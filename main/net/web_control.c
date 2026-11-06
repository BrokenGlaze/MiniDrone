#include "web_control.h"

#include "board_config.h"

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "WEB";

/* 由 EMBED_TXTFILES 生成的符号 */
extern const unsigned char index_html_start[] asm("_binary_index_html_start");
extern const unsigned char index_html_end[] asm("_binary_index_html_end");

/* ---------------- 串口日志镜像（网页控制台） ---------------- */
#define LOG_LINES     48
#define LOG_LINE_LEN  220
#define LOG_BATCH     12

static char s_log[LOG_LINES][LOG_LINE_LEN];
static int s_log_tail;
static int s_log_filled;
static uint32_t s_log_total;
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_log_hook_done;

typedef struct {
    float   throttle;
    bool    armed;
    bool    valid;
    int64_t last_us;
    float   kp;
    float   kd;
    float   out_limit;
    int     yaw_sign;
    float   sp_roll;
    float   sp_pitch;
    bool    auto_tune;
} cmd_store_t;

typedef struct {
    float roll, pitch, yaw;
    float fl, fr, rl, rr;
    float vbat;
    float thr;
    float acc[3];
    float gyro[3];
    bool  armed;
} telem_t;

static cmd_store_t s_cmd;
static telem_t s_tm;
static SemaphoreHandle_t s_lock;
static httpd_handle_t s_server;
static bool s_started;

/* 调参默认值，来自 board_config；网页可实时改写 */
static float s_kp = BOARD_ANGLE_KP;
static float s_kd = BOARD_RATE_KP;
static float s_lim = BOARD_PID_OUTPUT_LIMIT;
static int   s_ysign = BOARD_YAW_SIGN_DEFAULT;
static float s_sp_roll;
static float s_sp_pitch;
static bool  s_auto_tune = false;

/* ---------------- 简易 JSON 取值（够用且不引入依赖） ---------------- */
static bool json_get_number(const char *json, const char *key, float *out)
{
    char pat[24];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) {
        return false;
    }
    p = strchr(p, ':');
    if (!p) {
        return false;
    }
    *out = (float)atof(p + 1);
    return true;
}

/* ---------------- 串口日志捕获：一份写 UART，一份进环形缓冲 ---------------- */
static int log_capture(const char *fmt, va_list args)
{
    char tmp[LOG_LINE_LEN];
    va_list cp;
    va_copy(cp, args);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, cp);
    va_end(cp);

    if (n > 0) {
        size_t len = strcspn(tmp, "\r\n");   /* 只存第一行，去掉换行 */
        if (len > 0) {
            portENTER_CRITICAL(&s_log_mux);
            memcpy(s_log[s_log_tail], tmp, len);
            s_log[s_log_tail][len] = '\0';
            s_log_tail = (s_log_tail + 1) % LOG_LINES;
            if (s_log_filled < LOG_LINES) {
                s_log_filled++;
            }
            s_log_total++;
            portEXIT_CRITICAL(&s_log_mux);
        }
    }

    /* 原样输出到串口，保持 monitor 里的日志不变 */
    fputs(tmp, stdout);
    fflush(stdout);
    return n;
}

static void log_hook_install(void)
{
    if (s_log_hook_done) {
        return;
    }
    esp_log_set_vprintf(log_capture);
    s_log_hook_done = true;
}

/* 把一行日志转义成 JSON 字符串内容 */
static void json_escape_line(const char *src, char *dst, size_t dst_size)
{
    size_t o = 0;
    for (const char *p = src; *p && o + 2 < dst_size; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            dst[o++] = '\\';
            dst[o++] = (char)c;
        } else if (c < 0x20) {
            /* 控制字符丢掉，避免破坏 JSON */
        } else {
            dst[o++] = (char)c;
        }
    }
    dst[o] = '\0';
}

/* ---------------- HTTP 处理 ---------------- */
static esp_err_t root_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)index_html_start,
                           index_html_end - index_html_start);
}

static esp_err_t cmd_post(httpd_req_t *req)
{
    char body[160];
    size_t got = 0;

    if (req->content_len <= 0 || req->content_len >= sizeof(body)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad length");
    }
    while (got < req->content_len) {
        int r = httpd_req_recv(req, body + got, req->content_len - got);
        if (r <= 0) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "recv failed");
        }
        got += (size_t)r;
    }
    body[got] = '\0';

    float thr = 0.0f;
    float arm = 0.0f;
    json_get_number(body, "thr", &thr);
    json_get_number(body, "arm", &arm);

    if (!isfinite(thr) || thr < 0.0f) {
        thr = 0.0f;
    } else if (thr > BOARD_WEB_MAX_THROTTLE_PERCENT) {
        thr = BOARD_WEB_MAX_THROTTLE_PERCENT;
    }

    float kp = s_kp;
    float kd = s_kd;
    float lim = s_lim;
    float ysign = (float)s_ysign;
    float sp_roll = s_sp_roll;
    float sp_pitch = s_sp_pitch;
    float auto_tune = s_auto_tune ? 1.0f : 0.0f;
    json_get_number(body, "kp", &kp);
    json_get_number(body, "kd", &kd);
    json_get_number(body, "lim", &lim);
    json_get_number(body, "ysign", &ysign);
    json_get_number(body, "sr", &sp_roll);
    json_get_number(body, "sp", &sp_pitch);
    json_get_number(body, "auto", &auto_tune);

    /* 限幅保护：避免网页误填把增益推到危险值 */
    if (!isfinite(kp) || kp < 0.0f) {
        kp = 0.0f;
    } else if (kp > 30.0f) {
        kp = 30.0f;
    }
    if (!isfinite(kd) || kd < 0.0f) {
        kd = 0.0f;
    } else if (kd > 0.5f) {
        kd = 0.5f;
    }
    if (!isfinite(lim) || lim < 5.0f) {
        lim = 5.0f;
    } else if (lim > 45.0f) {
        lim = 45.0f;
    }
    int sign = (ysign >= 0.0f) ? 1 : -1;

    /* 摇杆目标倾角限幅 */
    if (!isfinite(sp_roll)) {
        sp_roll = 0.0f;
    } else if (sp_roll > BOARD_WEB_MAX_TILT_DEG) {
        sp_roll = BOARD_WEB_MAX_TILT_DEG;
    } else if (sp_roll < -BOARD_WEB_MAX_TILT_DEG) {
        sp_roll = -BOARD_WEB_MAX_TILT_DEG;
    }
    if (!isfinite(sp_pitch)) {
        sp_pitch = 0.0f;
    } else if (sp_pitch > BOARD_WEB_MAX_TILT_DEG) {
        sp_pitch = BOARD_WEB_MAX_TILT_DEG;
    } else if (sp_pitch < -BOARD_WEB_MAX_TILT_DEG) {
        sp_pitch = -BOARD_WEB_MAX_TILT_DEG;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cmd.throttle = thr;
    s_cmd.armed    = (arm > 0.5f);
    s_cmd.valid    = true;
    s_cmd.last_us  = esp_timer_get_time();
    s_cmd.kp       = kp;
    s_cmd.kd       = kd;
    s_cmd.out_limit = lim;
    s_cmd.yaw_sign  = sign;
    s_cmd.sp_roll   = sp_roll;
    s_cmd.sp_pitch  = sp_pitch;
    s_cmd.auto_tune = (auto_tune > 0.5f);
    s_kp = kp;
    s_kd = kd;
    s_lim = lim;
    s_ysign = sign;
    s_sp_roll = sp_roll;
    s_sp_pitch = sp_pitch;
    s_auto_tune = s_cmd.auto_tune;
    telem_t tm = s_tm;
    xSemaphoreGive(s_lock);

    /* 响应里直接带回遥测和当前参数，网页就不用再单独轮询 /state */
    char json[560];
    snprintf(json, sizeof(json),
             "{\"ok\":1,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
             "\"fl\":%.0f,\"fr\":%.0f,\"rl\":%.0f,\"rr\":%.0f,"
             "\"vbat\":%.2f,\"thr\":%.1f,\"armed\":%d,\"link\":1,"
             "\"kp\":%.2f,\"kd\":%.3f,\"lim\":%.0f,\"ysign\":%d,\"auto\":%d,"
             "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
             "\"gx\":%.0f,\"gy\":%.0f,\"gz\":%.0f}",
             tm.roll, tm.pitch, tm.yaw, tm.fl, tm.fr, tm.rl, tm.rr,
             tm.vbat, tm.thr, tm.armed ? 1 : 0, kp, kd, lim, sign,
             s_cmd.auto_tune ? 1 : 0,
             tm.acc[0], tm.acc[1], tm.acc[2],
             tm.gyro[0], tm.gyro[1], tm.gyro[2]);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t state_get(httpd_req_t *req)
{
    char json[420];

    xSemaphoreTake(s_lock, portMAX_DELAY);
    telem_t tm = s_tm;
    float kp = s_kp, kd = s_kd, lim = s_lim;
    int ysign = s_ysign;
    bool auto_tune = s_auto_tune;
    bool link = s_cmd.valid &&
                (esp_timer_get_time() - s_cmd.last_us <
                 (int64_t)BOARD_WEB_DEADMAN_MS * 1000);
    xSemaphoreGive(s_lock);

    snprintf(json, sizeof(json),
             "{\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
             "\"fl\":%.0f,\"fr\":%.0f,\"rl\":%.0f,\"rr\":%.0f,"
             "\"vbat\":%.2f,\"thr\":%.1f,\"armed\":%d,\"link\":%d,"
             "\"kp\":%.2f,\"kd\":%.3f,\"lim\":%.0f,\"ysign\":%d,\"auto\":%d}",
             tm.roll, tm.pitch, tm.yaw, tm.fl, tm.fr, tm.rl, tm.rr,
             tm.vbat, tm.thr, tm.armed ? 1 : 0, link ? 1 : 0, kp, kd, lim, ysign,
             auto_tune ? 1 : 0);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

/* GET /log?since=N：增量返回串口日志（每次最多 12 行） */
static esp_err_t log_get(httpd_req_t *req)
{
    char batch[LOG_BATCH][LOG_LINE_LEN];
    char esc[LOG_LINE_LEN * 2];
    char query[64];
    char val[16];
    int since = -1;

    if (httpd_req_get_url_query_len(req) > 0 &&
        httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "since", val, sizeof(val)) == ESP_OK) {
        since = atoi(val);
    }

    int oldest, total, from, to, count = 0;

    portENTER_CRITICAL(&s_log_mux);
    total = (int)s_log_total;
    oldest = total - s_log_filled;
    from = (since >= 0) ? since : total - LOG_BATCH;
    if (from < oldest) {
        from = oldest;
    }
    if (from > total) {
        from = total;
    }
    to = from + LOG_BATCH;
    if (to > total) {
        to = total;
    }
    for (int i = from; i < to; i++) {
        strncpy(batch[count], s_log[i % LOG_LINES], LOG_LINE_LEN - 1);
        batch[count][LOG_LINE_LEN - 1] = '\0';
        count++;
    }
    portEXIT_CRITICAL(&s_log_mux);

    char head[64];
    snprintf(head, sizeof(head), "{\"total\":%d,\"next\":%d,\"lines\":[", total, to);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send_chunk(req, head, HTTPD_RESP_USE_STRLEN);

    for (int i = 0; i < count; i++) {
        json_escape_line(batch[i], esc, sizeof(esc));
        char item[LOG_LINE_LEN * 2 + 4];
        int len = snprintf(item, sizeof(item), "%s\"%s\"", i ? "," : "", esc);
        httpd_resp_send_chunk(req, item, len);
    }

    httpd_resp_send_chunk(req, "]}", HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

/* ---------------- 初始化 ---------------- */
static bool wifi_start_ap(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS 初始化失败: %s", esp_err_to_name(err));
        return false;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wc = { 0 };
    strncpy((char *)wc.ap.ssid, BOARD_WIFI_SSID, sizeof(wc.ap.ssid) - 1);
    wc.ap.ssid_len = strlen(BOARD_WIFI_SSID);
    strncpy((char *)wc.ap.password, BOARD_WIFI_PASS, sizeof(wc.ap.password) - 1);
    wc.ap.channel = BOARD_WIFI_CHANNEL;
    wc.ap.max_connection = 2;
    wc.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wc.ap.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 2.4G 拥挤时 40MHz 容易受干扰，固定 20MHz 换稳定性 */
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);

    ESP_LOGI(TAG, "WiFi 热点已启动：%s / %s，浏览器打开 http://192.168.4.1",
             BOARD_WIFI_SSID, BOARD_WIFI_PASS);
    return true;
}

static esp_err_t favicon_get(httpd_req_t *req)
{
    return httpd_resp_send(req, NULL, 0);
}

static bool http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 6;
    cfg.lru_purge_enable = true;
    cfg.stack_size = 8192;          /* /log 需要约 3KB 局部缓冲 */
    cfg.keep_alive_enable = true;   /* 复用连接：10Hz 指令不再每条都新建 TCP */
    cfg.keep_alive_idle = 15;       /* 空闲连接保留 15 秒，减少 408/重连噪音 */
    cfg.recv_wait_timeout = 2;      /* 缩短半开连接占用 socket 的时间 */
    cfg.send_wait_timeout = 2;

    /* 这两类日志只是空闲连接超时/对端正常断开，属于噪音，别让它们刷屏 */
    esp_log_level_set("httpd_txrx", ESP_LOG_NONE);
    esp_log_level_set("httpd_uri", ESP_LOG_NONE);

    if (httpd_start(&s_server, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "HTTP 服务启动失败");
        return false;
    }

    httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_get };
    httpd_uri_t cmd  = { .uri = "/cmd", .method = HTTP_POST, .handler = cmd_post };
    httpd_uri_t st   = { .uri = "/state", .method = HTTP_GET, .handler = state_get };
    httpd_uri_t lg   = { .uri = "/log", .method = HTTP_GET, .handler = log_get };
    httpd_uri_t fav  = { .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_get };

    httpd_register_uri_handler(s_server, &root);
    httpd_register_uri_handler(s_server, &cmd);
    httpd_register_uri_handler(s_server, &st);
    httpd_register_uri_handler(s_server, &lg);
    httpd_register_uri_handler(s_server, &fav);

    ESP_LOGI(TAG, "HTTP 服务已启动，等待手机连接");
    return true;
}

void web_control_start(void)
{
    if (s_started) {
        return;
    }

    log_hook_install();   /* 先接管日志，WiFi 初始化日志也能在网页看到 */

    /* 复位原因也写进网页日志：反复出现欠压复位就说明电池/供电撑不住 WiFi */
    ESP_LOGW(TAG, "启动：复位原因=%d（0/1=上电, 5=欠压, 4=panic, 3=软件）",
             (int)esp_reset_reason());

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        ESP_LOGE(TAG, "创建互斥锁失败");
        return;
    }

    if (!wifi_start_ap()) {
        return;
    }
    if (!http_start()) {
        return;
    }
    s_started = true;
}

bool web_control_get(rc_cmd_t *out)
{
    if (!out) {
        return false;
    }

    out->throttle = 0.0f;
    out->armed = false;
    out->link_ok = false;

    if (!s_lock) {
        return false;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool fresh = s_cmd.valid &&
                 (esp_timer_get_time() - s_cmd.last_us <
                  (int64_t)BOARD_WEB_DEADMAN_MS * 1000);
    out->throttle = s_cmd.throttle;
    out->armed    = s_cmd.armed;
    out->link_ok  = fresh;
    out->kp       = s_kp;
    out->kd       = s_kd;
    out->out_limit = s_lim;
    out->yaw_sign = s_ysign;
    out->sp_roll  = s_sp_roll;
    out->sp_pitch = s_sp_pitch;
    out->auto_tune = s_auto_tune;
    xSemaphoreGive(s_lock);

    if (!fresh) {
        out->throttle = 0.0f;
        out->armed = false;
    }
    return fresh;
}

void web_control_telemetry(float roll, float pitch, float yaw,
                           float fl, float fr, float rl, float rr,
                           float vbat, float thr, bool armed,
                           const float accel_g[3], const float gyro_dps[3])
{
    if (!s_lock) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_tm.roll  = roll;
    s_tm.pitch = pitch;
    s_tm.yaw   = yaw;
    s_tm.fl = fl;
    s_tm.fr = fr;
    s_tm.rl = rl;
    s_tm.rr = rr;
    s_tm.vbat = vbat;
    s_tm.thr = thr;
    s_tm.acc[0]  = accel_g[0];
    s_tm.acc[1]  = accel_g[1];
    s_tm.acc[2]  = accel_g[2];
    s_tm.gyro[0] = gyro_dps[0];
    s_tm.gyro[1] = gyro_dps[1];
    s_tm.gyro[2] = gyro_dps[2];
    s_tm.armed = armed;
    xSemaphoreGive(s_lock);
}
