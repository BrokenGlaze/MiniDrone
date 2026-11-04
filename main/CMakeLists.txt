# 自动收集 main 目录下所有 .c / .cpp 源文件，新增文件后执行 idf.py reconfigure 即可
file(GLOB_RECURSE ALL_C_SRCS   "./*.c")
file(GLOB_RECURSE ALL_CPP_SRCS "./*.cpp")

idf_component_register(SRCS ${ALL_C_SRCS} ${ALL_CPP_SRCS}
                       INCLUDE_DIRS "." "drivers" "algorithm" "flight" "net"
                       EMBED_TXTFILES "index.html")
