cmake_minimum_required(VERSION 3.16)
project(ZTMKontrolEQ8 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(ztm8_kontroleq MODULE src/kontroleq_clap.cpp)
target_include_directories(ztm8_kontroleq PRIVATE src third_party/clap/include)
target_compile_options(ztm8_kontroleq PRIVATE -O3 -fvisibility=hidden -Wall -Wextra -pthread)
target_link_options(ztm8_kontroleq PRIVATE
    -pthread
    -s
    -static-libstdc++
    -static-libgcc
    -Wl,--exclude-libs,ALL
)
set_target_properties(ztm8_kontroleq PROPERTIES
    PREFIX ""
    SUFFIX ".clap"
    OUTPUT_NAME "ZTM KontrolEQ8"
)
