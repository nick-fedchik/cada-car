cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cada_esp32_cam_zephyr LANGUAGES C)

set(CADA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

target_sources(app PRIVATE
    src/main.c
)

target_include_directories(app PRIVATE
    ${CADA_ROOT}/include
    ${CADA_ROOT}/firmware/common
)

target_compile_options(app PRIVATE -Wall -Wextra -Werror)
