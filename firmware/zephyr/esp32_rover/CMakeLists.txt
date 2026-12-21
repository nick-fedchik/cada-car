cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(cada_esp32_rover_zephyr LANGUAGES C)

set(CADA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

target_sources(app PRIVATE
    src/main.c
    ${CADA_ROOT}/core/cada_fsm.c
    ${CADA_ROOT}/core/cada_i2c_drivers.c
    ${CADA_ROOT}/core/cada_surface_ml.c
    ${CADA_ROOT}/core/cada_guard.c
    ${CADA_ROOT}/core/cada_docking.c
)

target_include_directories(app PRIVATE
    ${CADA_ROOT}/include
    ${CADA_ROOT}/core
    ${CADA_ROOT}/firmware/common
)

target_compile_options(app PRIVATE -Wall -Wextra -Werror)
