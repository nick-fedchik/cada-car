cmake_minimum_required(VERSION 3.20)
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()
project(cada_car VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(CADA_STRICT_WARNINGS "Treat compiler warnings in project C code as errors" ON)

set(CADA_WARN_FLAGS -Wall -Wextra -Wpedantic)
if(CADA_STRICT_WARNINGS)
    list(APPEND CADA_WARN_FLAGS -Werror)
endif()

find_package(Threads REQUIRED)

# 1. OS-free deterministic core (shared across FreeRTOS, Zephyr, and Linux host tools)
add_library(cada_core STATIC
    core/cada_fsm.c
    core/cada_i2c_drivers.c
    core/cada_surface_ml.c
    core/cada_guard.c
    core/cada_docking.c
)
target_include_directories(cada_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(cada_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core)
target_compile_options(cada_core PRIVATE ${CADA_WARN_FLAGS})

# 2. POSIX UDP client engine (100 ms monotonic heartbeat + oscillogram ring buffers)
add_library(cada_client STATIC
    client/cada_client.c
)
target_include_directories(cada_client PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(cada_client PUBLIC cada_core Threads::Threads)
target_compile_options(cada_client PRIVATE ${CADA_WARN_FLAGS})

# 3. Host chassis simulator & console gamepad/CLI controller
add_executable(cada_sim tools/cada_sim.c)
target_link_libraries(cada_sim PRIVATE cada_core)
target_compile_options(cada_sim PRIVATE ${CADA_WARN_FLAGS})

add_executable(cada_ctl tools/cada_ctl.c)
target_link_libraries(cada_ctl PRIVATE cada_client)
target_compile_options(cada_ctl PRIVATE ${CADA_WARN_FLAGS})

# 4. Golden vector generator & CTest suite
enable_testing()

add_executable(generate_vectors tests/generate_vectors.c)
target_include_directories(generate_vectors PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(generate_vectors PRIVATE ${CADA_WARN_FLAGS})

set(CADA_QEMU_ENV "")
if(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64" AND EXISTS "/usr/aarch64-linux-gnu")
    set(CADA_QEMU_ENV "QEMU_LD_PREFIX=/usr/aarch64-linux-gnu")
elseif(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "armv7l" AND EXISTS "/usr/arm-linux-gnueabihf")
    set(CADA_QEMU_ENV "QEMU_LD_PREFIX=/usr/arm-linux-gnueabihf")
endif()

add_executable(test_proto_and_fsm tests/test_proto_and_fsm.c)
target_link_libraries(test_proto_and_fsm PRIVATE cada_core)
target_compile_options(test_proto_and_fsm PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME proto_and_fsm COMMAND test_proto_and_fsm)

add_executable(test_onboard_modules
    tests/test_onboard_modules.c
    firmware/freertos/esp32_rover/main/rover_main.c
    firmware/freertos/esp32_cam/main/cam_main.c
)
target_include_directories(test_onboard_modules PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/tests
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/common
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/freertos/esp32_rover/main
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/freertos/esp32_cam/main
)
target_link_libraries(test_onboard_modules PRIVATE cada_core)
target_compile_options(test_onboard_modules PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME onboard_modules COMMAND test_onboard_modules)

add_executable(test_client_and_deadman tests/test_client_and_deadman.c)
target_link_libraries(test_client_and_deadman PRIVATE cada_client)
target_compile_options(test_client_and_deadman PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME client_and_deadman COMMAND test_client_and_deadman $<TARGET_FILE:cada_sim>)

if(CADA_QEMU_ENV)
    set_tests_properties(proto_and_fsm onboard_modules client_and_deadman
        PROPERTIES ENVIRONMENT "${CADA_QEMU_ENV}")
endif()
