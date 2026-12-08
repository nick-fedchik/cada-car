cmake_minimum_required(VERSION 3.20)
project(cada_car VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(CADA_BUILD_C2 "Build SDL2 + Dear ImGui + ImPlot C2 dashboard" ON)
option(CADA_ENABLE_CUDA_TRT "Enable NVIDIA Ampere GPU pipeline (nvJPEG + CUDA-OpenGL Interop)" OFF)
option(CADA_STRICT_WARNINGS "Treat compiler warnings in project C/C++ code as errors" ON)

set(CADA_WARN_FLAGS -Wall -Wextra -Wpedantic)
if(CADA_STRICT_WARNINGS)
    list(APPEND CADA_WARN_FLAGS -Werror)
endif()

find_package(Threads REQUIRED)

# 1. OS-free deterministic core (shared with ESP-IDF firmware)
add_library(cada_core STATIC
    core/cada_fsm.c
)
target_include_directories(cada_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(cada_core PRIVATE ${CADA_WARN_FLAGS})

# 2. POSIX UDP client engine (100 ms monotonic heartbeat + oscillogram ring buffers)
add_library(cada_client STATIC
    client/cada_client.c
)
target_include_directories(cada_client PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(cada_client PUBLIC cada_core Threads::Threads)
target_compile_options(cada_client PRIVATE ${CADA_WARN_FLAGS})

# 3. Pre-hardware chassis simulator & console gamepad controller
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

add_executable(test_proto_and_fsm tests/test_proto_and_fsm.c)
target_link_libraries(test_proto_and_fsm PRIVATE cada_core)
target_compile_options(test_proto_and_fsm PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME proto_and_fsm COMMAND test_proto_and_fsm)

add_executable(test_client_and_deadman tests/test_client_and_deadman.c)
target_link_libraries(test_client_and_deadman PRIVATE cada_client)
target_compile_options(test_client_and_deadman PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME client_and_deadman COMMAND test_client_and_deadman $<TARGET_FILE:cada_sim>)
if(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64" AND EXISTS "/usr/aarch64-linux-gnu")
    set_tests_properties(client_and_deadman PROPERTIES ENVIRONMENT "QEMU_LD_PREFIX=/usr/aarch64-linux-gnu")
endif()

add_executable(test_autopilot tests/test_autopilot.cpp)
target_include_directories(test_autopilot PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/c2
)
target_compile_options(test_autopilot PRIVATE ${CADA_WARN_FLAGS})
add_test(NAME autopilot_preempt COMMAND test_autopilot)

# 5. Stationary C2 Dashboard (SDL2 + OpenGL 3 + Dear ImGui + ImPlot + libturbojpeg / optional nvJPEG)
if(CADA_BUILD_C2 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui/imgui.cpp")
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(SDL2 QUIET sdl2)
        pkg_check_modules(TURBOJPEG QUIET libturbojpeg)
    endif()
    find_package(OpenGL QUIET)

    if(SDL2_FOUND AND TURBOJPEG_FOUND AND OpenGL_FOUND)
        add_library(cada_imgui STATIC
            third_party/imgui/imgui.cpp
            third_party/imgui/imgui_draw.cpp
            third_party/imgui/imgui_tables.cpp
            third_party/imgui/imgui_widgets.cpp
            third_party/imgui/backends/imgui_impl_sdl2.cpp
            third_party/imgui/backends/imgui_impl_opengl3.cpp
            third_party/implot/implot.cpp
            third_party/implot/implot_items.cpp
        )
        target_include_directories(cada_imgui SYSTEM PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui
            ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui/backends
            ${CMAKE_CURRENT_SOURCE_DIR}/third_party/implot
            ${SDL2_INCLUDE_DIRS}
        )

        add_executable(cada_c2
            c2/main.cpp
            c2/mjpeg_receiver.cpp
        )
        target_include_directories(cada_c2 PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/include
            ${CMAKE_CURRENT_SOURCE_DIR}/c2
            ${TURBOJPEG_INCLUDE_DIRS}
        )
        target_link_libraries(cada_c2 PRIVATE
            cada_client
            cada_imgui
            ${SDL2_LIBRARIES}
            ${TURBOJPEG_LIBRARIES}
            OpenGL::GL
            dl
        )
        target_compile_options(cada_c2 PRIVATE $<$<COMPILE_LANGUAGE:C,CXX>:${CADA_WARN_FLAGS}>)

        if(CADA_ENABLE_CUDA_TRT)
            if(NOT DEFINED CMAKE_CUDA_COMPILER AND EXISTS "/usr/local/cuda/bin/nvcc")
                set(CMAKE_CUDA_COMPILER "/usr/local/cuda/bin/nvcc")
            endif()
            set(CMAKE_CUDA_STANDARD 17)
            set(CMAKE_CUDA_STANDARD_REQUIRED ON)
            enable_language(CUDA)
            find_package(CUDAToolkit REQUIRED)
            set_target_properties(cada_c2 PROPERTIES CUDA_ARCHITECTURES "86;87")
            target_sources(cada_c2 PRIVATE c2/ampere_gpu_pipeline.cu)
            target_compile_definitions(cada_c2 PRIVATE CADA_HAVE_AMPERE_GPU=1)
            target_link_libraries(cada_c2 PRIVATE CUDA::cudart CUDA::nvjpeg)

            find_path(TENSORRT_INCLUDE_DIR NvInfer.h
                PATHS /usr/include /usr/include/aarch64-linux-gnu /usr/include/x86_64-linux-gnu /usr/local/include)
            find_library(TENSORRT_LIBRARY nvinfer
                PATHS /usr/lib /usr/lib/aarch64-linux-gnu /usr/lib/x86_64-linux-gnu /usr/local/lib)
            if(TENSORRT_INCLUDE_DIR AND TENSORRT_LIBRARY)
                message(STATUS "TensorRT enabled for cada_c2: ${TENSORRT_LIBRARY}")
                target_include_directories(cada_c2 PRIVATE ${TENSORRT_INCLUDE_DIR})
                target_link_libraries(cada_c2 PRIVATE ${TENSORRT_LIBRARY})
                target_compile_definitions(cada_c2 PRIVATE CADA_HAVE_TENSORRT=1)
            endif()
        endif()

        add_executable(cada_mjpeg_sim tools/cada_mjpeg_sim.c)
        target_include_directories(cada_mjpeg_sim PRIVATE ${TURBOJPEG_INCLUDE_DIRS})
        target_link_libraries(cada_mjpeg_sim PRIVATE ${TURBOJPEG_LIBRARIES} Threads::Threads m)
        target_compile_options(cada_mjpeg_sim PRIVATE ${CADA_WARN_FLAGS})
    else()
        message(STATUS "cada_c2 skipped: SDL2, OpenGL, or libturbojpeg not found for target architecture")
    endif()
endif()
