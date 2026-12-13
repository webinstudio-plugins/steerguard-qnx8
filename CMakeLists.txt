cmake_minimum_required(VERSION 3.16)
project(steerguard_qnx8 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(SG_ENABLE_HEAP_WRAP "Enable linker -Wl,--wrap=malloc zero-heap proof" OFF)

add_library(steerguard_core STATIC src/steerguard_core.c)
target_include_directories(steerguard_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(steerguard_core PRIVATE -Wall -Wextra -Werror -Wpedantic)

add_executable(test_steerguard_kernel tests/test_steerguard_kernel.c)
target_link_libraries(test_steerguard_kernel PRIVATE steerguard_core)
target_compile_options(test_steerguard_kernel PRIVATE -Wall -Wextra -Werror)

if(SG_ENABLE_HEAP_WRAP)
    target_compile_definitions(test_steerguard_kernel PRIVATE SG_HEAP_WRAP=1)
    target_link_options(test_steerguard_kernel PRIVATE
        -Wl,--wrap=malloc
        -Wl,--wrap=calloc
        -Wl,--wrap=realloc
        -Wl,--wrap=free
    )
endif()

add_executable(bench_and_trace src/bench_and_trace.c)
target_link_libraries(bench_and_trace PRIVATE steerguard_core)
target_compile_options(bench_and_trace PRIVATE -Wall -Wextra -Werror)

enable_testing()
add_test(NAME steerguard_safety_kernel COMMAND test_steerguard_kernel)
