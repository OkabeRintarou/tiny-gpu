cmake_minimum_required(VERSION 3.20)
project(tiny_gpu LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(tinygpu_sim STATIC
    sim/src/memory.cpp
    sim/src/trace.cpp
    sim/src/iss.cpp
    sim/src/iss_exec.cpp
    sim/src/runtime.cpp
)

target_include_directories(tinygpu_sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/sim/include
)

target_compile_options(tinygpu_sim PRIVATE
    -Wall -Wextra -Werror
)

enable_testing()

add_executable(m1_iss_tests
    tests/m1_iss/test_m1_iss.cpp
)

target_link_libraries(m1_iss_tests PRIVATE tinygpu_sim)
target_compile_options(m1_iss_tests PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(m1_iss_tests PRIVATE
    TINYGPU_KERNEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/build/kernels_m1"
)

add_test(NAME m1_iss_tests COMMAND m1_iss_tests)
