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

add_executable(iss_tests
    tests/iss/test_iss.cpp
)

target_link_libraries(iss_tests PRIVATE tinygpu_sim)
target_compile_options(iss_tests PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(iss_tests PRIVATE
    TINYGPU_KERNEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/build/kernels"
)

add_test(NAME iss_tests COMMAND iss_tests)
