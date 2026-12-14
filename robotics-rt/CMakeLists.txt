cmake_minimum_required(VERSION 3.20)
project(bigboi_robotics_rt LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenMP)

# Portable SIMD profile: HP Z820 Xeon E5-2670 v1 (Sandy Bridge) supports AVX1/SSE4.2 ONLY (no AVX2/FMA!)
if(MSVC)
    add_compile_options(/W3 /O2 /EHsc /arch:AVX)
else()
    add_compile_options(-Wall -Wextra -O3 -march=sandybridge)
endif()

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(gen_test_clouds tools/gen_test_clouds.cpp)

add_executable(synthetic_pipeline_tests tests/synthetic_pipeline_tests.cpp)
if(OpenMP_CXX_FOUND)
    target_link_libraries(synthetic_pipeline_tests PRIVATE OpenMP::OpenMP_CXX)
endif()

add_executable(operator_server src/remote/operator_server.cpp)
if(OpenMP_CXX_FOUND)
    target_link_libraries(operator_server PRIVATE OpenMP::OpenMP_CXX)
endif()
if(WIN32)
    target_link_libraries(operator_server PRIVATE ws2_32)
endif()

enable_testing()
add_test(NAME generate_synthetic_suite COMMAND gen_test_clouds --out-dir ${CMAKE_CURRENT_BINARY_DIR}/test_data --seed 42)
add_test(NAME verify_modular_pipeline  COMMAND synthetic_pipeline_tests --test-data ${CMAKE_CURRENT_BINARY_DIR}/test_data)
