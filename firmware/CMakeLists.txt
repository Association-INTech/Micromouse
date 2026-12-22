cmake_minimum_required(VERSION 3.22)

set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cubemx/cmake/gcc-arm-none-eabi.cmake)

project(ratatech C CXX ASM)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_subdirectory(cubemx)
add_subdirectory(../core core)
target_link_libraries(${CMAKE_PROJECT_NAME} core)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE include)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE src/app_main.cpp)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
