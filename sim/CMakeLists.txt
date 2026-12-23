cmake_minimum_required(VERSION 3.22)

project(ratatech_simulate CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_subdirectory(../core core)

add_executable(${CMAKE_PROJECT_NAME} src/basic.cpp)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE core mujoco glfw)
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
