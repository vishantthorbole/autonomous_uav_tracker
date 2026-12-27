cmake_minimum_required(VERSION 3.16)
project(autonomous_uav_tracker LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(test_pid src/pid_controller.cpp tests/test_pid.cpp)
target_include_directories(test_pid PRIVATE include)
target_compile_options(test_pid PRIVATE -Wall -Wextra -Werror)
