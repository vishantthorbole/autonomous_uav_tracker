cmake_minimum_required(VERSION 3.16)
project(autonomous_uav_tracker LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

add_executable(test_pid src/pid_controller.cpp tests/test_pid.cpp)
target_include_directories(test_pid PRIVATE include)
target_compile_options(test_pid PRIVATE -Wall -Wextra -Werror)

add_executable(test_vision src/vision_tracker.cpp tests/test_vision.cpp)
target_include_directories(test_vision PRIVATE include)
target_include_directories(test_vision SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_vision PRIVATE ${OpenCV_LIBS} Threads::Threads)
target_compile_options(test_vision PRIVATE -Wall -Wextra -Werror)
find_package(MAVSDK REQUIRED)

add_library(flight_controller src/flight_controller.cpp)
target_include_directories(flight_controller PUBLIC include)
target_compile_options(flight_controller PRIVATE -Wall -Wextra -Werror)
target_link_libraries(flight_controller PUBLIC MAVSDK::mavsdk)

add_executable(test_flight tests/test_flight.cpp)
target_compile_options(test_flight PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_flight PRIVATE flight_controller)
add_library(tracker_controller
    src/tracker_controller.cpp
    src/pid_controller.cpp
)
target_include_directories(tracker_controller PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_compile_options(tracker_controller PRIVATE -Wall -Wextra -Werror)
target_link_libraries(tracker_controller PUBLIC flight_controller ${OpenCV_LIBS})

add_executable(test_tracker tests/test_tracker.cpp)
target_compile_options(test_tracker PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test_tracker PRIVATE tracker_controller)
add_executable(uav_tracker src/main.cpp)
target_compile_options(uav_tracker PRIVATE -Wall -Wextra -Werror)
target_link_libraries(uav_tracker PRIVATE tracker_controller)