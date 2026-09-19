cmake_minimum_required(VERSION 3.10)
project(assist_transport_general)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/)

set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )

colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
    trajectory_msgs
    assist_ros2plugin
    assist_transport_general_msgs
)

target_link_libraries(${PROJECT_NAME} assist_core)

assist_create_autoload(${PROJECT_NAME} assist_ros2plugin)
