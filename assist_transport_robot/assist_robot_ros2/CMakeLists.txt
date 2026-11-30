cmake_minimum_required(VERSION 3.10)
project(assist_robot_ros2)

set(CMAKE_CXX_STANDARD 17)

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)
find_package(assist_robot REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )

target_link_libraries(${PROJECT_NAME} 
    assist_core 
    assist_robot
)

colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    std_msgs
    sensor_msgs
    trajectory_msgs
    image_transport
    geometry_msgs
    assist_ros2plugin
    assist_robot_msgs
)

assist_create_plugin(${PROJECT_NAME}
    persistence [[silent]]
    auto-load [[
assist_ros2plugin
assist_robot
]])


