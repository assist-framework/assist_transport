cmake_minimum_required(VERSION 3.10)
project(assist_eigen_ros2)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )


colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    image_transport
    geometry_msgs
    std_msgs
    assist_ros2plugin
    assist_transport_general_msgs
    assist_eigen_msgs
)

target_link_libraries(${PROJECT_NAME} assist_core )

assist_create_autoload(${PROJECT_NAME}  assist_ros2plugin)
