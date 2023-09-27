cmake_minimum_required(VERSION 3.5)
project(assist_eigen_ros2)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(assist_ros2plugin REQUIRED)
find_package(assist_transport_general_msgs REQUIRED)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

set(required_dependencies
    "rclcpp"
    "std_msgs"
    "image_transport"
    "geometry_msgs"
    "std_msgs"
    "assist_ros2plugin"
    "assist_transport_general_msgs"
    "assist_eigen_msgs"
)



file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})

find_package(assist_core REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )
target_link_libraries(${PROJECT_NAME} assist_core )
                      
ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})

ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src/)

ament_auto_package()


