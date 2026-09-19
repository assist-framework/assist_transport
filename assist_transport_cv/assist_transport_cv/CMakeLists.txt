cmake_minimum_required(VERSION 3.10)
project(assist_transport_cv)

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
find_package(assist_cv REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )


colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    std_msgs
    image_transport
    assist_ros2plugin
    cv_bridge
)

target_link_libraries(${PROJECT_NAME} assist_core assist_cv)
            
assist_create_autoload(${PROJECT_NAME}  
    assist_ros2plugin
    assist_cv
)
