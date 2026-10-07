cmake_minimum_required(VERSION 3.10)
project(assist_transport_sofa)

set(CMAKE_CXX_STANDARD 17)

include_directories(src/)


file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_MODULE_PATH \\$\\{CMAKE_MODULE_PATH\\} ${CMAKE_CURRENT_SOURCE_DIR}/../../cmake)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Eigen REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.SimpleApi REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.Framework REQUIRED)")

find_package(assist_core REQUIRED)
find_package(spdlog REQUIRED)

add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES})

add_colcon_cmake(${PROJECT_NAME} "list(APPEND CMAKE_PREFIX_PATH \"${CMAKE_BINARY_DIR}/_deps/spdlog-src/cmake/\")")

colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
    assist_ros2plugin
    assist_transport_sofa_msgs
)

target_link_libraries(${PROJECT_NAME}
    assist_core
    spdlog
    Sofa.SimpleApi
    Sofa.Framework
)

assist_create_plugin(${PROJECT_NAME}
    persistence [[silent]]
    auto-load [[
assist_ros2plugin
assist_sofa
]])

