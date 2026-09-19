cmake_minimum_required(VERSION 3.10)
project(assist_transport_cuda)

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

file(GLOB_RECURSE CUDA_SOURCES
    "src/*.cu"
)

find_package(CUDAToolkit REQUIRED)
find_package(assist_core REQUIRED)
find_package(spdlog REQUIRED)

# ---------------------------------------------------------------------------
# Standalone colcon CMake generation
# ---------------------------------------------------------------------------

# Must be available before importing SOFA package configs.
add_colcon_cmake_pre(${PROJECT_NAME}
    "set(CMAKE_MODULE_PATH \\$\\{CMAKE_MODULE_PATH\\} ${CMAKE_CURRENT_SOURCE_DIR}/../../cmake)"
)
add_colcon_cmake_pre(${PROJECT_NAME}
    "find_package(Eigen REQUIRED)"
)

# SOFA packages used for headers/configuration in the standalone colcon build.
# IMPORTANT: do NOT find_package(SofaCUDA.Core) here and do NOT put it in
# colcon_link_libraries().  Its exported build-tree config currently contains
# a malformed INTERFACE_INCLUDE_DIRECTORIES path.
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.SimpleApi REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.Framework REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.GL REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "find_package(Sofa.Component.Mass REQUIRED)")
add_colcon_cmake(${PROJECT_NAME} "link_directories(\"${ASSIST_INSTALL_LIBS}\")")

add_colcon_cmake(${PROJECT_NAME} "")
add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_CUDA_COMPILER ${CMAKE_CUDA_COMPILER})")
add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_CUDA_ARCHITECTURES ${CMAKE_CUDA_ARCHITECTURES})")

# Explicit include paths for SofaCUDA in the standalone colcon build.
add_colcon_cmake(${PROJECT_NAME} "")
add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${SofaCUDA_SOURCE_DIR}/src\")")
add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${SofaCUDA.Core_SOURCE_DIR}/src\")")
add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${CMAKE_BINARY_DIR}/include/SofaCUDA.Core/SofaCUDA.Core/\")")

include_directories("${CMAKE_CURRENT_SOURCE_DIR}/src")

add_library(${PROJECT_NAME} SHARED
    ${HEADER_FILES}
    ${SOURCE_FILES}
    ${CUDA_SOURCES}
    ${README_FILES}
)

# Main Assist build: SofaCUDA.Core is already a real target because SofaCUDA is
# built in-tree.
target_link_libraries(${PROJECT_NAME}
    assist_core
    spdlog
    CUDA::cublas
    Sofa.Framework
    Sofa.GL
    Sofa.Component.Mass
    SofaCUDA.Core
)


# ROS/ament dependencies only.
colcon_link_libraries(${PROJECT_NAME}
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
    assist_ros2plugin
)


assist_create_autoload(${PROJECT_NAME}
    assist_ros2plugin
    assist_sofa
)
