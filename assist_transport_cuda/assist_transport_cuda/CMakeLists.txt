cmake_minimum_required(VERSION 3.5)
project(assist_transport_cuda)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)
include_directories(src/)
set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)
enable_language(CUDA)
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

#find_package(spdlog_header_only REQUIRED)
find_package(tight_inclusion REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(assist_core REQUIRED)
# find_package(Sofa.SimpleApi REQUIRED)
find_package(Sofa.Framework REQUIRED)
find_package(Sofa.GL REQUIRED)
find_package(Sofa.Component.Mass REQUIRED)
# find_package(Sofa.Component.Collision.Detection.Algorithm REQUIRED)
#find_package(SofaCUDA.Core REQUIRED)
find_package(spdlog REQUIRED)

# find_package(SofaCUDA REQUIRED)
# find_package(SofaCUDA.Core REQUIRED)
# Not pretty

#get_target_property(SOFA_CUDA_CORE_INCLUDE_DIRS SofaCUDA.Core INCLUDE_DIRECTORIES)

add_colcon_cmake(${PROJECT_NAME} "set(SofaCUDA_FOUND TRUE)")
add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_CUDA_COMPILER ${CMAKE_CUDA_COMPILER})")
add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_CUDA_ARCHITECTURES ${CMAKE_CUDA_ARCHITECTURES})")
add_colcon_cmake(${PROJECT_NAME} "set(CMAKE_CUDA_HOST_COMPILER ${CMAKE_CUDA_HOST_COMPILER})")
add_colcon_cmake(${PROJECT_NAME} "set(CUDA_HOST_COMPILER ${CUDA_HOST_COMPILER})")

add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${SofaCUDA_SOURCE_DIR}/src\")")
add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${SofaCUDA.Core_SOURCE_DIR}/src\")")
add_colcon_cmake(${PROJECT_NAME} "include_directories(\"${CMAKE_BINARY_DIR}/include/SofaCUDA.Core/SofaCUDA.Core/\")")

include_directories("${SofaCUDA_SOURCE_DIR}")
include_directories("${CMAKE_BINARY_DIR}/include")
add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES} ${CUDA_SOURCES} ${README_FILES})
#add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )
target_link_libraries(${PROJECT_NAME}
    assist_core
    # tight_inclusion
    # spdlog_header_only
    Sofa.Framework
    Sofa.GL
    Sofa.Component.Mass
    # Sofa.SimpleApi
    # Sofa.Component.Collision.Detection.Algorithm
    # SofaCUDA
#    SofaCUDA.Core
    CUDA::cublas
    spdlog
)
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
