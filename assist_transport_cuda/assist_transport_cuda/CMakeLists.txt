cmake_minimum_required(VERSION 3.5)
project(assist_transport_cuda)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)

set(required_dependencies
    "rclcpp"
    "std_msgs"
    "assist_ros2plugin"
    "assist_transport_cuda_msgs"
)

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

ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})

find_package(assist_core REQUIRED)
find_package(Sofa.Framework REQUIRED)
find_package(Sofa.Component.Collision.Detection.Algorithm REQUIRED)
find_package(Sofa.GUI REQUIRED)
find_package(Sofa.GUI.Component REQUIRED)
find_package(SofaCUDA REQUIRED)
find_package(ZLIB REQUIRED)
# Not pretty
cuda_include_directories("${SofaCUDA_SOURCE_DIR}")
cuda_include_directories("${CMAKE_BINARY_DIR}/include")
cuda_add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES} ${CUDA_SOURCES} ${README_FILES} OPTIONS ${VERBOSE_PTXAS} ${WINDOWSOPTIONS})


#add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )
target_link_libraries(${PROJECT_NAME}
    assist_core
    Sofa.Framework
    Sofa.Component.Collision.Detection.Algorithm
    Sofa.GUI
    Sofa.GUI.Component
    SofaCUDA
    ZLIB::ZLIB
)


ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})

ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src/)

ament_auto_package()
