cmake_minimum_required(VERSION 3.5)
project(assist_robot_msgs)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)

set(required_dependencies_interface
    "std_msgs"
    "geometry_msgs"
)

file(GLOB_RECURSE MESSAGE_FILES
    RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}
    "*.msg"
    "*.srv"

)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MESSAGE_FILES}
  DEPENDENCIES builtin_interfaces ${required_dependencies_interface}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
