cmake_minimum_required(VERSION 3.10)
project(assist_transport_general_msgs)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)

file(GLOB_RECURSE MESSAGE_FILES
    "*.msg"
    "*.srv"
)

add_library(${PROJECT_NAME} INTERFACE ${MESSAGE_FILES})

colcon_link_libraries(${PROJECT_NAME}
    std_msgs
    geometry_msgs
)
