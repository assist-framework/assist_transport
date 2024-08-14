cmake_minimum_required(VERSION 3.5)
project(assist_transport_general_msgs)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

set(CMAKE_CXX_FLAGS -Wl,--no-as-needed)

file(GLOB_RECURSE MESSAGE_FILES
    "*.msg"
    "*.srv"
)

colcon_link_libraries(${PROJECT_NAME}
    std_msgs
    geometry_msgs
)

add_library(${PROJECT_NAME} ${MESSAGE_FILES})
target_link_libraries(${PROJECT_NAME} )
