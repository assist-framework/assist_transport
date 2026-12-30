cmake_minimum_required(VERSION 3.10)
project(assist_transport_general_msgs)
set(CMAKE_CXX_STANDARD 17)


file(GLOB_RECURSE MESSAGE_FILES CONFIGURE_DEPENDS
    "*.msg"
    "*.srv"
)

add_library(${PROJECT_NAME} INTERFACE ${MESSAGE_FILES})

colcon_link_libraries(${PROJECT_NAME}
    std_msgs
    geometry_msgs
)
