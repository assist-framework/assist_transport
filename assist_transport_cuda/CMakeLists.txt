if(CMAKE_CUDA_COMPILER)
if (TARGET SofaCUDA.Core)
    add_ros2_plugin(assist_transport_cuda)
endif()
endif()


