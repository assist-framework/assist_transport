# cmake/FindEigen.cmake
find_package(Eigen3 REQUIRED)
if(NOT TARGET Eigen)
    add_library(Eigen INTERFACE IMPORTED)
    target_link_libraries(Eigen INTERFACE Eigen3::Eigen)
endif()
