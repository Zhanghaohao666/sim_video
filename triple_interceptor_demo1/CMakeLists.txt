cmake_minimum_required(VERSION 3.10)
project(triple_interceptor_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gazebo REQUIRED)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_definitions(${GAZEBO_CXX_FLAGS})

add_library(triple_interceptor_plugin SHARED src/triple_interceptor_plugin.cc)
target_link_libraries(triple_interceptor_plugin ${GAZEBO_LIBRARIES})
