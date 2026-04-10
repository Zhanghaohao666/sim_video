cmake_minimum_required(VERSION 3.10)
project(drone_intercept_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gazebo REQUIRED)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_definitions(${GAZEBO_CXX_FLAGS})

add_library(drone_intercept_plugin SHARED src/drone_intercept_plugin.cc)
target_link_libraries(drone_intercept_plugin ${GAZEBO_LIBRARIES})
