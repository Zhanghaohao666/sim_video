cmake_minimum_required(VERSION 3.10)
project(precision_drop_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gazebo REQUIRED)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_definitions(${GAZEBO_CXX_FLAGS})

add_library(precision_drop_drone_plugin SHARED src/precision_drop_drone_plugin.cc)
target_link_libraries(precision_drop_drone_plugin ${GAZEBO_LIBRARIES})

add_library(payload_ballistics_plugin SHARED src/payload_ballistics_plugin.cc)
target_link_libraries(payload_ballistics_plugin ${GAZEBO_LIBRARIES})
