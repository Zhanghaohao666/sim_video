cmake_minimum_required(VERSION 3.10)
project(dynamic_landing_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(gazebo REQUIRED)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_definitions(${GAZEBO_CXX_FLAGS})

add_library(truck_motion_plugin SHARED src/truck_motion_plugin.cc)
target_link_libraries(truck_motion_plugin ${GAZEBO_LIBRARIES})

add_library(platform_motion_plugin SHARED src/platform_motion_plugin.cc)
target_link_libraries(platform_motion_plugin ${GAZEBO_LIBRARIES})

add_library(iris_autopilot_plugin SHARED src/iris_autopilot_plugin.cc)
target_link_libraries(iris_autopilot_plugin ${GAZEBO_LIBRARIES})
