cmake_minimum_required(VERSION 3.10)
project(ff_lins)

## Build Options

set(CMAKE_CXX_STANDARD 17)
# Prefer a local Ceres (>=2.1) over the system 1.14 package when available.
list(PREPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
if (CMAKE_BUILD_TYPE STREQUAL Release)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -O3")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3")
endif()

## ThirdParty Libraries

# glog
list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

# abseil
set(ABSL_PROPAGATE_CXX_STD ON CACHE BOOL "" FORCE)
set(ABSL_BUILD_TESTING OFF CACHE BOOL "" FORCE)
add_subdirectory(thirdparty/abseil-cpp-20230125.0)

## Core library (sources still under ff_lins/ directory)

add_subdirectory(ff_lins)

## Executable

find_package(catkin REQUIRED COMPONENTS
    roscpp std_msgs sensor_msgs nav_msgs geometry_msgs
    pcl_conversions rosbag tf2_ros)
catkin_package(
    LIBRARIES
    CATKIN_DEPENDS roscpp std_msgs sensor_msgs nav_msgs geometry_msgs
                   pcl_conversions rosbag tf2_ros)
include_directories(
    ${catkin_INCLUDE_DIRS})

include_directories(
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/ff_lins)
add_executable(${PROJECT_NAME}_ros
    ROS/main.cc
    ROS/fusion.cc
    ROS/lidar/lidar_converter.cc
    ROS/lidar/lidar_viewer_rviz.cc)

option(FF_LINS_WITH_LIVOX "Enable Livox CustomMsg input for R3LIVE" OFF)
if(FF_LINS_WITH_LIVOX)
    find_package(livox_ros_driver REQUIRED)
    target_include_directories(${PROJECT_NAME}_ros PRIVATE ${livox_ros_driver_INCLUDE_DIRS})
    add_dependencies(${PROJECT_NAME}_ros ${livox_ros_driver_EXPORTED_TARGETS})
else()
    target_compile_definitions(${PROJECT_NAME}_ros PRIVATE DISABLE_LIVOX)
endif()

add_dependencies(${PROJECT_NAME}_ros ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_ros
    ${catkin_LIBRARIES}
    ff_lins
    stdc++fs)

# PCL
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
target_link_libraries(${PROJECT_NAME}_ros ${PCL_LIBRARIES})
