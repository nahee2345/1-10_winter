cmake_minimum_required(VERSION 3.16)
project(tt02_live_bridge LANGUAGES CXX)

# Jazzy vendor packages expose imported Gazebo targets, even when pkg-config
# cannot discover the vendor installation. Native Harmonic is also supported.
find_package(gz_transport_vendor QUIET)
find_package(gz_msgs_vendor QUIET)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(Threads REQUIRED)

set(TT02_TEST_MAX_SPEED_KMH "10" CACHE STRING "Native trial speed cap (km/h)")
if(NOT TT02_TEST_MAX_SPEED_KMH MATCHES "^(3|6|8|10|11|15)$")
    message(FATAL_ERROR "Invalid TT02_TEST_MAX_SPEED_KMH")
endif()

add_library(live_bridge SHARED ../live_camera_bridge.cc)
target_compile_features(live_bridge PRIVATE cxx_std_17)
target_compile_definitions(live_bridge PRIVATE TT02_TEST_MAX_SPEED_KMH=${TT02_TEST_MAX_SPEED_KMH})
target_link_libraries(live_bridge PRIVATE gz-transport13::gz-transport13 gz-msgs10::gz-msgs10 Threads::Threads)
set_target_properties(live_bridge PROPERTIES PREFIX "" OUTPUT_NAME "live_bridge")

option(TT02_ROS2_IMAGE "Build native ROS image subscriber" OFF)
if(TT02_ROS2_IMAGE)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(sensor_msgs REQUIRED)
    add_library(ros76_image_rx SHARED ../ros76_image_rx.cc)
    target_compile_features(ros76_image_rx PRIVATE cxx_std_17)
    ament_target_dependencies(ros76_image_rx rclcpp sensor_msgs)
    target_link_libraries(ros76_image_rx Threads::Threads gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
    set_target_properties(ros76_image_rx PROPERTIES PREFIX "" OUTPUT_NAME "ros76_image_rx")
endif()
