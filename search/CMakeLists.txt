cmake_minimum_required(VERSION 3.8)
project(search)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# MRTP navigation package (Navigator). Optional so the tracker can be built and
# tested on its own; the full `search` executable needs it.
find_package(navigation QUIET)

set(TRACKER_DEPS rclcpp sensor_msgs geometry_msgs vision_msgs visualization_msgs
                 tf2 tf2_ros tf2_geometry_msgs)

# ---- person tracking library (detections -> people on the map) ----
add_library(person_tracker src/person_tracker.cpp)
target_include_directories(person_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(person_tracker ${TRACKER_DEPS})

# ---- standalone tracker (for teleop tests) ----
add_executable(person_tracker_node src/person_tracker_node.cpp)
target_link_libraries(person_tracker_node person_tracker)
ament_target_dependencies(person_tracker_node ${TRACKER_DEPS})
install(TARGETS person_tracker_node DESTINATION lib/${PROJECT_NAME})

# ---- full search node: Navigator + tracker ----
if(navigation_FOUND)
  add_executable(search src/search_node.cpp)
  target_link_libraries(search person_tracker)
  ament_target_dependencies(search ${TRACKER_DEPS} navigation)
  install(TARGETS search DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "package 'navigation' (MRTP) not found: building only person_tracker_node")
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
