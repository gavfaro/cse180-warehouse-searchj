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
find_package(lifecycle_msgs REQUIRED)
# MRTP navigation package (Navigator). Optional so the tracker can be built and
# tested on its own; the full `search` executable needs it.
find_package(navigation QUIET)

set(TRACKER_DEPS rclcpp sensor_msgs geometry_msgs vision_msgs visualization_msgs
                 tf2 tf2_ros tf2_geometry_msgs)

# ---- geometry library, Person 2 (detection box -> point in map) ----
add_library(projector src/projector.cpp)
target_include_directories(projector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(projector ${TRACKER_DEPS})

# standalone geometry test (fake mode needs no detector)
add_executable(geometry_test src/geometry_test.cpp)
target_link_libraries(geometry_test projector)
ament_target_dependencies(geometry_test ${TRACKER_DEPS})
install(TARGETS geometry_test DESTINATION lib/${PROJECT_NAME})

# ---- person tracking library, Person 1 (merging, markers, final list) ----
add_library(person_tracker src/person_tracker.cpp)
target_link_libraries(person_tracker projector)
target_include_directories(person_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(person_tracker ${TRACKER_DEPS})

# ---- standalone tracker (for teleop tests) ----
add_executable(person_tracker_node src/person_tracker_node.cpp)
target_link_libraries(person_tracker_node person_tracker)
ament_target_dependencies(person_tracker_node ${TRACKER_DEPS})
install(TARGETS person_tracker_node DESTINATION lib/${PROJECT_NAME})

# ---- full search node, Person 3: Navigator tour + tracker ----
if(navigation_FOUND)
  add_executable(search src/search_node.cpp src/waypoint_tour.cpp)
  target_link_libraries(search person_tracker)
  ament_target_dependencies(search ${TRACKER_DEPS} navigation lifecycle_msgs)
  install(TARGETS search DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "package 'navigation' (MRTP) not found: building only person_tracker_node")
endif()

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_projector_math test/test_projector_math.cpp)
  target_include_directories(test_projector_math PRIVATE include)
endif()
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
