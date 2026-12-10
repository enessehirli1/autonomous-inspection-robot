cmake_minimum_required(VERSION 3.8)
project(landerpi_bt_nodes)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)

set(dependencies
  rclcpp
  behaviortree_cpp_v3
  nav2_behavior_tree
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pluginlib
)

include_directories(include)

# IsGoalYawAligned BT condition node
add_library(is_goal_yaw_aligned_bt_node SHARED
  src/is_goal_yaw_aligned.cpp
)
ament_target_dependencies(is_goal_yaw_aligned_bt_node ${dependencies})
target_compile_definitions(is_goal_yaw_aligned_bt_node PRIVATE BT_PLUGIN_EXPORT)

install(TARGETS is_goal_yaw_aligned_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_export_include_directories(include)
ament_export_libraries(is_goal_yaw_aligned_bt_node)
ament_export_dependencies(${dependencies})

ament_package()
