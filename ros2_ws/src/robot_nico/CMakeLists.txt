cmake_minimum_required(VERSION 3.8)
project(robot_nico)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(behavior_architecture REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
  rclcpp
  rclcpp_lifecycle
  ament_index_cpp
  behavior_architecture
  behaviortree_cpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
)

# Include directories
include_directories(
  include
)

# Robot Nico orchestrator library (for use with mission_executor)
add_library(${PROJECT_NAME}_orchestrator SHARED
  src/robot_nico_orchestrator.cpp
)
ament_target_dependencies(${PROJECT_NAME}_orchestrator ${dependencies})

# Robot Nico BT nodes plugin library
add_library(${PROJECT_NAME}_bt_nodes SHARED
  src/bt_nodes/bt_plugins.cpp
  src/bt_nodes/log_message_action.cpp
)
ament_target_dependencies(${PROJECT_NAME}_bt_nodes ${dependencies})

# Required for BehaviorTree.CPP plugin export
target_compile_definitions(${PROJECT_NAME}_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

# Install libraries
install(TARGETS ${PROJECT_NAME}_orchestrator ${PROJECT_NAME}_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Robot Nico orchestrator executable (original/legacy main)
add_executable(robot_nico_main
  src/robot_nico_main.cpp
  src/robot_nico_orchestrator.cpp
  src/bt_nodes/log_message_action.cpp
)

ament_target_dependencies(robot_nico_main ${dependencies})
target_link_libraries(robot_nico_main yaml-cpp)

add_executable(gps_emulator_node
  src/gps_emulator_node.cpp
)

ament_target_dependencies(gps_emulator_node ${dependencies})

# Install executables
install(TARGETS
  robot_nico_main
  gps_emulator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/object_frames.py
  scripts/object_lidar_localizer.py
  scripts/object_detector.py
  scripts/object_depth_localizer.py
  scripts/zebra.py
  scripts/outdoor_grid.py
  scripts/walk_route.py
  scripts/drops.py
  scripts/blocked_pavement.py
  scripts/crossing_images.py
  scripts/crossing_scan.py
  scripts/crossing_multiview.py
  scripts/crossing_perception.py
  scripts/describe_core.py
  scripts/describe_scene.py
  scripts/intent_core.py
  scripts/intent_service.py
  scripts/train_intent.py
  scripts/motion_core.py
  scripts/motion_gate.py
  scripts/route_core.py
  scripts/tf_tools.py
  scripts/route_announcer.py
  scripts/cloud_to_scan.py
  scripts/nav2_starter.py
  scripts/go2_real_posture.py
  scripts/pseudo_guided.py
  scripts/crossing_core.py
  scripts/crossing_supervisor.py
  scripts/vehicle_monitor.py
  scripts/tf_to_odom.py
  scripts/robot_nico_services_status.py
  scripts/navigate_outdoor_route_server.py
  scripts/outdoor_sim_sensors.py
  scripts/outdoor_first_map.py
  scripts/outdoor_isaac_tf.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install behavior tree files
install(DIRECTORY
  behaviors
  DESTINATION share/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# Install map files
install(DIRECTORY
  maps
  DESTINATION share/${PROJECT_NAME}
)

# Install include directory
install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# Sourcing the workspace selects the DDS profile that large LiDAR clouds need.
ament_environment_hooks(env-hooks/nico_dds.dsv)

# NICO_ROOT is the folder of the repository: models, scenarios and maps are looked for there.
get_filename_component(NICO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." REALPATH)
ament_environment_hooks(env-hooks/nico_root.dsv.in)

ament_package()
