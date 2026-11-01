cmake_minimum_required(VERSION 3.8)
project(controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)


# ============================================================
# LQR
# ============================================================

add_library(
  lqr_tracker_core
  src/lqr_tracker.cpp
)

target_compile_features(
  lqr_tracker_core
  PUBLIC
  cxx_std_17
)

target_include_directories(
  lqr_tracker_core
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  lqr_tracker_node
  src/lqr_tracker_node.cpp
)

target_link_libraries(
  lqr_tracker_node
  lqr_tracker_core
)

ament_target_dependencies(lqr_tracker_node
  rclcpp rcl_interfaces geometry_msgs nav_msgs std_msgs diagnostic_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs
)
install(TARGETS lqr_tracker_core EXPORT lqr_tracker_coreTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS lqr_tracker_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(lqr_tracker_coreTargets HAS_LIBRARY_TARGET)

# ============================================================
# DWA
# ============================================================

add_library(
  dwa_tracker_core
  src/dwa_tracker.cpp
)

target_compile_features(
  dwa_tracker_core
  PUBLIC
  cxx_std_17
)

target_include_directories(
  dwa_tracker_core
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  dwa_tracker_node
  src/dwa_tracker_node.cpp
)

add_library(scan_obstacles src/scan_obstacles.cpp)
target_compile_features(scan_obstacles PUBLIC cxx_std_17)
target_include_directories(scan_obstacles PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(scan_obstacles rclcpp sensor_msgs tf2 tf2_ros tf2_geometry_msgs)

target_link_libraries(
  dwa_tracker_node
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  dwa_tracker_core
  scan_obstacles
)

ament_target_dependencies(
  dwa_tracker_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  rcl_interfaces
)


# ============================================================
# Safety Gate
# ============================================================

add_library(
  safety_gate_core
  src/safety_gate.cpp
)

target_compile_features(
  safety_gate_core
  PUBLIC
  cxx_std_17
)

target_include_directories(
  safety_gate_core
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  safety_gate_node
  src/safety_gate_node.cpp
)

target_link_libraries(
  safety_gate_node
  safety_gate_core
)

ament_target_dependencies(
  safety_gate_node
  rclcpp
  rcl_interfaces
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)


# ============================================================
# Install
# ============================================================

install(
  TARGETS
    lqr_tracker_core
    dwa_tracker_core
    scan_obstacles
    safety_gate_core

  EXPORT
    controller_targets

  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    lqr_tracker_node
    dwa_tracker_node
    safety_gate_node

  DESTINATION
    lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(
  controller_targets
  HAS_LIBRARY_TARGET
)


# ============================================================
# Tests
# ============================================================

if(BUILD_TESTING)

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(
    test_lqr_tracker
    test/test_lqr_tracker.cpp
  )

  target_link_libraries(
    test_lqr_tracker
    lqr_tracker_core
  )

  ament_add_gtest(test_dwa_tracker test/test_dwa_tracker.cpp)
  target_link_libraries(test_dwa_tracker dwa_tracker_core)
  ament_add_gtest(test_scan_obstacles test/test_scan_obstacles.cpp)
  target_link_libraries(test_scan_obstacles scan_obstacles)

  ament_add_pytest_test(test_dwa_tracker_node test/test_dwa_tracker_node.py
    TIMEOUT 90
    ENV
      "DWA_EXECUTABLE=$<TARGET_FILE:dwa_tracker_node>"
      "DWA_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/dwa_tracker.yaml"
      "GATE_EXECUTABLE=$<TARGET_FILE:safety_gate_node>"
      "GATE_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/safety_gate.yaml"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
      "ROS_LOCALHOST_ONLY=1"
  )

  ament_add_gtest(
    test_safety_gate
    test/test_safety_gate.cpp
  )

  target_link_libraries(
    test_safety_gate
    safety_gate_core
  )

  ament_add_pytest_test(
    test_safety_gate_node
    test/test_safety_gate_node.py

    TIMEOUT 90

    ENV
      "GATE_EXECUTABLE=$<TARGET_FILE:safety_gate_node>"
      "GATE_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/safety_gate.yaml"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
      "ROS_LOCALHOST_ONLY=1"
  )

  ament_add_pytest_test(
    test_lqr_tracker_node
    test/test_lqr_tracker_node.py

    TIMEOUT 60

    ENV
      "TRACKER_EXECUTABLE=$<TARGET_FILE:lqr_tracker_node>"
      "TRACKER_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/lqr_tracker.yaml"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
      "ROS_LOCALHOST_ONLY=1"
  )

  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

endif()


ament_package()
