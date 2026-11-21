cmake_minimum_required(VERSION 3.8)
project(arm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(arm_control)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/test_virtual_joint scripts/fixed_grasp_test scripts/fixed_grasp_server
  scripts/open_door_test scripts/open_door_server scripts/so101_open_door_server
  DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_virtual_description test/test_virtual_description.py
    ENV "PYTHONDONTWRITEBYTECODE=1"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_virtual_arm test/test_virtual_arm.py TIMEOUT 90
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_fixed_grasp test/test_fixed_grasp.py TIMEOUT 90
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_grasp_server test/test_grasp_server.py TIMEOUT 90
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_open_door test/test_open_door.py TIMEOUT 120
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_open_door_server test/test_open_door_server.py TIMEOUT 90
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_pytest_test(test_so101_door test/test_so101_door.py TIMEOUT 180
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  # Optional integration uses the separately built SO101 workspace; no new
  # runtime dependency or second arm implementation is installed here.
  ament_add_pytest_test(test_moveit_pipeline test/test_moveit_pipeline.py TIMEOUT 240
    ENV "PYTHONDONTWRITEBYTECODE=1" "ROS_LOCALHOST_ONLY=1"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}")
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
