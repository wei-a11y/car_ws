colcon build
source install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py 

ros2 topic echo /clicked_point
