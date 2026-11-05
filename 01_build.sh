colcon build
source install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py 

ros2 topic echo /clicked_point

source install/setup.bash
ros2 launch rplidar_ros view_rplidar_a1_launch.py   serial_port:=/dev/ttyUSB1   serial_baudrate:=115200   scan_mode:=Express

    
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
