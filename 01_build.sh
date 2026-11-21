colcon build
source install/setup.bash
ros2 launch arm_control virtual_arm_navigation.launch.py 

ros2 topic echo /clicked_point

source install/setup.bash
ros2 launch rplidar_ros view_rplidar_a1_launch.py   serial_port:=/dev/ttyUSB1   serial_baudrate:=115200   scan_mode:=Express

    
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200

查看机械臂串口 ls -l /dev/serial/by-id/

机械臂rviz ros2 launch so101_moveit_config demo.launch.py

机械臂接moveit ros2 launch so101_moveit_config demo.launch.py \
  hardware_type:=real \
  usb_port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AB0180589-if00

手动设置目标点  ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 \
bash tools/moveit_door_real_env.sh ros2 run so101_moveit_door_demo door_target \
  --current \
  --pull 0 0 -1 --pull-frame tool --distance 0.005

小车读取目标点  ros2 run tf2_ros tf2_echo map base_footprint
              要把它存成新目标 B，在现有 goals: 下和 A 同级加上这一段。[waypoints.yaml](/home/xinxinzi/cars_ws/car_ws/src/task/config/waypoints.yaml)
              B:
                x: 4.550
                y: 5.320
                yaw: -0.140

  

重新预检  ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 \
bash tools/moveit_door_real_env.sh ros2 service call \
  /so101_moveit_door/check std_srvs/srv/Trigger '{}'





cd /home/xinxinzi/armstudy/so101_workespace
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
```


```bash
bash tools/door_demo_env.sh ros2 launch so101_bringup follower.launch.py \
  hardware_type:=real \
  usb_port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AB0180589-if00 \
  arm_controller:=trajectory_controller \
  use_rviz:=false
```




```bash
bash tools/moveit_door_real_env.sh rviz2 \
  -d src/so101-ros-ai-humble/so101_moveit_door_demo/config/target_real.rviz
```



```bash
bash tools/moveit_door_real_env.sh ros2 run so101_moveit_door_demo door_target \
  --current \
  --pull 0 0 -1 \
  --pull-frame tool \
  --distance 0.005
```



```bash
bash tools/moveit_door_real_env.sh ros2 service call \
  /so101_moveit_door/check std_srvs/srv/Trigger '{}'
```


```bash
bash tools/moveit_door_real_env.sh ros2 service call \
  /so101_moveit_door/start std_srvs/srv/Trigger '{}'
```


```bash
bash tools/moveit_door_real_env.sh ros2 service call \
  /so101_moveit_door/stop std_srvs/srv/Trigger '{}'




最新测试机械臂命令： ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 
                  bash tools/moveit_door_real_env.sh ros2 launch so101_moveit_door_demo target_real_35s.launch.py   enable_execution:=true pull_mode:=hold return_to_start:=true real_speed_limit:=0.4 real_acceleration_limit:=0.4 cycle_duration:=0.0 



导航   ros2 launch arm_control virtual_arm_navigation.launch.py \
  arm_backend:=so101 \
  arm_task:=open_door \
  controller_type:=dwa \
  start_sim:=false \
  map_yaml:=/home/xinxinzi/cars_ws/car_ws/map/maps/room.yaml

目标点  ros2 run task goal_selector --ros-args \
  -p target:=A \
  -p config_file:=/home/xinxinzi/cars_ws/car_ws/src/task/config/waypoints.yaml