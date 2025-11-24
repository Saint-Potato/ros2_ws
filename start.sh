# 1. Source the NEW workspace (Crucial!)
source ~/ros_gz_ws/install/setup.bash

# 2. Run the bridge with your config file
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=~/hydrone_workspace/ros2_ws/camera_bridge.yaml