import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    hydrone_description_dir = get_package_share_directory('hydrone_description')
    
    # PX4 SITL and Gazebo
    # Note: This assumes PX4-Autopilot is setup and sourced or we launch it via script
    # For simplicity, we'll launch Gazebo with the world and spawn the model
    # The user might need to run PX4 SITL separately or we can try to wrap it.
    # Given the complexity of PX4 launch in ROS 2, we often use the px4_ros_com scripts or launch gz manually.
    
    # For this migration, we will focus on launching Gazebo and the ROS 2 nodes.
    # The user is expected to run `make px4_sitl_default gazebo` or similar in PX4 dir, 
    # but we can try to automate spawning if we have the plugins.
    
    # Let's assume we launch a standard Gazebo world
    
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', 'empty.sdf'],
            output='screen'
        ),
        
        # Spawn entity (if using ignition/gazebo fortress)
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'hydrone',
                '-file', os.path.join(hydrone_description_dir, 'models', 'hydrone', 'hydrone.sdf'),
                '-x', '0', '-y', '0', '-z', '0.5'
            ],
            output='screen'
        ),
        
        # Bridge for ROS 2 <-> Gazebo (if needed for sensors not handled by PX4)
        # PX4 usually handles MAVLink bridge.
    ])
