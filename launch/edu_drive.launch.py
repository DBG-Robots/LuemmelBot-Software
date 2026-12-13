import os
import yaml

from launch import LaunchDescription
from launch_ros.actions import Node

from launch.substitutions import EnvironmentVariable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
   
    package_path = FindPackageShare('edu_drive_ros2')
    parameter_file = PathJoinSubstitution([
      package_path,
      'parameter',
      'edu_drive.yaml'
    ])

    # Controller profile written by `ros2 run edu_drive_ros2 setup_controller.py` (override with EDU_CONTROLLER_PROFILE)
    profile_file = os.environ.get(
      'EDU_CONTROLLER_PROFILE', os.path.expanduser('~/.config/luemmelbot/controllers/radiomaster.yaml'))

    edu_drive = Node(
      package='edu_drive_ros2',
      executable='edu_drive_ros2_node',
      name='luemmelbot_node',
      parameters=[parameter_file] + ([profile_file] if os.path.exists(profile_file) else []),
      #prefix=['gdbserver localhost:3210'],
      namespace=os.environ.get('EDU_ROBOT_NAMESPACE', "luemmelbot"),
      output='screen'
    )  
    
    return LaunchDescription([
        edu_drive
    ])
