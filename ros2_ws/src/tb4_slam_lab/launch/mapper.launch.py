from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('method',default_value='icp'),
        DeclareLaunchArgument('output_dir',default_value='results/icp'),
        Node(package='tb4_slam_lab',executable='mapper',output='screen',parameters=[{'use_sim_time':True,'method':LaunchConfiguration('method'),'output_dir':LaunchConfiguration('output_dir')}]),
    ])
