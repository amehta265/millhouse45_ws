# Starts the maze runner. Run on the robot, after the TurtleBot3 bringup and the camera:
#   ros2 launch millhouse45_maze_runner maze_runner.launch.py
#   ros2 launch millhouse45_maze_runner maze_runner.launch.py stop_dist:=0.45
# Everything runs on the robot so a slow GT network cannot leave the robot driving on stale data (handout warning).
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'millhouse45_maze_runner'


def generate_launch_description():
    stop_dist = LaunchConfiguration('stop_dist')
    drive_speed = LaunchConfiguration('drive_speed')
    return LaunchDescription([
        DeclareLaunchArgument('stop_dist', default_value='0.40'),
        DeclareLaunchArgument('drive_speed', default_value='0.15'),
        Node(package=PKG, executable='maze_runner.py', name='maze_runner', output='screen',
             parameters=[{'stop_dist': stop_dist, 'drive_speed': drive_speed}]),
    ])
