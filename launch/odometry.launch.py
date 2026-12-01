"""whill_odometry を単体で起動する（パラメータはコードの既定値）.

  ros2 launch whill_odometry odometry.launch.py                       # 車椅子 red
  ros2 launch whill_odometry odometry.launch.py motor_speed_topic:=/Drp5_whill_blue/whill_node/motor_speed_ts

入力 motor_speed_ts は引数 motor_speed_topic に、出力 odom は /wheelchair/odom に付け替える。
自己位置推定と一緒に起動するときは localization_bringup（env:=<色> で param/<色>/ の env.yaml の remappings と whill_odometry.yaml を読む）。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'motor_speed_topic', default_value='/Drp5_whill_red/whill_node/motor_speed_ts',
            description='motor_speed_ts of the wheelchair (Drp5_whill_<color>)'),
        Node(
            package='whill_odometry',
            executable='whill_odometry_node',
            name='whill_odometry',
            remappings=[('motor_speed_ts', LaunchConfiguration('motor_speed_topic')),
                        ('odom', '/wheelchair/odom')],
            output='screen',
        ),
    ])
