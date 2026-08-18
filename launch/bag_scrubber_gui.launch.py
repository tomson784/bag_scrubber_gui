#!/usr/bin/env python3
"""bag_scrubber_gui を起動する launch ファイルのサンプル。

使用例:
  ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py bag_dir:=/path/to/bag
  ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py bag_dir:=/path/to/bag rate:=2.0
  ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py \
      bag_dir:=/path/to/bag exclude_regex:='/path/to/.*/camera/.*'
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bag_dir_arg = DeclareLaunchArgument(
        'bag_dir',
        description='再生する bag ディレクトリのパス（複数 bag をマージしたい場合は '
                     'このファイルの Node arguments に直接パスを追加してください）',
    )
    rate_arg = DeclareLaunchArgument(
        'rate',
        default_value='1.0',
        description='初期再生速度倍率',
    )
    exclude_regex_arg = DeclareLaunchArgument(
        'exclude_regex',
        default_value='',
        description='除外するトピック名の正規表現（未指定なら空文字で無効）',
    )

    bag_scrubber_gui_node = Node(
        package='bag_scrubber_gui',
        executable='bag_scrubber_gui',
        name='rosbag2_player',
        output='screen',
        arguments=[
            LaunchConfiguration('bag_dir'),
            '--rate', LaunchConfiguration('rate'),
            '--exclude-regex', LaunchConfiguration('exclude_regex'),
        ],
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('exclude_regex'), "' != ''"])
        ),
    )

    bag_scrubber_gui_node_no_exclude = Node(
        package='bag_scrubber_gui',
        executable='bag_scrubber_gui',
        name='rosbag2_player',
        output='screen',
        arguments=[
            LaunchConfiguration('bag_dir'),
            '--rate', LaunchConfiguration('rate'),
        ],
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('exclude_regex'), "' == ''"])
        ),
    )

    return LaunchDescription([
        bag_dir_arg,
        rate_arg,
        exclude_regex_arg,
        bag_scrubber_gui_node,
        bag_scrubber_gui_node_no_exclude,
    ])
