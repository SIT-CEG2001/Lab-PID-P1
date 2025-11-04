from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    # Declare a boolean launch argument
    use_draw_path = LaunchConfiguration('use_draw_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_draw_path',
            default_value='true',
            description='Run the draw_path node to show the reference path.'
        ),

        # 1. turtlesim simulator
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen'
        ),

        # 2. draw the reference path (only if enabled)
        Node(
            package='turtle_runner',
            executable='draw_path',
            name='draw_path',
            output='screen',
            condition=IfCondition(use_draw_path)
        ),

        # 3. run PID runner
        Node(
            package='turtle_runner',
            executable='pid_runner',
            name='pid_runner',
            output='screen'
        ),
    ])
