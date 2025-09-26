from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim'
        ),
        Node(
            package='turtle_shapes',          # <- matches your src/turtle_shapes folder
            executable='turtle_commander',    # <- must match entry point in setup.py
            name='turtleCommander'
        ),
    ])
