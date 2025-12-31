# turtle_color.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # room1: 아무 제어도 받지 않는 turtlesim (가만히 있음)
    turtlesim_node = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='sim',
        namespace='room1',
        output='screen'
    )

    # room2: 배경색 노랑 + 제어 대상
    yellow_turtlesim = Node(
        package='turtlesim',
        executable='turtlesim_node',
        namespace='room2',   
        name='sim',
        output='screen',
        parameters=[
            {'background_r': 255},
            {'background_g': 255},
            {'background_b': 0}
        ]
    )

    # room2 turtlesim만 제어
    my_circle_node = Node(
        package='my_turtle_pkg',
        executable='circle_node',
        name='my_driver',
        output='screen',
        remappings=[
            ('/cmd_vel', '/room2/turtle1/cmd_vel')  
        ]
    )

    return LaunchDescription([
        turtlesim_node,
        yellow_turtlesim,
        my_circle_node
    ])
