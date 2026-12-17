import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']
MAP_PATH=os.environ['MY_MAP_PATH']


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='True')
    x_pose = LaunchConfiguration('x_pose', default='-2.0')
    y_pose = LaunchConfiguration('y_pose', default='-0.5')
    world = LaunchConfiguration('world', default='turtlebot3_world')
    map_path = MAP_PATH+'.yaml'
    param_file_name = TURTLEBOT3_MODEL + '.yaml'
    
    param_dir = os.path.join(
        get_package_share_directory('turtlebot3_navigation2'),
        'param', 'humble', param_file_name)   

    rviz_config_dir = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'rviz', 'nav2_default_view.rviz')

    declare_args = [
        DeclareLaunchArgument('world', default_value='turtlebot3_world',
                              description='Nome del launch file Gazebo (senza .launch.py)'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
    ]

    turtlebot3_world_cmd = IncludeLaunchDescription( #va a richiamare altri launch file
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch'),
            '/', world, '.launch.py']),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'x_pose': x_pose,
            'y_pose': y_pose
        }.items()
    )
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch'),
            '/bringup_launch.py']),
        launch_arguments={
            'map': map_path, #The map parameter is need by bringup_launch.py but is not used in case slam is active
            'use_sim_time': use_sim_time,
            'slam': 'True',
            'params_file': param_dir}.items(),
    )

    rviz_cmd = Node( # lancia un nodo specifico 
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    explore_lite_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('explore_lite'), 'launch'),
            '/explore.launch.py']),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    ld = LaunchDescription()
    for arg in declare_args:
        ld.add_action(arg)
    ld.add_action(turtlebot3_world_cmd)
    ld.add_action(navigation_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(explore_lite_cmd)
    return ld
