"""Example of the follow_path action: starts Gazebo, spawns a doctor and asks it to walk a circle.

    ros2 launch gazebo_ros_actor_plugin follow_path_example.launch.py

Any other node can ask the same actor to walk a path, e.g. from the command line:
    ros2 action send_goal --feedback /DoctorFemaleWalk/follow_path nav2_msgs/action/FollowPath \
        "{path: {header: {frame_id: world}, poses: [{pose: {position: {x: 4.0, y: 0.0}}}]}}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('gazebo_ros_actor_plugin')

    model_name = LaunchConfiguration('model_name')
    path_file = LaunchConfiguration('path_file')
    max_velocity = LaunchConfiguration('max_velocity')
    animation_factor = LaunchConfiguration('animation_factor')

    declare_model_name_cmd = DeclareLaunchArgument(
        name='model_name',
        default_value='DoctorFemaleWalk',
        description='Name of the actor; its action is /<model_name>/follow_path')

    declare_path_file_cmd = DeclareLaunchArgument(
        name='path_file',
        default_value=os.path.join(pkg_share, 'config', 'follow_path_example.yaml'),
        description='Parameter file of follow_path_client.py with the waypoints (world frame)')

    declare_max_velocity_cmd = DeclareLaunchArgument(
        name='max_velocity',
        default_value='1.0',
        description='Walking speed of the actor on the path, in m/s')

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'gazebo.launch.py')))

    declare_animation_factor_cmd = DeclareLaunchArgument(
        name='animation_factor', default_value='2.0',
        description='Seconds of walking animation per metre walked: smaller = slower steps')

    # Spawn on the example circle (2, 0), facing along it.
    spawn_doctor_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'spawn.DoctorFemaleWalk.launch.py')),
        launch_arguments={
            'model_name': model_name,
            'x_pose': '2.0',
            'y_pose': '0.0',
            'yaw_pose': '1.57',
            'max_velocity': max_velocity,
            'animation_factor': animation_factor,
        }.items())

    # Runs in the actor's namespace, so its relative action name "follow_path" reaches this actor.
    # It waits until the actor's action server is up, then sends the path once and exits when done.
    follow_path_client_cmd = Node(
        package='gazebo_ros_actor_plugin',
        executable='follow_path_client.py',
        name='follow_path_client',
        namespace=model_name,
        parameters=[path_file],
        output='screen')

    ld = LaunchDescription()
    ld.add_action(declare_model_name_cmd)
    ld.add_action(declare_path_file_cmd)
    ld.add_action(declare_max_velocity_cmd)
    ld.add_action(declare_animation_factor_cmd)
    ld.add_action(gazebo_cmd)
    ld.add_action(spawn_doctor_cmd)
    ld.add_action(follow_path_client_cmd)
    return ld
