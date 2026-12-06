import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, AppendEnvironmentVariable
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Constants for paths to different files and folders
    pkg_share = get_package_share_directory('gazebo_ros_actor_plugin')

    # Add model path to environment variable
    models_path = os.path.join(pkg_share, 'config', 'skins')
    xacro_sdf_model_path = os.path.join(models_path, 'BrownShirtGuyMoonwalk', 'model.sdf.xacro')

    # Launch configuration variables specific to simulation
    model_name = LaunchConfiguration('model_name', default='BrownShirtGuyMoonwalk')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    z_pose = LaunchConfiguration('z_pose', default='1.0')
    roll_pose = LaunchConfiguration('roll_pose', default='0.0')
    pitch_pose = LaunchConfiguration('pitch_pose', default='0.0')
    yaw_pose = LaunchConfiguration('yaw_pose', default='0.0')
    namespace = LaunchConfiguration('actor_namespace', default='')
    linear_velocity = LaunchConfiguration('max_velocity', default='1.0')
    publish_pose = LaunchConfiguration('publish_pose', default='true')
    pose_publish_rate = LaunchConfiguration('pose_publish_rate', default='30.0')
    animation_factor = LaunchConfiguration('animation_factor')
    gazebo_resource_path = LaunchConfiguration('gazebo_resource_path')

    declare_model_name_cmd = DeclareLaunchArgument(
        name='model_name',
        default_value='BrownShirtGuyMoonwalk',
        description='Name of the model in Gazebo.'
    )

    declare_spawn_x_val_cmd = DeclareLaunchArgument(
        name='x_pose',
        default_value='0.0',
        description='x pose of model to spawn'
    )

    declare_spawn_y_val_cmd = DeclareLaunchArgument(
        name='y_pose',
        default_value='0.0',
        description='y pose of model to spawn'
    )

    declare_spawn_z_val_cmd = DeclareLaunchArgument(
        name='z_pose',
        default_value='1.0',
        description='z pose of model to spawn'
    )

    declare_spawn_roll_cmd = DeclareLaunchArgument(
        name='roll_pose',
        default_value='0.0',
        description='Roll pose of model to spawn'
    )

    declare_spawn_pitch_cmd = DeclareLaunchArgument(
        name='pitch_pose',
        default_value='0.0',
        description='Pitch pose of model to spawn'
    )

    declare_spawn_yaw_cmd = DeclareLaunchArgument(
        name='yaw_pose',
        default_value='0.0',
        description='Yaw pose of model to spawn'
    )

    gazebo_resource_path_arg = DeclareLaunchArgument(
        'gazebo_resource_path', 
        default_value='', 
        description='Path(s) to add to environment so that Gazebo is capable to search for model files there.'
    )

    declare_actor_namespace_cmd = DeclareLaunchArgument(
        name='actor_namespace',
        default_value='',
        description='ROS namespace of the actor. Its topics and action are /<actor_namespace>/<model_name>/cmd_vel, /pose, ...'
    )

    declare_max_velocity_cmd = DeclareLaunchArgument(
        name='max_velocity',
        default_value='1.0',
        description='Walking speed on a path, in m/s (fixed at spawn; cmd_vel sets its own speed)'
    )

    declare_publish_pose_cmd = DeclareLaunchArgument(
        name='publish_pose',
        default_value='true',
        description='If Actor should publish its gazebo-world-frame pose to a topic.'
    )

    declare_pose_publish_rate_cmd = DeclareLaunchArgument(
        name='pose_publish_rate',
        default_value='30.0',
        description='Publishing rate of the actor pose in Hz.'
    )

    declare_animation_factor_cmd = DeclareLaunchArgument(
        name='animation_factor',
        default_value='2.0',
        description='Seconds of walking animation per metre walked: smaller = slower steps'
    )

    model_string = Command([
        'xacro ', xacro_sdf_model_path,
        ' actor_name:=', model_name,
        ' ros_namespace:=', namespace,
        ' linear_velocity:=', linear_velocity,
        ' publish_pose:=', publish_pose,
        ' pose_publish_rate:=', pose_publish_rate,
        ' animation_factor:=', animation_factor,
        ' pose_offset_x:=', x_pose,
        ' pose_offset_y:=', y_pose,
        ' pose_offset_z:=', z_pose,
        ' pose_offset_roll:=', roll_pose,
        ' pose_offset_pitch:=', pitch_pose,
        ' pose_offset_yaw:=', yaw_pose
    ])

    # add to environment 
    gz_resource_path = AppendEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gazebo_resource_path) 
    append_gazebo_model_path_env_models = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", models_path) 

    # Spawn the actor in Gazebo
    spawn_cmd = Node(
        package='ros_gz_sim', 
        executable='create',
        arguments=[
            '-string', model_string,
            '-name', model_name,
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
            '-Y', yaw_pose,
            '-P', pitch_pose,
            '-R', roll_pose,
            # No '-allow_renaming': Gazebo refuses an actor whose name is taken. Otherwise re-running a
            # launch file adds a renamed duplicate (e.g. Doctor_0) that nobody can address, while the
            # commands go to the first actor. Several actors of one skin need different model_names.
        ],
        output='screen'              
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    # launch arguments
    ld.add_action(gazebo_resource_path_arg)
    ld.add_action(declare_model_name_cmd)
    ld.add_action(declare_spawn_x_val_cmd)
    ld.add_action(declare_spawn_y_val_cmd)
    ld.add_action(declare_spawn_z_val_cmd)
    ld.add_action(declare_spawn_roll_cmd)
    ld.add_action(declare_spawn_pitch_cmd)
    ld.add_action(declare_spawn_yaw_cmd)
    ld.add_action(declare_actor_namespace_cmd)
    ld.add_action(declare_max_velocity_cmd)
    ld.add_action(declare_publish_pose_cmd)
    ld.add_action(declare_pose_publish_rate_cmd)
    ld.add_action(declare_animation_factor_cmd)
    # Gazebo model path adding / environmet variables
    ld.add_action(append_gazebo_model_path_env_models) 
    ld.add_action(gz_resource_path)
    # Spawn model
    ld.add_action(spawn_cmd)

    return ld
