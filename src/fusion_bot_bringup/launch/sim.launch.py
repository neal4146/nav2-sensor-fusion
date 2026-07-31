import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = get_package_share_directory('fusion_bot_bringup')
    description_share = get_package_share_directory('fusion_bot_description')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(bringup_share, 'worlds', 'fusion_world.sdf'),
        description='Full path to the world SDF to load',
    )
    declare_headless_cmd = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run the Gazebo server without the 3D GUI client',
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use /clock from Gazebo'
    )
    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Start rviz2 alongside the sim'
    )
    # Spawns just past the low-friction patch's leading edge is NOT used -
    # spawn at the true origin so the robot's own driven path (commanded
    # externally, e.g. via teleop or a bag of cmd_vel) is what carries it
    # through the patch at x~5.5 and the corridor at x~13, matching
    # fusion_world.sdf's zone layout.
    declare_x_pose_cmd = DeclareLaunchArgument('x_pose', default_value='0.0')
    declare_y_pose_cmd = DeclareLaunchArgument('y_pose', default_value='0.0')
    declare_z_pose_cmd = DeclareLaunchArgument('z_pose', default_value='0.05')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('fusion_bot_description'), 'urdf', 'fusion_bot.urdf.xacro']
    )
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    set_env_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', description_share
    )

    gz_sim_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r -s -v 2 ', world]}.items(),
    )
    gz_sim_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        condition=UnlessCondition(headless),
        launch_arguments={'gz_args': '-g -v 2'}.items(),
    )

    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    )

    spawn_robot_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'fusion_bot',
            '-topic', 'robot_description',
            '-x', x_pose, '-y', y_pose, '-z', z_pose,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(bringup_share, 'config', 'bridge.yaml'),
            'use_sim_time': use_sim_time,
        }],
    )

    # Zone bounds mirror gps_denied_corridor's placement in fusion_world.sdf
    # (pose x=13, roof 6.0 x 4.0 -> x:[10,16], y:[-2,2]). Kept here as
    # explicit parameters rather than baked into the node so a different
    # world/layout doesn't require touching the node's source.
    gps_denial_cmd = Node(
        package='fusion_bot_bringup',
        executable='gps_denial_node.py',
        name='gps_denial_node',
        output='screen',
        parameters=[{
            'zone_x_min': 10.0,
            'zone_x_max': 16.0,
            'zone_y_min': -2.0,
            'zone_y_max': 2.0,
            'use_sim_time': use_sim_time,
        }],
    )

    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', os.path.join(description_share, 'rviz', 'fusion_bot.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    ld = LaunchDescription()
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_headless_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)
    ld.add_action(declare_z_pose_cmd)

    ld.add_action(set_env_resource_path)
    ld.add_action(gz_sim_server)
    ld.add_action(gz_sim_client)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(spawn_robot_cmd)
    ld.add_action(bridge_cmd)
    ld.add_action(gps_denial_cmd)
    ld.add_action(rviz_cmd)
    return ld
