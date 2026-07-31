from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # No sim exists yet (that's M3) -- declared for consistency with later
    # milestones that reuse this same launch file pattern against Gazebo's
    # clock.
    use_sim_time = LaunchConfiguration('use_sim_time')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('fusion_bot_description'), 'urdf', 'fusion_bot.urdf.xacro']
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('fusion_bot_description'), 'rviz', 'fusion_bot.rviz']
    )

    # ParameterValue(..., value_type=str) removes any ambiguity in how
    # launch's parameter-type inference treats the xacro-processed XML
    # string -- it's plain text as far as robot_state_publisher is
    # concerned, not something to be reinterpreted as e.g. a list.
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),
        # No controller/sim is present yet, so joint_state_publisher_gui
        # supplies /joint_states by hand -- this is how M2 verifies the
        # wheel joints and TF tree without a physics engine.
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
