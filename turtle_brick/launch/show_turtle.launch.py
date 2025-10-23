import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
import os


def generate_launch_description():
    # Find package and important file paths
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')
    xacroModelPath = os.path.join(pkgPath, 'urdf', 'turtle.urdf.xacro')
    default_rviz_config = os.path.join(pkgPath, 'rviz', 'turtle_robot.rviz')

    # Launch arguments
    use_jsp_arg = launch.actions.DeclareLaunchArgument(
        name='use_jsp',
        default_value='gui',
        description=(
            "Choose joint state publisher mode: "
            "'gui' -> joint_state_publisher_gui (default), "
            "'jsp' -> joint_state_publisher, "
            "'none' -> disable both."
        )
    )

    rviz_config_arg = launch.actions.DeclareLaunchArgument(
        name='rviz_config',
        default_value=default_rviz_config,
        description="Path to the RViz config file relative to the package's share directory."
    )

    # Robot description (from xacro)
    robot_desc = Command(['xacro', xacroModelPath])
    params = {'robot_description': robot_desc}

    # Robot State Publisher
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    # Joint State Publisher (GUI)
    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=launch.conditions.IfCondition(
            LaunchConfiguration('use_jsp').perform(None) == 'gui'
        )
    )

    # Joint State Publisher (non-GUI)
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=launch.conditions.IfCondition(
            LaunchConfiguration('use_jsp').perform(None) == 'jsp'
        )
    )

    # RViz node
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )

    # Launch Description
    return launch.LaunchDescription([
        use_jsp_arg,
        rviz_config_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        joint_state_publisher_node,
        rviz_node
    ])
