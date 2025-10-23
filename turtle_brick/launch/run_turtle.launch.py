import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
import os
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')
    xacroModelPath = os.path.join(pkgPath, 'urdf/turtle.urdf.xacro')    
    robot_desc = Command(['xacro ', xacroModelPath])
    params = {'robot_description': robot_desc}
    rviz_config_file = os.path.join(pkgPath, 'rviz/turtle_robot.rviz')
    robo_launch_file = os.path.join(pkgPath, 'launch', 'show_turtle.launch.py')
    

    """robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[params],
        condition=launch.conditions.UnlessCondition(LaunchConfiguration('gui'))
    )

    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=launch.conditions.IfCondition(LaunchConfiguration('gui'))
    )

    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file])
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,"""
    
    movement_node = launch_ros.actions.Node(       
            package='turtle_brick',
            executable='turtle_robot',
            name='turtle_robot',
            output='screen'
    )
    turtle_node = launch_ros.actions.Node(       
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen',  
            parameters=[
                {'holonomic': True} # Set the custom parameter
            ]  
    )

    robo_include = launch.actions.IncludeLaunchDescription(
           PythonLaunchDescriptionSource(robo_launch_file),
           launch_arguments={'use_jsp': 'none'}.items()
        )


    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='gui',
            default_value='False',
            description='This is a flag for joint_state_publisher_gui'
        ),

        launch.actions.DeclareLaunchArgument(
            name='model',
            default_value=xacroModelPath,
            description='Path to the urdf model file'
        ),

       
        movement_node,
        turtle_node,   
        robo_include     
    ])
