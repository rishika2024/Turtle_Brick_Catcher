from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import EqualsSubstitution
import launch_ros
import os
from launch.conditions import IfCondition
import yaml


def generate_launch_description():
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')
    xacroModelPath = os.path.join(pkgPath, 'urdf/turtle.urdf.xacro')
    rviz_config_file = os.path.join(pkgPath, 'rviz/turtle_robot.rviz')
    #config_path = os.path.join(pkgPath, 'config/turtle_config.yaml')



    # Launch arguments
    use_jsp_arg = DeclareLaunchArgument(
        'use_jsp',
        default_value='gui',
        description="Choose 'gui', 'jsp', or 'none' for joint state publisher mode."
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='true',
        description="Choose 'true' or 'false' depending on if you want rviz to be displayed"
    )

    # Robot description
    robot_desc = Command(['xacro ', xacroModelPath])
    params = {'robot_description': robot_desc}

    # Core nodes
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('use_jsp'), 'gui'))
  
    )

    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('use_jsp'), 'jsp'))
    )

    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file], 
        condition = IfCondition(EqualsSubstitution(LaunchConfiguration('rviz_config'), 'true'))        
      )   
    


    return LaunchDescription([
        use_jsp_arg,   
        rviz_config_arg,      
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        joint_state_publisher_node,
        rviz_node,
       
    ])
