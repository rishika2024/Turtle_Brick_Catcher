import launch
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
import os # not part of declarative ros2 launchfiles
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution
from launch.conditions import IfCondition

def generate_launch_description():
    # Not declarative
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')    
    robo_launch_file = os.path.join(pkgPath, 'launch', 'show_turtle.launch.py')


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
                {'holonomic': True}
            ],
    )

    robo_include = launch.actions.IncludeLaunchDescription(
           PythonLaunchDescriptionSource(robo_launch_file), # unnecessary use of PythonLaunchDescriptionSource
           launch_arguments={'use_jsp': 'none', 'rviz_enable': 'true'}.items()
    )
    
    

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='gui',
            default_value='False',
            description='This is a flag for joint_state_publisher_gui'
        ),  

       
        movement_node,
        turtle_node,   
        robo_include,
            
    ])
