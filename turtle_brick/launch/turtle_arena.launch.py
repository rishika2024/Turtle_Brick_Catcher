import launch
from launch.substitutions import Command, LaunchConfiguration

from launch import LaunchDescription
import launch_ros
import os
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')
    rviz_config_file = os.path.join(pkgPath, 'rviz/arena.rviz')
    turtle_launch_file = os.path.join(pkgPath, 'launch', 'run_turtle.launch.py')

    arena_node = launch_ros.actions.Node(
            package='turtle_brick',
            executable='arena',
            name='arena',   
            output='screen'        
        )    
    
    rviz_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]            
        )
    turtle_include = launch.actions.IncludeLaunchDescription(
           PythonLaunchDescriptionSource(turtle_launch_file)
        )

    return LaunchDescription([            
            rviz_node,
            arena_node,
            turtle_include
              
        ])
