import launch
from launch.substitutions import Command, LaunchConfiguration
from launch import LaunchDescription
import launch_ros
import os

def generate_launch_description():
    pkgPath = launch_ros.substitutions.FindPackageShare(package='turtle_brick').find('turtle_brick')
    rviz_config_file = os.path.join(pkgPath, 'rviz/arena.rviz')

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
    return LaunchDescription([            
            rviz_node,
            arena_node
              
        ])
