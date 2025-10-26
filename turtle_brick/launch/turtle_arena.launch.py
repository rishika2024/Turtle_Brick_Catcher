import launch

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
            output='screen' ,            
                     
        )    
    
    turtle_include = launch.actions.IncludeLaunchDescription(
           PythonLaunchDescriptionSource(turtle_launch_file),
           launch_arguments={'use_jsp': 'none', 'rviz_enable': 'false', 'turtle_config': 'true'}.items()
        )
    
    catcher_node = launch_ros.actions.Node(
            package='turtle_brick',
            executable='catcher',
            name='catcher',   
            output='screen' ,             
                  
        )    
    
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file], 
    )
    

    return LaunchDescription([            
            
            arena_node,
            turtle_include,    
            catcher_node, 
            rviz_node     
              
        ])
