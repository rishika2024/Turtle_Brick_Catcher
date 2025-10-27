# homework-2-rishika2024

ME495 Embedded Systems Homework 2
Author: Rishika Bera

'This project simulates a turtle robot catching a falling brick using ROS 2 and turtlesim. It includes a URDF/Xacro robot model visualized in RViz2, custom interfaces, and nodes for control and physics simulation.

turtle_brick — main package containing the robot model, configuration, physics, and control nodes.

turtle_brick_interfaces — defines custom message (Tilt) and service (Place) types.

The robot publishes joint states, odometry, TFs, and drives toward goal poses while controlling a tilting platform.

The arena node simulates gravity and renders walls and the falling brick; the catcher node moves the turtle to catch or report unreachable bricks.

Launch files visualize the robot, run the full simulation, and integrate all nodes.'

## Quickstart
1. Use `ros2 launch turtle_brick turtle_arena use_jsp:=none rviz_config:=true` to start the arena and turtle simulation
2. Use `ros2 service call /place turtle_brick_interfaces/srv/Place "{place: {x: 6.0, y: 6.0, z: 7.0}}"` to place a brick and `ros2 service call /drop turtle_brick_interfaces/srv/Drop`
3. Use `ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 3.0}}}" --once` to move turtle to a specific
coordinate
4. Use `ros2 topic pub /tilt turtle_brick_interfaces/msg/Tilt "{tilt_angle: 0.5236}" --once` to tilt the turtle platform 
5. Here is a video of the turtle when the brick is within catching range

   https://private-user-images.githubusercontent.com/172546714/505755233-a85f6a44-3c0a-46de-9bd3-02cedb68dc91.mp4?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NjE1MDM2MTEsIm5iZiI6MTc2MTUwMzMxMSwicGF0aCI6Ii8xNzI1NDY3MTQvNTA1NzU1MjMzLWE4NWY2YTQ0LTNjMGEtNDZkZS05YmQzLTAyY2VkYjY4ZGM5MS5tcDQ_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjUxMDI2JTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI1MTAyNlQxODI4MzFaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT04NWM2YzA0ZDAwNGFhODE1MGE5ZjIzZGE0Y2U0ZGRhZWJkNzAwODFhOGUyZmIyMjQ5Y2RkZmZiYzc2NmQxMTRjJlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9.uRJQPKKcct75qqUkJgdYDF6hp2dXhOXyYnYHshBNJXM


6. Here is a video of the turtle when the brick cannot be caught

   https://private-user-images.githubusercontent.com/172546714/505277226-a229c4c5-58dc-46c2-87fa-9af3244bba5a.mp4?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NjEzMTA3NjgsIm5iZiI6MTc2MTMxMDQ2OCwicGF0aCI6Ii8xNzI1NDY3MTQvNTA1Mjc3MjI2LWEyMjljNGM1LTU4ZGMtNDZjMi04N2ZhLTlhZjMyNDRiYmE1YS5tcDQ_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjUxMDI0JTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI1MTAyNFQxMjU0MjhaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT0zNDY3NDUwNTgxMjA4MmVkYTc2YWI0OGYwNGY5ZWFhNDJmYjA1ZjJhYjMwMTM0MWQ0YWYwODcxYzg0OTZmNGY3JlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9._RttdtF3aOjzqVavLSjnvnxvmUseHmJxWxcX-BMxD78

   
