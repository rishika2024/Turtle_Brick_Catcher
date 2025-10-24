# homework-2-rishika2024

ME495 Embedded Systems Homework 2
Author: 'Rishika Bera'

${A brief overview of what the package does}

## Quickstart
1. Use `ros2 launch turtle_brick turtle_arena use_jsp:=none rviz_config:=true` to start the arena and turtle simulation
2. Use `ros2 service call /place turtle_brick_interfaces/srv/Place "{place: {x: 5.0, y: 5.0, z: 5.0}}"` to place a brick and `ros2 service call /drop turtle_brick_interfaces/srv/Drop`
3. Here is a video of the turtle when the brick is within catching range
   ${embed video here, it must be playable on github. Upload the video as an issue and link to it}

4. Here is a video of the turtle when the brick cannot be caught

   ${embed video here, it must be playable on github. Upload the video as an issue and link to it}
