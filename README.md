# homework-2-rishika2024

ME495 Embedded Systems Homework 2
Author: 'Rishika Bera'

${A brief overview of what the package does}

## Quickstart
1. Use `ros2 launch turtle_brick turtle_arena use_jsp:=none rviz_config:=true` to start the arena and turtle simulation
2. Use `ros2 service call /place turtle_brick_interfaces/srv/Place "{place: {x: 5.0, y: 5.0, z: 5.0}}"` to place a brick and `ros2 service call /drop turtle_brick_interfaces/srv/Drop`
3. Here is a video of the turtle when the brick is within catching range
   https://private-user-images.githubusercontent.com/172546714/505277226-a229c4c5-58dc-46c2-87fa-9af3244bba5a.mp4?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3NjEzMTA3NjgsIm5iZiI6MTc2MTMxMDQ2OCwicGF0aCI6Ii8xNzI1NDY3MTQvNTA1Mjc3MjI2LWEyMjljNGM1LTU4ZGMtNDZjMi04N2ZhLTlhZjMyNDRiYmE1YS5tcDQ_WC1BbXotQWxnb3JpdGhtPUFXUzQtSE1BQy1TSEEyNTYmWC1BbXotQ3JlZGVudGlhbD1BS0lBVkNPRFlMU0E1M1BRSzRaQSUyRjIwMjUxMDI0JTJGdXMtZWFzdC0xJTJGczMlMkZhd3M0X3JlcXVlc3QmWC1BbXotRGF0ZT0yMDI1MTAyNFQxMjU0MjhaJlgtQW16LUV4cGlyZXM9MzAwJlgtQW16LVNpZ25hdHVyZT0zNDY3NDUwNTgxMjA4MmVkYTc2YWI0OGYwNGY5ZWFhNDJmYjA1ZjJhYjMwMTM0MWQ0YWYwODcxYzg0OTZmNGY3JlgtQW16LVNpZ25lZEhlYWRlcnM9aG9zdCJ9._RttdtF3aOjzqVavLSjnvnxvmUseHmJxWxcX-BMxD78

4. Here is a video of the turtle when the brick cannot be caught

   ${embed video here, it must be playable on github. Upload the video as an issue and link to it}
