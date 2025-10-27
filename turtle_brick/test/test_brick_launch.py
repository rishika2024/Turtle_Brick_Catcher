import os
import sys
import time
import unittest

import launch
import launch_ros
import launch_testing.actions
import rclpy

import launch_ros.actions
import launch_testing
import time
import pytest

from geometry_msgs.msg import Twist

movement_node = launch_ros.actions.Node(       
            package='turtle_brick',
            executable='turtle_robot',
            name='turtle_robot',
            output='screen'
    )

def generate_test_description():
    return (launch.LaunchDescription(
            
            movement_node,

            # Launch tests 0.5 s later
            launch.actions.TimerAction(
                period=0.5, actions=[launch_testing.actions.ReadyToTest()]),
        ) 
    )
@launch_testing.post_shutdown_test()
class TurtleRobot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_turtlesim')

    def tearDown(self):
        self.node.destroy_node()

    def test_cmd_vel_frequency(self, proc_output):
        """Check whether pose messages published"""
        
        timestamps =[]
        sub = self.node.create_subscription(
            Twist, '/turtle1/cmd_vel',
            lambda msg: timestamps.append(self.node.get_clock().now().to_msg()), 100)
        try:
            # Listen to the cmd_vel topic for 10 s
            end_time = time.time() + 10
            while time.time() < end_time:
                # spin to get subscriber callback executed
                rclpy.spin_once(self.node, timeout_sec=1)
            # Calculate intervals between consecutive messages
            
            ######################### Begin_Citation [11] ########################## # noqa: E26
            if len(timestamps) < 2:
                self.fail("Did not receive enough pose messages to measure frequency")
    
            # Convert ROS2 builtin_interfaces/msg/Time to float seconds delta = time_difference
            times_sec = [
                t.sec + t.nanosec * 1e-9 for t in timestamps
            ]
            deltas = [t2 - t1 for t1, t2 in zip(times_sec[:-1], times_sec[1:])]
    
            avg_period = sum(deltas) / len(deltas)
            freq = 1.0 / avg_period
            print(f"Cmd publishing frequency: {freq:.2f} Hz")

            ######################### Begin_Citation [11] ########################## # noqa: E26
    
            # Assert the frequency is within expected bounds
            self.assertGreater(freq, 95.0)
            self.assertLess(freq, 105.0)
        
        finally:        
            self.node.destroy_subscription(sub)

    def test_logs_spawning(self, proc_output):
        """Check whether logging properly"""
        proc_output.assertWaitFor(
            'Cmd Vel frequency =',
            timeout=5, stream='stderr')



