import math
from math import cos, sin
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster, TransformStamped
from turtle_brick_interfaces.msg import Tilt
from turtlesim_msgs.msg import Pose

import yaml


class TurtleRobot(Node):
    """
    ROS 2 node bridging turtlesim with standard ROS interfaces.

      - Publishes `joint_states`, `odom`, and TF transforms.
      - Subscribes to turtlesim pose, goal poses, and tilt messages.
      - Drives the simulated robot toward goals and updates state at 100 Hz.
    """

    def __init__(self):
        """Initialize the node, load parameters, and create ROS entities."""
        super().__init__('turtle_robot')

        # Load configuration YAML
        config_path = os.path.join(
            get_package_share_directory('turtle_brick'),
            'config',
            'turtle.yaml',
        )
        with open(config_path, 'r', encoding='utf-8') as file:
            params = yaml.safe_load(file)

        # Physical parameters
        self.wheel_radius = params['wheel_radius']
        self.platform_height = params['platform_height']
        self.base_height = (
            (13 / 9) * self.wheel_radius + (5 / 18) * self.platform_height
        )

        # Robot control parameters
        robot_params = params['turtle_robot']['ros__parameters']
        self.max_linear_speed = robot_params['max_linear_speed']
        self.tolerance = robot_params['tolerance']

        # ROS setup
        qos_profile = QoSProfile(depth=10)
        self.timer = self.create_timer(1 / 100, self.update)

        # Publishers
        self.joint_pub = self.create_publisher(JointState, 'joint_states', qos_profile)
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', qos_profile)
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile)

        # Subscribers
        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, qos_profile
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, 'goal_pose', self.goal_pose_callback, qos_profile
        )
        self.tilt_sub = self.create_subscription(
            Tilt, 'tilt', self.tilt_callback, qos_profile
        )

        # TF broadcaster
        self.broadcaster = TransformBroadcaster(self, qos=qos_profile)

        # Robot state
        self.platform = 0.0
        self.stem = 0.0
        self.wheel = 0.0
        self.target_x = None
        self.target_y = None
        self.goal_active = False
        self.target_angle = 0.0
        self.tilt_angle = 0.0
        self.current_pose = None
        self.previous_pose = None

        # TF and odom messages
        self.odom_trans = TransformStamped()
        self.odom_trans.header.frame_id = 'odom'
        self.odom_trans.child_frame_id = 'base_link'

        self.joint_state = JointState()
        self.odom = Odometry()
        self.odom.header.frame_id = 'odom'
        self.odom.child_frame_id = 'base_link'

    def pose_callback(self, pose_msg: Pose):
        """
        Update current and previous pose from turtlesim.

        Args:
            pose_msg (turtlesim_msgs.msg.Pose): Latest pose message.
        """
        self.previous_pose = self.current_pose
        self.current_pose = pose_msg

    def tilt_callback(self, msg: Tilt):
        """
        Receive platform tilt updates.

        Args:
            msg (turtle_brick_interfaces.msg.Tilt): Tilt angle message.
        """
        self.tilt_angle = msg.tilt_angle
        if self.tilt_angle > 0.0:
            self.update()

    def goal_pose_callback(self, msg: PoseStamped):
        """
        Activate goal tracking and set target position.

        Args:
            msg (geometry_msgs.msg.PoseStamped): Target position.
        """
        self.target_x = msg.pose.position.x
        self.target_y = msg.pose.position.y
        self.goal_active = True

    def update(self):
        """
        Run the main loop at 100 Hz.

        Updates joint states, publishes transforms, odometry,
        and velocity commands; drives toward goal if active.
        """
        self.platform = self.tilt_angle
        msg = Twist()

        now = self.get_clock().now()
        self.joint_state.header.stamp = now.to_msg()
        self.joint_state.name = [
            'cylinder_to_platform',
            'base_to_stem',
            'stem_to_wheel',
        ]
        self.joint_state.position = [self.tilt_angle, self.stem, self.wheel]

        self.odom_trans.header.stamp = now.to_msg()
        self.odom.header.stamp = now.to_msg()

        if not self.current_pose:
            return

        # Transform and odom pose
        self.odom_trans.transform.translation.x = self.current_pose.x
        self.odom_trans.transform.translation.y = self.current_pose.y
        self.odom_trans.transform.translation.z = self.base_height
        self.odom_trans.transform.rotation = euler_to_quaternion(
            0.0, 0.0, self.current_pose.theta
        )

        self.odom.pose.pose.position.x = self.current_pose.x
        self.odom.pose.pose.position.y = self.current_pose.y
        self.odom.pose.pose.position.z = self.platform_height
        self.odom.pose.pose.orientation = euler_to_quaternion(
            0.0, 0.0, self.current_pose.theta
        )
        self.odom.pose.covariance = [0.0] * 36
        self.odom.twist.covariance = [0.0] * 36

        # Goal tracking
        if self.goal_active and self.target_x is not None and self.target_y is not None:
            dx = self.target_x - self.current_pose.x
            dy = self.target_y - self.current_pose.y
            distance = math.hypot(dx, dy)
            ######################### Begin_Citation [8] ########################## # noqa: E26
            self.target_angle = math.atan2(dy, dx)
            ######################### Begin_Citation [8] ########################## # noqa: E26

            if distance < self.tolerance:
                self.goal_active = False
                msg.linear.x = 0.0
                msg.linear.y = 0.0
            else:
                direction_x = dx / distance
                direction_y = dy / distance
                msg.linear.x = direction_x * self.max_linear_speed
                msg.linear.y = direction_y * self.max_linear_speed

        # Wheel rotation (rolling without slip)
        if self.previous_pose:
            delta = math.hypot(
                self.current_pose.x - self.previous_pose.x,
                self.current_pose.y - self.previous_pose.y,
            )
            self.wheel += delta / self.wheel_radius

        # Publish everything
        self.cmd_vel_pub.publish(msg)
        self.joint_pub.publish(self.joint_state)
        self.broadcaster.sendTransform(self.odom_trans)

        # Copy velocity to odometry
        self.odom.twist.twist.linear.x = msg.linear.x
        self.odom.twist.twist.linear.y = msg.linear.y
        self.odom.twist.twist.angular.z = msg.angular.z
        self.odom_pub.publish(self.odom)


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """
    Convert Euler angles to a Quaternion.

    Args:
        roll (float): Rotation about X-axis (radians).
        pitch (float): Rotation about Y-axis (radians).
        yaw (float): Rotation about Z-axis (radians).

    Returns:
        geometry_msgs.msg.Quaternion: Equivalent quaternion.
    """
    qx = sin(roll / 2) * cos(pitch / 2) * cos(yaw / 2) - cos(roll / 2) * sin(
        pitch / 2
    ) * sin(yaw / 2)
    qy = cos(roll / 2) * sin(pitch / 2) * cos(yaw / 2) + sin(roll / 2) * cos(
        pitch / 2
    ) * sin(yaw / 2)
    qz = cos(roll / 2) * cos(pitch / 2) * sin(yaw / 2) - sin(roll / 2) * sin(
        pitch / 2
    ) * cos(yaw / 2)
    qw = cos(roll / 2) * cos(pitch / 2) * cos(yaw / 2) + sin(roll / 2) * sin(
        pitch / 2
    ) * sin(yaw / 2)
    return Quaternion(x=qx, y=qy, z=qz, w=qw)


def main(args=None):
    """Start the turtle_robot node."""
    rclpy.init(args=args)
    node = TurtleRobot()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
