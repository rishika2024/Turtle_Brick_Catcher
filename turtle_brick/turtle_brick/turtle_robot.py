import math
import os
import yaml
from math import sin, cos
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import (
    Quaternion,
    Twist,
    PoseStamped,
)
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster, TransformStamped
from turtlesim_msgs.msg import Pose
from turtle_brick_interfaces.msg import Tilt
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory


class TurtleRobot(Node):
    """
    A ROS 2 node that bridges the turtlesim robot with standard ROS interfaces.

    This node:
      - Publishes the robot's `joint_states`, odometry (`odom`), and TF transforms.
      - Subscribes to turtlesim's `/turtle1/pose` topic to get real position updates.
      - Accepts `goal_pose` (PoseStamped) messages and drives the turtle to the target.
      - Responds to `Tilt` messages to tilt the platform joint.
      - Publishes velocity commands (`/turtle1/cmd_vel`) to move the turtle.

    The node runs at 100 Hz and handles all necessary transformations and kinematic updates.
    """

    def __init__(self):
        """Initialize the TurtleRobot node, load parameters, and set up ROS entities."""
        super().__init__('turtle_robot')

        # Load configuration parameters from YAML
        config_path = os.path.join(
            get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml')
        with open(config_path, 'r') as file:
            params = yaml.safe_load(file)
        
        # Basic physical parameters
        self.wheel_radius = params['wheel_radius']  
        self.platform_height = params['platform_height']
        self.base_height = (13/9)*self.wheel_radius + (5/18)*self.platform_height        
        
        # Motion and control parameters
        robot_params = params['turtle_robot']['ros__parameters']
        self.max_linear_speed = robot_params['max_linear_speed']
        self.tolerance = robot_params['tolerance']

        # Main update loop (100 Hz)
        self.timer = self.create_timer(1/100, self.update)
        qos_profile = QoSProfile(depth=10)

        # Publishers
        self.joint_pub = self.create_publisher(JointState, 'joint_states', qos_profile)
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', qos_profile)
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile)

        # Subscribers
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, qos_profile) 
        self.goal_sub = self.create_subscription(PoseStamped, 'goal_pose', self.goal_pose_callback, qos_profile)    
        self.tilt_sub = self.create_subscription(Tilt, 'tilt', self.tilt_callback, qos_profile)

        # Transform broadcaster for base_link ↔ odom
        self.broadcaster = TransformBroadcaster(self, qos=qos_profile)   

        # Robot joint states
        self.platform = 0.0       
        self.stem = 0.0
        self.wheel = 0.0        

        # Pose and goal state
        self.target_x = None
        self.target_y = None
        self.goal_active = False
        self.target_angle = 0.0  
        self.tilt_angle = 0.0               
        self.current_pose = None       

        # TF and odometry message setup
        self.odom_trans = TransformStamped()
        self.odom_trans.header.frame_id = 'odom'
        self.odom_trans.child_frame_id = 'base_link'
        self.joint_state = JointState()

        self.odom = Odometry()        
        self.odom.header.frame_id = "odom"
        self.odom.child_frame_id = "base_link"           

    def pose_callback(self, pose_msg):
        """
        Callback for turtlesim pose updates.

        Updates the current and previous pose of the turtle.

        Args:
            pose_msg (turtlesim_msgs.msg.Pose): The latest pose from turtlesim.
        """
        self.previous_pose = self.current_pose 
        self.current_pose = pose_msg  

        if self.current_pose is None and self.previous_pose is None:
            return

    def tilt_callback(self, msg: Tilt):
        """
        Callback for tilt messages.

        Sets the current platform tilt angle based on the message received.

        Args:
            msg (turtle_brick_interfaces.msg.Tilt): Message containing the tilt angle.
        """
        self.tilt_angle = msg.tilt_angle
        if self.tilt_angle > 0.0:
            self.update()

    def goal_pose_callback(self, msg: PoseStamped):
        """
        Callback for goal pose messages.

        Activates goal tracking and sets the target coordinates.

        Args:
            msg (geometry_msgs.msg.PoseStamped): Target position for the turtle.
        """
        self.target_x = msg.pose.position.x
        self.target_y = msg.pose.position.y        
        self.goal_active = True       

    def update(self):
        """
        Main update function called at 100 Hz.

        - Updates joint states and publishes them.
        - Broadcasts the odom → base_link transform.
        - Publishes odometry and velocity commands.
        - Moves the turtle toward a goal pose if active.
        """
        self.platform = self.tilt_angle
        msg = Twist()
    
        now = self.get_clock().now()        
        self.last_time = now
        self.current_time = self.get_clock().now()

        # Joint state update
        self.joint_state.header.stamp = now.to_msg()
        self.joint_state.name = ['cylinder_to_platform', 'base_to_stem', 'stem_to_wheel']
        self.joint_state.position = [self.tilt_angle, self.stem, self.wheel]  
    
        self.odom_trans.header.stamp = now.to_msg()
        self.odom.header.stamp = now.to_msg()
    
        if self.current_pose is not None:            
            # Update TF transform
            self.odom_trans.transform.translation.x = self.current_pose.x
            self.odom_trans.transform.translation.y = self.current_pose.y
            self.odom_trans.transform.translation.z = self.base_height
            self.odom_trans.transform.rotation = euler_to_quaternion(0, 0, self.current_pose.theta)
            
            # Publish joint states and TF
            self.joint_pub.publish(self.joint_state)
            self.broadcaster.sendTransform(self.odom_trans)
    
            # Update odometry pose
            self.odom.pose.pose.position.x = self.current_pose.x
            self.odom.pose.pose.position.y = self.current_pose.y
            self.odom.pose.pose.position.z = self.platform_height 
            self.odom.pose.pose.orientation = euler_to_quaternion(0, 0, self.current_pose.theta)
            self.odom.pose.covariance = [0.0]*36
            self.odom.twist.covariance = [0.0]*36
           
            # Move toward goal if active
            if self.goal_active and self.target_x is not None and self.target_y is not None:
                dx = self.target_x - self.current_pose.x
                dy = self.target_y - self.current_pose.y
                distance = math.hypot(dx, dy)
                self.target_angle = math.atan2(dy, dx)
                
                if distance < 0.1:
                    # Stop if within tolerance
                    self.goal_active = False                                        
                    msg.linear.x = 0.0
                    msg.linear.y = 0.0                   
                else:
                    # Move in normalized direction
                    direction_x = dx / distance
                    direction_y = dy / distance
                    
                    msg.linear.x = direction_x * self.max_linear_speed
                    msg.linear.y = direction_y * self.max_linear_speed                  
            
            # Publish velocity
            self.cmd_vel_pub.publish(msg)
            self.stem = self.target_angle

            # Wheel rotation update (rolling without slip)
            self.wheel += math.hypot(
                (self.current_pose.x - self.previous_pose.x),
                (self.current_pose.y - self.previous_pose.y)
            ) / self.wheel_radius
    
            # Copy cmd_vel to odometry twist
            self.odom.twist.twist.linear.x = msg.linear.x
            self.odom.twist.twist.linear.y = msg.linear.y
            self.odom.twist.twist.angular.z = msg.angular.z
            
            # Publish odometry
            self.odom_pub.publish(self.odom)
        else:
            return 


def euler_to_quaternion(roll, pitch, yaw):
    """
    Convert Euler angles (roll, pitch, yaw) to a Quaternion message.

    Args:
        roll (float): Rotation around X-axis in radians.
        pitch (float): Rotation around Y-axis in radians.
        yaw (float): Rotation around Z-axis in radians.

    Returns:
        geometry_msgs.msg.Quaternion: The corresponding quaternion.
    """
    qx = sin(roll/2) * cos(pitch/2) * cos(yaw/2) - cos(roll/2) * sin(pitch/2) * sin(yaw/2)
    qy = cos(roll/2) * sin(pitch/2) * cos(yaw/2) + sin(roll/2) * cos(pitch/2) * sin(yaw/2)
    qz = cos(roll/2) * cos(pitch/2) * sin(yaw/2) - sin(roll/2) * sin(pitch/2) * cos(yaw/2)
    qw = cos(roll/2) * cos(pitch/2) * cos(yaw/2) + sin(roll/2) * sin(pitch/2) * sin(yaw/2)
    return Quaternion(x=qx, y=qy, z=qz, w=qw)


def main(args=None):
    """
    Entry point for the turtle_robot node.

    Initializes the ROS client library, starts the node, and keeps it spinning.
    """
    rclpy.init(args=args)            
    node = TurtleRobot()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()
