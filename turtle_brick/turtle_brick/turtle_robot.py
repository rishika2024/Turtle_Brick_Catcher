from math import sin, cos, pi
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster, TransformStamped
from geometry_msgs.msg import Twist
from turtlesim_msgs.msg import Pose
from turtle_brick_interfaces.msg import Tilt
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import math
from std_srvs.srv import Empty
import yaml
import os
from ament_index_python.packages import get_package_share_directory

#from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

#ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 3.0}}}" --once
#ros2 topic pub /tilt turtle_brick_interfaces/msg/Tilt "{tilt_angle: 0.5236}" --once


class TurtleRobot(Node):

    def __init__(self):
        super().__init__('turtle_robot')

        config_path = os.path.join(
        get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml')

        with open(config_path, 'r') as file:
            params = yaml.safe_load(file)
        
        
        self.wheel_radius = params['wheel_radius']  
        self.platform_height = params['platform_height']
        self.base_height = (13/9)*self.wheel_radius + (5/18)*self.platform_height 
        self.get_logger().info(f"wheel radius = {self.wheel_radius}, platform height = {self.platform_height}")
        
       
        robot_params = params['turtle_robot']['ros__parameters']
        self.max_linear_speed = robot_params['max_linear_speed']
        self.tolerance = robot_params['tolerance']


        qos_profile = QoSProfile(depth=10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', qos_profile)
        self.broadcaster = TransformBroadcaster(self, qos=qos_profile)
        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(1/100, self.update)
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', qos_profile)
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, qos_profile) 
        self.goal_sub = self.create_subscription(PoseStamped, 'goal_pose', self.goal_pose_callback, qos_profile)    
        self.tilt_sub = self.create_subscription(Tilt, 'tilt', self.tilt_callback, qos_profile) 
        
        #self.client = self.create_client(Empty, 'reset', callback_group=self.cbgroup)
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos_profile)
       

        # robot state
        self.platform = 0.0       
        self.stem = 0.0
        self.wheel = 0.0
        

        """#turtle state
        self.cmd_vel_theta = 0.0
        self.cmd_vel_dist = 0.0"""

        #target
        self.target_x = None
        self.target_y = None
        self.goal_active = False

        self.x = 0.0
        self.y = 0.0
        self.z = 1.6    
        self.wheel_radius = 0.5  
        self.theta = 0.0  
        self.tilt_angle = 0.0
        self.platform_height = 2.9

        # Pose tracking
        
        self.current_pose = None

      
        # message declarations
        self.odom_trans = TransformStamped()
        self.odom_trans.header.frame_id = 'odom'
        self.odom_trans.child_frame_id = 'base_link'
        self.joint_state = JointState()

        self.odom = Odometry()        
        self.odom.header.frame_id = "odom"
        self.odom.child_frame_id = "base_link"

      

        self.get_logger().info("{0} started".format(self.get_name()))
    
        
    def pose_callback(self, pose_msg ):
        

        """
        The pose function keeps track of the current pose and the previous pose
        It also calculates the actual distance traversed

        """            
        
       
        self.current_pose = pose_msg  

        if self.current_pose is None:
            return

    """def reach_target(self, target_x = 0.0, target_y = 0.0, current_x = 0.0, current_y = 0.0, current_theta = 0.0): 

    
        This function implements a p-control-algorithm to reach the target. 

        Args:
        - target_x (float) : the x coordinate of the target position
        - target_y (float) : the y coordinate of the target position
        - current_x (float) : the x coordinate of the current position
        - current_y (float) : the y coordinate of the current position
        - theta (float) : current orientation of the turtle with respect to its x-axis         


        Returns:
        - True : if the target has been reached
        - False: if target is not reached
          
        msg = Twist()
        current_distance = math.dist([target_x, target_y], [current_x, current_y])     
        dx = target_x - current_x
        dy = target_y - current_y
        theta_wrt_target = math.atan2(dy, dx)
        theta_error = theta_wrt_target - current_theta
        theta_error = math.atan2(math.sin(theta_error), math.cos(theta_error))

        if current_distance < self.tolerance:
            return True

        if abs(theta_error) > 0.01:
            self.cmd_vel_theta = theta_error * 3
            msg.angular.z = self.cmd_vel_theta
            msg.linear.x = 0.0            
            
        else: 
            self.cmd_vel_dist = current_distance * 2
            msg.angular.z = 0.0
            msg.linear.x = min(self.cmd_vel_dist, self.max_linear_speed)
            
           

        self.cmd_vel_pub.publish(msg) 
        return False   """
    

    def tilt_callback(self, msg: Tilt):
        self.get_logger().info(f'Given Tilt Angle: {msg.tilt_angle}')
        self.tilt_angle = msg.tilt_angle
        return 

    
    def goal_pose_callback(self, msg: PoseStamped):
        
        self.target_x = msg.pose.position.x
        self.target_y = msg.pose.position.y        
        self.goal_active = True
        #self.get_logger().info(f"New goal received: x={self.target_x}, y={self.target_y}")  

        self.current_velocity_x = 0.0
        self.current_velocity_y = 0.0    
    

    
    def update(self):
        self.platform = self.tilt_angle
        msg = Twist()
    
        # update joint_state
        now = self.get_clock().now()        
        self.last_time = now
        
        self.joint_state.header.stamp = now.to_msg()
        self.joint_state.name = ['cylinder_to_platform', 'base_to_stem', 'stem_to_wheel']
        self.joint_state.position = [self.platform, self.stem, self.wheel]          
    
        self.odom_trans.header.stamp = now.to_msg()
        self.odom.header.stamp = now.to_msg()
    
        # send it to odom
        
        if self.current_pose is not None:            
            self.odom_trans.transform.translation.x = self.current_pose.x
            self.odom_trans.transform.translation.y = self.current_pose.y
            self.odom_trans.transform.translation.z = self.base_height
            self.odom_trans.transform.rotation = euler_to_quaternion(0, 0, self.current_pose.theta)
        
            # send the joint state and transform
            self.joint_pub.publish(self.joint_state)
            self.broadcaster.sendTransform(self.odom_trans)
    
            self.odom.pose.pose.position.x = self.current_pose.x
            self.odom.pose.pose.position.y = self.current_pose.y
            self.odom.pose.pose.position.z = self.platform_height 
            self.odom.pose.pose.orientation = euler_to_quaternion(0, 0, self.current_pose.theta)
            
            # Ignore covariance
            self.odom.pose.covariance = [0.0]*36
            self.odom.twist.covariance = [0.0]*36
           
            # Move turtlesim:
            if self.goal_active and self.target_x is not None and self.target_y is not None:
                dx = self.target_x - self.current_pose.x
                dy = self.target_y - self.current_pose.y
                distance = math.hypot(dx, dy)
                
                # Stop if close enough
                if distance < 0.1:
                    self.goal_active = False                                        
                    msg.linear.x = 0.0
                    msg.linear.y = 0.0                   
                    
                else:
                    
                    direction_x = dx / distance
                    direction_y = dy / distance
                    
                    msg.linear.x = direction_x * self.max_linear_speed
                    msg.linear.y = direction_y * self.max_linear_speed                  
            
            self.cmd_vel_pub.publish(msg)
    
            # Directly copy cmd_vel to odom 
            self.odom.twist.twist.linear.x = msg.linear.x
            self.odom.twist.twist.linear.y = msg.linear.y
            self.odom.twist.twist.angular.z = msg.angular.z
            
            # Publish odom
            self.odom_pub.publish(self.odom)
               
        else:
            return 

           
        

def euler_to_quaternion(roll, pitch, yaw):
    qx = sin(roll/2) * cos(pitch/2) * cos(yaw/2) - cos(roll/2) * sin(pitch/2) * sin(yaw/2)
    qy = cos(roll/2) * sin(pitch/2) * cos(yaw/2) + sin(roll/2) * cos(pitch/2) * sin(yaw/2)
    qz = cos(roll/2) * cos(pitch/2) * sin(yaw/2) - sin(roll/2) * sin(pitch/2) * cos(yaw/2)
    qw = cos(roll/2) * cos(pitch/2) * cos(yaw/2) + sin(roll/2) * sin(pitch/2) * sin(yaw/2)
    return Quaternion(x=qx, y=qy, z=qz, w=qw)


def main(args=None):
    rclpy.init(args=args)            
    node = TurtleRobot()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()