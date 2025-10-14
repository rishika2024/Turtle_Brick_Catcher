from math import sin, cos, pi
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster, TransformStamped
from geometry_msgs.msg import Twist
from turtlesim_msgs.msg import Pose

import math

class TurtleRobot(Node):

    def __init__(self):
        super().__init__('turtle_robot')

        qos_profile = QoSProfile(depth=10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', qos_profile)
        self.broadcaster = TransformBroadcaster(self, qos=qos_profile)
        self.timer = self.create_timer(1/30, self.update)
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)      
        
        self.degree = pi / 180.0
        self.tolerence = 0.01

        # robot state
        self.platform = 0.0       
        self.stem = 0.0
        self.wheel = 0.0
        self.base_height = 1.6
        
        
        # message declarations
        self.odom_trans = TransformStamped()
        self.odom_trans.header.frame_id = 'odom'
        self.odom_trans.child_frame_id = 'base_link'
        self.joint_state = JointState()

        self.get_logger().info("{0} started".format(self.get_name()))
        
    def pose_callback(self, pose_msg ):

        """
        The pose function keeps track of the current pose and the previous pose
        It also calculates the actual distance traversed

        """            
        
        self.current_pose = pose_msg 

    def reach_target(self, target_x = 0.0, target_y = 0.0, current_x = 0.0, current_y = 0.0, current_theta = 0.0): 

        """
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
        """    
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
            cmd_vel_theta = theta_error * 2
            msg.angular.z = cmd_vel_theta
            msg.linear.x = 0.0
            msg.linear.y = 0.0
        else: 
            cmd_vel_dist = current_distance * 1.5
            msg.angular.z = 0.0
            msg.linear.x = cmd_vel_dist
            msg.linear.y = 0.0

        self.cmd_vel_pub.publish(msg) 
        return False
    
    def get_goal_position(self):
        while rclpy.ok(): # Continue as long as ROS 2 is running
            
            target_x = input("Enter the goal x coordinate: ")
            target_y = input("Enter the goal y coordinate: ")           
                
            msg = Float64()
            msg.x = target_x
            msg.y = target_y
            self.publisher_.publish(msg)
            self.get_logger().info(f'Goal X coordinate: "{target_x}" and Goal Y coordinate: "{target_y}"')  

            current_x = self.current_pose.x
            current_y = self.current_pose.y
            current_theta = self.current_pose.theta

            self.reach_target(self, target_x = target_x, target_y = target_y, current_x = current_x, current_y = current_y , current_theta = current_theta)




    """def update(self):
        # update joint_state
        now = self.get_clock().now()
        self.joint_state.header.stamp = now.to_msg()
        self.joint_state.name = ['cylinder_to_platform', 'base_to_stem', 'stem_to_wheel']
        self.joint_state.position = [self.platform, self.stem, self.wheel]

        # update transform                
        self.odom_trans.header.stamp = now.to_msg()
        self.odom_trans.transform.translation.x = 0.0
        self.odom_trans.transform.translation.y = 0.0  
        self.odom_trans.transform.translation.z = 1.6
        self.odom_trans.transform.rotation = \
            euler_to_quaternion(0, 0, pi/2) # roll,pitch,yaw

        # send the joint state and transform
        self.joint_pub.publish(self.joint_state)
        self.broadcaster.sendTransform(self.odom_trans)
        

        # Create new robot state
        self.platform += self.degree
        if self.platform > 1.57:
            self.platform = -1.57

       
        


def euler_to_quaternion(roll, pitch, yaw):
    qx = sin(roll/2) * cos(pitch/2) * cos(yaw/2) - cos(roll/2) * sin(pitch/2) * sin(yaw/2)
    qy = cos(roll/2) * sin(pitch/2) * cos(yaw/2) + sin(roll/2) * cos(pitch/2) * sin(yaw/2)
    qz = cos(roll/2) * cos(pitch/2) * sin(yaw/2) - sin(roll/2) * sin(pitch/2) * cos(yaw/2)
    qw = cos(roll/2) * cos(pitch/2) * cos(yaw/2) + sin(roll/2) * sin(pitch/2) * sin(yaw/2)
    return Quaternion(x=qx, y=qy, z=qz, w=qw)"""


def main(args=None):
    rclpy.init(args=args)            
    node = TurtleRobot()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()