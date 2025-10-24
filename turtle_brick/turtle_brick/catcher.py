import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
import numpy as np

from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Duration

from turtle_brick.physics import  World
from tf2_ros import TransformException
from turtle_brick_interfaces.srv import Place
from turtle_brick_interfaces.srv import Drop
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Bool
import math
from visualization_msgs.msg import Marker
from turtle_brick_interfaces.msg import Tilt


#ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 3.0}}}" --once
#ros2 service call /place turtle_brick_interfaces/srv/Place "{place: {x: 5.0, y: 5.0, z: 5.0}}"



class Catcher(Node):

    def __init__(self):
        super().__init__('catcher')

        config_path = os.path.join(
        get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml')

        with open(config_path, 'r') as file:
            params = yaml.safe_load(file)
               
        
        self.platform_height = params['platform_height'] + 0.2 # offset for platform lenght
        self.platform_radius = params['platform_radius']


        robot_params = params['turtle_robot']['ros__parameters']
        self.max_linear_speed = robot_params['max_linear_speed']

        robot_params = params['arena']['ros__parameters']
        self.gravity = robot_params['gravity_accel']
        
        qos_profile = QoSProfile(depth=10)        
        self.last_time = self.get_clock().now()        
        self.timer_update = self.create_timer(1/250, self.update)
        self.robo_goal_pub= self.create_publisher(PoseStamped, 'goal_pose', qos_profile=qos_profile)
        self.drop_flag_sub = self.create_subscription(Bool, 'drop_flag', self.drop_callback, qos_profile=qos_profile)
        self.place_flag_sub = self.create_subscription(Bool, 'place_flag', self.place_callback, qos_profile=qos_profile)
        self.slide_flag_sub = self.create_subscription(Bool, 'slide_flag', self.slide_callback, qos_profile=qos_profile)
        self.marker_text_pub = self.create_publisher(Marker, 'text_marker', qos_profile)        
        self.tilt_pub = self.create_publisher(Tilt, 'tilt', qos_profile)  
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)    
        self.base_link_x=None
        self.base_link_y=None
        
        self.brick_x = None
        self.brick_y = None
        self.brick_z = None

        self.drop_flag = False
        self.place_flag = False
        self.unreachable_flag = False
        self.calculation_done = False

        self.caught_brick = False

        self.tilt = 0.5236
        self.tilt_flag = False
        self.slide_flag = False

        self.platform_x = None
        self.platform_y = None

        self.reached_center_flag = False

        self.initial_brick_x = None
        self.initial_brick_y = None
        self.initial_brick_z = None
        self.initial_base_x = None
        self.initial_base_y = None
        self.time_brick = None
        self.time_robot = None
           
    
    
    def drop_callback(self, msg:Bool):
        if msg.data:
            self.drop_flag = True
    
    def place_callback(self, msg:Bool):
        if msg.data:
            self.place_flag = True
            self.calculation_done = False 

    def slide_callback(self, msg:Bool):
        if msg.data:
            self.slide_flag = True
            self.tilt_flag = False 
            self.tilt = 0.0

    def update(self):
        
        msg = PoseStamped()
        tilt_msg = Tilt()

        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()

        try:
            brick_transform = self.tf_buffer.lookup_transform(
                target_frame='world',      
                source_frame='brick', 
                time=rclpy.time.Time()
            )
            self.brick_x = brick_transform.transform.translation.x
            self.brick_y = brick_transform.transform.translation.y   
            self.brick_z = brick_transform.transform.translation.z          
        except TransformException as ex:
            #self.get_logger().warn(f"Could not get brick transform: {ex}")
            return

        try: 
            base_transform = self.tf_buffer.lookup_transform(
                target_frame='odom',      
                source_frame='base_link', 
                time=rclpy.time.Time()
            )
            self.base_link_x = base_transform.transform.translation.x
            self.base_link_y = base_transform.transform.translation.y            
        except TransformException as ex:
            #self.get_logger().warn(f"Could not get base transform: {ex}")
            return
       
        if self.place_flag and not self.calculation_done:
            self.calculate_timing()
            self.calculation_done = True
    
        if self.drop_flag:
            self.move_to_brick(msg)

            if self.caught_brick:
                self.move_to_center(msg)

                if self.reached_center_flag:
                    self.tilt_platform(tilt_msg)

                    if self.slide_flag:
                        self.tilt_platform(tilt_msg)
            

        
        
    def calculate_timing(self):
        """Calculate timing once when place flag is received"""
        if (self.brick_x is not None and self.brick_y is not None and 
            self.brick_z is not None and self.base_link_x is not None and 
            self.base_link_y is not None):
            
            # Store initial positions for the calculation
            self.initial_brick_z = float(self.brick_z)
            self.initial_brick_x = float(self.brick_x)  
            self.initial_brick_y = float(self.brick_y)
            self.initial_base_x = float(self.base_link_x)
            self.initial_base_y = float(self.base_link_y)
            
            # Calculate times based on initial positions
            self.time_brick = math.sqrt(abs(2*(self.initial_brick_z - self.platform_height)/self.gravity))
            distance = math.sqrt((self.initial_brick_y - self.initial_base_y)**2 + 
                               (self.initial_brick_x - self.initial_base_x)**2)
            self.time_robot = distance / self.max_linear_speed
            
            self.get_logger().info(f"Initial calculation - robot time = {self.time_robot:.2f}, brick time = {self.time_brick:.2f}")
            
            if self.time_robot > self.time_brick:
                self.show_unreachable_message()
                self.unreachable_flag = True


    def move_to_brick(self, msg):

        if (self.initial_base_x is not None and self.initial_brick_y is not None and 
            self.initial_base_y is not None and self.initial_brick_y is not None):
            
        
            if self.unreachable_flag:
                msg.pose.position.x = self.initial_base_x 
                msg.pose.position.y = self.initial_base_y            
                return
            else: 
                # Go to brick's initial position when place was called
                msg.pose.position.x = self.initial_brick_x
                msg.pose.position.y = self.initial_brick_y 
                distance = math.sqrt((self.initial_base_x - self.initial_brick_x)**2 + 
                                       (self.initial_base_y - self.initial_brick_y)**2)
                if distance < 0.1:  # 10cm tolerance
                    self.caught_brick = True          
        
            self.robo_goal_pub.publish(msg)    

    def show_unreachable_message(self):
        unreachable_text = Marker()
        unreachable_text.header.frame_id = "world"
        unreachable_text.header.stamp = self.get_clock().now().to_msg()
        unreachable_text.ns = "text_flag"
        unreachable_text.id = 10
        unreachable_text.type = Marker.TEXT_VIEW_FACING
        unreachable_text.text = "Unreachable"
        unreachable_text.action = Marker.ADD
        unreachable_text.scale.z = 1.0
        unreachable_text.color.r = 0.0  # Changed to red for visibility
        unreachable_text.color.g = 0.0
        unreachable_text.color.b = 0.0
        unreachable_text.color.a = 1.0           
        unreachable_text.lifetime = Duration(sec=3) 
        self.marker_text_pub.publish(unreachable_text)

    def move_to_center(self, msg):   
        if self.caught_brick:
            msg.pose.position.x = 5.444
            msg.pose.position.y = 5.444
            self.reached_center_flag = True
            self.tilt_flag = True       
        self.robo_goal_pub.publish(msg)

    def tilt_platform(self, tilt_msg):
        if self.tilt_flag:
            tilt_msg.tilt_angle = self.tilt
            self.tilt_pub.publish(tilt_msg)
        else:
            self.tilt = 0.0
            tilt_msg.tilt_angle = self.tilt
            self.tilt_pub.publish(tilt_msg)

    

            
"""def quaternion_to_matrix(qx, qy, qz, qw):
    # Converts quaternion to 3x3 rotation matrix
    return np.array([
        [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx**2 + qy**2)]
    ])   

def forward_vector(qx, qy, qz, qw):
    R = quaternion_to_matrix(qx, qy, qz, qw)
    forward_vector = R @ np.array([1, 0, 0])
    return forward_vector"""
            
    
def main(args=None):
    rclpy.init(args=args)            
    node = Catcher()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()
