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
        self.platform_angle = params['tilt_angle']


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
        
        
        self.marker_text_pub = self.create_publisher(Marker, 'text_marker', qos_profile)        
        self.tilt_pub = self.create_publisher(Tilt, 'tilt', qos_profile)  

        self.slide_pub = self.create_publisher(Bool, 'slide', qos_profile)  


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
        """

        self.caught_brick = False

        
        self.tilt_flag = False
        self.slide_flag = False

        self.platform_x = None
        self.platform_y = None

        self.slide_complete_flag = False

        self.reached_center_flag = False"""

        self.robo_state = "IDLE" # IDLE, MOVE_TO_CENTER, MOVE_TO_BRICK, TILTING, CENTRE, COMPLETE
        self.brick_state = "IDLE" # IDLE, DROP, CAUGHT, SLIDE, COMPLETE

        self.initial_brick_x = None
        self.initial_brick_y = None
        self.initial_brick_z = None
        self.initial_base_x = None
        self.initial_base_y = None
        self.time_brick = None
        self.time_robot = None
        self.centre_x = 5.4445
        self.centre_y = 5.4445

       # self.slide_flag_pub = self.create_publisher(Bool, 'slide_flag', qos_profile=qos_profile)

        #self.slide_complete_sub = self.create_subscription(Bool, 'slide_complete', self.slide_complete_callback, qos_profile=qos_profile)

         
            

    def update(self):
        
        msg = PoseStamped()
        tilt_msg = Tilt()
        slide_msg = Bool()        
        
        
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
        
        if self.brick_state == "PLACING" and not self.calculation_done:
            self.calculate_timing()
            self.calculation_done = True
            return
        
        if self.brick_state == "DROPPING":
            self.move_to_brick(msg)
            return
        
        if self.brick_state == "CAUGHT" and self.robo_state == "CAUGHT":
            self.move_to_center(msg)
            return
        
        if self.brick_state == "IDLE" and self.robo_state == "CENTRE":
            self.robo_state = "TILTING"
            self.tilt_platform(tilt_msg)
            #self.get_logger().info(f"T {tilt_msg}.")
            
            return
        
        if self.brick_state == "IDLE" and self.robo_state == "TILTING":
            self.slide_brick(slide_msg)
            self.get_logger().info(f"T {slide_msg}.")
            if self.brick_state == "SLIDE":
                self.brick_state = "COMPLETE"
            return
        
        if self.brick_state == "COMPLETE" and self.robo_state == "TILTING":
            self.robo_state = "COMPLETE"

        

        """
        
        if self.drop_flag and not self.caught_brick:
            self.tilt = 0.0
            self.move_to_brick(msg)
            return
        
        if self.caught_brick and not self.reached_center_flag:
            self.move_to_center(msg)
            #self.get_logger().info("Moving to center...")
            return
        
        if self.reached_center_flag and not self.tilt_flag:
            # Begin tilting phase
            self.tilt_flag = True
            self.tilt_platform(tilt_msg)
            return
        
        if self.tilt_flag and not self.slide_flag:
            # Trigger slide once
            self.tilt_platform(tilt_msg)
            self.slide_flag = True
            self.slide_flag_pub.publish(Bool(data=True))
            #self.get_logger().info("Slide started.")
            return
        
        if self.slide_complete_flag:
            # Once arena signals slide complete
            tilt_msg.tilt_angle = 0.0
            self.tilt_pub.publish(tilt_msg)
            #self.get_logger().info("Tilt reset to 0.0 after slide complete.")
            self.slide_complete_flag = False
            return"""
                
        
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
            
            #self.get_logger().info(f"Initial calculation - robot time = {self.time_robot:.2f}, brick time = {self.time_brick:.2f}")
            
            if self.time_robot > self.time_brick:
                self.show_unreachable_message()
                self.unreachable_flag = True


    def move_to_brick(self, msg:PoseStamped):

        if (self.initial_base_x is not None and self.initial_brick_y is not None and 
            self.initial_base_y is not None and self.initial_brick_y is not None):            
        
            if self.unreachable_flag:
                msg.pose.position.x = self.initial_base_x 
                msg.pose.position.y = self.initial_base_y  
                self.robo_state = "IDLE"          
                return
            else: 
                # Go to brick's initial position when place was called
                msg.pose.position.x = self.initial_brick_x
                msg.pose.position.y = self.initial_brick_y 
                self.brick_state = "MOVING_TO_BRICK"       

            self.robo_goal_pub.publish(msg)  
            self.robo_state = "CAUGHT"
            self.brick_state = "CAUGHT"

   

    def move_to_center(self, msg:PoseStamped):   
        if self.robo_state == "CAUGHT" and self.brick_state == "CAUGHT":
            msg.pose.position.x = self.centre_x
            msg.pose.position.y = self.centre_y 
            self.brick_state = "IDLE"                            
        self.robo_goal_pub.publish(msg)
        self.robo_state = "MOVING_TO_CENTRE"

        if self.base_link_x is not None and self.base_link_y is not None:
            if math.sqrt((self.base_link_x - self.centre_x)**2 + (self.base_link_y - self.centre_y)**2) < 0.2:
                self.robo_state = "CENTRE"        

    def tilt_platform(self, tilt_msg:Tilt):
        self.robo_state = "TILTING"
        tilt_msg.tilt_angle = self.platform_angle
        self.get_logger().info(f"T {tilt_msg}.")                 
        self.tilt_pub.publish(tilt_msg)  

        
    def slide_brick(self, slide_msg:Bool):
        if self.robo_state == "TILTING" :           
            self.brick_state = "SLIDE" 
            if self.brick_state == "SLIDE":
                slide_msg.data = True        
        self.slide_pub.publish(slide_msg)     

    def drop_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "DROPPING"            
    
    def place_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "PLACING"
            self.calculation_done = False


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



    
def main(args=None):
    rclpy.init(args=args)            
    node = Catcher()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()
