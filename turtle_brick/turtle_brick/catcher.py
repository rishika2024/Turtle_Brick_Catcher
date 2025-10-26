import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Duration

from tf2_ros import TransformException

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

        # parameters from yaml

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

        #timing
        
        qos_profile = QoSProfile(depth=10)        
        self.last_time = self.get_clock().now()        
        self.timer_update = self.create_timer(1/250, self.update)

        #publisher
        self.robo_goal_pub= self.create_publisher(PoseStamped, 'goal_pose', qos_profile=qos_profile)
        self.marker_text_pub = self.create_publisher(Marker, 'text_marker', qos_profile) 
        self.slide_pub = self.create_publisher(Bool, 'slide', qos_profile) 
        self.tilt_pub = self.create_publisher(Tilt, 'tilt', qos_profile) 
        self.unreachable_pub = self.create_publisher(Bool, 'unreachable', qos_profile)   

        #subscriber
        self.drop_flag_sub = self.create_subscription(Bool, 'drop_flag', self.drop_callback, qos_profile=qos_profile)
        self.place_flag_sub = self.create_subscription(Bool, 'place_flag', self.place_callback, qos_profile=qos_profile)
        self.caughtflag_sub = self.create_subscription(Bool, 'caught_flag', self.caught_callback, qos_profile=qos_profile)
        self.ground_sub = self.create_subscription(Bool, 'ground_flag', self.ground_callback, qos_profile=qos_profile)

        #for transform_listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)    

        #initializing arguments     
        self.base_link_x=None
        self.base_link_y=None        
        self.brick_x = None
        self.brick_y = None
        self.brick_z = None
        self.initial_brick_x = None
        self.initial_brick_y = None
        self.initial_brick_z = None
        self.initial_base_x = None
        self.initial_base_y = None
        self.time_brick = None
        self.time_robot = None
        self.centre_x = 5.4445
        self.centre_y = 5.4445  

        #flags        
        self.unreachable_flag = False        
        self.calculation_done = False

        #state        
        self.robo_state = "IDLE" # IDLE, MOVE_TO_CENTER, MOVE_TO_BRICK, TILTING, CENTRE, COMPLETE
        self.brick_state = "IDLE" # DROP PLACE CAUGHT

            
            
    def update(self):
        
        msg = PoseStamped()
        tilt_msg = Tilt()
        #slide_msg = Bool()       
        unreachable_msg = Bool() 
        
        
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
        except TransformException:            
            return

        try: 
            base_transform = self.tf_buffer.lookup_transform(
                target_frame='odom',      
                source_frame='base_link', 
                time=rclpy.time.Time()
            )
            self.base_link_x = base_transform.transform.translation.x
            self.base_link_y = base_transform.transform.translation.y            
        except TransformException:            
            return
        
        if self.brick_state == "PLACE" and not self.calculation_done:
            self.calculate_timing()
            self.calculation_done = True
            return
        
        if self.brick_state == "DROP":
            self.move_to_brick(msg) 
            self.get_logger().info(f"robo {self.robo_state}, brick {self.brick_state}")           
            return
        
        if self.robo_state == "MOVING_TO_BRICK":
            dist = math.sqrt((self.base_link_x-self.brick_x)**2 + (self.base_link_y-self.brick_y)**2)
            if dist < 0.3:
                self.robo_state = "AT_BRICK_LOCATION"
            return

        if self.robo_state == "AT_BRICK_LOCATION" and self.brick_state == "CAUGHT":
            self.robo_state = "CAUGHT"
            return
        
        if self.robo_state == "CAUGHT" and self.brick_state == "CAUGHT":
            self.move_to_center(msg)
            self.get_logger().info(f"robo {self.robo_state}, brick {self.brick_state}")
            return
        
        if self.robo_state == "MOVING_TO_CENTRE":
            if self.brick_x is not None and self.brick_y is not None:
                dist = math.sqrt((self.base_link_x - self.centre_x)**2 + (self.base_link_y - self.centre_y)**2)
                if dist < 0.3:
                    self.get_logger().info(f"{self.robo_state}")
                    self.robo_state = "CENTRE" 
            return
        
        if self.robo_state == "CENTRE" and self.brick_state == "CAUGHT":
            self.robo_state = "TILTING"
            self.tilt_platform(tilt_msg)
            return
        
        if self.robo_state == "TILTING" and self.brick_state == "COMPLETE":
            self.un_tilt_platform(tilt_msg)
            self.robo_state = "COMPLETE"
            
            return
        
    def calculate_timing(self):
        unreachable_msg = Bool() 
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
            
            
            if not (self.time_brick - self.time_robot) > 0.5:
                self.show_unreachable_message()
                self.unreachable_flag = True
                self.unreachable(unreachable_msg)
                            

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
                self.robo_state = "MOVING_TO_BRICK"       

            self.robo_goal_pub.publish(msg)
            """ if self.brick_state == "CAUGHT":                
                self.robo_state = "CAUGHT"
            #self.brick_state = "CAUGHT"""
   

    def move_to_center(self, msg:PoseStamped):   
        
        msg.pose.position.x = self.centre_x
        msg.pose.position.y = self.centre_y
        #self.brick_state = "IDLE"                            
        self.robo_goal_pub.publish(msg)
        self.robo_state = "MOVING_TO_CENTRE"              

    def tilt_platform(self, tilt_msg:Tilt):        
        tilt_msg.tilt_angle = self.platform_angle                       
        self.tilt_pub.publish(tilt_msg)  

    def un_tilt_platform(self, tilt_msg:Tilt):
        if self.robo_state == "TILTING":
            tilt_msg.tilt_angle = 0.0                            
            self.tilt_pub.publish(tilt_msg)  
            


    def drop_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "DROP"   

    def caught_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "CAUGHT" 

    def ground_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "COMPLETE"          
    
    def place_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "PLACE"
            self.calculation_done = False

    def unreachable(self, unreachable_msg: Bool):
        if self.unreachable_flag:
            unreachable_msg.data = True
            self.unreachable_pub.publish(unreachable_msg)        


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
        unreachable_text.color.r = 0.0 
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