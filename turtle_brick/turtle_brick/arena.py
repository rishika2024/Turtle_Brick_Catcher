
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
import math
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
from tf_transformations import quaternion_matrix

from turtle_brick.physics import  World
from tf2_ros import TransformBroadcaster, TransformStamped, TransformException
from turtle_brick_interfaces.srv import Place
from turtle_brick_interfaces.srv import Drop
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from std_msgs.msg import Bool

import yaml
import os
from ament_index_python.packages import get_package_share_directory

from builtin_interfaces.msg import Duration
from turtle_brick_interfaces.msg import Tilt

from sensor_msgs.msg import JointState

#ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 3.0}}}" --once
#ros2 service call /place turtle_brick_interfaces/srv/Place "{place: {x: 5.0, y: 5.0, z: 5.0}}"
#


class Arena(Node):

    def __init__(self):
        super().__init__('arena')

        #getting yaml parameters
        config_path = os.path.join(
        get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml')

        with open(config_path, 'r') as file:
            params = yaml.safe_load(file)
               
        
        self.platform_height = params['platform_height'] + 0.2 # offset for platform lenght
        self.platform_radius = params['platform_radius']

        robot_params = params['arena']['ros__parameters']
        self.wall_lenght = robot_params['wall_lenght']
        self.wall_thickness = robot_params['wall_thickness']
        self.wall_height = robot_params['wall_height']
        self.gravity = robot_params['gravity_accel']

        #timer        
        qos_profile = QoSProfile(depth=10)        
        self.last_time = self.get_clock().now()        
        self.timer_update = self.create_timer(1/250, self.update)

        #maker publisher
        self.marker_wall_pub = self.create_publisher(MarkerArray, 'wall_marker_array', qos_profile)
        self.marker_brick_pub = self.create_publisher(Marker, 'brick_marker', qos_profile)
        self.origin_list = [[-0.125, 5.544445], [5.544445, -0.125], [5.544445, 11.21389], [11.21389, 5.544445]]  
        self.scale_list =   [[self.wall_thickness, self.wall_lenght], 
                             [self.wall_lenght, self.wall_thickness], 
                             [self.wall_lenght, self.wall_thickness], 
                             [self.wall_thickness, self.wall_lenght]]     
        #physiscs world
        self.world = None

        #broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        #Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)   

        #services
        self.srv_place = self.create_service(Place, 'place', self.place_brick) 
        self.srv_drop = self.create_service(Drop, 'drop', self.drop_brick)

        #publishers
        self.drop_pub = self.create_publisher(Bool, 'drop_flag', qos_profile=qos_profile)
        self.place_pub = self.create_publisher(Bool, 'place_flag', qos_profile=qos_profile)
        self.caught_pub = self.create_publisher(Bool, 'caught_flag', qos_profile=qos_profile)                  

        #subscribers
        self.tilt_sub = self.create_subscription(Tilt, 'tilt', self.tilt_callback, qos_profile=qos_profile) 
        #self.slide_sub = self.create_subscription(Bool, 'slide', self.slide_callback, qos_profile=qos_profile)
        self.unreachable_sub = self.create_subscription(Bool, 'unreachable', self.unreachable_callback, qos_profile=qos_profile)
        self.jointstates_sub = self.create_subscription(JointState, 'joint_states', self.joint_state_callback, qos_profile=qos_profile)
            

        #flags
        self.slide_complete_flag = False        
        self.brick_on_platform = False
        #self.slide_flag = False        
        self.tilt_flag = False
        self.drop = False
        self.brick_visible = False
        self.unreachable_flag = False

        #states:
        self.brick_state = "VISIBLE_IN_AIR"  #DROP, DROP_N_SLIDE_COMPLETE, DROP_COMPLETE

        #Initializing Values
        self.base_link_x=None
        self.base_link_y=None     
        self.cylinder_angle = None
        self.cylinder_position = None
        self.base_coordinates = [None, None]
        self.tilt_angle = 0.0
        self.joint_angle = None


        #Display Wall Markers
        self.publish_arena()      


    def publish_arena(self):

        walls_array = MarkerArray()        
        for i in range(4):
            wall = Marker()
            wall.header.frame_id = "world"
            wall.header.stamp = self.get_clock().now().to_msg()
            wall.ns = "arena"
            wall.id = i
            wall.type = Marker.CUBE
            wall.action = Marker.ADD
            wall.pose.position.x = self.origin_list[i][0]
            wall.pose.position.y = self.origin_list[i][1]
            wall.pose.position.z = 0.5
            wall.pose.orientation.x = 0.0
            wall.pose.orientation.y = 0.0
            wall.pose.orientation.z = 0.0
            wall.pose.orientation.w = 1.0
            wall.scale.x = self.scale_list[i][0]
            wall.scale.y = self.scale_list[i][1]
            wall.scale.z = self.wall_height
            wall.color.r = 0.0
            wall.color.g = 1.0
            wall.color.b = 0.0
            wall.color.a = 0.8 
            wall.lifetime = Duration(sec=0, nanosec=0) 
            walls_array.markers.append(wall)             
        self.marker_wall_pub.publish(walls_array)

    def place_brick(self, request, response):  
        (x,y,z) = (request.place.x, request.place.y, request.place.z)
        self.world = World(brick=(x,y,z), gravity=self.gravity, radius=self.platform_radius, dt=0.1, height = self.platform_height, theta = self.tilt_angle, base_coordinates=self.base_coordinates)
        #self.brick_visible = True
        self.brick_state = "VISIBLE_IN_AIR"
        self.place_pub.publish(Bool(data=True))
        self.get_logger().info(f'Brick placed at x:{x}, y:{y}, z:{z}')         
         
        response.success = True
        return response
    
    def drop_brick(self, request, response):
        if self.world == None:
            response.success = False
            self.get_logger().info(f"1)brick state = {self.brick_state}, unreachable = {self.unreachable_flag}")
            return response
        else:            
            self.brick_state = "DROP"
            self.drop_pub.publish(Bool(data=True))
            self.get_logger().info(f"2)brick state = {self.brick_state}, unreachable = {self.unreachable_flag}")
            response.success = True
            return response     

    def tilt_callback(self, msg:Tilt):
        if abs(msg.tilt_angle) > 0.4:
            self.tilt_flag = True    
            self.tilt_angle = msg.tilt_angle  
            

    """def slide_callback(self, msg:Bool):
        if msg.data:
            self.brick_state = "SLIDE"""

    def unreachable_callback(self, msg:Bool):        
        self.unreachable_flag = msg.data

    def joint_state_callback(self, msg: JointState):
        try:
            idx = msg.name.index('cylinder_to_platform')
            self.joint_angle = msg.position[idx]
        except ValueError:
            # Joint not found in this message
            return
                
    
    def update(self):
        self.publish_arena() 
        
        if self.world == None:
            return
        if self.brick_state == "VISIBLE_IN_AIR" or self.brick_state == "DROP":
            self.get_logger().info(f"3)brick state = {self.brick_state}, unreachable = {self.unreachable_flag}")
            x,y,z = self.world.brick
            brick = Marker()
            brick.header.frame_id = "world"
            brick.header.stamp = self.get_clock().now().to_msg()
            brick.ns = "brick"
            brick.id = 5
            brick.type = Marker.CUBE
            brick.action = Marker.ADD
            brick.pose.position.x = x
            brick.pose.position.y = y
            brick.pose.position.z = z
            brick.pose.orientation.x = 0.0
            brick.pose.orientation.y = 0.0
            brick.pose.orientation.z = 0.0
            brick.pose.orientation.w = 1.0
            brick.scale.x = 0.4
            brick.scale.y = 0.3
            brick.scale.z = 0.3
            brick.color.r = 0.4
            brick.color.g = 0.2
            brick.color.b = 0.0
            brick.color.a = 0.8               
            self.marker_brick_pub.publish(brick)
    
            transform = TransformStamped()        
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = "world"
            transform.child_frame_id = "brick"
    
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
    
            self.tf_broadcaster.sendTransform(transform)      
                   
            

        try:
            t = self.tf_buffer.lookup_transform(
                target_frame='odom',      
                source_frame='base_link', 
                time=rclpy.time.Time()
            )
            self.base_link_x = t.transform.translation.x
            self.base_link_y = t.transform.translation.y
            self.base_coordinates[0] = self.base_link_x
            self.base_coordinates[1] = self.base_link_y
            
        except TransformException:            
            return
        

        """
        try:
            platform_transform = self.tf_buffer.lookup_transform(
                target_frame='odom',      
                source_frame='platform_link', 
                time=rclpy.time.Time()
            )
            quaternion = platform_transform.transform.rotation
            matrix = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]    
            self.platform_to_brick_matrix = quaternion_matrix(matrix)
            self.world.transformation_matrix = self.platform_to_brick_matrix

        except TransformException:            
            return"""
        
        if self.joint_angle is not None:
            #self.get_logger().info(f"Cylinder-to-platform joint angle: {self.joint_angle:.3f} rad")
        
            self.world.theta = self.joint_angle

        
        if self.brick_state == "DROP" and self.unreachable_flag:
            self.get_logger().info(f"4) state = {self.brick_state}, unreachable = {self.unreachable_flag}")
            self.world.drop()    
            self.brick_state = 'DROP_COMPLETE'
    
        if self.brick_state == 'DROP' and not self.unreachable_flag:
            self.get_logger().info(f"5)brick state = {self.brick_state}, unreachable = {self.unreachable_flag}")
            self.world.drop_n_slide()
            if z >= self.platform_height + 0.1:
                self.caught_pub.publish(Bool(data = False))
            else:
                self.caught_pub.publish(Bool(data = True))
                



            #self.brick_state = "DROP_N_SLIDE_COMPLETE"



        """if self.base_link_x is not None and self.base_link_y is not None:
            dist = math.sqrt((self.base_link_x - x)**2 + (self.base_link_y - y)**2)
            if dist<=self.platform_radius and abs(self.platform_height - z) < 0.1:
                self.drop = False
                #z = self.platform_height      
                x =  self.base_link_x 
                y = self.base_link_y
                self.world.brick = (x, y, z) 
                self.brick_on_platform = True
                
            
            if self.slide_flag:
                # Allow world to slide
                self.world.slide()

                # Check if slide is complete
                if not self.brick_on_platform and z < 0.05:
                    x =  self.base_link_x 
                    y = self.base_link_y
                    x, y, z = self.world.brick
                    self.world.brick = (x, y, 0.0)      # Snap z to ground                    
                    self.slide_flag = False
                    self.tilt_flag = False
                    self.slide_complete_flag = True
                    self.slide_complete_pub.publish(Bool(data=True))    """   



 
def main(args=None):
    rclpy.init(args=args)            
    node = Arena()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()