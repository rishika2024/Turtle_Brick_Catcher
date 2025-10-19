
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile


from visualization_msgs.msg import Marker 


from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

#ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 3.0}}}" --once


class Arena(Node):

    def __init__(self):
        super().__init__('arena')

        # Callback group for mutually exclusive callbacks
        self.cbgroup = MutuallyExclusiveCallbackGroup()
        qos_profile = QoSProfile(depth=10)        
        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(0.01, self.publish_arena)     
        self.marker_pub = self.create_publisher(Marker, 'visualization_marker', qos_profile)
        self.origin_list = [[-0.5, 5.544445], [5.544445, -0.5], [5.544445, 11.58889], [11.58889, 5.544445]]  
        self.scale_list =   [[1.0, 12.08889], [12.08889, 1.0], [12.08889, 1.0], [1.0, 12.08889]]      
        
        


    def publish_arena(self):
        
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
            wall.scale.z = 1.0
            wall.color.r = 0.0
            wall.color.g = 1.0
            wall.color.b = 0.0
            wall.color.a = 0.8               
            self.marker_pub.publish(wall)
        
 
def main(args=None):
    rclpy.init(args=args)            
    node = Arena()                    
    rclpy.spin(node)                 
    node.destroy_node()          
    rclpy.shutdown() 


if __name__ == '__main__':
    main()