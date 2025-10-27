import os
import math
import yaml
import numpy as np
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_ros import (
    TransformBroadcaster,
    TransformStamped,
    TransformException,
)
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from turtle_brick_interfaces.msg import Tilt
from turtle_brick_interfaces.srv import Place, Drop
from turtle_brick.physics import World


class Arena(Node):
    """
    ROS 2 node representing the arena where the brick falls and the turtle operates.
    
      -Publish visual markers for arena walls and the brick.
      -Simulate brick physics using the `World` class.
      -Manage TF frames for the brick and base_link.
      -Provide services to place and drop the brick.
      -Track events such as catching, reaching the ground, and unreachable states.
    """

    def __init__(self):
        """Initialize the arena node, parameters, services, and publishers."""
        super().__init__('arena')

        # Load parameters from YAML
        config_path = os.path.join(
            get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml'
        )
        with open(config_path, 'r', encoding='utf-8') as file:
            params = yaml.safe_load(file)

        # Arena and robot geometry
        self.platform_height = params['platform_height'] + 0.2  # offset for platform
        self.platform_radius = params['platform_radius']

        robot_params = params['arena']['ros__parameters']
        self.wall_lenght = robot_params['wall_lenght']
        self.wall_thickness = robot_params['wall_thickness']
        self.wall_height = robot_params['wall_height']
        self.gravity = robot_params['gravity_accel']

        # Timer setup
        qos_profile = QoSProfile(depth=10)
        self.last_time = self.get_clock().now()
        self.timer_update = self.create_timer(1 / 100, self.update)

        # Publishers for visualization and state
        self.marker_wall_pub = self.create_publisher(
            MarkerArray, 'wall_marker_array', qos_profile
        )
        self.marker_brick_pub = self.create_publisher(Marker, 'brick_marker', qos_profile)

        # Wall geometry
        self.origin_list = [
            [-0.125, 5.544445],
            [5.544445, -0.125],
            [5.544445, 11.21389],
            [11.21389, 5.544445],
        ]
        self.scale_list = [
            [self.wall_thickness, self.wall_lenght],
            [self.wall_lenght, self.wall_thickness],
            [self.wall_lenght, self.wall_thickness],
            [self.wall_thickness, self.wall_lenght],
        ]

        # Physics world instance
        self.world = None

        # TF broadcaster and listener
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Services for placing and dropping the brick
        self.srv_place = self.create_service(Place, 'place', self.place_brick)
        self.srv_drop = self.create_service(Drop, 'drop', self.drop_brick)

        # Event publishers
        self.drop_pub = self.create_publisher(Bool, 'drop_flag', qos_profile=qos_profile)
        self.place_pub = self.create_publisher(
            Bool, 'place_flag', qos_profile=qos_profile
        )
        self.caught_pub = self.create_publisher(
            Bool, 'caught_flag', qos_profile=qos_profile
        )
        self.ground_pub = self.create_publisher(
            Bool, 'ground_flag', qos_profile=qos_profile
        )

        # Subscribers
        self.tilt_sub = self.create_subscription(
            Tilt, 'tilt', self.tilt_callback, qos_profile=qos_profile
        )
        self.unreachable_sub = self.create_subscription(
            Bool, 'unreachable', self.unreachable_callback, qos_profile=qos_profile
        )
        self.jointstates_sub = self.create_subscription(
            JointState, 'joint_states', self.joint_state_callback, qos_profile=qos_profile
        )

        # Internal state flags
        self.slide_complete_flag = False
        self.brick_on_platform = False
        self.tilt_flag = False
        self.drop = False
        self.brick_visible = False
        self.unreachable_flag = False

        # Brick state
        self.brick_state = "VISIBLE_IN_AIR"

        # Geometry / TF state
        self.base_link_x = None
        self.base_link_y = None
        self.cylinder_angle = None
        self.cylinder_position = None
        self.base_coordinates = [None, None]
        self.tilt_angle = 0.0
        self.joint_angle = None

        # Display initial arena
        self.publish_arena()

    def publish_arena(self):
        """
        Publish wall markers for the arena boundary.

        Each wall is a green semi-transparent cube in RViz.
        """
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
            wall.pose.orientation.w = 1.0
            wall.scale.x = self.scale_list[i][0]
            wall.scale.y = self.scale_list[i][1]
            wall.scale.z = self.wall_height
            wall.color.g = 1.0
            wall.color.a = 0.8
            wall.lifetime = Duration(sec=0, nanosec=0)
            walls_array.markers.append(wall)
        self.marker_wall_pub.publish(walls_array)

    def place_brick(self, request, response):
        """
        Handle the `/place` service call to spawn the brick.

        Args:
            request (Place.Request): Desired brick (x, y, z) coordinates.
            response (Place.Response): Service response object.

        Returns:
            Place.Response: Result indicating success.
        """
        (x, y, z) = (request.place.x, request.place.y, request.place.z)
        self.world = World(
            brick=(x, y, z),
            gravity=self.gravity,
            radius=self.platform_radius,
            dt=0.1,
            height=self.platform_height,
            theta=self.tilt_angle,
            base_coordinates=self.base_coordinates,
        )
        self.brick_state = "VISIBLE_IN_AIR"
        self.place_pub.publish(Bool(data=True))
        self.get_logger().info(f'Brick placed at x:{x}, y:{y}, z:{z}')
        response.success = True
        return response

    def drop_brick(self, request, response):
        """
        Handle the `/drop` service call to start the brick drop simulation.

        Args:
            request (Drop.Request): Drop trigger request.
            response (Drop.Response): Service response object.

        Returns:
            Drop.Response: Indicates if drop started successfully.
        """
        if self.world is None:
            response.success = False
            return response

        self.brick_state = "DROP"
        self.drop_pub.publish(Bool(data=True))
        response.success = True
        return response

    def tilt_callback(self, msg: Tilt):
        """
        React to tilt angle messages from the robot platform.

        Args:
            msg (turtle_brick_interfaces.msg.Tilt): Platform tilt message.
        """
        if abs(msg.tilt_angle) > 0.4:
            self.tilt_flag = True
            self.tilt_angle = msg.tilt_angle
            if self.world:
                self.world.theta = self.tilt_angle
            self.get_logger().info(f"Tilt angle updated: {self.tilt_angle:.3f}")

    def unreachable_callback(self, msg: Bool):
        """
        Receive unreachable flag from catcher node.

        Args:
            msg (std_msgs.msg.Bool): True if the brick is unreachable.
        """
        self.unreachable_flag = msg.data

    def joint_state_callback(self, msg: JointState):
        """
        Extract the joint angle of the cylinder-to-platform joint.

        Args:
            msg (sensor_msgs.msg.JointState): Joint states from the robot.
        """
        try:
            idx = msg.name.index('cylinder_to_platform')
            self.joint_angle = msg.position[idx]
        except ValueError:
            # Joint not found
            return

    def update(self):
        """
        Periodic update loop running at 100 Hz.

        Publishes arena markers, updates brick transform and markers,
        runs physics simulation, and updates contact states.
        """
        self.publish_arena()

        if self.world is None:
            return

        # Publish brick marker and TF
        if self.brick_state in ("VISIBLE_IN_AIR", "DROP"):
            x, y, z = self.world.brick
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
            brick.pose.orientation.w = 1.0
            brick.scale.x = 0.4
            brick.scale.y = 0.3
            brick.scale.z = 0.3
            brick.color.r = 0.4
            brick.color.g = 0.2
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

        # Lookup base_link transform
        try:
            t = self.tf_buffer.lookup_transform(
                target_frame='odom',
                source_frame='base_link',
                time=rclpy.time.Time(),
            )
            self.base_link_x = t.transform.translation.x
            self.base_link_y = t.transform.translation.y
            self.base_coordinates[0] = self.base_link_x
            self.base_coordinates[1] = self.base_link_y
            self.world.base_coordinates = self.base_coordinates
            self.world.theta = self.tilt_angle
        except TransformException:
            return

        # Update world with joint tilt angle
        if self.joint_angle is not None:
            self.world.theta = self.joint_angle

        # Physics updates
        if self.brick_state == "DROP" and self.unreachable_flag:
            self.world.drop()

        if self.brick_state == 'DROP' and not self.unreachable_flag:
            self.world.drop_n_slide()

            x, y, z = self.world.brick
            if (z - self.platform_height) <= 0.5:
                self.caught_pub.publish(Bool(data=True))
            else:
                self.caught_pub.publish(Bool(data=False))

            if z < 0.4:
                self.ground_pub.publish(Bool(data=True))
            else:
                self.ground_pub.publish(Bool(data=False))


def main(args=None):
    """Entry point for the arena node."""
    rclpy.init(args=args)
    node = Arena()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
