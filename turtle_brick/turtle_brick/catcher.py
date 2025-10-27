import os
import math
import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker
from std_msgs.msg import Bool
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from turtle_brick_interfaces.msg import Tilt


class Catcher(Node):
    """
    ROS 2 node controlling the turtle robot to catch a falling brick.
    
      - Monitor transforms of the robot (`base_link`) and brick (`brick`).
      - Compute timing feasibility based on gravity and velocity.
      - Drive the robot to catch the brick if reachable.
      - Show an “Unreachable” text marker when the catch is impossible.
      - Tilt and untilt the platform to dump the brick after catching it.
    """

    def __init__(self):
        """Initialize the Catcher node, parameters, publishers, and subscribers."""
        super().__init__('catcher')

        # Load configuration parameters
        config_path = os.path.join(
            get_package_share_directory('turtle_brick'), 'config', 'turtle.yaml'
        )
        with open(config_path, 'r', encoding='utf-8') as file:
            params = yaml.safe_load(file)

        # Robot/platform geometry
        self.platform_height = params['platform_height'] + 0.2
        self.platform_radius = params['platform_radius']
        self.platform_angle = params['tilt_angle']

        # Motion parameters
        robot_params = params['turtle_robot']['ros__parameters']
        self.max_linear_speed = robot_params['max_linear_speed']
        robot_params = params['arena']['ros__parameters']
        self.gravity = robot_params['gravity_accel']

        # ROS setup
        qos_profile = QoSProfile(depth=10)
        self.timer_update = self.create_timer(1 / 250, self.update)

        # Publishers
        self.robo_goal_pub = self.create_publisher(
            PoseStamped, 'goal_pose', qos_profile=qos_profile
        )
        self.marker_text_pub = self.create_publisher(
            Marker, 'text_marker', qos_profile
        )
        self.slide_pub = self.create_publisher(Bool, 'slide', qos_profile)
        self.tilt_pub = self.create_publisher(Tilt, 'tilt', qos_profile)
        self.unreachable_pub = self.create_publisher(Bool, 'unreachable', qos_profile)

        # Subscribers
        self.drop_flag_sub = self.create_subscription(
            Bool, 'drop_flag', self.drop_callback, qos_profile=qos_profile
        )
        self.place_flag_sub = self.create_subscription(
            Bool, 'place_flag', self.place_callback, qos_profile=qos_profile
        )
        self.caughtflag_sub = self.create_subscription(
            Bool, 'caught_flag', self.caught_callback, qos_profile=qos_profile
        )
        self.ground_sub = self.create_subscription(
            Bool, 'ground_flag', self.ground_callback, qos_profile=qos_profile
        )

        # TF buffer/listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Transform variables
        self.base_link_x = None
        self.base_link_y = None
        self.brick_x = None
        self.brick_y = None
        self.brick_z = None
        self.initial_brick_x = None
        self.initial_brick_y = None
        self.initial_brick_z = None
        self.initial_base_x = None
        self.initial_base_y = None

        # Timing / state
        self.time_brick = None
        self.time_robot = None
        self.centre_x = 5.4445
        self.centre_y = 5.4445

        # Flags and state variables
        self.unreachable_flag = False
        self.calculation_done = False
        self.robo_state = "IDLE"   # IDLE, MOVING_TO_BRICK, AT_BRICK_LOCATION, TILTING, etc.
        self.brick_state = "IDLE"  # IDLE, PLACE, DROP, CAUGHT, COMPLETE

    def update(self):
        """
        Periodic update loop running at 250 Hz.

        - Tracks transforms for brick and robot.
        - Handles motion between states (move to brick, return to center, tilt).
        - Publishes goal poses and tilt commands as needed.
        """
        msg = PoseStamped()
        tilt_msg = Tilt()
        unreachable_msg = Bool()

        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()

        # Get brick position
        try:
            brick_transform = self.tf_buffer.lookup_transform(
                target_frame='world',
                source_frame='brick',
                time=rclpy.time.Time(),
            )
            self.brick_x = brick_transform.transform.translation.x
            self.brick_y = brick_transform.transform.translation.y
            self.brick_z = brick_transform.transform.translation.z
        except TransformException:
            return

        # Get robot base position
        try:
            base_transform = self.tf_buffer.lookup_transform(
                target_frame='odom',
                source_frame='base_link',
                time=rclpy.time.Time(),
            )
            self.base_link_x = base_transform.transform.translation.x
            self.base_link_y = base_transform.transform.translation.y
        except TransformException:
            return

        # Handle state transitions
        if self.brick_state == "PLACE" and not self.calculation_done:
            self.calculate_timing()
            self.calculation_done = True
            return

        if self.brick_state == "DROP":
            self.move_to_brick(msg)
            self.get_logger().info(
                f"robo {self.robo_state}, brick {self.brick_state}"
            )
            return

        if self.robo_state == "MOVING_TO_BRICK":
            dist = math.sqrt(
                (self.base_link_x - self.brick_x) ** 2
                + (self.base_link_y - self.brick_y) ** 2
            )
            if dist < 0.3:
                self.robo_state = "AT_BRICK_LOCATION"
            return

        if self.robo_state == "AT_BRICK_LOCATION" and self.brick_state == "CAUGHT":
            self.robo_state = "CAUGHT"
            return

        if self.robo_state == "CAUGHT" and self.brick_state == "CAUGHT":
            self.move_to_center(msg)
            self.get_logger().info(
                f"robo {self.robo_state}, brick {self.brick_state}"
            )
            return

        if self.robo_state == "MOVING_TO_CENTRE":
            dist = math.sqrt(
                (self.base_link_x - self.centre_x) ** 2
                + (self.base_link_y - self.centre_y) ** 2
            )
            if dist < 0.3:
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
        """
        Compute whether the robot can reach the brick before it falls.

        Uses simple kinematic timing:
            t_brick = sqrt(2 * height / gravity)
            t_robot = distance / max_speed
        If the robot cannot reach the brick in time, a text marker is displayed.
        """
        unreachable_msg = Bool()
        if (
            self.brick_x is not None
            and self.brick_y is not None
            and self.brick_z is not None
            and self.base_link_x is not None
            and self.base_link_y is not None
        ):
            # Record initial positions
            self.initial_brick_z = float(self.brick_z)
            self.initial_brick_x = float(self.brick_x)
            self.initial_brick_y = float(self.brick_y)
            self.initial_base_x = float(self.base_link_x)
            self.initial_base_y = float(self.base_link_y)

            # Compute timing
            self.time_brick = math.sqrt(
                abs(
                    2 * (self.initial_brick_z - self.platform_height) / self.gravity
                )
            )
            distance = math.sqrt(
                (self.initial_brick_y - self.initial_base_y) ** 2
                + (self.initial_brick_x - self.initial_base_x) ** 2
            )
            self.time_robot = distance / self.max_linear_speed

            if not (self.time_brick - self.time_robot) > 0.5:
                self.show_unreachable_message()
                self.unreachable_flag = True
                self.unreachable(unreachable_msg)

    def move_to_brick(self, msg: PoseStamped):
        """
        Command the robot to move toward the brick's initial position.

        Args:
            msg (geometry_msgs.msg.PoseStamped): Target pose message.
        """
        if (
            self.initial_base_x is not None
            and self.initial_brick_y is not None
            and self.initial_base_y is not None
            and self.initial_brick_y is not None
        ):
            if self.unreachable_flag:
                msg.pose.position.x = self.initial_base_x
                msg.pose.position.y = self.initial_base_y
                self.robo_state = "IDLE"
                return

            msg.pose.position.x = self.initial_brick_x
            msg.pose.position.y = self.initial_brick_y
            self.robo_state = "MOVING_TO_BRICK"
            self.robo_goal_pub.publish(msg)

    def move_to_center(self, msg: PoseStamped):
        """
        Command the robot to return to the center of the arena.

        Args:
            msg (geometry_msgs.msg.PoseStamped): Target pose message.
        """
        msg.pose.position.x = self.centre_x
        msg.pose.position.y = self.centre_y
        self.robo_goal_pub.publish(msg)
        self.robo_state = "MOVING_TO_CENTRE"

    def tilt_platform(self, tilt_msg: Tilt):
        """
        Tilt the robot’s platform to dump the brick.

        Args:
            tilt_msg (turtle_brick_interfaces.msg.Tilt): Tilt command message.
        """
        tilt_msg.tilt_angle = self.platform_angle
        self.tilt_pub.publish(tilt_msg)

    def un_tilt_platform(self, tilt_msg: Tilt):
        """
        Return the robot’s platform to level orientation.

        Args:
            tilt_msg (turtle_brick_interfaces.msg.Tilt): Tilt command message.
        """
        if self.robo_state == "TILTING":
            tilt_msg.tilt_angle = 0.0
            self.tilt_pub.publish(tilt_msg)

    # --- Callbacks for flags ---

    def drop_callback(self, msg: Bool):
        """Set brick state to DROP when drop flag is received."""
        if msg.data:
            self.brick_state = "DROP"

    def caught_callback(self, msg: Bool):
        """Set brick state to CAUGHT when caught flag is received."""
        if msg.data:
            self.brick_state = "CAUGHT"

    def ground_callback(self, msg: Bool):
        """Set brick state to COMPLETE when it hits the ground."""
        if msg.data:
            self.brick_state = "COMPLETE"

    def place_callback(self, msg: Bool):
        """Set brick state to PLACE when the brick is positioned."""
        if msg.data:
            self.brick_state = "PLACE"
            self.calculation_done = False

    def unreachable(self, unreachable_msg: Bool):
        """Publish the unreachable flag."""
        if self.unreachable_flag:
            unreachable_msg.data = True
            self.unreachable_pub.publish(unreachable_msg)

    def show_unreachable_message(self):
        """
        Display a 3-second 'Unreachable' text marker in RViz.

        Used when the brick cannot be caught in time.
        """
        unreachable_text = Marker()
        unreachable_text.header.frame_id = "world"
        unreachable_text.header.stamp = self.get_clock().now().to_msg()
        unreachable_text.ns = "text_flag"
        unreachable_text.id = 10
        unreachable_text.type = Marker.TEXT_VIEW_FACING
        unreachable_text.text = "Unreachable"
        unreachable_text.action = Marker.ADD
        unreachable_text.scale.z = 1.0
        unreachable_text.color.a = 1.0
        unreachable_text.lifetime = Duration(sec=3)
        self.marker_text_pub.publish(unreachable_text)


def main(args=None):
    """Entry point for the Catcher node."""
    rclpy.init(args=args)
    node = Catcher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
