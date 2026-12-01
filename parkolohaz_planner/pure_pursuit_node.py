
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException

from parkolohaz_planner import pure_pursuit as pp
from parkolohaz_planner.yaw_utils import quaternion_to_yaw


class PurePursuitNode(Node):

    def __init__(self):
        super().__init__('pure_pursuit')
        self.declare_parameter('wheelbase', 2.7)
        self.declare_parameter('max_steer_deg', 35.0)
        self.declare_parameter('lookahead_min', 2.0)
        self.declare_parameter('lookahead_max', 6.0)
        self.declare_parameter('lookahead_gain', 1.0)
        self.declare_parameter('v_max', 3.0)
        self.declare_parameter('v_min', 0.5)
        self.declare_parameter('curve_gain', 2.0)
        self.declare_parameter('stop_gain', 0.8)
        self.declare_parameter('goal_tolerance', 0.5)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/plan', self.path_callback, latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path = []
        self.nearest = 0
        self.last_speed = 0.0
        self.errors = []
        self.start_time = None
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('pure_pursuit elindult, várom az útvonalat (/plan)')

    def path_callback(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.nearest = 0
        self.errors = []
        self.start_time = self.get_clock().now()
        self.get_logger().info(f'Új útvonal: {len(self.path)} pont')

    def param(self, name):
        return self.get_parameter(name).value

    def control_loop(self):
        if not self.path:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        x, y = tf.transform.translation.x, tf.transform.translation.y
        yaw = quaternion_to_yaw(tf.transform.rotation)

        self.nearest, error = pp.nearest_index(self.path, x, y, self.nearest, window=80)
        self.errors.append(error)

        gx, gy = self.path[-1]
        dist_to_goal = math.hypot(gx - x, gy - y)
        if dist_to_goal < self.param('goal_tolerance'):
            self.finish()
            return

        ld = pp.lookahead_distance(self.last_speed, self.param('lookahead_min'),
                                   self.param('lookahead_max'), self.param('lookahead_gain'))
        _, (tx, ty) = pp.find_lookahead_point(self.path, x, y, self.nearest, ld)

        L = self.param('wheelbase')
        kappa = pp.curvature_to_point(x, y, yaw, tx, ty)
        steer = pp.steering_from_curvature(kappa, L, math.radians(self.param('max_steer_deg')))
        speed = pp.target_speed(kappa, dist_to_goal, self.param('v_max'), self.param('v_min'),
                                self.param('curve_gain'), self.param('stop_gain'))
        self.last_speed = speed

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = speed * math.tan(steer) / L
        self.cmd_pub.publish(cmd)
        self.publish_lookahead(tx, ty)

    def finish(self):
        self.cmd_pub.publish(Twist())
        duration = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        mean_err = sum(self.errors) / len(self.errors)
        self.get_logger().info(
            f'CÉLBA ÉRT: {duration:.1f} s, átlagos eltérés {mean_err:.2f} m, '
            f'max eltérés {max(self.errors):.2f} m')
        self.path = []
        self.last_speed = 0.0

    def publish_lookahead(self, tx, ty):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'lookahead', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = tx, ty, 0.5
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.8
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.9, 0.0, 1.0
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()