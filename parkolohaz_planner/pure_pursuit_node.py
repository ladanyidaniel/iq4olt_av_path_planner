import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import Twist, PoseStamped
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException

from parkolohaz_planner.controller import Controller, DEFAULTS
from parkolohaz_planner.route import poses_to_segments
from parkolohaz_planner.yaw_utils import quaternion_to_yaw


class PurePursuitNode(Node):

    def __init__(self):
        super().__init__('pure_pursuit')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.controller = Controller(self.read_params())

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, '/plan', self.path_callback, latched)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)
        self.prediction_pub = self.create_publisher(Path, '/prediction', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.last_state = 'IDLE'
        self.last_index = 0
        self.start_time = None
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('pure_pursuit elindult, várom az útvonalat (/plan)')

    def read_params(self):
        return {name: self.get_parameter(name).value for name in DEFAULTS}

    def map_callback(self, msg):
        info = msg.info
        self.controller.set_grid((info.width, info.height, info.resolution,
                                  info.origin.position.x, info.origin.position.y,
                                  list(msg.data)))

    def path_callback(self, msg):
        poses = [(p.pose.position.x, p.pose.position.y, quaternion_to_yaw(p.pose.orientation))
                 for p in msg.poses]
        segments = poses_to_segments(poses)
        if not segments:
            return
        self.controller.p.update(self.read_params())
        self.controller.set_path(segments)
        self.start_time = self.get_clock().now()
        self.last_index = 0
        kinds = ' + '.join('előre' if d > 0 else 'tolatás' for _, d in segments)
        self.get_logger().info(f'Új útvonal: {kinds}')

    def control_loop(self):
        if self.controller.state in ('IDLE', 'DONE', 'STUCK'):
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        x, y = tf.transform.translation.x, tf.transform.translation.y
        yaw = quaternion_to_yaw(tf.transform.rotation)

        self.controller.p.update(self.read_params())
        speed, steer, target = self.controller.step(x, y, yaw)

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = speed * math.tan(steer) / self.controller.p['wheelbase']
        self.cmd_pub.publish(cmd)

        if target is not None:
            self.publish_lookahead(*target)
        self.publish_prediction()
        self.report_state()

    def report_state(self):
        c = self.controller
        if c.state == 'SWITCH' and c.index != self.last_index:
            self.get_logger().info('Irányváltás: megállok, és tolatva folytatom'
                                   if c.segments[c.index][1] < 0 else
                                   'Irányváltás: megállok, és előre folytatom')
            self.last_index = c.index
        if c.state == self.last_state:
            return
        if c.state == 'MANEUVER':
            self.get_logger().warn(f'Vészfék: előre ütköznék, tolatva fordulok ({c.maneuvers}.)')
        elif c.state == 'DONE':
            duration = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
            self.get_logger().info(
                f'CÉLBA ÉRT: {duration:.1f} s, átlagos eltérés '
                f'{sum(c.errors) / len(c.errors):.2f} m, max eltérés {max(c.errors):.2f} m, '
                f'vészfékes fordulások: {c.maneuvers}')
        elif c.state == 'STUCK':
            self.get_logger().error('Megálltam: ütközés lenne, adj új célt')
        self.last_state = c.state

    def publish_lookahead(self, tx, ty):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'lookahead', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = tx, ty, 0.5
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.6
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.9, 0.0, 1.0
        self.marker_pub.publish(m)

    def publish_prediction(self):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.controller.prediction:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.prediction_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
