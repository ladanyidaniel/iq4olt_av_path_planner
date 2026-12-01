import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from parkolohaz_planner.yaw_utils import yaw_to_quaternion, quaternion_to_yaw
from parkolohaz_planner.footprint import LENGTH, WIDTH, REAR_OVERHANG, collides

WHEEL_RADIUS, WHEEL_WIDTH = 0.35, 0.25


def wheel_quaternion(steer):
    s45 = math.sin(math.pi / 4)
    cz, sz = math.cos(steer / 2), math.sin(steer / 2)
    return cz * s45, sz * s45, sz * s45, cz * s45


class VehicleSim(Node):

    def __init__(self):
        super().__init__('vehicle_sim')
        self.declare_parameter('wheelbase', 2.7)
        self.declare_parameter('max_steer_deg', 35.0)
        self.declare_parameter('max_accel', 2.0)
        self.declare_parameter('max_decel', 3.0)
        self.declare_parameter('start_x', 6.0)
        self.declare_parameter('start_y', 5.0)
        self.declare_parameter('start_yaw', 0.0)

        self.x = self.get_parameter('start_x').value
        self.y = self.get_parameter('start_y').value
        self.yaw = self.get_parameter('start_yaw').value
        self.v = 0.0
        self.steer = 0.0
        self.cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.map_msg = None
        self.collisions = 0

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.initialpose_callback, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/vehicle_markers', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info('vehicle_sim elindult')

    def cmd_callback(self, msg):
        self.cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def initialpose_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.v = 0.0
        self.get_logger().info(f'Jármű áthelyezve: ({self.x:.1f}, {self.y:.1f})')

    def map_callback(self, msg):
        self.map_msg = msg

    def step(self):
        L = self.get_parameter('wheelbase').value
        max_steer = math.radians(self.get_parameter('max_steer_deg').value)

        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        target_v = self.cmd.linear.x if age < 0.5 else 0.0

        if abs(target_v) > 0.01:
            self.steer = math.atan(self.cmd.angular.z * L / target_v)
        self.steer = max(-max_steer, min(max_steer, self.steer))

        dv = target_v - self.v
        dv = max(-self.get_parameter('max_decel').value * self.dt,
                 min(self.get_parameter('max_accel').value * self.dt, dv))
        self.v += dv

        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.v / L * math.tan(self.steer) * self.dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        colliding = self.check_collision()
        self.publish_tf()
        self.publish_markers(colliding, L)

    def check_collision(self):
        if self.map_msg is None:
            return False
        info = self.map_msg.info
        grid = (info.width, info.height, info.resolution,
                info.origin.position.x, info.origin.position.y, self.map_msg.data)
        if collides(grid, self.x, self.y, self.yaw):
            self.collisions += 1
            self.get_logger().warn('ÜTKÖZÉS!', throttle_duration_sec=1.0)
            return True
        return False

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        q = yaw_to_quaternion(self.yaw)
        t.transform.rotation.x, t.transform.rotation.y = q[0], q[1]
        t.transform.rotation.z, t.transform.rotation.w = q[2], q[3]
        self.tf_broadcaster.sendTransform(t)

    def box(self, mid, x, z, sx, sy, sz, color):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.frame_locked = True
        m.ns, m.id = 'vehicle', mid
        m.type, m.action = Marker.CUBE, Marker.ADD
        m.pose.position.x, m.pose.position.z = x, z
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def wheel(self, mid, x, y, steer):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.frame_locked = True
        m.ns, m.id = 'vehicle', mid
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, WHEEL_RADIUS
        q = wheel_quaternion(steer)
        m.pose.orientation.x, m.pose.orientation.y = q[0], q[1]
        m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
        m.scale.x = m.scale.y = 2 * WHEEL_RADIUS
        m.scale.z = WHEEL_WIDTH
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.1, 0.1, 1.0
        return m

    def publish_markers(self, colliding, L):
        if colliding:
            body = (1.0, 0.1, 0.1, 1.0)
        elif self.v < -0.05:
            body = (1.0, 0.6, 0.0, 1.0)
        else:
            body = (0.2, 0.5, 1.0, 1.0)
        center = LENGTH / 2 - REAR_OVERHANG
        y = WIDTH / 2 - WHEEL_WIDTH / 2
        arr = MarkerArray()
        arr.markers = [
            self.box(0, center, 0.75, LENGTH, WIDTH, 0.7, body),
            self.box(1, center - 0.3, 1.35, 2.3, WIDTH - 0.2, 0.5, (0.75, 0.85, 0.95, 1.0)),
            self.wheel(2, 0.0, y, 0.0),
            self.wheel(3, 0.0, -y, 0.0),
            self.wheel(4, L, y, self.steer),
            self.wheel(5, L, -y, self.steer),
        ]
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
