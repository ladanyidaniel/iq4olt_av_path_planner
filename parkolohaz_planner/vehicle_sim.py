import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster

from parkolohaz_planner.yaw_utils import yaw_to_quaternion, quaternion_to_yaw

LENGTH, WIDTH, REAR_OVERHANG = 4.5, 1.8, 0.9


class VehicleSim(Node):

    def __init__(self):
        super().__init__('vehicle_sim')
        self.declare_parameter('wheelbase', 2.7)
        self.declare_parameter('max_steer_deg', 35.0)
        self.declare_parameter('max_accel', 2.0)
        self.declare_parameter('max_decel', 3.0)
        self.declare_parameter('start_x', 3.5)
        self.declare_parameter('start_y', 31.5)
        self.declare_parameter('start_yaw', 0.0)

        self.x = self.get_parameter('start_x').value
        self.y = self.get_parameter('start_y').value
        self.yaw = self.get_parameter('start_yaw').value
        self.v = 0.0
        self.cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.map_msg = None
        self.collisions = 0

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.initialpose_callback, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.marker_pub = self.create_publisher(Marker, '/vehicle_marker', 10)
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

        steer = 0.0
        if abs(target_v) > 0.01:
            steer = math.atan(self.cmd.angular.z * L / target_v)
        steer = max(-max_steer, min(max_steer, steer))

        dv = target_v - self.v
        dv = max(-self.get_parameter('max_decel').value * self.dt,
                 min(self.get_parameter('max_accel').value * self.dt, dv))
        self.v += dv

        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.v / L * math.tan(steer) * self.dt
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        colliding = self.check_collision()
        self.publish_tf()
        self.publish_marker(colliding)

    def check_collision(self):
        
        if self.map_msg is None:
            return False
        info = self.map_msg.info
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for lx in (-REAR_OVERHANG, 0.45, 1.8, 3.15, LENGTH - REAR_OVERHANG):
            for ly in (-WIDTH / 2, 0.0, WIDTH / 2):
                px = self.x + c * lx - s * ly
                py = self.y + s * lx + c * ly
                gx = int((px - info.origin.position.x) / info.resolution)
                gy = int((py - info.origin.position.y) / info.resolution)
                outside = not (0 <= gx < info.width and 0 <= gy < info.height)
                if outside or self.map_msg.data[gy * info.width + gx] >= 50:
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

    def publish_marker(self, colliding):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'vehicle', 0
        m.type, m.action = Marker.CUBE, Marker.ADD
        m.pose.position.x = LENGTH / 2 - REAR_OVERHANG
        m.pose.position.z = 0.75
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = LENGTH, WIDTH, 1.5
        m.color.a = 0.8
        if colliding:
            m.color.r, m.color.g, m.color.b = 1.0, 0.1, 0.1
        else:
            m.color.r, m.color.g, m.color.b = 0.2, 0.5, 1.0
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()