import os
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException
from ament_index_python.packages import get_package_share_directory

from parkolohaz_planner.grid_utils import build_cost_grid
from parkolohaz_planner import parking as pk
from parkolohaz_planner import path_tools as pt
from parkolohaz_planner.route import Planner, segments_to_poses
from parkolohaz_planner.yaw_utils import yaw_to_quaternion, quaternion_to_yaw


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner')
        self.declare_parameter('map_file', 'varos.txt')
        self.declare_parameter('inflation_radius', 1.2)
        self.declare_parameter('cost_radius', 5.0)
        self.declare_parameter('cost_weight', 5.0)
        self.declare_parameter('smoothing', True)
        self.declare_parameter('shortcut_cost', 2.5)

        map_file = self.get_parameter('map_file').value
        if not os.path.isabs(map_file):
            share = get_package_share_directory('parkolohaz_planner')
            map_file = os.path.join(share, 'maps', map_file)
        self.spots = pk.find_spots(map_file)
        self.get_logger().info(f'{len(self.spots)} szabad parkolóhely a térképen')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/plan', latched)
        self.cost_pub = self.create_publisher(OccupancyGrid, '/cost_map', latched)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_msg = None
        self.planner = None
        self.get_logger().info('planner elindult, várom a célt (2D Goal Pose)')

    def map_callback(self, msg):
        if self.map_msg is not None and msg.info == self.map_msg.info:
            return
        self.map_msg = msg
        info = msg.info
        data = list(msg.data)
        cost = build_cost_grid(
            info.width, info.height, data, info.resolution,
            self.get_parameter('inflation_radius').value,
            self.get_parameter('cost_radius').value,
            self.get_parameter('cost_weight').value)
        grid = (info.width, info.height, info.resolution,
                info.origin.position.x, info.origin.position.y, data)
        self.planner = Planner(cost, grid, self.spots, self.get_parameter('smoothing').value,
                               self.get_parameter('shortcut_cost').value)
        self.publish_cost_map(cost)
        self.get_logger().info('Költségtérkép kész')

    def publish_cost_map(self, cost):
        weight = max(self.get_parameter('cost_weight').value, 1e-6)
        out = OccupancyGrid()
        out.header = self.map_msg.header
        out.info = self.map_msg.info
        out.data = [100 if c is None else min(99, int(c / weight * 99)) for c in cost]
        self.cost_pub.publish(out)

    def goal_callback(self, goal):
        if self.planner is None:
            self.get_logger().warn('Még nincs térkép, nem tudok tervezni')
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException as ex:
            self.get_logger().warn(f'Nem tudom, hol a jármű (map -> base_link): {ex}')
            return
        x, y = tf.transform.translation.x, tf.transform.translation.y
        yaw = quaternion_to_yaw(tf.transform.rotation)
        gx, gy = goal.pose.position.x, goal.pose.position.y

        t0 = time.time()
        segments, info = self.planner.plan(x, y, yaw, gx, gy)
        elapsed_ms = (time.time() - t0) * 1000.0
        if segments is None:
            self.get_logger().warn(f'{info} ({gx:.1f}, {gy:.1f})')
            return

        self.path_pub.publish(self.to_path_msg(segments_to_poses(segments)))
        length = sum(pt.path_length(points) for points, _ in segments)
        kinds = ' + '.join('előre' if d > 0 else 'tolatás' for _, d in segments)
        self.get_logger().info(
            f'Út kész ({info}): {length:.1f} m, szakaszok: {kinds}, '
            f'{self.planner.expanded} kibontott cella, {elapsed_ms:.0f} ms')

    def to_path_msg(self, poses):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            q = yaw_to_quaternion(yaw)
            pose.pose.orientation.z, pose.pose.orientation.w = q[2], q[3]
            path.poses.append(pose)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
