import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException

from parkolohaz_planner.grid_utils import build_cost_grid, world_to_grid, grid_to_world
from parkolohaz_planner.astar import astar


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner')
        self.declare_parameter('inflation_radius', 1.2)
        self.declare_parameter('cost_radius', 3.0)
        self.declare_parameter('cost_weight', 5.0)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/plan', latched)
        self.cost_pub = self.create_publisher(OccupancyGrid, '/cost_map', latched)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_msg = None
        self.cost = None
        self.get_logger().info('planner elindult, várom a térképet és a célt (2D Goal Pose)')

    def map_callback(self, msg):
        if self.map_msg is not None and msg.info == self.map_msg.info:
            return
        self.map_msg = msg
        info = msg.info
        self.cost = build_cost_grid(
            info.width, info.height, list(msg.data), info.resolution,
            self.get_parameter('inflation_radius').value,
            self.get_parameter('cost_radius').value,
            self.get_parameter('cost_weight').value)
        self.publish_cost_map()
        self.get_logger().info('Költségtérkép kész')

    def publish_cost_map(self):
        """A felfújt térkép megjelenítése RViz-ben (tiltott = 100, drága = 1..99)."""
        weight = max(self.get_parameter('cost_weight').value, 1e-6)
        out = OccupancyGrid()
        out.header = self.map_msg.header
        out.info = self.map_msg.info
        out.data = [100 if c is None else min(99, int(c / weight * 99)) for c in self.cost]
        self.cost_pub.publish(out)

    def goal_callback(self, goal):
        if self.cost is None:
            self.get_logger().warn('Még nincs térkép, nem tudok tervezni')
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException as ex:
            self.get_logger().warn(f'Nem tudom, hol a jármű (map -> base_link): {ex}')
            return

        info = self.map_msg.info
        ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
        start = world_to_grid(tf.transform.translation.x, tf.transform.translation.y,
                              ox, oy, res)
        target = world_to_grid(goal.pose.position.x, goal.pose.position.y, ox, oy, res)

        t0 = time.time()
        cells, expanded = astar(self.cost, info.width, info.height, start, target)
        elapsed_ms = (time.time() - t0) * 1000.0
        if not cells:
            self.get_logger().warn(
                f'Nincs út {start} -> {target} (a cél vagy a start falban / felfújt zónában?)')
            return

        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for gx, gy in cells:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = grid_to_world(gx, gy, ox, oy, res)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

        length = sum(math.dist(cells[i], cells[i + 1]) for i in range(len(cells) - 1)) * res
        self.get_logger().info(
            f'Út kész: {length:.1f} m, {len(cells)} pont, {expanded} kibontott cella, '
            f'{elapsed_ms:.0f} ms')


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()