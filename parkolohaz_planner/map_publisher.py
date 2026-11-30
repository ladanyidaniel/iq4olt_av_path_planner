import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from ament_index_python.packages import get_package_share_directory

from parkolohaz_planner.grid_utils import load_ascii_map


class MapPublisher(Node):

    def __init__(self):
        super().__init__('map_publisher')
        self.declare_parameter('map_file', 'parkolohaz.txt')
        self.declare_parameter('cells_per_char', 4)  # 1 karakter = 1 m -> 0.25 m felbontás

        map_file = self.get_parameter('map_file').value
        cells_per_char = self.get_parameter('cells_per_char').value
        if not os.path.isabs(map_file):
            share = get_package_share_directory('parkolohaz_planner')
            map_file = os.path.join(share, 'maps', map_file)

        width, height, data = load_ascii_map(map_file, cells_per_char)

        self.map_msg = OccupancyGrid()
        self.map_msg.header.frame_id = 'map'
        self.map_msg.info.resolution = 1.0 / cells_per_char
        self.map_msg.info.width = width
        self.map_msg.info.height = height
        self.map_msg.info.origin.orientation.w = 1.0  # origó: (0, 0), forgatás nélkül
        self.map_msg.data = data

        # TRANSIENT_LOCAL: a később induló node-ok is megkapják az utolsó térképet
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.timer = self.create_timer(1.0, self.publish_map)
        self.get_logger().info(
            f'Térkép betöltve: {map_file} ({width}x{height} cella, '
            f'{self.map_msg.info.resolution} m/cella)')

    def publish_map(self):
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.map_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()