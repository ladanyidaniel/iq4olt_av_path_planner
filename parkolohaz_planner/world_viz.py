import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from ament_index_python.packages import get_package_share_directory

from parkolohaz_planner import parking as pk
from parkolohaz_planner.vehicle_sim import WHEEL_RADIUS, wheel_quaternion

CAR_COLORS = [(0.8, 0.1, 0.1), (0.95, 0.95, 0.95), (0.15, 0.15, 0.15), (0.6, 0.6, 0.65),
              (0.1, 0.4, 0.2), (0.9, 0.7, 0.1), (0.3, 0.2, 0.6), (0.5, 0.3, 0.1)]


def read_lines(path):
    with open(path, encoding='utf-8') as f:
        lines = [line.rstrip('\n') for line in f if line.strip()]
    lines.reverse()
    return lines


def rectangles(lines, symbol):
    open_rects = {}
    done = []
    for y, line in enumerate(lines):
        runs = []
        x = 0
        while x < len(line):
            if line[x] == symbol:
                x0 = x
                while x < len(line) and line[x] == symbol:
                    x += 1
                runs.append((x0, x))
            else:
                x += 1
        current = {}
        for run in runs:
            if run in open_rects:
                current[run] = (open_rects.pop(run)[0], y + 1)
            else:
                current[run] = (y, y + 1)
        done += [(r[0], y0, r[1], y1) for r, (y0, y1) in open_rects.items()]
        open_rects = current
    done += [(r[0], y0, r[1], y1) for r, (y0, y1) in open_rects.items()]
    return done


def components(lines, symbol):
    cells = {(x, y) for y, line in enumerate(lines) for x, ch in enumerate(line) if ch == symbol}
    boxes = []
    while cells:
        stack = [cells.pop()]
        xs, ys = [], []
        while stack:
            x, y = stack.pop()
            xs.append(x)
            ys.append(y)
            for nb in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if nb in cells:
                    cells.remove(nb)
                    stack.append(nb)
        boxes.append((min(xs), min(ys), max(xs) + 1, max(ys) + 1))
    return boxes


class WorldViz(Node):

    def __init__(self):
        super().__init__('world_viz')
        self.declare_parameter('map_file', 'varos.txt')
        map_file = self.get_parameter('map_file').value
        if not os.path.isabs(map_file):
            share = get_package_share_directory('parkolohaz_planner')
            map_file = os.path.join(share, 'maps', map_file)
        lines = read_lines(map_file)
        self.markers = self.build(lines, pk.find_spots(map_file))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/world_markers', latched)
        self.pub.publish(self.markers)
        self.get_logger().info(f'3D világ: {len(self.markers.markers)} elem')

    def marker(self, mtype, color, ns):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = ns
        m.id = self.next_id
        self.next_id += 1
        m.type, m.action = mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = (float(c) for c in color[:3])
        m.color.a = color[3] if len(color) > 3 else 1.0
        return m

    def cube(self, ns, x0, y0, x1, y1, z0, z1, color):
        m = self.marker(Marker.CUBE, color, ns)
        m.pose.position.x, m.pose.position.y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        m.pose.position.z = (z0 + z1) / 2.0
        m.scale.x, m.scale.y, m.scale.z = float(x1 - x0), float(y1 - y0), float(z1 - z0)
        return m

    def build(self, lines, spots):
        self.next_id = 0
        width = max(len(line) for line in lines)
        out = [self.cube('ground', 0, 0, width, len(lines), -0.12, -0.02, (0.25, 0.25, 0.27))]

        for x0, y0, x1, y1 in rectangles(lines, '#'):
            thick = min(x1 - x0, y1 - y0) >= 3
            height = 8.0 if thick else 1.0
            color = (0.72, 0.68, 0.62) if thick else (0.5, 0.5, 0.5)
            out.append(self.cube('buildings', x0, y0, x1, y1, 0.0, height, color))

        for i, (x0, y0, x1, y1) in enumerate(components(lines, 'P')):
            r, g, b = CAR_COLORS[i % len(CAR_COLORS)]
            along_x = (x1 - x0) >= (y1 - y0)
            m = 0.2
            out.append(self.cube('parked', x0 + m, y0 + m, x1 - m, y1 - m, 0.25, 1.1, (r, g, b)))
            if along_x:
                out.append(self.cube('parked', x0 + 1.2, y0 + 0.3, x1 - 1.4, y1 - 0.3, 1.1, 1.55,
                                     (0.7, 0.8, 0.9)))
            else:
                out.append(self.cube('parked', x0 + 0.3, y0 + 1.2, x1 - 0.3, y1 - 1.4, 1.1, 1.55,
                                     (0.7, 0.8, 0.9)))
            out += self.wheels(x0, y0, x1, y1, along_x)

        for spot in spots:
            out += self.spot_outline(spot)
        arr = MarkerArray()
        arr.markers = out
        return arr

    def wheels(self, x0, y0, x1, y1, along_x):
        out = []
        if along_x:
            spots = [(x, y) for x in (x0 + 1.0, x1 - 1.0) for y in (y0 + 0.15, y1 - 0.15)]
            q = wheel_quaternion(0.0)
        else:
            spots = [(x, y) for x in (x0 + 0.15, x1 - 0.15) for y in (y0 + 1.0, y1 - 1.0)]
            q = wheel_quaternion(1.5708)
        for x, y in spots:
            m = self.marker(Marker.CYLINDER, (0.08, 0.08, 0.08), 'parked')
            m.pose.position.x, m.pose.position.y = float(x), float(y)
            m.pose.position.z = WHEEL_RADIUS
            m.pose.orientation.x, m.pose.orientation.y = q[0], q[1]
            m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
            m.scale.x = m.scale.y = 2 * WHEEL_RADIUS
            m.scale.z = 0.25
            out.append(m)
        return out

    def spot_outline(self, spot):
        hx, hy = spot.axis
        nx, ny = spot.normal
        hl, hw = spot.length / 2, spot.width / 2
        corners = [(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw), (-hl, -hw)]
        line = self.marker(Marker.LINE_STRIP, (1.0, 1.0, 1.0), 'spots')
        line.scale.x = 0.15
        for a, b in corners:
            line.points.append(Point(x=spot.cx + a * hx + b * nx, y=spot.cy + a * hy + b * ny,
                                     z=0.02))
        text = self.marker(Marker.TEXT_VIEW_FACING, (0.2, 0.6, 1.0), 'spots')
        text.pose.position.x, text.pose.position.y, text.pose.position.z = spot.cx, spot.cy, 0.5
        text.scale.z = 1.5
        text.text = 'P'
        return [line, text]


def main(args=None):
    rclpy.init(args=args)
    node = WorldViz()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
