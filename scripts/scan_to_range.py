#!/usr/bin/env python3
# ============================================================
# solucion_robot — scan_to_range.py
# ------------------------------------------------------------
# El sensor Sharp se simula en Ignition como gpu_lidar de 1 haz
# y el bridge lo entrega como sensor_msgs/LaserScan en /sharp/scan.
# Este nodo lo reexpone como sensor_msgs/Range en /sharp/range,
# que es el tipo que pediste y el que produce el ESP32 real.
# ============================================================
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range


class ScanToRange(Node):
    def __init__(self):
        super().__init__('scan_to_range')
        self.sub = self.create_subscription(
            LaserScan, 'sharp/scan', self.cb, 10)
        self.pub = self.create_publisher(Range, 'sharp/range', 10)

    def cb(self, scan: LaserScan):
        r = Range()
        r.header = scan.header
        r.radiation_type = Range.INFRARED
        r.field_of_view = 0.05
        r.min_range = 0.04
        r.max_range = 0.50
        # Toma el haz central (único)
        if scan.ranges:
            val = scan.ranges[len(scan.ranges) // 2]
            r.range = max(r.min_range, min(r.max_range, val))
        self.pub.publish(r)


def main():
    rclpy.init()
    node = ScanToRange()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
