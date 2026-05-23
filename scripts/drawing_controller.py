#!/usr/bin/env python3
# ============================================================
# solucion_robot — drawing_controller.py
# ------------------------------------------------------------
# Cerebro del dibujo. Lee waypoints.json y guía al robot
# waypoint a waypoint con un controlador go-to-goal sencillo
# (proporcional) publicando /cmd_vel. Sube/baja el marcador
# según el campo "pen" de cada waypoint:
#   pen=False -> marcador ARRIBA (viaja sin dibujar)
#   pen=True  -> marcador ABAJO  (dibuja)
#
# Funciona en los 3 modos porque solo usa /odom y /cmd_vel:
#   - Gazebo : /odom viene del plugin DiffDrive (vía bridge)
#   - RViz   : /odom viene del simulador cinemático
#   - Físico : /odom viene de odom_fusion.py (ESP32)
#
# Control del marcador:
#   - Físico/general : publica std_msgs/Bool en /pen_state
#   - Gazebo         : publica std_msgs/Float64 en /pen_position
# ============================================================
import json
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64
from visualization_msgs.msg import Marker


def euler_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class DrawingController(Node):
    def __init__(self):
        super().__init__('drawing_controller')

        # ---- Parámetros ----
        self.declare_parameter('waypoints_file', 'waypoints.json')
        self.declare_parameter('linear_speed', 0.08)     # m/s
        self.declare_parameter('angular_speed', 1.0)     # rad/s máx
        self.declare_parameter('pos_tolerance', 0.01)    # m
        self.declare_parameter('yaw_tolerance', 0.05)    # rad
        self.declare_parameter('pen_up_angle', 6.0388)   # rad (gazebo)
        self.declare_parameter('pen_down_angle', 6.2797)
        self.declare_parameter('use_gazebo_pen', True)

        wp_file = self.get_parameter('waypoints_file').value
        self.v_max = self.get_parameter('linear_speed').value
        self.w_max = self.get_parameter('angular_speed').value
        self.pos_tol = self.get_parameter('pos_tolerance').value
        self.yaw_tol = self.get_parameter('yaw_tolerance').value
        self.pen_up = self.get_parameter('pen_up_angle').value
        self.pen_down = self.get_parameter('pen_down_angle').value
        self.use_gz_pen = self.get_parameter('use_gazebo_pen').value

        import os
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('solucion_robot')
        if not os.path.isfile(wp_file):
            wp_file = os.path.join(share, 'config', 'waypoints.json')
        with open(wp_file) as f:
            self.waypoints = json.load(f)
        self.get_logger().info(f'{len(self.waypoints)} waypoints de {wp_file}')
        # ---- Estado ----
        self.x = self.y = self.yaw = 0.0
        self.have_odom = False
        self.idx = 0
        self.pen_is_down = False

        # ---- ROS I/O ----
        self.sub_odom = self.create_subscription(
            Odometry, 'odom', self.odom_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_pen_bool = self.create_publisher(Bool, 'pen_state', 10)
        self.pub_pen_pos = self.create_publisher(Float64, 'pen_position', 10)
        self.pub_marker = self.create_publisher(Marker, 'drawn_path', 10)

        self.marker = self._init_marker()
        self.set_pen(False)  # arranca arriba

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

    def _init_marker(self):
        m = Marker()
        m.header.frame_id = 'odom'
        m.ns = 'drawing'
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.005
        m.color.r = 0.0
        m.color.g = 0.0
        m.color.b = 1.0
        m.color.a = 1.0
        m.pose.orientation.w = 1.0
        return m

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = euler_yaw(msg.pose.pose.orientation)
        self.have_odom = True

    def set_pen(self, down: bool):
        if down == self.pen_is_down:
            return
        self.pen_is_down = down
        # Señal genérica (físico): Bool
        self.pub_pen_bool.publish(Bool(data=down))
        # Señal Gazebo: ángulo del servo
        if self.use_gz_pen:
            ang = self.pen_down if down else self.pen_up
            self.pub_pen_pos.publish(Float64(data=float(ang)))
        self.get_logger().info(f'Marcador {"ABAJO" if down else "ARRIBA"}')

    def control_loop(self):
        if not self.have_odom:
            return
        if self.idx >= len(self.waypoints):
            self.pub_cmd.publish(Twist())  # detener
            self.set_pen(False)
            self.get_logger().info('Dibujo completado.', once=True)
            return

        wp = self.waypoints[self.idx]
        dx = wp['x'] - self.x
        dy = wp['y'] - self.y
        dist = math.hypot(dx, dy)

        # ¿Llegamos al waypoint?
        if dist < self.pos_tol:
            self.idx += 1
            return

        # Antes de dibujar un tramo, ajusta el marcador
        self.set_pen(wp['pen'])

        # Si dibuja, registra el punto en el marker de RViz
        if wp['pen']:
            self.marker.points.append(Point(x=self.x, y=self.y, z=0.0))
            self.marker.header.stamp = self.get_clock().now().to_msg()
            self.pub_marker.publish(self.marker)

        # Controlador go-to-goal
        target_yaw = math.atan2(dy, dx)
        yaw_err = math.atan2(math.sin(target_yaw - self.yaw),
                             math.cos(target_yaw - self.yaw))

        cmd = Twist()
        if abs(yaw_err) > self.yaw_tol:
            # Gira primero (apunta al objetivo)
            cmd.angular.z = max(-self.w_max,
                                min(self.w_max, 2.0 * yaw_err))
        else:
            # Avanza, corrigiendo rumbo suavemente
            cmd.linear.x = min(self.v_max, 0.5 * dist)
            cmd.angular.z = max(-self.w_max,
                                min(self.w_max, 1.0 * yaw_err))
        self.pub_cmd.publish(cmd)


def main():
    rclpy.init()
    node = DrawingController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
