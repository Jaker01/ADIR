#!/usr/bin/env python3
# ============================================================
# solucion_robot — odom_fusion.py
# ------------------------------------------------------------
# Calcula la odometría en el PC a partir de los ticks crudos
# del ESP32 (/wheel_ticks) y, opcionalmente, fusiona el yaw del
# giroscopio de la IMU (/imu/data) para mejorar la orientación.
#
# Publica:
#   /odom  (nav_msgs/Odometry)
#   TF odom -> base_footprint
#
# Este nodo SOLO se usa en modo HARDWARE REAL. En Gazebo, el
# plugin diff_drive ya publica /odom directamente.
# ============================================================
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OdomFusion(Node):
    def __init__(self):
        super().__init__('odom_fusion')

        # ----- Parámetros (de tu modelo real) -----
        self.declare_parameter('wheel_separation', 0.0992)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('ticks_per_rev', 1440.0)
        self.declare_parameter('use_imu_yaw', True)

        self.L = self.get_parameter('wheel_separation').value
        self.R = self.get_parameter('wheel_radius').value
        self.tpr = self.get_parameter('ticks_per_rev').value
        self.use_imu = self.get_parameter('use_imu_yaw').value

        # metros por tick
        self.m_per_tick = (2.0 * math.pi * self.R) / self.tpr

        # ----- Estado -----
        self.x = self.y = self.th = 0.0
        self.last_left = None
        self.last_right = None
        self.gyro_z = 0.0
        self.last_time = self.get_clock().now()

        # ----- ROS I/O -----
        self.sub_ticks = self.create_subscription(
            Int32MultiArray, 'wheel_ticks', self.ticks_cb, 10)
        if self.use_imu:
            self.sub_imu = self.create_subscription(
                Imu, 'imu/data', self.imu_cb, 10)

        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.tf_br = TransformBroadcaster(self)

        self.get_logger().info('odom_fusion listo (ticks + IMU yaw).')

    def imu_cb(self, msg: Imu):
        self.gyro_z = msg.angular_velocity.z

    def ticks_cb(self, msg: Int32MultiArray):
        if len(msg.data) < 2:
            return
        left, right = msg.data[0], msg.data[1]

        if self.last_left is None:
            self.last_left, self.last_right = left, right
            return

        d_left = (left - self.last_left) * self.m_per_tick
        d_right = (right - self.last_right) * self.m_per_tick
        self.last_left, self.last_right = left, right

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            dt = 1e-3

        # Modelo de odometría diferencial
        d_center = (d_left + d_right) / 2.0
        d_theta_enc = (d_right - d_left) / self.L

        # Fusión simple: si hay IMU, usa el yaw del giroscopio para
        # la rotación (más fiable que los encoders en giros).
        if self.use_imu:
            d_theta = self.gyro_z * dt
        else:
            d_theta = d_theta_enc

        # Integración (punto medio)
        self.x += d_center * math.cos(self.th + d_theta / 2.0)
        self.y += d_center * math.sin(self.th + d_theta / 2.0)
        self.th += d_theta
        self.th = math.atan2(math.sin(self.th), math.cos(self.th))

        v = d_center / dt
        w = d_theta / dt
        self.publish(now, v, w)

    def publish(self, stamp, v, w):
        q = yaw_to_quaternion(self.th)

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = q
        self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = OdomFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
