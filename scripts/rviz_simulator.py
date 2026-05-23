#!/usr/bin/env python3
# ============================================================
# solucion_robot — rviz_simulator.py
# ------------------------------------------------------------
# Simulador CINEMÁTICO (sin físicas) para el modo RViz.
# Integra /cmd_vel y publica /odom, TF odom->base_footprint y
# /joint_states (gira las ruedas y mueve el brazo del marcador).
# Ideal para validar el algoritmo de dibujo sin Gazebo.
# ============================================================
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from tf2_ros import TransformBroadcaster


def yaw_to_q(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class RvizSimulator(Node):
    def __init__(self):
        super().__init__('rviz_simulator')

        self.declare_parameter('wheel_separation', 0.0992)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('pen_up_angle', 6.0388)
        self.declare_parameter('pen_down_angle', 6.2797)
        self.L = self.get_parameter('wheel_separation').value
        self.R = self.get_parameter('wheel_radius').value
        self.pen_up = self.get_parameter('pen_up_angle').value
        self.pen_down = self.get_parameter('pen_down_angle').value

        self.x = self.y = self.yaw = 0.0
        self.vx = self.wz = 0.0
        self.left_pos = self.right_pos = 0.0
        self.brazo_pos = self.pen_up
        self.last = self.get_clock().now()

        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.create_subscription(Bool, 'pen_state', self.pen_cb, 10)
        self.create_subscription(Float64, 'pen_position', self.pen_pos_cb, 10)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_js = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_br = TransformBroadcaster(self)

        self.timer = self.create_timer(0.02, self.update)  # 50 Hz
        self.get_logger().info('rviz_simulator (cinemático) listo.')

    def cmd_cb(self, msg):
        self.vx = msg.linear.x
        self.wz = msg.angular.z

    def pen_cb(self, msg):
        self.brazo_pos = self.pen_down if msg.data else self.pen_up

    def pen_pos_cb(self, msg):
        self.brazo_pos = msg.data

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        if dt <= 0:
            return

        # Integración cinemática
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.yaw += self.wz * dt

        # Giro de las ruedas (para visual)
        v_left = self.vx - self.wz * self.L / 2.0
        v_right = self.vx + self.wz * self.L / 2.0
        self.left_pos += (v_left / self.R) * dt
        self.right_pos += (v_right / self.R) * dt

        q = yaw_to_q(self.yaw)
        stamp = now.to_msg()

        # Odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.wz
        self.pub_odom.publish(odom)

        # TF
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = q
        self.tf_br.sendTransform(t)

        # Joint states (ruedas + brazo)
        js = JointState()
        js.header.stamp = stamp
        js.name = ['RI_joint', 'RD_joint', 'RL_joint', 'brazo_joint']
        js.position = [self.left_pos, self.right_pos, 0.0, self.brazo_pos]
        self.pub_js.publish(js)


def main():
    rclpy.init()
    node = RvizSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
