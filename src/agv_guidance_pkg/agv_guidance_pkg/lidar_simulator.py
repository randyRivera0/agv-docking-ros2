"""Simula el AGV (cinematica 1D hacia la marca de acoplamiento) y su LIDAR (nube de puntos PointCloud2).

Mundo: eje x hacia la grua; la marca de acoplamiento esta en x = 0 y el AGV parte en x = -start_distance_m.
La nube se publica en el marco del AGV (x adelante, y izquierda).
"""
import random
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64

from agv_guidance_pkg.common import (CONTROL_QOS, LIDAR_QOS, TOPIC_CMD_VEL, TOPIC_DISTANCE,
                                 TOPIC_LIDAR)
from agv_guidance_pkg.logic import pack_xyz


class LidarSimulator(Node):
    def __init__(self):
        super().__init__('lidar_simulator')
        self.declare_parameter('start_distance_m', 25.0)
        self.declare_parameter('lidar_range_m', 30.0)
        self.declare_parameter('lidar_rate_hz', 10.0)
        self.declare_parameter('noise_sigma_m', 0.01)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('seed', 42)
        # Intruso (persona / vehiculo) que aparece en el carril para probar la parada de seguridad.
        self.declare_parameter('intruder_enabled', False)
        self.declare_parameter('intruder_world_x_m', -10.0)
        self.declare_parameter('intruder_trigger_distance_m', 22.0)
        self.declare_parameter('intruder_duration_s', 6.0)

        self._range = self.get_parameter('lidar_range_m').value
        self._noise = self.get_parameter('noise_sigma_m').value
        self._cmd_timeout = self.get_parameter('cmd_timeout_s').value
        self._rng = random.Random(self.get_parameter('seed').value)

        self._x = -self.get_parameter('start_distance_m').value  # posicion del AGV en el mundo
        self._speed = 0.0
        self._last_cmd = None
        self._last_tick = time.monotonic()
        self._intruder_t0 = None
        self._intruder_done = False
        self._scene = self._build_scene()

        self.create_subscription(Twist, TOPIC_CMD_VEL, self._on_cmd, CONTROL_QOS)
        self._pub_dist = self.create_publisher(Float64, TOPIC_DISTANCE, CONTROL_QOS)
        self._pub_cloud = self.create_publisher(PointCloud2, TOPIC_LIDAR, LIDAR_QOS)
        self.create_timer(0.05, self._physics_tick)
        self.create_timer(1.0 / self.get_parameter('lidar_rate_hz').value, self._lidar_tick)
        self.get_logger().info(
            f'Simulador listo: AGV a {-self._x:.1f} m de la marca de acoplamiento, '
            f'intruso={"SI" if self.get_parameter("intruder_enabled").value else "NO"}')

    @staticmethod
    def _build_scene():
        """Pilas de contenedores a ambos lados del carril y patas de la grua (fuera del corredor)."""
        pts = []
        for wx in range(-30, 8, 2):
            for wy in (-5.0, 5.0):
                for wz in (0.5, 1.5, 2.5):
                    pts.append((float(wx), wy, wz))
        for wy in (-3.5, 3.5):
            for wz in (1.0, 3.0, 5.0, 7.0):
                pts.append((0.0, wy, wz))
        return pts

    def _on_cmd(self, msg):
        self._speed = msg.linear.x
        self._last_cmd = time.monotonic()

    def _intruder_active(self):
        if not self.get_parameter('intruder_enabled').value or self._intruder_done:
            return False
        now = time.monotonic()
        if self._intruder_t0 is None:
            if -self._x <= self.get_parameter('intruder_trigger_distance_m').value:
                self._intruder_t0 = now
                self.get_logger().warn('>>> Intruso entra al carril de transferencia')
            return self._intruder_t0 is not None
        if now - self._intruder_t0 > self.get_parameter('intruder_duration_s').value:
            self._intruder_done = True
            self.get_logger().info('>>> Intruso abandona el carril')
            return False
        return True

    def _physics_tick(self):
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        # Vigilancia de comandos: sin comando reciente el vehiculo se detiene.
        if self._last_cmd is None or now - self._last_cmd > self._cmd_timeout:
            self._speed = 0.0
        self._x += self._speed * dt
        self._pub_dist.publish(Float64(data=-self._x))

    def _lidar_tick(self):
        world = list(self._scene)
        if self._intruder_active():
            ix = self.get_parameter('intruder_world_x_m').value
            for dx in (-0.2, 0.0, 0.2):
                for dy in (-0.3, 0.0, 0.3):
                    for dz in (0.2, 0.9, 1.7):
                        world.append((ix + dx, dy, dz))
        g = self._rng.gauss
        points = [(wx - self._x + g(0, self._noise), wy + g(0, self._noise), wz)
                  for wx, wy, wz in world if -1.0 < wx - self._x <= self._range]

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'agv_lidar'
        msg.height = 1
        msg.width = len(points)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        msg.data = pack_xyz(points)
        self._pub_cloud.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
