"""Tablero de texto: imprime en terminal un resumen periodico del estado del AGV."""
import time

import rclpy
from agv_interfaces_pkg.msg import ProximityAlert
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64

from agv_guidance_pkg.common import (CONTROL_QOS, PROXIMITY_QOS, TOPIC_CMD_VEL, TOPIC_DISTANCE,
                                 TOPIC_PROXIMITY)
from agv_guidance_pkg.logic import ZONE_NAMES


class ConsoleMonitor(Node):
    def __init__(self):
        super().__init__('console_monitor')
        self.declare_parameter('period_s', 1.0)
        self._t0 = time.monotonic()
        self._dist = None
        self._speed = 0.0
        self._prox = None
        self.create_subscription(Float64, TOPIC_DISTANCE, lambda m: setattr(self, '_dist', m.data), CONTROL_QOS)
        self.create_subscription(Twist, TOPIC_CMD_VEL, lambda m: setattr(self, '_speed', m.linear.x), CONTROL_QOS)
        self.create_subscription(ProximityAlert, TOPIC_PROXIMITY, lambda m: setattr(self, '_prox', m), PROXIMITY_QOS)
        self.create_timer(self.get_parameter('period_s').value, self._print)

    def _print(self):
        t = time.monotonic() - self._t0
        dist = f'{self._dist:8.3f} m' if self._dist is not None else '   --- m'
        if self._prox is None:
            prox = 'sin datos LIDAR'
        else:
            obst = f'{self._prox.min_distance_m:5.2f} m' if self._prox.obstacle_detected else 'despejado'
            prox = f'{ZONE_NAMES[self._prox.zone]:<11} ({obst}, {self._prox.points_in_corridor} pts)'
        self.get_logger().info(f't={t:6.1f}s | a marca: {dist} | v={self._speed:4.2f} m/s | proximidad: {prox}')


def main(args=None):
    rclpy.init(args=args)
    node = ConsoleMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
