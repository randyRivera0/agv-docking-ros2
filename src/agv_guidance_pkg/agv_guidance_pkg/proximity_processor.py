"""Procesa la nube de puntos LIDAR y publica la proximidad del obstaculo mas cercano en el corredor."""
import rclpy
from agv_interfaces_pkg.msg import ProximityAlert
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from agv_guidance_pkg.common import (LIDAR_QOS, PROXIMITY_QOS, TOPIC_LIDAR, TOPIC_PROXIMITY,
                                 SubscriptionEventCallbacks)
from agv_guidance_pkg.logic import (ZONE_NAMES, classify_zone, min_corridor_distance, unpack_xyz)


class ProximityProcessor(Node):
    def __init__(self):
        super().__init__('proximity_processor')
        self.declare_parameter('corridor_half_width_m', 1.5)
        self.declare_parameter('max_range_m', 30.0)
        self.declare_parameter('warning_distance_m', 15.0)
        self.declare_parameter('stop_distance_m', 3.0)

        self._last_zone = None
        self._clouds = 0
        self._deadline_misses = 0

        # La cola KEEP_LAST(5) RELIABLE evita perdidas; si el flujo se retrasa, el deadline lo reporta.
        callbacks = SubscriptionEventCallbacks(deadline=self._on_deadline_missed)
        self.create_subscription(PointCloud2, TOPIC_LIDAR, self._on_cloud, LIDAR_QOS,
                                 event_callbacks=callbacks)
        self._pub = self.create_publisher(ProximityAlert, TOPIC_PROXIMITY, PROXIMITY_QOS)
        self.create_timer(10.0, self._report_stats)
        self.get_logger().info('Procesador de proximidad listo (QoS: RELIABLE, KEEP_LAST 5, deadline 250 ms)')

    def _on_deadline_missed(self, info):
        self._deadline_misses += 1
        self.get_logger().warn(f'QoS deadline incumplido: llegada de nube LIDAR tardia (total={self._deadline_misses})')

    def _on_cloud(self, msg):
        self._clouds += 1
        max_range = self.get_parameter('max_range_m').value
        dist, count = min_corridor_distance(
            unpack_xyz(bytes(msg.data)), self.get_parameter('corridor_half_width_m').value, max_range)
        detected = dist is not None
        zone = classify_zone(dist if detected else max_range,
                             self.get_parameter('warning_distance_m').value,
                             self.get_parameter('stop_distance_m').value)

        out = ProximityAlert()
        out.header = msg.header
        out.obstacle_detected = detected
        out.min_distance_m = float(dist if detected else max_range)
        out.zone = zone
        out.points_in_corridor = count
        self._pub.publish(out)

        if zone != self._last_zone:
            self._last_zone = zone
            where = f'obstaculo a {out.min_distance_m:.2f} m' if detected else 'corredor despejado'
            self.get_logger().info(f'Zona de proximidad -> {ZONE_NAMES[zone]} ({where})')

    def _report_stats(self):
        self.get_logger().info(f'Nubes procesadas={self._clouds}, deadlines incumplidos={self._deadline_misses}')


def main(args=None):
    rclpy.init(args=args)
    node = ProximityProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
