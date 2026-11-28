"""Cliente de la accion Dock: envia la meta, muestra el feedback en terminal y permite probar la cancelacion."""
import sys
import time

import rclpy
from agv_interfaces_pkg.action import Dock
from rclpy.action import ActionClient
from rclpy.node import Node

from agv_guidance_pkg.common import ACTION_DOCK


class DockingClient(Node):
    def __init__(self):
        super().__init__('docking_client')
        self.declare_parameter('target_gap_m', 0.30)
        self.declare_parameter('tolerance_m', 0.0)
        self.declare_parameter('cancel_after_s', 0.0)  # > 0: cancela la maniobra pasado ese tiempo
        self._client = ActionClient(self, Dock, ACTION_DOCK)
        self._initial = None
        self._last_print = 0.0

    def _on_feedback(self, msg):
        fb = msg.feedback
        if self._initial is None:
            self._initial = max(fb.distance_remaining_m, 1e-6)
        now = time.monotonic()
        if now - self._last_print < 0.5:
            return
        self._last_print = now
        progress = min(max(1.0 - fb.distance_remaining_m / self._initial, 0.0), 1.0)
        bar = '#' * int(progress * 20)
        self.get_logger().info(
            f'[{bar:<20}] {progress * 100:5.1f}% | restan {fb.distance_remaining_m:8.3f} m '
            f'({fb.distance_remaining_m * 1000:9.1f} mm) | v={fb.current_speed_mps:4.2f} '
            f'(lim {fb.speed_limit_mps:4.2f}) m/s | {fb.phase}')

    def run(self):
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('Servidor de acoplamiento no disponible')
            return 2
        goal = Dock.Goal(target_gap_m=self.get_parameter('target_gap_m').value,
                         tolerance_m=self.get_parameter('tolerance_m').value)
        self.get_logger().info(f'Enviando meta: gap final = {goal.target_gap_m * 1000:.0f} mm')
        send = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error('Meta rechazada por el servidor')
            return 3

        cancel_after = self.get_parameter('cancel_after_s').value
        result_future = handle.get_result_async()
        t0, cancelled = time.monotonic(), False
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if cancel_after > 0.0 and not cancelled and time.monotonic() - t0 >= cancel_after:
                self.get_logger().warn('!!! Enviando CANCELACION por seguridad operativa')
                handle.cancel_goal_async()
                cancelled = True

        wrapper = result_future.result()
        res = wrapper.result
        self.get_logger().info(
            f'RESULTADO: success={res.success} | error final={res.final_error_m * 1000:.1f} mm | {res.message}')
        return 0 if res.success else 1


def main(args=None):
    rclpy.init(args=args)
    node = DockingClient()
    try:
        code = node.run()
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)
