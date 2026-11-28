"""Servidor de la accion Dock: maniobra final de acoplamiento milimetrico bajo la grua portico.

- Limites de velocidad por carril: parametros del sistema (modificables en caliente con `ros2 param set`).
- Feedback submetrico de distancia restante.
- Cancelacion = interrupcion inmediata (velocidad 0 en el mismo ciclo de control).
- Seguridad: obstaculo en zona de parada o perdida de datos de sensores => detenido; aborta tras un tiempo.
"""
import time

import rclpy
from agv_interfaces_pkg.action import Dock
from agv_interfaces_pkg.msg import ProximityAlert
from geometry_msgs.msg import Twist, Vector3
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64

from agv_guidance_pkg.common import (ACTION_DOCK, CONTROL_QOS, PROXIMITY_QOS, TOPIC_CMD_VEL,
                                 TOPIC_DISTANCE, TOPIC_PROXIMITY)
from agv_guidance_pkg.logic import ZONE_STOP, ZONE_WARNING, next_speed, target_speed

DT = 0.05  # ciclo de control: 20 Hz
FEEDBACK_EVERY = 4  # ticks entre feedbacks (5 Hz)


class DockingActionServer(Node):
    def __init__(self):
        super().__init__('docking_action_server')
        # Limites de velocidad por carril de transferencia (cargados desde agv_params.yaml via launch).
        self.declare_parameter('lane_ids', ['L1', 'L2', 'L3'])
        self.declare_parameter('lane_speed_limits_mps', [4.0, 3.0, 2.0])
        self.declare_parameter('active_lane', 'L1')
        self.declare_parameter('global_speed_ceiling_mps', 8.0)
        self.declare_parameter('docking_zone_m', 5.0)
        self.declare_parameter('docking_speed_limit_mps', 0.30)
        self.declare_parameter('warning_speed_factor', 0.5)
        self.declare_parameter('profile_decel_mps2', 0.5)
        self.declare_parameter('max_accel_mps2', 1.0)
        self.declare_parameter('max_decel_mps2', 1.5)
        self.declare_parameter('emergency_decel_mps2', 4.0)
        self.declare_parameter('default_tolerance_m', 0.005)
        self.declare_parameter('obstacle_timeout_s', 15.0)
        self.declare_parameter('sensor_timeout_s', 1.0)
        self.add_on_set_parameters_callback(self._validate_params)

        self._distance = None
        self._t_distance = 0.0
        self._zone = ZONE_STOP
        self._obstacle_m = None
        self._t_proximity = 0.0
        self._active = False

        cb = ReentrantCallbackGroup()
        self.create_subscription(Float64, TOPIC_DISTANCE, self._on_distance, CONTROL_QOS, callback_group=cb)
        self.create_subscription(ProximityAlert, TOPIC_PROXIMITY, self._on_proximity, PROXIMITY_QOS,
                                 callback_group=cb)
        self._cmd_pub = self.create_publisher(Twist, TOPIC_CMD_VEL, CONTROL_QOS)
        self._server = ActionServer(
            self, Dock, ACTION_DOCK,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self.get_logger().info(
            f'Servidor de acoplamiento listo. Carril activo={self.get_parameter("active_lane").value}, '
            f'limite={self._lane_limit():.2f} m/s')

    # ------------------------------------------------------------------ parametros
    def _lane_limit(self):
        ids = list(self.get_parameter('lane_ids').value)
        limits = list(self.get_parameter('lane_speed_limits_mps').value)
        return limits[ids.index(self.get_parameter('active_lane').value)]

    def _validate_params(self, params):
        new = {p.name: p.value for p in params}

        def cur(name):
            return new[name] if name in new else self.get_parameter(name).value

        ids, limits, lane = list(cur('lane_ids')), list(cur('lane_speed_limits_mps')), cur('active_lane')
        ceiling = cur('global_speed_ceiling_mps')
        if len(ids) != len(limits):
            return SetParametersResult(successful=False, reason='lane_ids y lane_speed_limits_mps deben tener igual largo')
        if any(v <= 0.0 or v > ceiling for v in limits):
            return SetParametersResult(successful=False, reason=f'limites de carril deben estar en (0, {ceiling}] m/s')
        if lane not in ids:
            return SetParametersResult(successful=False, reason=f'active_lane "{lane}" no existe en lane_ids')
        if 'active_lane' in new or 'lane_speed_limits_mps' in new:
            self.get_logger().info(f'Parametros de carril: {lane} -> {limits[ids.index(lane)]:.2f} m/s')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ sensores
    def _on_distance(self, msg):
        self._distance = msg.data
        self._t_distance = time.monotonic()

    def _on_proximity(self, msg):
        self._zone = msg.zone
        self._obstacle_m = msg.min_distance_m if msg.obstacle_detected else None
        self._t_proximity = time.monotonic()

    # ------------------------------------------------------------------ accion
    def _on_goal(self, goal):
        if self._active:
            self.get_logger().warn('Meta rechazada: ya hay un acoplamiento en curso')
            return GoalResponse.REJECT
        if goal.target_gap_m < 0.0 or goal.tolerance_m < 0.0:
            self.get_logger().warn('Meta rechazada: target_gap_m y tolerance_m deben ser >= 0')
            return GoalResponse.REJECT
        self._active = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle):
        self.get_logger().warn('Cancelacion solicitada: interrupcion inmediata de la maniobra')
        return CancelResponse.ACCEPT

    def _publish_speed(self, speed):
        self._cmd_pub.publish(Twist(linear=Vector3(x=float(speed))))

    def _execute(self, goal_handle):
        try:
            return self._run(goal_handle)
        finally:
            self._publish_speed(0.0)
            self._active = False

    def _finish(self, goal_handle, status, success, error, message):
        self._publish_speed(0.0)
        getattr(goal_handle, status)()
        self.get_logger().info(f'Maniobra {status.upper()}: {message}')
        return Dock.Result(success=success, final_error_m=float(error), message=message)

    def _run(self, goal_handle):
        goal = goal_handle.request
        gap = goal.target_gap_m
        tol = goal.tolerance_m or self.get_parameter('default_tolerance_m').value
        sensor_timeout = self.get_parameter('sensor_timeout_s').value
        self.get_logger().info(
            f'Acoplamiento iniciado: gap={gap * 1000:.0f} mm, tolerancia={tol * 1000:.1f} mm, '
            f'carril={self.get_parameter("active_lane").value}')

        # Esperar a que lleguen los primeros datos de odometria y proximidad.
        t_wait = time.monotonic()
        while self._t_distance == 0.0 or self._t_proximity == 0.0:
            if time.monotonic() - t_wait > 3 * sensor_timeout:
                return self._finish(goal_handle, 'abort', False, 0.0, 'Sin datos de sensores al iniciar')
            time.sleep(DT)

        speed, tick, blocked_since = 0.0, 0, None
        while True:
            now = time.monotonic()
            if not rclpy.ok():
                return self._finish(goal_handle, 'abort', False, 0.0, 'Sistema apagandose')
            if goal_handle.is_cancel_requested:
                return self._finish(goal_handle, 'canceled', False, self._distance - gap,
                                    'Cancelado por el operador: parada inmediata')

            remaining = self._distance - gap
            stale = (now - self._t_distance > sensor_timeout) or (now - self._t_proximity > sensor_timeout)
            if remaining <= tol and not stale:
                return self._finish(goal_handle, 'succeed', True, remaining,
                                    f'Acoplado: error final {remaining * 1000:.1f} mm (tol {tol * 1000:.1f} mm)')

            zone = ZONE_STOP if stale else self._zone
            in_docking = remaining <= self.get_parameter('docking_zone_m').value
            lane_limit = self._lane_limit()
            target = target_speed(
                remaining, lane_limit, self.get_parameter('docking_speed_limit_mps').value,
                self.get_parameter('docking_zone_m').value, self.get_parameter('profile_decel_mps2').value,
                zone, self.get_parameter('warning_speed_factor').value)
            decel = (self.get_parameter('emergency_decel_mps2').value if zone == ZONE_STOP
                     else self.get_parameter('max_decel_mps2').value)
            speed = next_speed(speed, target, DT, self.get_parameter('max_accel_mps2').value, decel)
            speed = min(speed, max(remaining, 0.0) / DT)  # nunca sobrepasar el objetivo en un tick
            self._publish_speed(speed)

            if zone == ZONE_STOP:
                blocked_since = blocked_since or now
                if now - blocked_since > self.get_parameter('obstacle_timeout_s').value:
                    why = 'datos de sensores perdidos' if stale else f'obstaculo a {self._obstacle_m:.2f} m'
                    return self._finish(goal_handle, 'abort', False, remaining, f'Abortado: {why}')
            else:
                blocked_since = None

            if tick % FEEDBACK_EVERY == 0:
                limit = lane_limit
                if in_docking:
                    limit = min(limit, self.get_parameter('docking_speed_limit_mps').value)
                if zone == ZONE_WARNING:
                    limit *= self.get_parameter('warning_speed_factor').value
                if zone == ZONE_STOP:
                    limit = 0.0
                phase = ('DETENIDO_SEGURIDAD' if zone == ZONE_STOP
                         else 'ACOPLAMIENTO' if in_docking else 'APROXIMACION')
                goal_handle.publish_feedback(Dock.Feedback(
                    distance_remaining_m=float(remaining), current_speed_mps=float(speed),
                    speed_limit_mps=float(limit), phase=phase))
            tick += 1
            time.sleep(DT)


def main(args=None):
    rclpy.init(args=args)
    node = DockingActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
