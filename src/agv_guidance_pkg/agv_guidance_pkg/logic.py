"""Logica pura (sin ROS) del guiado: zonas de proximidad, perfil de velocidad y empaquetado de nubes."""
import math
import struct

ZONE_CLEAR = 0
ZONE_WARNING = 1
ZONE_STOP = 2
ZONE_NAMES = {ZONE_CLEAR: 'LIBRE', ZONE_WARNING: 'ADVERTENCIA', ZONE_STOP: 'PARADA'}


def classify_zone(distance_m, warning_m, stop_m):
    if distance_m <= stop_m:
        return ZONE_STOP
    if distance_m <= warning_m:
        return ZONE_WARNING
    return ZONE_CLEAR


def min_corridor_distance(points, half_width_m, max_range_m):
    """Devuelve (distancia minima, n puntos) de los puntos dentro del corredor frontal; (None, 0) si no hay."""
    best = None
    count = 0
    for x, y, _z in points:
        if 0.0 < x <= max_range_m and abs(y) <= half_width_m:
            count += 1
            if best is None or x < best:
                best = x
    return best, count


def target_speed(remaining_m, lane_limit_mps, docking_limit_mps, docking_zone_m,
                 profile_decel_mps2, zone, warning_factor):
    """Velocidad objetivo: limite de carril, limite de acoplamiento, reduccion por advertencia y rampa de frenado."""
    if zone == ZONE_STOP:
        return 0.0
    limit = lane_limit_mps
    if remaining_m <= docking_zone_m:
        limit = min(limit, docking_limit_mps)
    if zone == ZONE_WARNING:
        limit *= warning_factor
    braking = math.sqrt(2.0 * profile_decel_mps2 * max(remaining_m, 0.0))
    return max(0.0, min(limit, braking))


def next_speed(previous_mps, target_mps, dt_s, max_accel_mps2, max_decel_mps2):
    """Limita la variacion de velocidad por tick (aceleracion / desaceleracion maximas)."""
    if target_mps > previous_mps:
        return min(target_mps, previous_mps + max_accel_mps2 * dt_s)
    return max(target_mps, previous_mps - max_decel_mps2 * dt_s)


def pack_xyz(points):
    """Lista de (x, y, z) -> bytes float32 little-endian (layout de PointCloud2 xyz, point_step = 12)."""
    return b''.join(struct.pack('<fff', x, y, z) for x, y, z in points)


def unpack_xyz(data):
    return [struct.unpack_from('<fff', data, off) for off in range(0, len(data) - 11, 12)]
