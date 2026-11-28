from agv_guidance_pkg.logic import (ZONE_CLEAR, ZONE_STOP, ZONE_WARNING, classify_zone,
                                min_corridor_distance, next_speed, pack_xyz, target_speed,
                                unpack_xyz)


def test_zones():
    assert classify_zone(20.0, 15.0, 3.0) == ZONE_CLEAR
    assert classify_zone(10.0, 15.0, 3.0) == ZONE_WARNING
    assert classify_zone(2.0, 15.0, 3.0) == ZONE_STOP


def test_corridor_ignores_side_stacks_and_points_behind():
    pts = [(8.0, 0.2, 1.0), (5.0, 4.0, 1.0), (-0.5, 0.0, 1.0), (40.0, 0.0, 1.0), (12.0, -1.0, 0.5)]
    assert min_corridor_distance(pts, 1.5, 30.0) == (8.0, 2)
    assert min_corridor_distance([(5.0, 4.0, 1.0)], 1.5, 30.0) == (None, 0)


def test_cloud_roundtrip():
    pts = [(1.0, 2.0, 3.0), (-4.5, 0.25, 0.0)]
    assert unpack_xyz(pack_xyz(pts)) == pts


def test_speed_limits():
    assert target_speed(20.0, 4.0, 0.3, 5.0, 0.5, ZONE_CLEAR, 0.5) == 4.0
    assert target_speed(20.0, 4.0, 0.3, 5.0, 0.5, ZONE_WARNING, 0.5) == 2.0
    assert target_speed(3.0, 4.0, 0.3, 5.0, 0.5, ZONE_CLEAR, 0.5) == 0.3
    assert target_speed(20.0, 4.0, 0.3, 5.0, 0.5, ZONE_STOP, 0.5) == 0.0
    assert target_speed(0.0, 4.0, 0.3, 5.0, 0.5, ZONE_CLEAR, 0.5) == 0.0
    # perfil de frenado: a 0.01 m la velocidad es muy baja
    assert target_speed(0.01, 4.0, 0.3, 5.0, 0.5, ZONE_CLEAR, 0.5) < 0.11


def test_closed_loop_docking_is_submetric_and_never_overshoots():
    dt, tol, gap = 0.05, 0.005, 0.30
    remaining, speed, t = 25.0 - gap, 0.0, 0.0
    while remaining > tol and t < 300.0:
        target = target_speed(remaining, 4.0, 0.3, 5.0, 0.5, ZONE_CLEAR, 0.5)
        speed = next_speed(speed, target, dt, 1.0, 1.5)
        speed = min(speed, max(remaining, 0.0) / dt)
        remaining -= speed * dt
        t += dt
        assert remaining >= -1e-9
    assert 0.0 <= remaining <= tol
    assert t < 120.0
