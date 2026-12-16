import math

import numpy as np

from peryton_nav.core.planner import (GridPlanner, NoGoZone, OccupancyMap, PathFollower, TrailRecorder,
                                      point_in_polygon, segment_hits_polygon)


def room_with_wall():
    """20 x 10 m room at 0.1 m, wall at x=10 from y=0 to y=7 (gap at the top)."""
    res, w, h = 0.1, 200, 100
    data = np.zeros((h, w), dtype=np.int8)
    data[0, :] = data[-1, :] = 100
    data[:, 0] = data[:, -1] = 100
    data[0:70, 99:101] = 100
    return OccupancyMap(w, h, res, 0.0, 0.0, data)


def path_is_clear(m, path, radius):
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        n = int(math.dist((x0, y0), (x1, y1)) / 0.05) + 1
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            cx, cy = m.to_cell(x, y)
            r = int(radius / m.resolution)
            if (m.data[max(cy - r, 0):cy + r + 1, max(cx - r, 0):cx + r + 1] >= 50).any():
                return False
    return True


def test_geometry_helpers():
    sq = [(0, 0), (2, 0), (2, 2), (0, 2)]
    assert point_in_polygon(1, 1, sq) and not point_in_polygon(3, 1, sq)
    assert segment_hits_polygon((-1, 1), (3, 1), sq)
    assert not segment_hits_polygon((-1, 3), (3, 3), sq)


def test_plans_around_wall():
    m = room_with_wall()
    r = GridPlanner(robot_radius_m=0.4).plan(m, (5, 3), (15, 3), [], 1.5)
    assert r.ok, r.message
    assert max(p[1] for p in r.path) > 7.0          # had to go through the gap
    assert path_is_clear(m, r.path, 0.3)
    assert r.path[0] == (5, 3) and r.path[-1] == (15, 3)


def test_shortcut_gives_straight_line_in_open_space():
    m = room_with_wall()
    r = GridPlanner(robot_radius_m=0.4).plan(m, (2, 2), (8, 5), [], 1.5)
    assert r.ok and len(r.path) == 2


def test_nogo_zone_forces_detour_and_rejects_goal_inside():
    m = room_with_wall()
    zone = NoGoZone("rack", [(3, 0.5), (4, 0.5), (4, 6), (3, 6)])
    p = GridPlanner(robot_radius_m=0.4)
    r = p.plan(m, (1.5, 3), (6, 3), [zone], 1.5)
    assert r.ok and max(pt[1] for pt in r.path) > 6.0
    for a, b in zip(r.path, r.path[1:]):
        assert not segment_hits_polygon(a, b, zone.points)
    bad = p.plan(m, (1.5, 3), (3.5, 3), [zone], 1.5)
    assert not bad.ok and "no-go" in bad.message


def test_nogo_zone_respects_altitude_band():
    m = room_with_wall()
    zone = NoGoZone("low", [(3, 0.5), (4, 0.5), (4, 9.5), (3, 9.5)], z_min=0, z_max=2)
    p = GridPlanner(robot_radius_m=0.4)
    assert not p.plan(m, (1.5, 3), (6, 3), [zone], 1.5).ok   # fully blocked below 2 m
    assert p.plan(m, (1.5, 3), (6, 3), [zone], 3.0).ok        # fly over it at 3 m


def test_goal_in_obstacle_or_outside_map():
    m = room_with_wall()
    p = GridPlanner(robot_radius_m=0.4)
    assert not p.plan(m, (5, 3), (10, 3), [], 1.5).ok
    assert not p.plan(m, (5, 3), (50, 3), [], 1.5).ok


def test_no_map_straight_line_with_zone_check():
    zone = NoGoZone("z", [(1, -1), (2, -1), (2, 1), (1, 1)])
    p = GridPlanner()
    assert p.plan(None, (0, 0), (3, 3), [zone], 1.0).ok
    assert not p.plan(None, (0, 0), (3, 0), [zone], 1.0).ok


def test_follower_respects_speed_and_finishes():
    f = PathFollower(path=[(0, 0, 1), (4, 0, 1), (4, 3, 1)], speed_mps=1.0)
    pos = np.array([0.0, 0, 1])
    prev = None
    for _ in range(200):
        sp, done = f.step(pos, 0.05)
        if prev is not None:
            assert math.dist(sp, prev) <= 0.05 + 1e-9
        prev = sp
        pos = pos + (np.array(sp) - pos) * 0.5     # drone lags the setpoint
        if done:
            break
    assert done and math.dist(pos, (4, 3, 1)) < 0.3


def test_follower_waits_for_slow_drone():
    f = PathFollower(path=[(0, 0, 1), (10, 0, 1)], speed_mps=2.0)
    for _ in range(100):
        sp, _ = f.step((0, 0, 1), 0.05)            # drone not moving at all
    assert sp[0] <= 4.0 + 0.1                       # carrot stays within 2 s of lead


def test_trail_return_path_skips_loops():
    t = TrailRecorder(spacing_m=0.5)
    route = [(x * 0.5, 0, 1) for x in range(9)]                       # out along x to 4 m
    route += [(4, y * 0.5, 1) for y in range(1, 5)]                  # up to y=2
    route += [(4 - x * 0.5, 2, 1) for x in range(1, 9)]              # back to x=0 at y=2
    route += [(0, 2 - y * 0.5, 1) for y in range(1, 4)]              # down near start
    for p in route:
        t.add(p)
    back = t.return_path((0, 0.5, 1))
    assert back[-1] == (0.0, 0.0, 1.0)
    assert len(back) < 5                            # took the short way home, not the loop
