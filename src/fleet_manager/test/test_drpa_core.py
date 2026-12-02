"""drpa_core birim testleri: I_trap, öncelik kuralı, çatışma histerezisi, sanal engeller."""

import math

from fleet_manager.drpa_core import (BODY_CENTER_OFFSET, body_center, choose_yield_pose,
                                     ClearingTracker, ConflictTracker,
                                     convex_polygons_intersect, footprint_is_free,
                                     disk_points, footprint_polygon, has_right_of_way,
                                     yield_candidates,
                                     point_in_polygon, ProgressMonitor, repulsive_radius,
                                     VirtualObstacleField)
import pytest


def _feed(mon, traj, dt=0.5, t0=0.0):
    """traj: [(x, y), ...] örneklerini dt aralıkla besler, son zamanı döndürür."""
    t = t0
    for x, y in traj:
        mon.add(t, x, y)
        t += dt
    return t - dt


# ==================================================================== I_trap
def test_stall_triggers_after_full_window():
    mon = ProgressMonitor(window_sec=6.0, min_progress_m=0.15)
    t = _feed(mon, [(1.0, 1.0)] * 12)         # 0..5.5 s: pencere dolmadı
    assert not mon.evaluate(t, 'navigating').trapped
    mon.add(6.0, 1.0, 1.0)
    r = mon.evaluate(6.0, 'navigating')
    assert r.trapped and r.reason == 'stall' and r.net == pytest.approx(0.0)


def test_slow_but_steady_progress_is_not_a_trap():
    mon = ProgressMonitor(window_sec=6.0, min_progress_m=0.15)
    t = _feed(mon, [(0.05 * k, 0.0) for k in range(14)])   # 0.1 m/s
    r = mon.evaluate(t, 'navigating')
    assert not r.trapped and r.net == pytest.approx(0.6)


def test_livelock_oscillation_triggers():
    mon = ProgressMonitor(window_sec=6.0, min_progress_m=0.15, livelock_min_path_m=0.8,
                          livelock_ratio=0.3)
    # 0.4 m ileri-geri salınım: net ~0.2 m (stall değil) ama yol ~2.4 m
    traj = [(0.0, 0.0), (0.4, 0.0)] * 6 + [(0.2, 0.0)]
    t = _feed(mon, traj)
    r = mon.evaluate(t, 'navigating')
    assert r.trapped and r.reason == 'livelock'
    assert r.path >= 0.8 and r.net <= 0.3 * r.path


@pytest.mark.parametrize('mode', ['idle', 'dwell', 'estop', 'hold', 'yield'])
def test_no_trap_outside_navigation(mode):
    mon = ProgressMonitor()
    t = _feed(mon, [(0.0, 0.0)] * 20)
    assert not mon.evaluate(t, mode).trapped
    assert len(mon.samples) == 0            # pencere sıfırlandı


def test_window_restarts_after_hold():
    mon = ProgressMonitor(window_sec=6.0)
    t = _feed(mon, [(0.0, 0.0)] * 10)
    mon.evaluate(t, 'hold')                  # sıfırlar
    mon.add(t + 0.5, 0.0, 0.0)
    assert not mon.evaluate(t + 0.5, 'navigating').trapped   # yeni pencere dolmadı


def test_no_trap_near_goal():
    mon = ProgressMonitor(goal_exempt_radius=0.5)
    t = _feed(mon, [(0.0, 0.0)] * 20)
    assert not mon.evaluate(t, 'navigating', goal_distance=0.3).trapped


def test_rearm_suppresses_repeated_triggers():
    mon = ProgressMonitor(window_sec=6.0, rearm_sec=6.0)
    t = _feed(mon, [(0.0, 0.0)] * 13)
    assert mon.evaluate(t, 'navigating').trapped
    t2 = _feed(mon, [(0.0, 0.0)] * 13, t0=t + 0.5)
    assert t2 - t > 6.0
    # rearm bitti ama pencere tetikten sonra yeniden doldu -> yeniden tetiklenir
    assert mon.evaluate(t2, 'navigating').trapped
    assert not mon.evaluate(t2 + 0.5, 'navigating').trapped


# ========================================================== öncelik kuralı
def test_right_of_way_priority_then_alphabetical():
    assert has_right_of_way('amr_2', 5, 'amr_1', 1)
    assert not has_right_of_way('amr_1', 1, 'amr_2', 5)
    assert has_right_of_way('amr_1', 0, 'amr_2', 0)
    assert not has_right_of_way('amr_2', 0, 'amr_1', 0)


def test_right_of_way_is_antisymmetric():
    for pa, pb in [(0, 0), (1, 0), (0, 3)]:
        assert has_right_of_way('amr_1', pa, 'amr_2', pb) != \
            has_right_of_way('amr_2', pb, 'amr_1', pa)


# ================================================================== çatışma
def test_conflict_hysteresis():
    ct = ConflictTracker(1.8, 2.2)
    assert ct.update('amr_2', 0, 'amr_1', 0, 2.0, True) is None
    assert ct.update('amr_2', 0, 'amr_1', 0, 1.7, True) == 'CONFLICT'
    assert ct.engaged['amr_1'] is False and ct.yielding_to() == ['amr_1']
    assert ct.update('amr_2', 0, 'amr_1', 0, 2.0, True) is None      # histerezis
    assert ct.update('amr_2', 0, 'amr_1', 0, 2.3, True) == 'CLEAR'
    assert ct.yielding_to() == []


def test_conflict_requires_both_busy_and_clears_when_other_idle():
    ct = ConflictTracker()
    assert ct.update('amr_1', 0, 'amr_2', 0, 1.0, False) is None
    assert ct.update('amr_1', 0, 'amr_2', 0, 1.0, True) == 'CONFLICT'
    assert ct.engaged['amr_2'] is True
    assert ct.update('amr_1', 0, 'amr_2', 0, 1.0, False) == 'CLEAR'


def test_both_sides_agree_on_who_yields():
    a, b = ConflictTracker(), ConflictTracker()
    a.update('amr_1', 2, 'amr_2', 2, 1.5, True)
    b.update('amr_2', 2, 'amr_1', 2, 1.5, True)
    assert a.engaged['amr_2'] is True and b.engaged['amr_1'] is False


def test_invalid_hysteresis_rejected():
    with pytest.raises(ValueError):
        ConflictTracker(2.0, 1.5)


# ================================================================= geometri
def test_footprint_and_body_center():
    poly = footprint_polygon(0.0, 0.0, 0.0)
    assert (0.32, 0.16) in poly and (-0.07, -0.16) in poly
    cx, cy = body_center(1.0, 2.0, math.pi / 2)
    assert (cx, cy) == pytest.approx((1.0, 2.125))
    rot = footprint_polygon(0.0, 0.0, math.pi)
    assert min(p[0] for p in rot) == pytest.approx(-0.32)
    grown = footprint_polygon(0.0, 0.0, 0.0, margin=0.1)
    flat = [v for pt in sorted(grown) for v in pt]   # pytest 6 approx: düz liste
    assert flat == pytest.approx([-0.17, -0.26, -0.17, 0.26, 0.42, -0.26, 0.42, 0.26])


def test_point_in_polygon_and_intersection():
    poly = footprint_polygon(0.0, 0.0, 0.0)
    assert point_in_polygon(0.3, 0.0, poly)
    assert not point_in_polygon(0.4, 0.0, poly)
    # Kafa kafaya: merkezler 0.6 m (ön uçlar 0.32 + 0.32 > 0.6) -> çakışır
    assert convex_polygons_intersect(poly, footprint_polygon(0.6, 0.0, math.pi))
    assert not convex_polygons_intersect(poly, footprint_polygon(0.7, 0.0, math.pi))
    assert not convex_polygons_intersect(poly, footprint_polygon(0.0, 0.4, 0.0))


def test_disk_points_cover_radius():
    pts = disk_points(1.0, -1.0, 0.55, 0.05)
    dists = [math.hypot(x - 1.0, y + 1.0) for x, y in pts]
    assert max(dists) == pytest.approx(0.55, abs=1e-9)
    assert min(dists) == 0.0
    rim = [d for d in dists if abs(d - 0.55) < 1e-9]
    assert len(rim) >= int(2 * math.pi * 0.55 / 0.05)       # kenarda boşluk yok


# ============================================================ sanal engeller
def test_neighbor_disk_radius_expands_when_trapped():
    f = VirtualObstacleField(base_radius=0.55, trap_radius=0.85)
    nb = [(3.0, 0.0, math.pi)]
    c = body_center(3.0, 0.0, math.pi)

    def rmax(pts):
        return max(math.hypot(x - c[0], y - c[1]) for x, y in pts)
    assert rmax(f.points(0.0, None, nb, trapped=False)) == pytest.approx(0.55)
    assert rmax(f.points(0.0, None, nb, trapped=True)) == pytest.approx(0.85)


def test_yielding_peer_disk_not_expanded_when_trapped():
    f = VirtualObstacleField(base_radius=0.55, trap_radius=0.85)
    nbs = [(3.0, 0.0, math.pi), (0.0, 3.0, 0.0)]
    pts = f.points(0.0, None, nbs, trapped=True, peer_yielding=[True, False])
    c1, c2 = body_center(*nbs[0]), body_center(*nbs[1])
    r1 = max(math.hypot(x - c1[0], y - c1[1]) for x, y in pts if x > 1.5)
    r2 = max(math.hypot(x - c2[0], y - c2[1]) for x, y in pts if y > 1.5)
    assert r1 == pytest.approx(0.55) and r2 == pytest.approx(0.85)


def test_prototype_default_radii_cover_body():
    f = VirtualObstacleField()
    half_diag = math.hypot(0.32 - BODY_CENTER_OFFSET, 0.16)
    assert half_diag == pytest.approx(0.2522, abs=1e-4)
    assert f.base_radius > half_diag and f.trap_radius > f.base_radius
    assert (f.base_radius, f.trap_radius) == pytest.approx((0.28, 0.42))


def test_pose_margin_is_added_to_both_radii():
    f = VirtualObstacleField(base_radius=0.55, trap_radius=0.85, pose_margin=0.2)
    assert (f.base_radius, f.trap_radius) == pytest.approx((0.75, 1.05))


def test_points_inside_own_footprint_are_removed():
    f = VirtualObstacleField(base_radius=0.55, own_margin=0.15)
    own = (0.0, 0.0, 0.0)
    pts = f.points(0.0, own, [(1.0, 0.0, math.pi)], trapped=False)
    grown = footprint_polygon(*own, margin=0.15)
    assert pts and not any(point_in_polygon(x, y, grown) for x, y in pts)


def test_trap_blob_expires_after_ttl():
    f = VirtualObstacleField(ttl=12.0)
    bx, by = f.trap_blob_center((0.0, 0.0, 0.0), ahead=1.3)
    assert (bx, by) == pytest.approx((1.3, 0.0))
    f.add_trap_blob(10.0, bx, by, 0.35)
    assert f.points(21.9, None, [], False)
    assert f.points(22.1, None, [], False) == []


# ========================================================= kenara çekilme
def _corridor_cost(x, y):
    """2.8 m koridor: y <= 0.1 ve y >= 2.9 raf (lethal), arası boş."""
    if y <= 0.1 or y >= 2.9:
        return 254
    return 0


def test_yield_candidates_right_first_and_geometry():
    c = yield_candidates((0.0, 0.0, 0.0), lateral=(0.8,), forward=0.3, yaw_offset=0.5)
    assert [n for n, *_ in c] == ['sağ 0.8 m', 'sol 0.8 m']
    _, x, y, yaw = c[0]
    assert (x, y, yaw) == pytest.approx((0.3, -0.8, -0.5))


def test_footprint_is_free_detects_walls():
    assert footprint_is_free(_corridor_cost, (5.0, 1.5, 0.0))
    assert not footprint_is_free(_corridor_cost, (5.0, 2.7, 0.0))   # üst kenar 2.96 (+pay)
    assert not footprint_is_free(lambda x, y: None, (0.0, 0.0, 0.0))  # harita dışı


def test_choose_yield_pose_in_corridor_avoids_shelf_and_winner():
    # amr_2 batıya bakıyor (y=1.5), amr_1 doğuya, gövde merkezleri ~1.8 m
    own = (6.0, 1.5, math.pi)
    other = (3.64, 1.5, 0.0)
    cand = choose_yield_pose(own, other, _corridor_cost)
    assert cand is not None
    name, x, y, yaw = cand
    assert footprint_is_free(_corridor_cost, (x, y, yaw))
    assert abs(y - 1.5) >= 0.5                       # gerçekten kenara
    oc, cc = body_center(*other), body_center(x, y, yaw)
    assert math.hypot(cc[0] - oc[0], cc[1] - oc[1]) >= 1.2


def test_choose_yield_pose_none_when_blocked():
    assert choose_yield_pose((0.0, 0.0, 0.0), None, lambda x, y: 254) is None


# ======================================================== hayalet iz temizliği
def test_clearing_tracker_clears_only_stale_cells_beyond_endpoint():
    ct = ClearingTracker(hold_sec=4.0, extend=0.1)
    assert ct.update(0.0, [(3.0, 0.0), (3.0, 1.0)], origin=(0.0, 0.0)) == []
    out = ct.update(1.0, [(3.0, 1.0)], origin=(0.0, 0.0))       # (3, 0) artık yok
    assert out == [pytest.approx((3.1, 0.0))]                   # ışın 0.1 m öteye uzatıldı


def test_clearing_tracker_forgets_after_hold():
    ct = ClearingTracker(hold_sec=4.0)
    ct.update(0.0, [(1.0, 1.0)], origin=(0.0, 0.0))
    assert len(ct.update(3.9, [], origin=(0.0, 0.0))) == 1
    assert ct.update(4.1, [], origin=(0.0, 0.0)) == []
    assert ct.last_seen == {}


def test_moving_disk_leaves_no_uncleared_cells():
    f = VirtualObstacleField(base_radius=0.55)
    ct = ClearingTracker(hold_sec=4.0)
    old = f.points(0.0, None, [(3.0, 0.0, 0.0)], False)
    ct.update(0.0, old, origin=(0.0, 0.0))
    new = f.points(1.0, None, [(5.0, 0.0, 0.0)], False)        # komşu 2 m ilerledi
    clear = ct.update(1.0, new, origin=(0.0, 0.0))
    new_keys = {ct._key(x, y) for x, y in new}
    stale = {ct._key(x, y) for x, y in old} - new_keys
    assert len(clear) == len(stale) > 0


# ============================================= koşullu disk genişletmesi (tez)
@pytest.mark.parametrize('trapped,yielding,expected', [
    (False, False, 0.75),     # normal seyir: R_base
    (True, False, 1.05),      # I_trap=1, komşu yol vermiyor: R_base + delta_R
    (True, True, 0.75),       # I_trap=1 ama komşu YIELD/HOLD: genişletme kapalı
    (False, True, 0.75),      # komşu yol veriyor, tuzak yok: R_base
])
def test_repulsive_radius_formula(trapped, yielding, expected):
    """R_rep = R_base + delta_R * I_trap * (1 - peer_yielding); R_base = 0.55 + 0.2 pay."""
    assert repulsive_radius(0.75, 0.30, trapped, yielding) == pytest.approx(expected)


def test_yielding_peer_keeps_base_ring_with_pose_margin():
    f = VirtualObstacleField(base_radius=0.55, trap_radius=0.85, pose_margin=0.2)
    nbs = [(3.0, 0.0, math.pi), (0.0, 4.0, 0.0)]
    pts = f.points(0.0, None, nbs, trapped=True, peer_yielding=[True, False])
    c1, c2 = body_center(*nbs[0]), body_center(*nbs[1])
    r1 = max(math.hypot(x - c1[0], y - c1[1]) for x, y in pts if y < 2.0)
    r2 = max(math.hypot(x - c2[0], y - c2[1]) for x, y in pts if y > 2.0)
    assert r1 == pytest.approx(0.75)      # taban halka korunur, genişleme yok
    assert r2 == pytest.approx(1.05)      # yol vermeyen komşuda tam I_trap tepkisi


def test_trap_blob_unaffected_by_peer_yielding():
    """Komşusuz yerel minimumda tuzak engeli normal çalışır."""
    f = VirtualObstacleField(ttl=12.0)
    f.add_trap_blob(0.0, 1.3, 0.0, 0.35)
    pts = f.points(1.0, None, [], trapped=True)
    assert pts and max(math.hypot(x - 1.3, y) for x, y in pts) == pytest.approx(0.35)
