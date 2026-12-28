"""Draw-and-Drive planning core (extension E1): known answers, connections, fix, preview."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from racelab.controllers.base import NominalModel
from racelab.controllers.path_follower import FollowerParams, PosePredictor
from racelab.core.types import Command
from racelab.drawdrive.check import RED, check_path
from racelab.drawdrive.connect import connect_to_target, dubins, join_to_path, trace
from racelab.drawdrive.fix import MAX_USEFUL_SHIFT, fix_path
from racelab.drawdrive.limits import CarLimits
from racelab.drawdrive.path import STROKE_SIGMA_M, PathPlan, Pose, distance_to, largest_shift, smooth
from racelab.drawdrive.preview import preview
from racelab.simulation.vehicle import Vehicle

CAR = CarLimits.load()
AREA = (3.0, 2.0)          # large: only the rule under test matters
MID = Pose(1.5, 1.0, 0.0)


def arc(r: float, left: bool, turn_deg: float = 120.0, start: Pose = MID) -> np.ndarray:
    return trace(start, [(1 if left else -1, r * math.radians(turn_deg))], r, r)


def names(rep, severity=None):
    return {c.name for c in rep.problems() if severity in (None, c.severity)}


# ---------------------------------------------------------------- path
def test_smoothing_keeps_the_end_points_and_length_of_a_line():
    p = np.stack([np.linspace(0, 1, 201), np.zeros(201)], axis=1)
    q = smooth(p, 0.03)
    assert np.allclose(q, p, atol=1e-9)


def test_curvature_sign_and_value():
    assert PathPlan(arc(0.3, left=True)).curvature.mean() == pytest.approx(1 / 0.3, rel=0.01)
    assert PathPlan(arc(0.3, left=False)).curvature.mean() == pytest.approx(-1 / 0.3, rel=0.01)


@pytest.mark.parametrize("pts", [[[0, 0]], [[0, 0], [0, 0]], [[0, 0], [float("nan"), 1]]])
def test_degenerate_paths_are_rejected(pts):
    with pytest.raises(ValueError):
        PathPlan.from_points(np.array(pts, float))


# ---------------------------------------------------------------- limits
@pytest.mark.parametrize("left", [True, False])
@pytest.mark.parametrize("v", [0.12, 0.15])
def test_minimum_radius_equals_the_simulated_steady_circle(left, v):
    """Acceptance: within 3 % of the vehicle model's own full-lock circle."""
    vp = CAR.vehicle
    veh, thr = Vehicle(vp), NominalModel.from_vehicle(vp).throttle_for(v, 1.0)
    veh.reset(0, 0, 0)
    pts = []
    for i in range(16_000):
        veh.command(Command(-1.0 if left else 1.0, thr))
        st = veh.step(0.002)
        if i > 4000:
            pts.append((st.x, st.y))
    p = np.array(pts)
    r = 0.5 * (p[:, 0].max() - p[:, 0].min())
    assert r == pytest.approx(CAR.min_radius(left, st.v), rel=0.03)


def test_radius_uses_understeer_unlike_the_track_studio_check():
    from racelab.track_studio.feasibility import FeasibilityLimits
    lim = FeasibilityLimits.from_vehicle(CAR.vehicle)
    assert CAR.min_radius(True) > 1.3 * lim.min_radius_left      # D-067: 0.187 m against 0.128 m
    assert CAR.min_radius(True, 0.2) > CAR.min_radius(True, 0.12)


# ---------------------------------------------------------------- known answers
@pytest.mark.parametrize("left", [True, False])
@pytest.mark.parametrize("factor, verdict", [(1.25, "green"), (1.15, "yellow"), (1.03, "yellow"), (0.95, "red"), (0.5, "red")])
def test_steady_turn_verdicts(left, factor, verdict):
    rep = check_path(PathPlan(arc(factor * CAR.min_radius(left), left, turn_deg=170)), CAR, area=AREA)
    assert rep.verdict == verdict
    if verdict != "green":
        assert names(rep) == {"turn_left" if left else "turn_right"}
        msg = rep.problems()[0].message
        assert ("Left" if left else "Right") in msg and "cm" in msg


def test_a_radius_can_be_fine_to_the_right_and_impossible_to_the_left():
    assert check_path(PathPlan(arc(0.12, left=False)), CAR, area=AREA).verdict == "green"
    assert check_path(PathPlan(arc(0.12, left=True)), CAR, area=AREA).verdict == "red"


def test_sudden_s_bend_is_red_and_the_same_bend_with_road_between_is_not():
    rl, rr = 1.25 * CAR.min_radius(True), 1.25 * CAR.min_radius(False)
    def s_bend(straight, sigma):
        return PathPlan.from_points(trace(MID, [(-1, 0.15), (0, straight), (1, 0.25)], rl, rr), sigma)
    rep = check_path(s_bend(0.0, 0.003), CAR, area=AREA)
    assert rep.verdict == "red" and names(rep) == {"steering_change"}
    assert check_path(s_bend(0.10, 0.025), CAR, area=AREA).verdict == "green"


def test_body_over_the_edge_while_the_path_is_inside():
    h = CAR.vehicle.width / 2
    def along_the_edge(y):
        return PathPlan.from_points(np.array([[0.3, y], [1.2, y]]))
    for y, verdict in ((h - 0.004, "red"), (h + 0.010, "yellow"), (h + 0.025, "green")):
        rep = check_path(along_the_edge(y), CAR, area=AREA)
        assert rep.verdict == verdict
        assert names(rep) == (set() if verdict == "green" else {"body_room"})


def test_front_corner_swings_out_in_a_turn():
    """Half the car width is not enough clearance in a tight turn (D-067)."""
    r = 1.25 * CAR.min_radius(False)
    p = PathPlan(arc(r, left=False, turn_deg=180, start=Pose(1.0, 1.0, 0.0)))
    width = float(p.xy[:, 0].max()) + CAR.vehicle.width / 2 + 0.003      # room for half the width only
    assert "body_room" in names(check_path(p, CAR, area=(width, 2.0)), "error")


@pytest.mark.parametrize("dx, dyaw, ok", [(0.0, 0.0, True), (0.012, 8.0, True), (0.03, 0.0, False), (0.0, 20.0, False)])
def test_start_must_match_the_car(dx, dyaw, ok):
    p = PathPlan.from_points(np.array([[1.0, 1.0], [2.0, 1.0]]))
    rep = check_path(p, CAR, Pose(1.0 - dx, 1.0, math.radians(dyaw)), AREA)
    assert ("start" not in names(rep)) == ok


def test_too_short_path_is_red():
    assert "length" in names(check_path(PathPlan.from_points(np.array([[1, 1], [1.05, 1]])), CAR, area=AREA), "error")


def test_faster_cap_is_quicker_but_slows_down_in_turns():
    p = PathPlan.from_points(trace(MID, [(0, 0.5), (-1, 0.15), (0, 0.5)], 0.3, 0.11), 0.02)
    slow, fast = check_path(p, CAR, area=AREA, v_cap=0.12), check_path(p, CAR, area=AREA, v_cap=0.20)
    assert fast.time_s < slow.time_s
    assert fast.speed.max() > 0.17
    assert fast.speed[np.argmin(p.curvature)] < 0.15
    assert fast.speed[0] == 0 and fast.speed[-1] == 0


# ---------------------------------------------------------------- connections
def test_every_dubins_word_ends_at_the_goal():
    rng = np.random.default_rng(1)
    for _ in range(100):
        a, b = (Pose(*rng.uniform(-1, 1, 2), rng.uniform(-3, 3)) for _ in range(2))
        words = dubins(a, b, 0.25, 0.10)
        assert words
        for ln, segs in words:
            q = PathPlan(trace(a, segs, 0.25, 0.10, ds=0.002))
            assert np.allclose(q.xy[-1], [b.x, b.y], atol=1e-6)
            assert abs(math.remainder(q.heading[-1] - b.yaw, 2 * math.pi)) < 0.03


def test_target_behind_the_car_uses_a_right_turn():
    rep = connect_to_target(MID, 1.2, 1.0, CAR, AREA)
    assert rep.verdict == "green"
    assert -rep.plan.curvature.min() > 1.5 * max(0.0, rep.plan.curvature.max())
    assert np.allclose(rep.plan.xy[-1], [1.2, 1.0], atol=0.002)


def test_target_needing_a_drive_forward_first():
    """Left of a car that stands close to the left end: only possible after driving ahead."""
    rep = connect_to_target(Pose(0.12, 0.4, 0.0), 0.12, 0.7, CAR, (1.5, 0.8))
    assert rep is not None and rep.verdict != "red"


def test_unreachable_target_gives_none():
    assert connect_to_target(Pose(0.2, 0.2, 0.0), 0.2, 0.35, CAR, (0.4, 0.4)) is None


def test_drawing_from_the_nose_with_a_wrong_angle_is_joined():
    start = Pose(0.5, 1.0, 0.0)
    drawn = PathPlan.from_points(np.array([[0.56, 1.01], [1.0, 1.15], [1.8, 1.2]]), STROKE_SIGMA_M)
    plan, ln = join_to_path(start, drawn, CAR, AREA)
    rep = check_path(plan, CAR, start, AREA)
    assert ln > 0 and rep.verdict == "green"
    assert distance_to(plan.xy[plan.s > ln + 0.1], drawn.xy).max() < 0.005     # the drawing itself is kept


# ---------------------------------------------------------------- fix
def test_fix_turns_a_sharp_corner_into_a_drivable_path():
    start = Pose(0.5, 0.8, 0.0)
    corner = PathPlan.from_points(np.array([[0.5, 0.8], [1.2, 0.8], [1.2, 1.5]]), STROKE_SIGMA_M)
    assert check_path(corner, CAR, start, AREA).verdict == "red"
    f = fix_path(corner, CAR, start, AREA)
    assert f.report.verdict == "green" and 0 < f.shift_m <= MAX_USEFUL_SHIFT
    assert f.shift_m == pytest.approx(largest_shift(f.report.plan.xy, corner.xy))


def test_fix_moves_a_path_back_onto_the_area():
    start, area = Pose(0.15, 0.4, 0.0), (1.5, 0.8)
    x = np.linspace(0.15, 1.3, 200)
    bulge = PathPlan.from_points(np.stack([x, 0.4 - 0.40 * np.exp(-((x - 0.8) / 0.16) ** 2)], axis=1))
    assert "body_room" in names(check_path(bulge, CAR, start, area), "error")
    f = fix_path(bulge, CAR, start, area)
    assert f.report is not None and f.report.verdict != "red"


def test_fix_says_why_when_there_is_no_room():
    start, area = Pose(0.1, 0.1, 0.0), (0.4, 0.4)
    u = PathPlan.from_points(np.array([[0.1, 0.1], [0.3, 0.1], [0.3, 0.3], [0.1, 0.3]]), STROKE_SIGMA_M)
    f = fix_path(u, CAR, start, area)
    assert f.report is None and len(f.message) > 20


# ---------------------------------------------------------------- simulated drive
def test_preview_confirms_a_green_path_and_reports_time():
    rep = connect_to_target(Pose(0.12, 0.4, 0.0), 1.2, 0.2, CAR, (1.5, 0.8))
    pv = preview(rep, CAR, Pose(0.12, 0.4, 0.0), (1.5, 0.8))
    assert rep.verdict == "green" and pv.nominal.ok(CAR)
    assert pv.nominal.max_error_m < 0.015
    assert pv.time_range_s[0] <= pv.nominal.time_s <= pv.time_range_s[1]
    assert abs(pv.nominal.time_s - rep.time_s) < 1.5


def test_preview_can_only_make_the_verdict_stricter():
    tight = PathPlan(arc(0.6 * CAR.min_radius(True), left=True, turn_deg=170))
    rep = check_path(tight, CAR, MID, AREA)
    assert rep.verdict == "red"
    preview(rep, CAR, MID, AREA)
    assert rep.verdict == "red" and "simulated_drive" in names(rep, "error")      # and it really fails


def test_simulated_drive_catches_what_geometry_accepts():
    """A path whose start is pushed against the edge: the geometry is yellow, some drives leave."""
    start, area = Pose(0.2, 0.0175, 0.0), (1.5, 0.8)
    rep = check_path(PathPlan.from_points(np.array([[0.2, 0.0175], [1.2, 0.0175]])), CAR, start, area)
    assert rep.verdict == "yellow"
    pv = preview(rep, CAR, start, area)
    assert any(not d.ok(CAR) for d in pv.varied) and rep.verdict != "green"


def test_a_path_that_crosses_itself_is_followed_in_order():
    r = 1.3 * CAR.min_radius(False)
    p = PathPlan.from_points(trace(MID, [(0, 0.3), (-1, 1.5 * math.pi * r), (0, 0.4)], r, r), 0.02)
    rep = check_path(p, CAR, MID, AREA)
    pv = preview(rep, CAR, MID, AREA)
    assert rep.verdict == "green" and pv.nominal.end_error_m < 0.02


def test_predictor_matches_the_vehicle_model():
    """Moving an old pose forward with the sent commands lands where the car really is."""
    vp = CAR.vehicle
    m = NominalModel.from_vehicle(vp, 0.0)
    pred = PosePredictor(m, FollowerParams(steer_lag_s=vp.steer_tau, actuator_latency_s=vp.actuator_latency))
    veh = Vehicle(vp)
    veh.reset(0, 0, 0)
    log = []
    worst = 0.0
    for i in range(120):
        t = 0.035 * i
        cmd = Command(math.sin(2.0 * t), m.throttle_for(0.12))
        veh.command(cmd)
        pred.note(t, cmd)
        for _ in range(7):
            veh.step(0.005)
        st = veh.state
        log.append((t + 0.035, st.x, st.y, st.yaw, st.v))
        if i > 40:
            a, b = log[-9], log[-1]
            x, y, _ = pred.predict(a[1], a[2], a[3], a[4], a[0], b[0])
            worst = max(worst, math.hypot(x - b[1], y - b[2]))
    assert worst < 0.004


def test_predictor_knows_that_the_car_is_setting_off():
    """The measured speed is a late mean; the commands already tell that the car moves (E3)."""
    vp = CAR.vehicle
    m = NominalModel.from_vehicle(vp, 0.0)
    pred = PosePredictor(m, FollowerParams(steer_lag_s=vp.steer_tau, actuator_latency_s=vp.actuator_latency))
    veh = Vehicle(vp)
    veh.reset(0, 0, 0)
    log, worst, lazy = [(0.0, 0.0, 0.0, 0.0)], 0.0, 0.0
    for i in range(60):
        t = 0.035 * i
        cmd = Command(0.5, m.throttle_for(0.12) if t > 0.3 else 0.0)
        veh.command(cmd)
        pred.note(t, cmd)
        for _ in range(7):
            veh.step(0.005)
        log.append((t + 0.035, veh.state.x, veh.state.y, veh.state.yaw))
        if i > 14:
            a, a0, b = log[-9], log[max(0, len(log) - 16)], log[-1]
            v = math.hypot(a[1] - a0[1], a[2] - a0[2]) / max(1e-6, a[0] - a0[0])
            x, y, _ = pred.predict(a[1], a[2], a[3], v, a[0], b[0])
            worst = max(worst, math.hypot(x - b[1], y - b[2]))
            lazy = max(lazy, math.hypot(a[1] + v * 0.28 * math.cos(a[3]) - b[1], a[2] + v * 0.28 * math.sin(a[3]) - b[2]))
    assert worst < 0.007 < 0.014 < lazy


def test_profile_carries_the_measured_lag_and_rejects_unknown_keys(tmp_path):
    assert CAR.vehicle.steer_tau == pytest.approx(0.20)
    from racelab.profile import ROOT
    d = json.loads((ROOT / "configs/profiles/draw_drive.json").read_text(encoding="utf-8"))
    d["draw_drive"]["typo"] = 1
    (tmp_path / "p.json").write_text(json.dumps(d))
    with pytest.raises(ValueError, match="typo"):
        CarLimits.load(tmp_path / "p.json")


@pytest.mark.parametrize("seed", range(6))
def test_random_drawings_never_show_a_false_green(seed):
    """Small version of scripts/draw_eval.py: green means an independent drive also succeeds."""
    import sys
    from racelab.profile import ROOT
    sys.path.insert(0, str(ROOT / "scripts"))
    from draw_eval import random_drawing

    from racelab.drawdrive.preview import Variation, simulate
    rng = np.random.default_rng(700 + seed)
    area = CAR.params.area_m
    for _ in range(4):
        start, pts = random_drawing(rng, area)
        s = PathPlan.from_points(pts, STROKE_SIGMA_M)
        j = join_to_path(start, s, CAR, area)
        rep = check_path(j[0] if j else s, CAR, start, area)
        if rep.verdict_level < RED:
            preview(rep, CAR, start, area)
        if rep.verdict == "green":
            assert simulate(rep, CAR, start, area, Variation(), seed=99, dt=0.0025).ok(CAR)
