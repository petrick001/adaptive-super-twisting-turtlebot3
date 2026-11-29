"""
Offline tests of the control law (no ROS, no robot): run with  python -m pytest -q tests

A simple plant (first-order velocity lags + unicycle kinematics) is driven by the controller from
ros2_ws/src/ast_tracker/ast_tracker/controller.py.  The tests check
  * the analytic reference derivatives against finite differences,
  * convergence onto the circle from 0.5 m outside (ST and AST),
  * robustness to the +20 % model error and to the reference jump of the paper scenario,
  * the qualitative claim of the paper: AST produces much smaller command chatter than ST.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "ros2_ws", "src", "ast_tracker"))
from ast_tracker.controller import SlidingController, Trajectory  # noqa: E402


def simulate(kind, mode, tau_true=0.12, scenario="paper", w_ref=0.15, dt=0.02, tau_nom=0.10):
    x = y = th = v = w = 0.0
    ctl = SlidingController(mode=mode, tau_v=tau_nom, tau_w=tau_nom)
    d = ctl.d
    tr = Trajectory(kind, x + d, y, th, w=w_ref)
    T = tr.period
    n = int(3 * T / dt)
    err, dv, last = [], [], 0.0
    for i in range(n):
        t = i * dt
        phase = 1 + int(t // T)
        paper = scenario == "paper"
        ref = tr.at(t, jumped=(paper and phase == 3))
        vc, wc, s, al, (px, py) = ctl.compute(x, y, th, v, w, ref, dt, tau_scale=1.2 if (paper and phase == 2) else 1.0)
        err.append((t, phase, math.hypot(px - ref[0], py - ref[1])))
        dv.append(abs(vc - last)); last = vc
        v += dt * (vc - v) / tau_true; w += dt * (wc - w) / tau_true
        x += dt * v * math.cos(th); y += dt * v * math.sin(th); th += dt * w
    return err, sum(dv) / len(dv), T


def rms(err, ph, skip=8.0):
    e = [e for t, p, e in err if p == ph and t - (ph - 1) * (err[-1][0] / 3) > skip]
    return math.sqrt(sum(a * a for a in e) / len(e))


def test_reference_derivatives_match_finite_differences():
    for kind in ("circle", "eight"):
        tr = Trajectory(kind, 0.12, 0.0, 0.3, w=0.15)
        h = 1e-4
        for t in (0.0, 7.3, 31.0, 80.0):
            a, b, c = tr.at(t - h), tr.at(t), tr.at(t + h)
            for k in (0, 1):                       # x, y
                vel = (c[k] - a[k]) / (2 * h)
                acc = (c[2 + k] - a[2 + k]) / (2 * h)
                assert abs(vel - b[2 + k]) < 1e-5
                assert abs(acc - b[4 + k]) < 1e-5


def test_circle_starts_half_a_metre_outside():
    tr = Trajectory("circle", 0.0, 0.0, 0.0)
    x0, y0 = tr.at(0.0)[:2]
    assert abs(math.hypot(x0 - 0.0, y0 - 0.0) - 0.5) < 1e-9          # first reference point is 0.5 m ahead
    assert abs(math.hypot(tr.cx - 0.0, tr.cy - 0.0) - 1.5) < 1e-9    # centre is R + gap = 1.5 m ahead


def test_st_and_ast_converge_on_the_circle():
    for mode in ("st", "ast"):
        err, chatter, T = simulate("circle", mode, scenario="plain")
        assert rms(err, 1) < 0.01 and rms(err, 2) < 0.005 and rms(err, 3) < 0.005, mode


def test_robust_to_model_error_and_jump():
    err, _, T = simulate("circle", "st", scenario="paper")
    assert rms(err, 2) < 0.01                                          # +20 % model error absorbed
    assert rms(err, 3) < 0.01                                          # recovered after the jump
    err, _, T = simulate("circle", "ast", scenario="paper")
    assert rms(err, 2) < 0.01
    assert rms(err, 3) < 0.03                                          # AST settles inside its band (about mu / lambda)


def test_ast_reduces_chatter():
    _, c_st, _ = simulate("circle", "st", scenario="plain")
    _, c_ast, _ = simulate("circle", "ast", scenario="plain")
    assert c_ast < c_st / 3


def test_figure_eight_is_tracked():
    err, _, _ = simulate("eight", "st", scenario="plain")
    assert rms(err, 2) < 0.01
    err, _, _ = simulate("eight", "ast", scenario="plain")
    assert rms(err, 2) < 0.025                                         # AST: guaranteed bound is about mu / lambda = 20 mm
