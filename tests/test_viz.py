"""Figures: vehicle bodies are drawn with the dimensions of scenario.tex Sec. 2."""
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pytest

from coop.config import load_config
from coop.viz import _body


@pytest.mark.parametrize("psi", [0.0, 0.05, -0.3])
def test_body_is_the_L_by_W_rectangle_rotated_by_psi(psi):
    """simulation.tex Sec. 2: a body is the L x W rectangle centred at (p_x, p_y), rotated by psi."""
    scene = load_config().scene
    fig, ax = plt.subplots()
    try:
        _body(ax, 10.0, 3.6, psi, scene.L_E, scene.W_E, "k", "E")
        corners = ax.patches[0].get_xy()[:4]
    finally:
        plt.close(fig)
    np.testing.assert_allclose(corners.mean(axis=0), [10.0, 3.6], atol=1e-12)
    sides = np.linalg.norm(np.diff(np.vstack((corners, corners[:1])), axis=0), axis=1)
    np.testing.assert_allclose(sorted(sides), [scene.W_E, scene.W_E, scene.L_E, scene.L_E])
    long_side = max((corners[(i + 1) % 4] - corners[i] for i in range(4)), key=np.linalg.norm)
    heading = math.atan2(long_side[1], long_side[0])
    assert math.isclose(math.remainder(heading - psi, math.pi), 0.0, abs_tol=1e-12)


def _saved_run(tmp_path):
    from coop.simulation import run_simulation, save_outputs

    save_outputs(run_simulation(load_config(["scene.T_sim=0.3"])), tmp_path)
    return tmp_path


def test_bodies_are_L_by_W_rectangles_on_any_axes():
    """simulation.tex Sec. 2: the bodies of E, O and S are L x W rectangles in axis units
    (psi = 0 for S), also on axes whose scales differ (the overview of the animations)."""
    from coop.scene import Dimensions, body_corners
    from coop.viz import _bodies

    scene = load_config().scene
    steps = {"E": np.array([[10.0, 0.0, 0.05, 30.0]]), "O": np.array([[-40.0, 3.6, -0.02, 35.0]]),
             "S": np.array([[80.0, 0.0, 0.0]])}
    sizes = {f"{key}_{name}": getattr(scene, f"{key}_{name}") for name in "EOS" for key in ("L", "W")}
    fig, ax = plt.subplots()
    try:
        ax.set_aspect("auto")
        _bodies(ax, steps, sizes, 0)
        drawn = [patch.get_xy()[:4] for patch in ax.patches]
    finally:
        plt.close(fig)
    assert len(drawn) == 3
    for corners, name in zip(drawn, "EOS"):
        p_x, p_y = steps[name][0, :2]
        psi = 0.0 if name == "S" else steps[name][0, 2]
        expected = body_corners(p_x, p_y, psi, Dimensions(sizes[f"L_{name}"], sizes[f"W_{name}"]))
        np.testing.assert_allclose(corners, expected, atol=1e-12)


def test_animations_have_one_frame_per_planning_cycle(tmp_path):
    """simulation.tex Sec. 1: one planning cycle per T_plan; each animation shows every cycle once."""
    import json

    from PIL import Image

    from coop.viz import render_candidates_gif, render_gif

    out = _saved_run(tmp_path)
    cycles = json.loads((out / "cycles.json").read_text())
    render_gif(out)
    render_candidates_gif(out)
    for name in ("episode.gif", "candidates.gif"):
        with Image.open(out / name) as image:
            assert image.n_frames == len(cycles)


def test_top_view_has_the_same_scale_along_and_across_the_road():
    """Bodies are drawn to scale: one metre takes the same length on both axes of the top view."""
    from coop.viz import ROAD_MARGIN, _layout

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane}
    for behind, ahead, rows in ((110.0, 180.0, 1), (40.0, 95.0, 2)):
        height, boxes = _layout(sizes, behind, ahead, rows)
        _, bottom, width, road = boxes["road"]
        assert width / (behind + ahead) == pytest.approx(road / (3 * scene.W_lane + 2 * ROAD_MARGIN))
        assert 0.0 < bottom and bottom + road < height


def test_view_holds_both_vehicles_and_every_drawn_trajectory(tmp_path):
    """The window of the top view is the same in every frame and nothing drawn leaves it."""
    from coop.viz import _view, load

    steps, cycles, metrics = load(_saved_run(tmp_path))
    scene = metrics["config"]["scene"]
    stride = round(metrics["config"]["planner"]["h"] / scene["dt_sim"])
    behind, ahead = _view(steps, scene, stride, len(cycles))
    for k in range(len(cycles)):
        x_E = steps["E"][k * stride, 0]
        drawn = np.r_[steps["planned"][k, ..., 0].ravel(), steps["candidates"][k, ..., 0].ravel()]
        drawn = drawn[np.isfinite(drawn)]
        for name in ("E", "O"):
            x, half = steps[name][k * stride, 0], scene[f"L_{name}"] / 2
            drawn = np.r_[drawn, x - half, x + half]
        assert x_E - behind <= drawn.min() and drawn.max() <= x_E + ahead


def test_timeline_labels_follow_kept_and_fallback_cycles():
    """A cycle that keeps the previous pair still drives it; a Fallback cycle drives no candidate."""
    from coop.viz import _driven_labels, _runs

    cycles = [{"fallback": False, "decision": {"pair": ["L", "C"]}},
              {"fallback": False, "kept_previous": True, "decision": {"pair": ["K", "A"]}},
              {"fallback": False, "decision": {"pair": ["K", "C"]}},
              {"fallback": True, "decision": {"pair": None}},
              {"fallback": True}]
    assert _driven_labels(cycles, 0) == ["L", "L", "K", None, None]
    assert _driven_labels(cycles, 1) == ["C", "C", "C", None, None]
    assert list(_runs(_driven_labels(cycles, 0))) == [(0, 1, "L"), (2, 2, "K"), (3, 4, None)]


def test_vehicles_outside_the_view_are_named_with_distance_and_lane():
    from coop.viz import _outside

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane, "L_O": scene.L_O, "L_S": scene.L_S}
    steps = {"E": np.array([[50.0, 0.0, 0.0, 30.0]]), "O": np.array([[-40.0, scene.W_lane, 0.0, 35.0]]),
             "S": np.array([[400.0, 0.0, 0.0]])}
    assert _outside(steps, sizes, 0, -60.0, 230.0) == ["S 350 m ahead in lane 2"]
    assert _outside(steps, sizes, 0, 0.0, 500.0) == ["O 90 m behind in lane 1"]
