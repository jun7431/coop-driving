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
    from coop.viz import _driven_labels

    cycles = [{"fallback": False, "decision": {"pair": ["L", "0"]}},
              {"fallback": False, "kept_previous": True, "decision": {"pair": ["K", "+1"]}},
              {"fallback": False, "decision": {"pair": ["K", "0"]}},
              {"fallback": True, "decision": {"pair": None}},
              {"fallback": True}]
    assert _driven_labels(cycles, 0) == ["L", "L", "K", None, None]
    assert _driven_labels(cycles, 1) == ["0", "0", "0", None, None]


def test_vehicles_outside_the_view_are_named_with_distance_and_lane():
    from coop.viz import _outside

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane, "L_O": scene.L_O, "L_S": scene.L_S}
    steps = {"E": np.array([[50.0, 0.0, 0.0, 30.0]]), "O": np.array([[-40.0, scene.W_lane, 0.0, 35.0]]),
             "S": np.array([[400.0, 0.0, 0.0]])}
    assert _outside(steps, sizes, 0, -60.0, 230.0) == ["S 350 m ahead in lane 2"]
    assert _outside(steps, sizes, 0, 0.0, 500.0) == ["O 90 m behind in lane 1"]


def test_close_up_has_the_same_scale_along_and_across_the_road():
    """Bodies are drawn to scale in the close-up too, and the views do not overlap."""
    from coop.viz import CLOSE_AHEAD, CLOSE_BEHIND, ROAD_MARGIN, _layout

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane}
    for behind, ahead, rows in ((110.0, 180.0, 1), (40.0, 95.0, 2)):
        height, boxes = _layout(sizes, behind, ahead, rows)
        _, bottom, width, closeup = boxes["closeup"]
        assert width / (CLOSE_BEHIND + CLOSE_AHEAD) == pytest.approx(
            closeup / (3 * scene.W_lane + 2 * ROAD_MARGIN))
        road_top = boxes["road"][1] + boxes["road"][3]
        assert road_top < bottom and bottom + closeup < boxes["header"][1]
        assert boxes["header"][1] + boxes["header"][3] < height


def test_whole_range_holds_the_close_up(tmp_path):
    """The box that marks the close-up lies inside the whole range in every frame."""
    from coop.viz import CLOSE_AHEAD, CLOSE_BEHIND, _view, load

    steps, cycles, metrics = load(_saved_run(tmp_path))
    scene = metrics["config"]["scene"]
    stride = round(metrics["config"]["planner"]["h"] / scene["dt_sim"])
    behind, ahead = _view(steps, scene, stride, len(cycles))
    assert behind >= CLOSE_BEHIND and ahead >= CLOSE_AHEAD


def test_mode_badge_tells_FCP_OAP_and_Fallback_apart():
    """simulation.tex Sec. 1: each cycle a vehicle plans in FCP or OAP; once F is empty both
    vehicles are in Fallback Mode. The badge names the mode and differs in fill for each."""
    from coop.viz import COLORS, CRITICAL, SURFACE, _badge, _mode

    planning = {"fallback": False, "modes": {"E": "OAP", "O": "FCP"}}
    stopped = {"fallback": True}
    assert (_mode(planning, "E"), _mode(planning, "O")) == ("OAP", "FCP")
    assert (_mode(stopped, "E"), _mode(stopped, "O")) == ("Fallback", "Fallback")
    faces = {}
    for cycle, name in ((planning, "E"), (planning, "O"), (stopped, "E")):
        mode = _mode(cycle, name)
        text, style = _badge(mode, name, 0.3)
        assert mode.upper() in text.upper()
        faces[mode] = style["bbox"]["facecolor"]
    assert faces == {"OAP": COLORS["E"], "FCP": SURFACE, "Fallback": CRITICAL}


def test_header_names_the_mode_and_the_candidate_driven():
    """cooperative_decision_making.tex Sec. 1: FCP plans j = -3..3 (acceleration j > 0,
    constant speed j = 0, deceleration j < 0); OAP plans L, R, K. In Fallback no candidate is driven."""
    from coop.viz import MODE_NAMES, _driving, candidate_name

    planning = {"fallback": False}
    named = {"L": "left change", "R": "right change", "K": "keep lane", "0": "constant speed",
             "+1": "accelerate", "+3": "accelerate", "-1": "decelerate", "-3": "decelerate"}
    for label, name in named.items():
        assert candidate_name(label) == name
    for mode, label in (("OAP", "L"), ("FCP", "-2")):
        text = _driving(planning, mode, label)
        assert MODE_NAMES[mode] in text and f"{label} {candidate_name(label)}" in text
    assert _driving({"fallback": True}, "Fallback", None) == MODE_NAMES["Fallback"]


def test_decisions_timeline_has_a_row_per_fcp_candidate():
    from coop.viz import _label_rows

    cycles = [{"fallback": False, "decision": {"pair": ["K", "-2"]}}]
    assert _label_rows(cycles, 3) == ("L", "R", "K", "-3", "-2", "-1", "0", "+1", "+2", "+3")
    assert _label_rows(cycles, None) == ("L", "R", "K", "-2")     # config without fcp_j_max


def test_vehicles_beyond_the_close_up_are_named_at_its_edge():
    """A vehicle outside the close-up is named at the edge it is beyond, at its lateral
    position, with its distance from E."""
    from coop.viz import _edge_chips

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane, "L_O": scene.L_O, "L_S": scene.L_S}
    steps = {"E": np.array([[50.0, 0.0, 0.0, 30.0]]), "O": np.array([[-40.0, scene.W_lane, 0.0, 35.0]]),
             "S": np.array([[400.0, 0.0, 0.0]])}
    x0, x1 = 30.0, 110.0
    fig, ax = plt.subplots()
    try:
        ax.set_xlim(x0, x1)
        ax.set_ylim(-2 * scene.W_lane, 2 * scene.W_lane)
        _edge_chips(ax, steps, sizes, 0, x0, x1)
        chips = {chip.get_text().strip("\N{BLACK LEFT-POINTING TRIANGLE}\N{BLACK RIGHT-POINTING TRIANGLE} "):
                 chip.xy for chip in ax.texts}
    finally:
        plt.close(fig)
    assert chips == {"O 90 m behind E": (x0, scene.W_lane), "S 350 m ahead of E": (x1, 0.0)}


def test_candidate_labels_stay_in_the_close_up():
    """A candidate is labelled at its end point, or where it leaves the window at the right
    edge; a candidate that does not enter the window has no label."""
    from coop.viz import _chips

    x0, x1 = 0.0, 80.0
    along = np.linspace(0.0, 1.0, 11)
    ends_inside = np.column_stack((10.0 + 50.0 * along, np.zeros_like(along)))
    leaves = np.column_stack((10.0 + 140.0 * along, 3.6 * along))
    beyond = np.column_stack((100.0 + 50.0 * along, np.zeros_like(along)))
    behind = np.column_stack((-90.0 + 50.0 * along, np.zeros_like(along)))
    fig, ax = plt.subplots()
    try:
        ax.set_xlim(x0, x1)
        ax.set_ylim(-5.4, 5.4)
        _chips(ax, [(ends_inside, "K", "k", True), (leaves, "L", "k", False),
                    (beyond, "+1", "k", False), (behind, "-1", "k", False)])
        anchors = {label.get_text(): label.xy for label in ax.texts}
    finally:
        plt.close(fig)
    assert set(anchors) == {"K", "L"}
    np.testing.assert_allclose(anchors["K"], ends_inside[-1])
    np.testing.assert_allclose(anchors["L"], (x1, 3.6 * (x1 - 10.0) / 140.0))


def test_tint_mixes_a_colour_with_its_ground():
    """A candidate that is not selected is drawn in an opaque shade between its vehicle colour
    and the road colour."""
    from matplotlib.colors import to_rgb

    from coop.viz import COLORS, OTHER_TINT, ROAD, _tint

    color, ground = to_rgb(COLORS["E"]), to_rgb(ROAD)
    np.testing.assert_allclose(_tint(COLORS["E"], ROAD, 1.0), color)
    np.testing.assert_allclose(_tint(COLORS["E"], ROAD, 0.0), ground)
    shade = _tint(COLORS["E"], ROAD)
    assert 0.0 < OTHER_TINT < 1.0 and len(shade) == 3
    for mixed, c, g in zip(shade, color, ground):
        assert min(c, g) <= mixed <= max(c, g)


EXTRA_OBSTACLES = "scene.extra_obstacles=[{lane=3,D=60.0,v=20.0},{lane=1,D=-150.0,v=25.0}]"


def _steps_with_extras(scene):
    """One state of E, O, S and two extra obstacles: S1 in lane 3 near E, S2 in lane 1 far behind."""
    return {"E": np.array([[50.0, 0.0, 0.0, 30.0]]), "O": np.array([[40.0, scene.W_lane, 0.0, 35.0]]),
            "S": np.array([[90.0, 0.0, 0.0]]),
            "S_extra": np.array([[[100.0, -scene.W_lane, 20.0], [-150.0, scene.W_lane, 25.0]]])}


def test_extra_obstacles_are_drawn_as_bodies_of_the_size_of_S():
    """simulation.tex Sec. 2: every obstacle body is the L_S x W_S rectangle with psi = 0; the
    extra obstacles are drawn after E, O and S and named S1, S2, ..."""
    from coop.scene import Dimensions, body_corners, obstacle_names
    from coop.viz import _bodies

    scene = load_config().scene
    steps = _steps_with_extras(scene)
    sizes = {f"{key}_{name}": getattr(scene, f"{key}_{name}") for name in "EOS" for key in ("L", "W")}
    n_extra = steps["S_extra"].shape[1]
    fig, ax = plt.subplots()
    try:
        _bodies(ax, steps, sizes, 0)
        drawn = [patch.get_xy()[:4] for patch in ax.patches]
        names = [text.get_text() for text in ax.texts]
    finally:
        plt.close(fig)
    assert len(drawn) == 3 + n_extra
    assert names == ["E", "O", *obstacle_names(n_extra)]
    for corners, (p_x, p_y, _) in zip(drawn[3:], steps["S_extra"][0]):
        expected = body_corners(p_x, p_y, 0.0, Dimensions(scene.L_S, scene.W_S))
        np.testing.assert_allclose(corners, expected, atol=1e-12)


def test_extra_obstacles_outside_a_view_are_named_like_S():
    """An extra obstacle outside a view is named in the note of the whole range and at the edge
    of the close-up, with its distance from E; one inside the view is not."""
    from coop.viz import _edge_chips, _outside

    scene = load_config().scene
    sizes = {"W_lane": scene.W_lane, "L_O": scene.L_O, "L_S": scene.L_S}
    steps = _steps_with_extras(scene)
    x0, x1 = 30.0, 110.0
    assert _outside(steps, sizes, 0, x0, x1) == ["S2 200 m behind in lane 1"]
    fig, ax = plt.subplots()
    try:
        ax.set_xlim(x0, x1)
        ax.set_ylim(-2 * scene.W_lane, 2 * scene.W_lane)
        _edge_chips(ax, steps, sizes, 0, x0, x1)
        chips = {chip.get_text().strip("\N{BLACK LEFT-POINTING TRIANGLE}\N{BLACK RIGHT-POINTING TRIANGLE} "):
                 chip.xy for chip in ax.texts}
    finally:
        plt.close(fig)
    assert chips == {"S2 200 m behind E": (x0, scene.W_lane)}


def test_every_figure_is_written_for_a_run_with_extra_obstacles(tmp_path):
    """A run with extra obstacles saves their states, and every figure and animation is drawn from it."""
    from coop.simulation import run_simulation, save_outputs
    from coop.viz import load, render_all

    config = load_config(["scene.T_sim=0.3", EXTRA_OBSTACLES])
    save_outputs(run_simulation(config), tmp_path)
    render_all(tmp_path, gif=True)
    steps, _, _ = load(tmp_path)
    assert steps["S_extra"].shape[1] == len(config.scene.extra_obstacles)
    for name in ("scene.png", "states.png", "decisions.png", "compute_time.png", "episode.gif",
                 "candidates.gif"):
        assert (tmp_path / name).stat().st_size > 0
