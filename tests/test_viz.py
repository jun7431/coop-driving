"""Figures: vehicle bodies are drawn with the dimensions of scenario.tex Sec. 2."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from coop.config import load_config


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


def test_whole_range_holds_the_close_up(tmp_path):
    """The box that marks the close-up lies inside the whole range in every frame."""
    from coop.viz import CLOSE_AHEAD, CLOSE_BEHIND, _view, load

    steps, cycles, metrics = load(_saved_run(tmp_path))
    scene = metrics["config"]["scene"]
    stride = round(metrics["config"]["planner"]["h"] / scene["dt_sim"])
    behind, ahead = _view(steps, scene, stride, len(cycles))
    assert behind >= CLOSE_BEHIND and ahead >= CLOSE_AHEAD


def test_decisions_timeline_has_a_row_per_fcp_candidate():
    from coop.viz import _label_rows

    cycles = [{"fallback": False, "decision": {"pair": ["K", "-2"]}}]
    assert _label_rows(cycles, 3) == ("L", "R", "K", "-3", "-2", "-1", "0", "+1", "+2", "+3")
    assert _label_rows(cycles, None) == ("L", "R", "K", "-2")     # config without fcp_j_max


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
