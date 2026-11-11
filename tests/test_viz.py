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
