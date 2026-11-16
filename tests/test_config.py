"""Config loader of the docs/-based planner: defaults from docs/ and rejection rules."""
import tomllib

import pytest

from coop.config import DEFAULT_CONFIG, load_config


def test_defaults_match_docs():
    config = load_config()
    scene, planner, selection = config.scene, config.planner, config.selection
    # scenario.tex Sec. 2
    assert (scene.v0_E, scene.D_O, scene.v0_O, scene.D_obs, scene.v_obs) == (30, 100, 35, 400, 0)
    assert (scene.W_lane, scene.L_E, scene.W_E, scene.T_sim) == (3.6, 5, 2, 15)
    assert [scene.lane_center(n) for n in (1, 2, 3)] == [3.6, 0.0, -3.6]
    # simulation.tex Sec. 1 and 3
    assert (scene.dt_sim, planner.h, planner.N) == (0.01, 0.1, 50)
    assert scene.v_max == planner.v_x_max == 40
    assert (planner.a_x_max, planner.a_x_soft, planner.k_target) == (6, 2, 30)
    assert (planner.d_2, selection.m_y, selection.m_x, planner.d_safe) == (2.5, 0.5, 10, 15)
    # controller.tex Sec. 1
    ctrl, vehicle = config.controller, config.vehicle
    assert (ctrl.accel_scale, ctrl.delta_max, vehicle.wheelbase, vehicle.l_r, ctrl.a_y_lim) == (6, 0.5, 2.8, 1.4, 3)


@pytest.mark.parametrize("override", [
    "scene.unknown=1",          # unknown key
    "nosuch.v0_E=1",            # unknown table
    "scene.v0_E",               # no value
    "scene.v0_E=fast",          # not TOML
    "scene.v0_E=\"30\"",        # wrong type
    "scene.lane_E=4",           # outside lanes 1..3
    "scene.v0_E=50",            # above v_max
    "planner.k_target=50",      # k_target must be < N
    "planner.k_target=1.5",     # integer required
    "planner.a_x_soft=7",       # soft above hard bound
    "planner.h=0.105",          # not a multiple of dt_sim
    "solver.name=\"NOPE\"",     # solver not installed
    "solver.accept_inaccurate=1",
    "cost.r_a=-1",
    "controller.curv_scale=0.25",   # removed with the curvature-input model
    "controller.delta_max=1.6",     # tan(delta) must stay finite
    "controller.delta_max=0",
    "controller.pp_min_segment=-0.001",
    "vehicle.wheelbase=0",
    "vehicle.l_r=-0.1",
])
def test_invalid_values_are_rejected(override):
    with pytest.raises(ValueError):
        load_config([override])


def test_unknown_and_missing_keys_in_file_are_rejected(tmp_path):
    text = DEFAULT_CONFIG.read_text()
    extra = tmp_path / "extra.toml"
    extra.write_text(text + "\n[extra]\nx = 1\n")
    with pytest.raises(ValueError, match="unknown tables"):
        load_config(config_path=extra)
    missing = tmp_path / "missing.toml"
    missing.write_text(text.replace("T_term = 1.0", ""))
    with pytest.raises(ValueError, match="missing keys"):
        load_config(config_path=missing)


def test_override_applies():
    assert load_config(["cost.w_l=2.5"]).cost.w_l == 2.5


def test_loaded_values_equal_file_values():
    """No default is dropped, renamed or altered between the TOML file and the loader."""
    values = tomllib.loads(DEFAULT_CONFIG.read_text())
    assert load_config().to_dict() == values
