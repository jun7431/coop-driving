"""Config loader of the docs/-based planner: defaults from docs/ and rejection rules."""
import tomllib

import pytest

from coop.config import DEFAULT_CONFIG, load_config


def test_defaults_match_docs():
    config = load_config()
    scene, planner, selection = config.scene, config.planner, config.selection
    # scenario.tex Sec. 2
    assert (scene.v0_E, scene.D_O, scene.v0_O, scene.D_obs, scene.v_obs) == (30, 100, 35, 400, 0)
    assert (scene.W_lane, scene.L_E, scene.W_E, scene.T_sim) == (3.6, 5, 2, 12)
    assert [scene.lane_center(n) for n in (1, 2, 3)] == [3.6, 0.0, -3.6]
    # simulation.tex Sec. 1 and 3
    assert (scene.dt_sim, planner.h, planner.N) == (0.01, 0.1, 100)
    assert scene.v_max == planner.v_x_max == 40
    assert (planner.a_x_max, planner.a_x_soft, planner.k_target) == (6, 2, 30)
    assert (planner.d_2, selection.m_y, selection.m_x, planner.d_safe) == (2.75, 0.75, 30, 15)
    assert planner.d_x_margin == 30
    assert planner.delta_lane == 0.8
    # non_communicating_decision_making.tex Sec. 4: continuation is the default behaviour
    assert planner.continuation is True
    # T_y^max = N h and dT_y = h are derived, not config keys
    assert (planner.T_y_min, planner.T_y_max, planner.delta_T_y) == (1, 10, 0.1)
    # fcp.tex Sec. 1: j = -3..3, delta_v = 3 m/s
    assert (planner.fcp_j_max, planner.delta_v) == (3, 3)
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
    "planner.k_target=100",     # k_target must be < N
    "planner.k_target=1.5",     # integer required
    "planner.a_x_soft=7",       # soft above hard bound
    "planner.h=0.105",          # not a multiple of dt_sim
    "solver.name=\"NOPE\"",     # solver not installed
    "solver.accept_inaccurate=1",
    "cost.r_a=-1",
    "controller.curv_scale=0.25",   # removed with the curvature-input model
    "controller.delta_max=1.6",     # tan(delta) must stay finite
    "controller.delta_max=0",
    "vehicle.wheelbase=0",
    "planner.window_tol=0",
    "planner.window_tol=-1e-5",
    "vehicle.l_r=-0.1",
    "planner.delta_v_A=3.0",        # replaced by planner.delta_v
    "planner.delta_v=0",
    "planner.fcp_j_max=0",
    "planner.fcp_j_max=1.5",        # integer required
    "planner.delta_lane=0",
    "planner.delta_lane=1.9",       # above W_lane / 2: the nearest lane would not be assigned
    "planner.T_y_min=0",
    "planner.delta_T_y=0.1",        # derived (= h): not a config key
    "planner.T_y_max=10.0",         # derived (= N h): not a config key
    "planner.T_y_min=10.1",         # above N h = 10 s: no settling time to search
    "planner.continuation=1",       # boolean required
    "scene.T_sim=12.05",            # simulation.tex Sec. 1: T_sim / h must be an integer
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


EXTRA_OBSTACLES = "scene.extra_obstacles=[{lane=3,D=60.0,v=0.0},{lane=1,D=-150,v=25.0}]"


def test_extra_obstacles_default_is_empty():
    """Default scene of scenario.tex Sec. 1: S is the only non-communicating vehicle."""
    config = load_config()
    assert config.scene.extra_obstacles == ()
    assert config.to_dict()["scene"]["extra_obstacles"] == []


def test_extra_obstacles_override_is_parsed():
    """Team request: extra obstacles are {lane, D, v} tables, kept in config order."""
    base, config = load_config(), load_config([EXTRA_OBSTACLES])
    extras = config.scene.extra_obstacles
    assert [(o.lane, o.D, o.v) for o in extras] == [(3, 60.0, 0.0), (1, -150.0, 25.0)]
    for extra in extras:
        assert type(extra.lane) is int and type(extra.D) is float and type(extra.v) is float
    saved = config.to_dict()["scene"]["extra_obstacles"]
    assert type(saved) is list and all(type(item) is dict for item in saved)
    assert saved == [{"lane": 3, "D": 60.0, "v": 0.0}, {"lane": 1, "D": -150.0, "v": 25.0}]
    # S itself is not touched by the extra obstacles.
    assert (config.scene.D_obs, config.scene.v_obs, config.scene.lane_S) == (
        base.scene.D_obs, base.scene.v_obs, base.scene.lane_S)


@pytest.mark.parametrize("value", [
    "3",                                    # not an array
    "[1]",                                  # entry is not a table
    "[{lane=1,D=10.0}]",                    # missing key
    "[{lane=1,D=10.0,v=0.0,L=5.0}]",        # unknown key
    "[{lane=4,D=10.0,v=0.0}]",              # outside lanes 1..3
    "[{lane=2.0,D=10.0,v=0.0}]",            # integer required
    "[{lane=1,D=\"far\",v=0.0}]",           # wrong type
    "[{lane=1,D=inf,v=0.0}]",               # not finite
    "[{lane=1,D=10.0,v=-1.0}]",             # scenario.tex Sec. 1: v_x^obs >= 0
])
def test_invalid_extra_obstacles_are_rejected(value):
    tomllib.loads(f"value = {value}")       # valid TOML: the loader rejects the value, not the syntax
    with pytest.raises(ValueError):
        load_config([f"scene.extra_obstacles={value}"])
