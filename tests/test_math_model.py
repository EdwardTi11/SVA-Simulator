import pytest
from src.math_model import (
    RobotParams,
    build_reference_profile,
    fit_sva_from_physics,
    make_sample_log,
    simulate_sva_pid,
)

@pytest.fixture
def default_params():
    """Reusable default parameters for tests."""
    return RobotParams()

def test_make_sample_log_structure(default_params):
    df = make_sample_log(default_params)

    expected_cols = {"time", "voltage", "position", "velocity", "acceleration"}
    assert set(df.columns) == expected_cols
    assert len(df) == int(default_params.duration / default_params.dt)
    assert not df.isna().any().any()

def test_build_reference_profile_boundaries():
    t, pos, vel, acc = build_reference_profile(duration=2.0, dt=0.02, target_pos=5.0)

    # Starts at 0 and reaches exact target position
    assert pos[0] == pytest.approx(0.0)
    assert pos[-1] == pytest.approx(5.0)
    # Quintic profile should start and end nearly at rest
    assert vel[0] == pytest.approx(0.0, abs=1e-2)
    assert vel[-1] == pytest.approx(0.0, abs=1e-2)
    assert len(t) == len(pos) == len(vel) == len(acc)

def test_fit_sva_recovers_known_gains(default_params):
    df = make_sample_log(default_params)
    gains = fit_sva_from_physics(df, default_params)

    # True expected gains = voltage_per_n * physical coefficient
    expected_ks = default_params.voltage_per_n * (
        default_params.mu_static * default_params.mass_kg * default_params.gravity
    )
    expected_kv = default_params.voltage_per_n * default_params.viscous_drag
    expected_ka = default_params.voltage_per_n * default_params.mass_kg

    assert gains["ks"] == pytest.approx(expected_ks, rel=0.05)
    assert gains["kv"] == pytest.approx(expected_kv, rel=0.05)
    assert gains["ka"] == pytest.approx(expected_ka, rel=0.05)
    assert gains["kg"] == pytest.approx(0.0, abs=1e-6)  # Flat surface (incline_deg=0)

def test_fit_sva_incline_gravity():
    vertical_params = RobotParams(incline_deg=90.0)
    df = make_sample_log(vertical_params)
    gains = fit_sva_from_physics(df, vertical_params)

    expected_kg = vertical_params.voltage_per_n * (
        vertical_params.mass_kg * vertical_params.gravity
    )
    assert gains["kg"] == pytest.approx(expected_kg, rel=0.05)

def test_fit_sva_without_acceleration_column(default_params):
    df = make_sample_log(default_params).drop(columns=["acceleration"])
    gains = fit_sva_from_physics(df, default_params)

    # Should still compute acceleration internally and return valid positive gains
    assert gains["ka"] > 0.0
    assert gains["kv"] > 0.0

def test_simulate_sva_pid_tracks_target(default_params):
    result = simulate_sva_pid(default_params, kp=4.0, ki=0.0, kd=0.1)

    assert result["rmse"] < 0.05
    final_pos = result["pos_chart"]["Simulated"].iloc[-1]
    assert final_pos == pytest.approx(default_params.target_pos, abs=0.05)

    # Total voltage effort must never exceed battery limit (u_max = 12V)
    total_effort = (
        result["effort_chart"]["Feedforward (SVA)"]
        + result["effort_chart"]["Feedback (PID)"]
    )
    assert total_effort.abs().max() <= default_params.u_max + 1e-9