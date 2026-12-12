import numpy as np
import pandas as pd

from src.controls.control import build_quintic_trajectory, simulate_closed_loop, synthesize_lqr_gains
from src.controls.physics import MOTORS, V_NOM, PlantConfig, get_true_constants, step_plant
from src.controls.sysid import fit_sva_gains, run_sysid_routine

def test_motors_and_true_constants_by_mechanism():
    """Verify nominal SVA/gravity gain signs across Drivetrain, Elevator, and Arm."""
    for mech in ("Drivetrain", "Elevator", "Arm"):
        cfg = PlantConfig(
            mechanism=mech,
            motor_name="Kraken X60",
            gear_ratio=12.0,
            mass_kg=25.0,
            mu_static=0.12,
            radius_m=0.06,
        )
        gains = get_true_constants(cfg)
        assert set(gains.keys()) == {"ks", "kv", "ka", "kg"}
        assert gains["ks"] > 0.0
        assert gains["kv"] > 0.0
        assert gains["ka"] > 0.0

        # Drivetrain has no gravity term; Elevator and Arm include gravity feedforward
        if mech == "Drivetrain":
            assert gains["kg"] == 0.0
        elif mech == "Elevator":
            assert gains["kg"] > 0.0
        elif mech == "Arm":
            assert gains["kg"] > 0.0

def test_step_plant_static_friction_hold_and_voltage_clamp():
    """Verify gravity hold, free-fall drop, and voltage saturation clamping in step_plant."""
    cfg = PlantConfig(mechanism="Elevator", mass_kg=30.0, mu_static=0.2, gear_ratio=15.0)
    gains = get_true_constants(cfg)

    # Applying exactly kg holds a stationary elevator in place
    pos_hold, vel_hold, acc_hold = step_plant(0.0, 0.0, gains["kg"], cfg)
    assert pos_hold == 0.0
    assert vel_hold == 0.0
    assert acc_hold == 0.0

    # Zero voltage on an elevator lets gravity accelerate it downward
    pos_drop, vel_drop, acc_drop = step_plant(0.0, 0.0, 0.0, cfg)
    assert pos_drop < 0.0
    assert vel_drop < 0.0
    assert acc_drop < 0.0

    # Excessive input voltage is clamped to V_NOM without numerical issues
    pos_hi, vel_hi, acc_hi = step_plant(0.0, 0.0, V_NOM * 5.0, cfg)
    assert acc_hi > 0.0
    assert vel_hi > 0.0
    assert pos_hi > 0.0

def test_sysid_routine_and_fit_sva_gains():
    """Verify SysId telemetry generation and OLS gain recovery across all mechanisms."""
    for mech in ("Drivetrain", "Elevator", "Arm"):
        cfg = PlantConfig(
            mechanism=mech,
            motor_name="Kraken X60",
            gear_ratio=10.0,
            mass_kg=18.0,
            mu_static=0.08,
            radius_m=0.35 if mech == "Arm" else 0.05,
        )
        df = run_sysid_routine(cfg)
        assert isinstance(df, pd.DataFrame)
        assert {"time", "voltage", "position", "velocity", "acceleration"}.issubset(df.columns)
        assert len(df) > 20
        assert not df.isna().any().any()

        fitted = fit_sva_gains(df, mech)
        true_gains = get_true_constants(cfg)
        assert fitted["kv"] > 0.0
        assert fitted["ka"] > 0.0
        # Finite-difference differentiation introduces moderate estimation error
        assert abs(fitted["kv"] - true_gains["kv"]) / true_gains["kv"] < 0.65
        assert abs(fitted["ka"] - true_gains["ka"]) / true_gains["ka"] < 0.75

def test_high_ratio_arm_sysid_and_simulation_remain_stable():
    """Verify stability and tracking on a high-gear-ratio arm (~90 deg / 1.57 rad move)."""
    cfg = PlantConfig(
        mechanism="Arm",
        motor_name="Kraken X60",
        gear_ratio=126.0,
        mass_kg=6.0,
        mu_static=0.10,
        radius_m=0.40,
    )
    sysid_df = run_sysid_routine(cfg)
    assert np.isfinite(sysid_df.to_numpy()).all()
    # Guard against runaway integration on stiff/high-ratio dynamics
    assert sysid_df["position"].abs().max() < 100.0
    assert sysid_df["velocity"].abs().max() < 100.0

    fitted = fit_sva_gains(sysid_df, cfg.mechanism)
    true_gains = get_true_constants(cfg)
    assert fitted["kv"] > true_gains["kv"] * 0.5
    assert fitted["ka"] > true_gains["ka"] * 0.5

    pid = synthesize_lqr_gains(
        fitted["kv"], fitted["ka"], target_pos=1.57, duration=2.5
    )
    out = simulate_closed_loop(
        cfg=cfg,
        duration=2.5,
        target_pos=1.57,
        sva_gains=fitted,
        pid_gains=pid,
    )
    assert np.isfinite(out["pos_chart"].to_numpy()).all()
    assert out["rmse"] < 0.1
    assert out["max_err"] < 0.1

def test_elevator_slider_boundary_sysid_and_simulation_track_target():
    """Verify low-mass, small-spool elevator SysId, gain clamping, and closed-loop accuracy."""
    cfg = PlantConfig(
        mechanism="Elevator",
        motor_name="Kraken X60",
        gear_ratio=35.0,
        mass_kg=2.0,
        mu_static=0.10,
        radius_m=0.015,
    )
    target_pos = 0.25
    duration = 2.5

    sysid_df = run_sysid_routine(cfg)
    assert np.isfinite(sysid_df.to_numpy()).all()

    fitted = fit_sva_gains(sysid_df, cfg.mechanism)
    true_gains = get_true_constants(cfg)

    lqr = synthesize_lqr_gains(
        fitted["kv"], fitted["ka"], target_pos=target_pos, duration=duration
    )
    # Cap gains at UI slider bounds to match dashboard behavior
    pid = {
        "kp": float(min(round(lqr["kp"], 2), 150.0)),
        "ki": 0.0,
        "kd": float(min(round(lqr["kd"], 3), 25.0)),
    }
    out = simulate_closed_loop(
        cfg=cfg,
        duration=duration,
        target_pos=target_pos,
        sva_gains=fitted,
        pid_gains=pid,
    )

    assert np.isfinite(out["pos_chart"].to_numpy()).all()
    assert abs(fitted["kv"] - true_gains["kv"]) / true_gains["kv"] < 0.65
    assert abs(fitted["ka"] - true_gains["ka"]) / true_gains["ka"] < 0.75
    assert out["rmse"] < 0.01
    assert out["max_err"] < 0.01\

def test_quintic_trajectory_and_lqr_gains():
    """Verify quintic trajectory endpoints and LQR gain behavior for position vs. velocity loops."""
    t, pos_ref, vel_ref, acc_ref = build_quintic_trajectory(duration=2.5, target_pos=4.0)
    assert len(t) == len(pos_ref) == len(vel_ref) == len(acc_ref)
    assert pos_ref[0] == 0.0
    assert np.isclose(pos_ref[-1], 4.0)
    # np.gradient uses one-sided differences at the boundaries, so use a looser tolerance
    assert np.isclose(vel_ref[0], 0.0, atol=1e-2)
    assert np.isclose(vel_ref[-1], 0.0, atol=1e-2)

    # Position loop enables both proportional and derivative terms; velocity loop zeroes kd
    pos_gains = synthesize_lqr_gains(kv=0.02, ka=0.005, target_pos=4.0, duration=2.5, loop_type="Position")
    assert pos_gains["kp"] > 0.0
    assert pos_gains["kd"] > 0.0
    assert pos_gains["ki"] == 0.0

    vel_gains = synthesize_lqr_gains(kv=0.02, ka=0.005, target_pos=4.0, duration=2.5, loop_type="Velocity")
    assert vel_gains["kp"] > 0.0
    assert vel_gains["kd"] == 0.0

def test_simulate_closed_loop_tracks_target():
    """Verify end-to-end SysId -> fit -> LQR -> closed-loop simulation output structure and error."""
    cfg = PlantConfig(mechanism="Elevator", motor_name="Kraken X60", gear_ratio=10.0, mass_kg=15.0)
    df = run_sysid_routine(cfg)
    sva = fit_sva_gains(df, cfg.mechanism)
    pid = synthesize_lqr_gains(sva["kv"], sva["ka"], target_pos=3.0, duration=2.5, loop_type="Position")

    out = simulate_closed_loop(cfg=cfg, duration=2.5, target_pos=3.0, sva_gains=sva, pid_gains=pid)
    assert {"rmse", "max_err", "pos_chart", "effort_chart"}.issubset(out.keys())
    assert out["rmse"] < 0.5
    assert set(out["pos_chart"].columns) == {"Setpoint", "Simulated"}
    assert set(out["effort_chart"].columns) == {"Feedforward (SVA)", "Feedback (PID)"}