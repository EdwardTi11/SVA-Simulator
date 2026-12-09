from dataclasses import dataclass
import numpy as np
import pandas as pd


@dataclass(frozen=True)
class RobotParams:
    # Tunable UI parameters
    mass_kg: float = 45.0          # Robot / moving carriage mass (kg)
    mu_static: float = 0.08        # Static / Coulomb friction coefficient (-)
    incline_deg: float = 0.0       # Slope/incline angle (deg; 0 = flat, 90 = vertical lift)
    duration: float = 2.5          # Simulation total duration (s)
    target_pos: float = 5.0        # Target trajectory displacement (rotations)

    # Fixed physical / RoboRIO constants
    viscous_drag: float = 18.0     # Viscous damping / back-EMF drag
    gravity: float = 9.81          # Standard Earth gravity (m/s^2)
    voltage_per_n: float = 0.035   # Motor command scaling (V per N)
    dt: float = 0.02               # Standard 50 Hz RoboRIO loop period (s)
    u_max: float = 12.0            # Standard 12V FRC battery limit (V)


def make_sample_log(params: RobotParams) -> pd.DataFrame:
    """Generate synthetic FRC mechanism telemetry from physical robot parameters."""
    t = np.arange(0.0, params.duration, params.dt)
    tau = np.clip(t / (params.duration * 0.8), 0.0, 1.0)
    pos = (params.target_pos * 0.8) * (1.0 - np.cos(np.pi * tau)) ** 1.5
    vel = np.gradient(pos, params.dt)
    acc = np.gradient(vel, params.dt)

    theta = np.radians(params.incline_deg)
    normal_force = params.mass_kg * params.gravity * np.cos(theta)
    gravity_force = params.mass_kg * params.gravity * np.sin(theta)

    deadband = 1e-3
    sgn_v = np.where(np.abs(vel) < deadband, 0.0, np.sign(vel))

    force_req = (
        params.mass_kg * acc
        + params.viscous_drag * vel
        + params.mu_static * normal_force * sgn_v
        + gravity_force
    )
    rng = np.random.default_rng(42)
    voltage = params.voltage_per_n * force_req + rng.normal(0.0, 0.05, size=len(t))

    return pd.DataFrame(
        {
            "time": t,
            "voltage": voltage,
            "position": pos,
            "velocity": vel,
            "acceleration": acc,
        }
    )


def fit_sva_from_physics(df: pd.DataFrame, params: RobotParams) -> dict[str, float]:
    """
    Regress voltage against physical load terms (mass*acc, drag*vel, static friction, gravity)
    and return effective kS, kV, kA feedforward gains along with fitted gravity bias.
    """
    vel = df["velocity"].to_numpy(dtype=float)
    volts = df["voltage"].to_numpy(dtype=float)

    if "acceleration" in df.columns and not np.allclose(df["acceleration"].to_numpy(dtype=float), 0.0):
        acc = df["acceleration"].to_numpy(dtype=float)
    else:
        if "time" in df.columns and len(vel) > 1:
            time = df["time"].to_numpy(dtype=float)
            if np.all(np.diff(time) > 0.0):
                acc = np.gradient(vel, time)
            else:
                acc = np.gradient(vel, params.dt)
        else:
            acc = np.gradient(vel, params.dt)

    acc = np.nan_to_num(acc, nan=0.0, posinf=0.0, neginf=0.0)

    theta = np.radians(params.incline_deg)
    normal_force = max(params.mass_kg * params.gravity * np.cos(theta), 1e-6)
    gravity_force = params.mass_kg * params.gravity * np.sin(theta)

    deadband = 1e-3
    sgn_v = np.where(np.abs(vel) < deadband, 0.0, np.sign(vel))

    f_static = params.mu_static * normal_force * sgn_v
    f_viscous = params.viscous_drag * vel
    f_inertial = params.mass_kg * acc

    y_target = volts - params.voltage_per_n * gravity_force
    design = np.column_stack([f_static, f_viscous, f_inertial])
    coeffs, _, _, _ = np.linalg.lstsq(design, y_target, rcond=None)

    c_s = float(max(coeffs[0], 1e-6))
    c_v = float(max(coeffs[1], 1e-6))
    c_a = float(max(coeffs[2], 1e-6))

    ks_fit = float(max(0.0, c_s * params.mu_static * normal_force))
    kv_fit = float(max(0.0, c_v * params.viscous_drag))
    ka_fit = float(max(0.0, c_a * params.mass_kg))
    kg_fit = float(c_v * gravity_force)

    return {
        "ks": ks_fit,
        "kv": kv_fit,
        "ka": ka_fit,
        "kg": kg_fit,
    }


def build_reference_profile(duration: float, dt: float, target_pos: float):
    """Create a smooth quintic position, velocity, and acceleration trajectory."""
    t = np.arange(0.0, duration, dt)
    move_time = max(0.5, duration * 0.75)
    tau = np.clip(t / move_time, 0.0, 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    pos_ref = target_pos * s
    vel_ref = np.gradient(pos_ref, dt)
    acc_ref = np.gradient(vel_ref, dt)
    return t, pos_ref, vel_ref, acc_ref


def simulate_sva_pid(params: RobotParams, kp: float, kd: float, ki: float = 0.0) -> dict:
    """Run closed-loop SVA-PID simulation using physical robot parameters."""
    df = make_sample_log(params)
    fitted = fit_sva_from_physics(df, params)

    ks = fitted["ks"]
    kv = fitted["kv"]
    ka = fitted["ka"]
    kg = fitted["kg"]

    kv_plant = max(kv, 1e-3)
    ka_plant = max(ka, 1e-3)
    u_max = max(params.u_max, 0.1)
    dt = params.dt

    t, pos_ref, vel_ref, acc_ref = build_reference_profile(
        duration=params.duration, dt=dt, target_pos=params.target_pos
    )

    pos = 0.0
    vel = 0.0
    integral = 0.0
    prev_error = pos_ref[0] - pos
    deadband = 1e-3

    pos_sim = np.zeros_like(t)
    ff_hist = np.zeros_like(t)
    fb_hist = np.zeros_like(t)
    err_hist = np.zeros_like(t)

    for i in range(len(t)):
        error = pos_ref[i] - pos
        deriv = (error - prev_error) / dt
        prev_error = error

        sgn_ref = 0.0 if abs(vel_ref[i]) < deadband else float(np.sign(vel_ref[i]))
        u_ff = ks * sgn_ref + kv * vel_ref[i] + ka * acc_ref[i] + kg

        max_int = u_max / max(ki, 1e-6) if ki > 0 else 0.0
        trial_integral = (
            float(np.clip(integral + error * dt, -max_int, max_int)) if ki > 0 else 0.0
        )
        u_fb_raw = kp * error + ki * trial_integral + kd * deriv
        u_total = float(np.clip(u_ff + u_fb_raw, -u_max, u_max))

        if u_total not in (-u_max, u_max):
            integral = trial_integral

        u_fb = u_total - u_ff

        if abs(vel) < deadband and abs(u_total - kg) <= ks:
            acc_actual = 0.0
            vel = 0.0
        else:
            sgn_vel = 0.0 if abs(vel) < deadband else float(np.sign(vel))
            acc_actual = (u_total - kv_plant * vel - ks * sgn_vel - kg) / ka_plant
            vel = vel + acc_actual * dt
            if abs(vel) < deadband and abs(u_total - kg) < ks:
                vel = 0.0

        pos = pos + vel * dt

        pos_sim[i] = pos
        ff_hist[i] = u_ff
        fb_hist[i] = u_fb
        err_hist[i] = error

    rmse = float(np.sqrt(np.mean(err_hist**2)))
    max_err = float(np.max(np.abs(err_hist)))

    return {
        "ks": ks,
        "kv": kv,
        "ka": ka,
        "kg": kg,
        "rmse": rmse,
        "max_err": max_err,
        "pos_chart": pd.DataFrame(
            {"Setpoint": pos_ref, "Simulated": pos_sim},
            index=pd.Index(t, name="Time (s)"),
        ),
        "effort_chart": pd.DataFrame(
            {"Feedforward (SVA)": ff_hist, "Feedback (PID)": fb_hist},
            index=pd.Index(t, name="Time (s)"),
        ),
    }