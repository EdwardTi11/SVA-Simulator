import numpy as np
import pandas as pd
from scipy.linalg import expm, solve_discrete_are

from .physics import DT, V_NOM, PlantConfig, gravity_voltage, sgn, step_plant

def build_quintic_trajectory(
    duration: float,
    target_pos: float,
    dt: float = DT,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Build a smooth path of motion from 0 to target_pos.
    Returns arrays for time, position, velocity, and acceleration.
    """
    step_count = max(1, int(np.ceil(duration / dt)))
    t = np.linspace(0.0, duration, step_count + 1)
    # Complete the move within 75% of duration (at least 0.5s) so motion settles
    move_time = max(0.5, duration * 0.75)
    tau = np.clip(t / move_time, 0.0, 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    pos_ref = target_pos * s
    vel_ref = np.gradient(pos_ref, t)
    acc_ref = np.gradient(vel_ref, t)
    return t, pos_ref, vel_ref, acc_ref

def synthesize_lqr_gains(
    kv: float,
    ka: float,
    target_pos: float,
    duration: float,
    dt: float = DT,
    loop_type: str = "Position",
) -> dict[str, float]:
    """Auto-tuning PID numbers from a motor's physical limits and a smooth path.
    Returns a dict with 'kp', 'ki', and 'kd'.
    """
    # Floor kv and ka to avoid division by zero or singular state matrices
    kv_safe = max(kv, 1e-3)
    ka_safe = max(ka, 1e-3)

    a_mat = np.array([[0.0, 1.0], [0.0, -kv_safe / ka_safe]], dtype=float)
    b_mat = np.array([[0.0], [1.0 / ka_safe]], dtype=float)

    # Discretize continuous state-space model via zero-order hold using matrix exponential
    n = 2
    aug = np.zeros((n + 1, n + 1), dtype=float)
    aug[:n, :n] = a_mat
    aug[:n, n:] = b_mat
    aug_exp = expm(aug * dt)
    a_d = aug_exp[:n, :n]
    b_d = aug_exp[:n, n:]

    # Scale Bryson's rule weights by trajectory magnitude and nominal voltage
    vel_ref = build_quintic_trajectory(duration, target_pos, dt)[2]
    q_pos = max(0.01 * abs(target_pos), 1e-4)
    q_vel = max(0.05 * float(np.max(np.abs(vel_ref))), 1e-4)
    r_eff = max(V_NOM, 0.1)

    q_mat = np.diag([1.0 / (q_pos**2), 1.0 / (q_vel**2)])
    r_mat = np.array([[1.0 / (r_eff**2)]], dtype=float)

    p_mat = solve_discrete_are(a_d, b_d, q_mat, r_mat)
    k_gain = np.linalg.solve(r_mat + b_d.T @ p_mat @ b_d, b_d.T @ p_mat @ a_d)

    kp = float(max(0.0, k_gain[0, 0]))
    kd = 0.0 if loop_type == "Velocity" else float(max(0.0, k_gain[0, 1]))
    return {"kp": kp, "ki": 0.0, "kd": kd}

def simulate_closed_loop(
    cfg: PlantConfig,
    duration: float,
    target_pos: float,
    sva_gains: dict[str, float],
    pid_gains: dict[str, float],
) -> dict:
    """Simulate closed-loop SVA feedforward + PID/PD feedback on the mechanism (plant).
    Returns RMSE, max error, and DataFrames for position and control effort charts.
    """
    ks = sva_gains["ks"]
    kv = sva_gains["kv"]
    ka = sva_gains["ka"]
    kg = sva_gains["kg"]
    kp = pid_gains["kp"]
    ki = pid_gains.get("ki", 0.0)
    kd = pid_gains["kd"]

    t, pos_ref, vel_ref, acc_ref = build_quintic_trajectory(duration, target_pos, DT)
    pos = vel = integral = 0.0
    prev_err = pos_ref[0] - pos

    n = len(t)
    pos_sim, ff_hist, fb_hist, err_hist = (np.zeros(n) for _ in range(4))

    for i in range(n):
        err = pos_ref[i] - pos
        deriv = (err - prev_err) / DT
        prev_err = err

        u_grav_ff = gravity_voltage(pos_ref[i], kg, cfg.mechanism)
        u_ff = ks * sgn(vel_ref[i]) + kv * vel_ref[i] + ka * acc_ref[i] + u_grav_ff

        trial_int = integral + err * DT if ki > 0 else 0.0
        u_total = float(np.clip(u_ff + kp * err + ki * trial_int + kd * deriv, -V_NOM, V_NOM))
        # Conditional integration (anti-windup): only accumulate when not saturated
        if ki > 0 and abs(u_total) < V_NOM:
            integral = trial_int

        pos, vel, _ = step_plant(pos, vel, u_total, cfg)
        pos_sim[i], ff_hist[i], fb_hist[i], err_hist[i] = pos, u_ff, u_total - u_ff, err

    idx = pd.Index(t, name="Time (s)")
    return {
        "rmse": float(np.sqrt(np.mean(err_hist**2))),
        "max_err": float(np.max(np.abs(err_hist))),
        "pos_chart": pd.DataFrame({"Setpoint": pos_ref, "Simulated": pos_sim}, index=idx),
        "effort_chart": pd.DataFrame({"Feedforward (SVA)": ff_hist, "Feedback (PID)": fb_hist}, index=idx),
    }