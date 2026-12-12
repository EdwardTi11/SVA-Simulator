import numpy as np
import pandas as pd

from .physics import DT, PlantConfig, get_true_constants, step_plant

def _make_segment(
    rows: list[tuple[float, float, float, float]],
    sample_dt: float,
) -> pd.DataFrame:
    """Build a telemetry DataFrame segment and estimate acceleration via gradient."""
    segment = pd.DataFrame(
        rows,
        columns=["time", "voltage", "position", "velocity"],
    )
    segment["acceleration"] = np.gradient(
        segment["velocity"].to_numpy(dtype=float),
        sample_dt,
    )
    return segment

def run_sysid_routine(
    cfg: PlantConfig,
    step_voltage: float = 10.0,
    ramp_rate: float = 1.5,
) -> pd.DataFrame:
    """Run quasistatic ramp and dynamic step SysId tests to collect telemetry."""
    segments: list[pd.DataFrame] = []
    t = 0.0
    true_gains = get_true_constants(cfg)
    # Mechanical/electrical velocity time constant ka / kv
    time_constant = true_gains["ka"] / max(true_gains["kv"], 1e-6)
    # Use smaller steps during fast transients so step response isn't aliased
    transient_dt = min(DT, time_constant / 10.0)

    # 1. Quasistatic forward & reverse ramps (reset state before each test)
    for direction in (1.0, -1.0):
        pos = vel = 0.0
        rows: list[tuple[float, float, float, float]] = []
        steps = max(1, int(round(step_voltage / (ramp_rate * DT))))
        for k in range(1, steps + 1):
            v = direction * min(step_voltage, k * ramp_rate * DT)
            pos, vel, _ = step_plant(pos, vel, v, cfg)
            t += DT
            rows.append((t, v, pos, vel))
        segments.append(_make_segment(rows, DT))

    # 2. Dynamic forward & reverse steps (reset state before each test)
    for direction in (1.0, -1.0):
        pos = vel = 0.0
        v = direction * step_voltage

        if transient_dt < DT:
            transient_rows: list[tuple[float, float, float, float]] = []
            # Capture ~5 time constants of high-rate transient behavior
            transient_steps = max(1, int(np.ceil(5.0 * time_constant / transient_dt)))
            for _ in range(transient_steps):
                pos, vel, _ = step_plant(pos, vel, v, cfg, dt=transient_dt)
                t += transient_dt
                transient_rows.append((t, v, pos, vel))

            segments.append(_make_segment(transient_rows, transient_dt))

        # Steady-state / post-transient window at standard sample rate DT
        rows: list[tuple[float, float, float, float]] = []
        for _ in range(40):
            pos, vel, _ = step_plant(pos, vel, v, cfg)
            t += DT
            rows.append((t, v, pos, vel))
        segments.append(_make_segment(rows, DT))

    return pd.concat(segments, ignore_index=True)

def fit_sva_gains(df: pd.DataFrame, mechanism: str) -> dict[str, float]:
    """Fit SVA (and gravity) feedforward gains from telemetry via ordinary least squares."""
    # Exclude near-stationary samples where Coulomb friction sign is ambiguous
    moving = df[df["velocity"].abs() > 1e-3].copy()
    if len(moving) < 4:
        moving = df.copy()

    pos = moving["position"].to_numpy(dtype=float)
    vel = moving["velocity"].to_numpy(dtype=float)
    acc = moving["acceleration"].to_numpy(dtype=float)
    volts = moving["voltage"].to_numpy(dtype=float)

    # Base model: V = kS * sign(v) + kV * v + kA * a (+ gravity term below)
    cols = [np.sign(vel), vel, acc]

    if mechanism == "Elevator":
        cols.append(np.ones_like(vel))
    elif mechanism == "Arm":
        cols.append(np.cos(pos))
    elif mechanism != "Drivetrain":
        raise ValueError(f"Unsupported mechanism: {mechanism}")

    design = np.column_stack(cols)

    # Filter out NaNs/infs before least squares
    valid = np.isfinite(design).all(axis=1) & np.isfinite(volts)
    design, volts = design[valid], volts[valid]

    if len(volts) < design.shape[1]:
        raise ValueError("Insufficient valid sysid samples.")

    # Normalize columns by L2 norm to improve numerical conditioning during lstsq
    scales = np.linalg.norm(design, axis=0)
    if np.any(scales < 1e-12):
        raise ValueError("Degenerate sysid design matrix.")

    coeffs, _, rank, _ = np.linalg.lstsq(
        design / scales, volts, rcond=None
    )

    if rank < design.shape[1]:
        raise ValueError("Sysid data cannot independently identify all gains.")

    # Rescale fitted coefficients back to original feature units
    coeffs /= scales

    return {
        "ks": float(max(0.0, coeffs[0])),
        "kv": float(max(1e-6, coeffs[1])),
        "ka": float(max(1e-6, coeffs[2])),
        "kg": float(coeffs[3]) if len(coeffs) > 3 else 0.0,
    }