import numpy as np
import pandas as pd

from .physics import DT, PlantConfig, _sgn, get_true_constants, step_plant

def run_sysid_routine(cfg: PlantConfig, step_voltage: float = 10.0, ramp_rate: float = 1.5) -> pd.DataFrame:
    segments: list[pd.DataFrame] = []
    t = 0.0
    true_gains = get_true_constants(cfg)
    time_constant = true_gains["ka"] / max(true_gains["kv"], 1e-6)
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
        seg = pd.DataFrame(rows, columns=["time", "voltage", "position", "velocity"])
        seg["acceleration"] = np.gradient(seg["velocity"].to_numpy(dtype=float), DT)
        segments.append(seg)

    # 2. Dynamic forward & reverse steps (reset state before each test)
    for direction in (1.0, -1.0):
        pos = vel = 0.0
        v = direction * step_voltage

        if transient_dt < DT:
            transient_rows: list[tuple[float, float, float, float]] = []
            transient_steps = max(1, int(np.ceil(5.0 * time_constant / transient_dt)))
            for _ in range(transient_steps):
                pos, vel, _ = step_plant(pos, vel, v, cfg, dt=transient_dt)
                t += transient_dt
                transient_rows.append((t, v, pos, vel))

            transient = pd.DataFrame(
                transient_rows, columns=["time", "voltage", "position", "velocity"]
            )
            transient["acceleration"] = np.gradient(
                transient["velocity"].to_numpy(dtype=float), transient_dt
            )
            segments.append(transient)

        rows: list[tuple[float, float, float, float]] = []
        for _ in range(40):
            pos, vel, _ = step_plant(pos, vel, v, cfg)
            t += DT
            rows.append((t, v, pos, vel))
        seg = pd.DataFrame(rows, columns=["time", "voltage", "position", "velocity"])
        seg["acceleration"] = np.gradient(seg["velocity"].to_numpy(dtype=float), DT)
        segments.append(seg)

    return pd.concat(segments, ignore_index=True)

def fit_sva_gains(df: pd.DataFrame, mechanism: str) -> dict[str, float]:
    moving = df[df["velocity"].abs() > 1e-3].copy()
    if len(moving) < 4:
        moving = df.copy()

    pos = moving["position"].to_numpy(dtype=float)
    vel = moving["velocity"].to_numpy(dtype=float)
    acc = moving["acceleration"].to_numpy(dtype=float)
    volts = moving["voltage"].to_numpy(dtype=float)

    cols = [np.sign(vel), vel, acc]

    if mechanism == "Drivetrain":
        pass
    elif mechanism == "Elevator":
        cols.append(np.ones_like(vel))
    elif mechanism == "Arm":
        cols.append(np.cos(pos))
    else:
        raise ValueError(f"Unsupported mechanism: {mechanism}")

    design = np.column_stack(cols)

    valid = np.isfinite(design).all(axis=1) & np.isfinite(volts)
    design, volts = design[valid], volts[valid]

    if len(volts) < design.shape[1]:
        raise ValueError("Insufficient valid sysid samples.")

    scales = np.linalg.norm(design, axis=0)
    if np.any(scales < 1e-12):
        raise ValueError("Degenerate sysid design matrix.")

    coeffs, _, rank, _ = np.linalg.lstsq(
        design / scales, volts, rcond=None
    )

    if rank < design.shape[1]:
        raise ValueError("Sysid data cannot independently identify all gains.")

    coeffs /= scales

    return {
        "ks": float(max(0.0, coeffs[0])),
        "kv": float(max(1e-6, coeffs[1])),
        "ka": float(max(1e-6, coeffs[2])),
        "kg": float(coeffs[3]) if len(coeffs) > 3 else 0.0,
    }