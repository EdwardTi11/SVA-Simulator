import numpy as np
import pandas as pd

from .physics import DT, PlantConfig, _sgn, step_plant

def run_sysid_routine(cfg: PlantConfig, step_voltage: float = 7.0, ramp_rate: float = 1.0) -> pd.DataFrame:
    pos = vel = 0.0
    rows: list[tuple[float, float, float, float]] = []
    t = 0.0

    # 1. Quasistatic forward & reverse ramps
    for direction in (1.0, -1.0):
        steps = max(1, int(round(step_voltage / (ramp_rate * DT))))
        for k in range(1, steps + 1):
            v = direction * min(step_voltage, k * ramp_rate * DT)
            pos, vel, _ = step_plant(pos, vel, v, cfg)
            t += DT
            rows.append((t, v, pos, vel))

    # 2. Dynamic forward & reverse steps
    for direction in (1.0, -1.0):
        v = direction * step_voltage
        for _ in range(25):
            pos, vel, _ = step_plant(pos, vel, v, cfg)
            t += DT
            rows.append((t, v, pos, vel))

    df = pd.DataFrame(rows, columns=["time", "voltage", "position", "velocity"])
    df["acceleration"] = np.gradient(df["velocity"].to_numpy(dtype=float), DT)
    return df

def fit_sva_gains(df: pd.DataFrame, mechanism: str) -> dict[str, float]:
    moving = df[df["velocity"].abs() > 1e-3].copy()
    if len(moving) < 4:
        moving = df.copy()

    pos = moving["position"].to_numpy(dtype=float)
    vel = moving["velocity"].to_numpy(dtype=float)
    acc = moving["acceleration"].to_numpy(dtype=float)
    volts = moving["voltage"].to_numpy(dtype=float)
    sgn_v = np.array([_sgn(v) for v in vel], dtype=float)

    cols = [sgn_v, vel, acc]
    if mechanism == "Elevator":
        cols.append(np.ones_like(vel))
    elif mechanism == "Arm":
        cols.append(np.cos(pos))

    design = np.column_stack(cols)
    coeffs, _, _, _ = np.linalg.lstsq(design, volts, rcond=None)

    ks = float(max(0.0, coeffs[0]))
    kv = float(max(1e-6, coeffs[1]))
    ka = float(max(1e-6, coeffs[2]))
    kg = float(coeffs[3]) if len(coeffs) > 3 else 0.0
    return {"ks": ks, "kv": kv, "ka": ka, "kg": kg}