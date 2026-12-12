from dataclasses import dataclass
import numpy as np

DT = 0.02
V_NOM = 12.0
GRAVITY = 9.81

# Motor specs: (stall_torque in N*m, free_speed in rad/s)
MOTORS: dict[str, tuple[float, float]] = {
    "Kraken X60": (7.09, 628.3),
}

@dataclass(frozen=True)
class PlantConfig:
    """Immutable configuration for an FRC mechanism."""

    mechanism: str = "Elevator"     # "Drivetrain", "Elevator", or "Arm"
    motor_name: str = "Kraken X60"
    gear_ratio: float = 10.0
    mass_kg: float = 20.0
    mu_static: float = 0.10
    radius_m: float = 0.05          # Wheel/spool radius (m) or arm COM length (m)

def sgn(x: float, deadband: float = 1e-3) -> float:
    """Return sign of x (-1, 0, or 1), zeroing tiny values inside deadband."""
    return 0.0 if abs(x) < deadband else float(np.sign(x))

def gravity_voltage(pos: float, kg: float, mechanism: str) -> float:
    """Compute gravity feedforward voltage for the given mechanism and position."""
    if mechanism == "Elevator":
        return kg
    if mechanism == "Arm":
        # Assumes pos=0 is horizontal where gravity torque is maximized (cos(0) = 1)
        return kg * float(np.cos(pos))
    return 0.0

def get_true_constants(cfg: PlantConfig) -> dict[str, float]:
    """Derive theoretical SVA (and gravity) voltage constants from mechanism specs."""

    stall_torque, free_speed = MOTORS[cfg.motor_name]
    # Guard against zero or non-positive ratio/radius values
    g = max(cfg.gear_ratio, 1e-6)
    r = max(cfg.radius_m, 1e-6)

    if cfg.mechanism == "Arm":
        # Rotational model using point-mass moment of inertia m * r^2
        inertia = cfg.mass_kg * (r**2)
        v_per_torque = V_NOM / (stall_torque * g)
        ks = cfg.mu_static * cfg.mass_kg * GRAVITY * r * v_per_torque
        kv = (V_NOM * g) / free_speed
        ka = inertia * v_per_torque
        kg = cfg.mass_kg * GRAVITY * r * v_per_torque
        return {"ks": ks, "kv": kv, "ka": ka, "kg": kg}

    # Linear model (Elevator and Drivetrain): map motor torque to output force
    v_per_force = (V_NOM * r) / (stall_torque * g)
    f_norm = cfg.mass_kg * GRAVITY
    ks = cfg.mu_static * f_norm * v_per_force
    kv = (V_NOM * g) / (free_speed * r)
    ka = cfg.mass_kg * v_per_force
    kg = cfg.mass_kg * GRAVITY * v_per_force if cfg.mechanism == "Elevator" else 0.0
    return {"ks": ks, "kv": kv, "ka": ka, "kg": kg}

def step_plant(
    pos: float,
    vel: float,
    voltage: float,
    cfg: PlantConfig,
    dt: float = DT,
) -> tuple[float, float, float]:
    """Advance mechanism state (pos, vel) by dt seconds under applied voltage.
    Returns updated (pos, vel, acc).
    """
    gains = get_true_constants(cfg)
    ks, kv, ka, kg = gains["ks"], gains["kv"], gains["ka"], gains["kg"]
    ka_safe = max(ka, 1e-6)

    u = float(np.clip(voltage, -V_NOM, V_NOM))
    # Substep explicit Euler updates so fast electrical/mechanical time constants stay stable
    substeps = max(1, int(np.ceil(dt * kv / ka_safe / 0.1)))
    sub_dt = dt / substeps
    acc = 0.0

    for _ in range(substeps):
        u_grav = gravity_voltage(pos, kg, cfg.mechanism)
        net_no_motion = u - u_grav

        # Static friction hold: stay stationary if nearly stopped and net effort <= kS
        if abs(vel) < 1e-3 and abs(net_no_motion) <= ks:
            return pos, 0.0, 0.0

        acc = (net_no_motion - ks * sgn(vel) - kv * vel) / ka_safe
        next_vel = vel + acc * sub_dt
        # Snap near-zero velocity to 0 when static friction can hold the load
        if abs(next_vel) < 1e-3 and abs(net_no_motion) <= ks:
            next_vel = 0.0
        pos += next_vel * sub_dt
        vel = next_vel

    return pos, vel, acc