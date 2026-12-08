# FRC SVA-PID Physics Simulator

A physics-based simulator for modeling an FRC robot mechanism using **Static-Velocity-Acceleration (SVA) feedforward** and **PID feedback control**.

The simulator allows users to adjust physical parameters, generate synthetic telemetry, estimate feedforward gains ($k_S$, $k_V$, $k_A$, $k_G$), and evaluate closed-loop position tracking.

Built with Python, NumPy, Pandas, Altair, and Streamlit.

## Features

- **Physics Modeling:** Simulates mass, friction, viscous drag, and gravity.
- **SVA Feedforward:** Estimates $k_S$, $k_V$, and $k_A$ through least-squares regression.
- **PID Control:** Implements proportional, integral, and derivative feedback.
- **Trajectory Generation:** Generates smooth quintic reference trajectories.
- **Interactive Dashboard:** Adjust physical parameters and control gains using Streamlit.
- **Performance Metrics:** Displays position RMSE and maximum tracking error.

## Project Structure

```text
.
├── sim.py           # Streamlit dashboard
├── math_model.py    # Physics, regression, and PID simulation
├── plot_graph.py    # Altair visualization utilities
├── pyproject.toml   # Project dependencies
├── uv.lock          # Locked dependency versions
└── README.md
```

## Physics Model

The simulator models four primary forces:

- Inertial force
- Viscous drag
- Static friction
- Gravity

The required mechanism force is approximated by:

$$F = ma + bv + \mu_s N\mathrm{sgn}(v) + mg\sin(\theta)$$

Where $m$ is mass, $a$ is acceleration, $b$ is viscous drag, $v$ is velocity, $\mu_s$ is the friction coefficient, and $\theta$ is the incline angle.

The normal force is:

$$N = mg\cos(\theta)$$

Force is converted into motor voltage using a configurable voltage-per-Newton scaling factor.

## Parameters

Parameters are defined in the `RobotParams` dataclass in `math_model.py`. Core physical, trajectory, and controller parameters are exposed via sliders in `sim.py`, while environment constants use fixed defaults.

| Category | Parameter | Default | UI Control |
|---|---|---:|:---:|
| Physical | `mass_kg` | 45.0 kg | Slider |
| Physical | `mu_static` | 0.08 | Slider |
| Physical | `incline_deg` | 0.0° | Slider |
| Trajectory | `target_pos` | 5.0 rot | Slider |
| Trajectory | `duration` | 2.5 s | Slider |
| PID | `kp` | 4.0 | Slider |
| PID | `ki` | 0.5 | Slider |
| PID | `kd` | 0.2 | Slider |
| Fixed Constant | `viscous_drag` | 18.0 | Fixed |
| Fixed Constant | `gravity` | 9.81 m/s² | Fixed |
| Fixed Constant | `voltage_per_n` | 0.035 V/N | Fixed |
| Fixed Constant | `dt` | 0.02 s | Fixed |
| Fixed Constant | `u_max` | 12.0 V | Fixed |

## SVA Feedforward Regression

The simulator estimates three feedforward gains from synthetic telemetry:

- $k_S$: Compensates for static friction.
- $k_V$: Compensates for velocity-dependent resistance.
- $k_A$: Compensates for inertial resistance.

The feedforward voltage is:

$$V_{FF} = k_S\mathrm{sgn}(v_{ref}) + k_Vv_{ref} + k_Aa_{ref} + k_G$$

The $k_G$ term accounts for gravitational bias. Gains are estimated using NumPy's least-squares solver (`np.linalg.lstsq`).

## PID Feedback Control

The PID controller calculates position error:

$$e(t) = x_{ref}(t) - x(t)$$

The feedback voltage is:

$$V_{FB} = k_Pe(t) + k_I\int e(t)\,dt + k_D\frac{de(t)}{dt}$$

Feedforward and feedback are combined into the final motor command:

$$V_{total} = \mathrm{clip}(V_{FF}+V_{FB},-V_{max},V_{max})$$

Integral limiting and conditional integration help prevent integral windup during voltage saturation.

## Simulation Workflow

```text
User Parameters
      |
      v
RobotParams
      |
      v
Synthetic Telemetry
      |
      v
SVA Gain Regression
      |
      v
Reference Trajectory
      |
      v
Feedforward + PID
      |
      v
Voltage Saturation
      |
      v
Physics Simulation
      |
      v
Performance Metrics
```

The `math_model.py` module handles telemetry generation, gain regression, trajectory generation, and closed-loop simulation. The `sim.py` module provides parameter configuration and visualization.

## Installation

**Requirements:** Python 3.10+ and [uv](https://docs.astral.sh/uv/getting-started/installation/).

Clone the repository:

```bash
git clone <repository-url>
cd <repository-folder>
```

Install dependencies:

```bash
uv sync
```

Run the simulator:

```bash
uv run streamlit run sim.py
```

Streamlit will provide a local URL to access the interactive dashboard.

## Limitations

- Telemetry is synthetically generated rather than collected from a physical robot.
- The physics model simplifies real-world motor and mechanism behavior.
- Motor response is approximated using voltage-to-force scaling.
- Simulation accuracy depends on the selected physical constants.
- Calculated gains are estimates and require real-world validation before use on a robot.

## Future Improvements

- Import real FRC characterization logs.
- Add motor-specific electrical and mechanical models.
- Compare simulations against actual robot telemetry.
- Support multiple mechanisms and configurable gearing.

---

**Built as a high school robotics engineering final project.**
