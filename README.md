# FRC SVA-PID Physics Simulator

A physics-based simulator for modeling FRC robot mechanisms (**Drivetrain**, **Elevator**, and **Arm**) using **Static-Velocity-Acceleration (SVA) feedforward** and **PID / LQR feedback control**.

The simulator allows users to configure mechanism hardware and trajectory settings, run WPILib-style System Identification (SysId) characterization routines, estimate feedforward gains ($k_S$, $k_V$, $k_A$, $k_G$) via ordinary least squares (OLS), and evaluate closed-loop tracking performance.

Built with Python, SciPy, NumPy, Pandas, Altair, and Streamlit.

## Features

- **Mechanism Physics Modeling:** Simulates Drivetrain, Elevator, and Arm dynamics with Kraken X60 motor specs, gear ratios, mechanism geometry, friction, and gravity compensation.
- **SysId & OLS Regression:** Runs quasistatic and dynamic characterization routines and estimates $k_S$, $k_V$, $k_A$, and $k_G$.
- **Trajectory & LQR/PID Control:** Generates smooth quintic reference trajectories and supports LQR gain synthesis alongside feedback control.
- **Interactive Dashboard:** Adjust mechanism parameters, trajectory targets, and control gains using Streamlit.
- **Performance Metrics:** Displays position RMSE and maximum tracking error alongside position and control-effort charts.

## Project Structure

```text
├── src/
│   ├── controls/
│   │   ├── control.py      # Quintic trajectory, LQR synthesis & closed-loop simulation
│   │   ├── physics.py      # PlantConfig, motor specs & step_plant dynamics
│   │   └── sysid.py        # SysId routine & OLS SVA gain regression
│   ├── plot_graph.py       # Altair visualization utilities
│   └── sim.py              # Streamlit dashboard
├── tests/
│   └── test_math.py        # Unit tests for physics, SysId, and control modules
├── .gitignore
├── AI_LOG.md
├── DESIGN.md
├── pyproject.toml          # Project dependencies & pytest config
├── README.md
└── uv.lock                 # Locked dependency versions
```

## Installation

**Requirements:** Python 3.10+ and [uv](https://docs.astral.sh/uv/getting-started/installation/).

Clone the repository:

```bash
git clone https://github.com/EdwardTi11/SVA-Simulator.git
cd SVA-Simulator
```

Install dependencies:

```bash
uv sync
```

## Usage:

Run the simulator:

```bash
uv run streamlit run src/sim.py
```

Once the Streamlit dashboard opens in your browser, use the sidebar to select the mechanism type (`Elevator`, `Drivetrain`, `Arm`) and configure hardware, trajectory, and gain settings (`gear_ratio`, `mass_kg`, `mu_static`, radius/length, `target_pos`, `duration`, `kp`, `kd`). The dashboard fits SVA feedforward gains from SysId data and plots closed-loop position tracking and voltage effort.

## Running Tests

Run the test suite:

```bash
uv run pytest
```

Running this command should output 7 passed.

These 7 tests verify the end-to-end workflow across mechanisms (synthetic SysId telemetry -> gain fitting -> LQR synthesis -> quintic trajectory generation -> closed-loop simulation), along with edge cases such as low-mass, small-spool elevators and stability/tracking on high-gear-ratio arms.

**Built as a high school robotics engineering final project.**