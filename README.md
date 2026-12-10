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
├── src/
│   ├── math_model.py       # Physics, regression, and PID simulation
│   ├── plot_graph.py       # Altair visualization utilities
│   └── sim.py              # Streamlit dashboard
├── tests/
│   └── test_math_model.py  # Unit tests for math_model.py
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

Run the simulator:

```bash
streamlit run src/sim.py
```

Streamlit will provide a local URL to access the interactive dashboard.

## Running Tests

Run the test suite:

```bash
uv run pytest
```

## Usage
Once the Streamlit dashboard opens in your browser, use the sidebar sliders to configure mechanism parameters (`mass_kg`, `mu_static`, `incline_deg`, `target_pos`, `duration`) and PID gains (`kp`, `ki`, `kd`). The dashboard automatically estimates SVA feedforward gains ($k_S, k_V, k_A, k_G$) and plots closed-loop position tracking and voltage effort.

**Built as a high school robotics engineering final project.**