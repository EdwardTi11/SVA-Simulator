# System Design: FRC SVA-PID Physics Simulator

## 1. Problem & Target Users

* **Users:** MorTorq Robot subteam during early stages of build season
* **The Problem:** During Build Season, Build Team Programmers programs mechanisms such as drivetrain and elevator that may not be avaliable in the early stages.

## 2. System Architecture & Control Model
The application separates control/physics simulation (`src/controls/`) from UI rendering (`src/sim.py` and `src/plot_graph.py`):
- **Physics & Plant Configuration (`src/controls/physics.py` — `PlantConfig`, `step_plant`, `get_true_constants`):** Models `Drivetrain`, `Elevator`, and `Arm` mechanisms using Kraken X60 motor parameters, gear ratios, mass (`mass_kg`), static friction (`mu_static`), and mechanism geometry (wheel/spool radius or arm center-of-mass distance), including gravity load ($k_G$) for elevators and arms.
- **System Identification (`src/controls/sysid.py` — `run_sysid_routine`, `fit_sva_gains`):** Runs WPILib-style quasistatic and dynamic characterization routines to generate synthetic telemetry and fits feedforward gains ($k_S$, $k_V$, $k_A$, and $k_G$) via ordinary least squares (`np.linalg.lstsq`).
- **Trajectory & Feedback/LQR Control (`src/controls/control.py` — `build_quintic_trajectory`, `synthesize_lqr_gains`, `simulate_closed_loop`):** Generates smooth quintic reference trajectories and simulates a discrete control loop with voltage clamping and optional LQR gain synthesis (`scipy.linalg.solve_discrete_are`) alongside feedback gains.
- **Interactive Dashboard (`src/sim.py`, `src/plot_graph.py`):** Exposes mechanism selection, physical parameters, trajectory targets, and control settings via Streamlit controls (`filter_mode=None` on dropdowns) and visualizes position tracking and control effort split using Altair charts.
- **Tunable Parameters:** Mechanism type (`Elevator`, `Drivetrain`, `Arm`), gear ratio (`gear_ratio`), mass (`mass_kg`), static friction (`mu_static`), radius/length, trajectory target (`target_pos`), duration, and feedback gains ($k_P$ and $k_D$).

## 3. Why Streamlit & Alternative Approaches
I chose **Streamlit** as a practical way to build an interactive Python dashboard without front-end HTML/CSS/JS boilerplate while keeping the entire simulation and plotting stack in Python.

#### 3.1. Rejected Approach: Monolithic `math_model.py` with Incline Angle
An earlier iteration grouped physics, OLS gain fitting, trajectory generation, and closed-loop simulation into a single `math_model.py` file using a generic incline angle (`incline_deg`) and `RobotParams`. While useful for getting an initial end-to-end prototype running quickly, it treats mechanism geometry too generally compared to dedicated `Drivetrain`, `Elevator`, and `Arm` models calculated differently according to the files in `src/controls/`.

#### 3.2. Alternative Approach: WPILib Simulation with AdvantageScope
Using WPILib simulation with AdvantageScope aligns with MorTorq's Java robot codebase and is well-suited for close-to-hardware tuning and log inspection. However, it introduces extra project/AdvantageScope setup overhead compared to a lightweight Python + Streamlit tool, which is faster to iterate with for quick early build-season estimates.

## 4. Limitations & Trade-Offs
- **Finite-Difference Differentiation & Step Noise:** Computing velocity and acceleration via `np.gradient` on discrete step/ramp data introduces boundary and step-edge estimation error, which can pull fitted $k_A$ values away from theoretical constants.
- **Discrete Simulation & Hardware Simplifications:** The plant uses discrete-time steps and simplified friction/gravity models rather than full multi-body dynamics or real RIO/CAN bus latency, so gains serve as a starting point rather than a replacement for on-robot tuning.