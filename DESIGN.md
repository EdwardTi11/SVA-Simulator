# System Design: FRC SVA-PID Physics Simulator

## 1. Problem & Target Users

* **Users:** MorTorq Robot subteam during early stages of build season
* **The Problem:** During Build Season, Build Team Programmers programs mechanisms such as drivetrain and elevator that may not be avaliable in the early stages.

## 2. System Architecture & Control Model
The application separates mathematical simulation (`math_model.py`) from UI rendering (`sim.py` and `plot_graph.py`):
* **Physics & Telemetry (`RobotParams`, `make_sample_log`):** Models inertial force ($ma$), viscous drag ($bv$), static/Coulomb friction ($\mu_s N\mathrm{sgn}(v)$), and gravity ($mg\sin(\theta)$) to generate synthetic characterization data with realistic sensor noise.
* **SVA Feedforward Regression (`fit_sva_from_physics`):** Uses ordinary least squares (`np.linalg.lstsq`) to estimate $k_S, k_V, k_A,$ and $k_G$ directly from voltage and motion data without relying on known friction constants.
* **Trajectory & Closed-Loop PID (`build_reference_profile`, `simulate_sva_pid`):** Generates smooth quintic reference trajectories and simulates a 50 Hz (`dt = 0.02s`) control loop with $\pm 12\text{V}$ battery clamping and conditional integration anti-windup.
* **Interactive Dashboard (`sim.py`, `plot_graph.py`):** Exposes physical and PID parameters via Streamlit sliders and visualizes position tracking and voltage effort split using Altair charts.
- **Tunable Parameters:** Robot mass (`mass_kg`), static friction ($\mu_s$), incline angle (`incline_deg`), trajectory displacement (`target_pos`), duration, and PID gains ($k_P$ and $k_D$). Note that $k_I$ is set to 0, as it is common practice in FRC for it to not be used.

## 3. Why Streamlit & Alternative Approaches
I chose **Streamlit** both as a personal learning opportunity to build interactive Python data apps without front-end HTML/CSS/JS boilerplate, and because it fits the team's workflow well.

## 4. Limitations
* Telemetry is synthetically generated rather than collected from a physical robot.
* The physics model simplifies real-world motor and mechanism behavior.
* Motor response is approximated using voltage-to-force scaling.
* Simulation accuracy depends on the selected physical constants.
* Calculated gains are estimates and require real-world validation before use on a robot.