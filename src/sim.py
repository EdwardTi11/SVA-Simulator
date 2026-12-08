import streamlit as st
import altair as alt

from math_model import RobotParams, simulate_sva_pid
from plot_graph import create_chart

def main():
    st.set_page_config(page_title="FRC SVA-PID Physics Simulator", layout="wide")

    # Theme
    dark = st.sidebar.toggle("🌙 Dark Mode", value=False)

    if dark:
        st.markdown("""
            <style>
                .stApp {
                    background-color: #0E1117;
                    color: #F1F5F9;
                }

                [data-testid="stSidebar"] {
                    background-color: #171B24;
                }

                /* Sidebar headings and labels */
                [data-testid="stSidebar"] h1,
                [data-testid="stSidebar"] h2,
                [data-testid="stSidebar"] h3,
                [data-testid="stSidebar"] p,
                [data-testid="stSidebar"] label,
                [data-testid="stSidebar"] [data-testid="stMarkdownContainer"] {
                    color: #F1F5F9 !important;
                }

                /* Toolbar */
                [data-testid="stHeader"],
                [data-testid="stToolbar"] {
                    background-color: #0E1117;
                }

                /* Metrics */
                [data-testid="stMetric"] {
                    background-color: #1E2430;
                    padding: 12px;
                    border-radius: 10px;
                }

                [data-testid="stMetricLabel"] {
                    color: #AAB4C5;
                }

                [data-testid="stMetricValue"] {
                    color: #FFFFFF;
                }

                /* Main headings */
                h1, h2, h3 {
                    color: #F1F5F9 !important;
                }
            </style>
        """, unsafe_allow_html=True)

    st.title("FRC SVA-PID Physics Simulator")
    st.caption("Adjust robot physical constants and simulation settings to regress kS, kV, and kA and simulate closed-loop SVA-PID tracking.")

    # Robot parameters
    st.sidebar.header("Robot Physical Parameters")
    mass_kg = st.sidebar.slider("Robot Weight / Mass (kg)", 5.0, 120.0, 45.0, 1.0)
    mu_static = st.sidebar.slider("Static Friction (mu_s)", 0.0, 0.5, 0.08, 0.01)
    viscous_drag = st.sidebar.slider("Viscous Drag", 0.0, 60.0, 18.0, 0.5)
    gravity = st.sidebar.slider("Gravity (m/s^2)", 0.0, 20.0, 9.81, 0.05)
    incline_deg = st.sidebar.slider("Incline / Tilt (deg)", -45.0, 90.0, 0.0, 1.0)
    voltage_per_n = st.sidebar.slider("Voltage per Newton (V/N)", 0.005, 0.200, 0.035, 0.005, format="%.3f")
    u_max = st.sidebar.slider("Max Voltage Limit (V)", 2.0, 24.0, 12.0, 0.5)

    # Trajectory
    st.sidebar.header("Trajectory & Time Step")
    target_pos = st.sidebar.slider("Target Position (rot)", 0.5, 20.0, 5.0, 0.5)
    duration = st.sidebar.slider("Duration (s)", 1.0, 10.0, 2.5, 0.25)
    dt = st.sidebar.select_slider("Time Step dt (s)", [0.005, 0.01, 0.02, 0.05], value=0.02)

    # PID
    st.sidebar.header("PID Feedback Gains")
    kp = st.sidebar.slider("kP (Proportional)", 0.0, 20.0, 4.0, 0.1)
    ki = st.sidebar.slider("kI (Integral)", 0.0, 10.0, 0.5, 0.1)
    kd = st.sidebar.slider("kD (Derivative)", 0.0, 5.0, 0.2, 0.05)

    params = RobotParams(
        mass_kg=mass_kg, mu_static=mu_static,
        viscous_drag=viscous_drag, gravity=gravity,
        incline_deg=incline_deg, voltage_per_n=voltage_per_n,
        dt=dt, duration=duration, target_pos=target_pos, u_max=u_max,
    )

    results = simulate_sva_pid(params, kp, ki, kd)

    # Metrics
    cols = st.columns(5)
    values = [
        ("Regressed kS", f"{results['ks']:.3f}"),
        ("Regressed kV", f"{results['kv']:.3f}"),
        ("Regressed kA", f"{results['ka']:.3f}"),
        ("Position RMSE", f"{results['rmse']:.4f} rot"),
        ("Max Abs Error", f"{results['max_err']:.4f} rot"),
    ]

    for col, (label, value) in zip(cols, values):
        col.metric(label, value)

    # Charts
    left, right = st.columns(2)

    with left:
        st.subheader("Position Tracking (Rotations)")
        st.altair_chart(create_chart(results["pos_chart"], dark), width='stretch')

    with right:
        st.subheader("Control Effort Split (Volts)")
        st.altair_chart(create_chart(results["effort_chart"], dark), width='stretch')

if __name__ == "__main__":
    main()