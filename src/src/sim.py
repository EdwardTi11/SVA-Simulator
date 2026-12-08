import streamlit as st

from .math_model import RobotParams, simulate_sva_pid

def main():
    st.set_page_config(page_title="FRC SVA-PID Physics Simulator", layout="wide")
    st.title("FRC SVA-PID Physics Simulator")
    st.caption(
        "Adjust robot physical constants and simulation settings to regress kS, kV, and kA "
        "and simulate closed-loop SVA-PID tracking."
    )

    st.sidebar.header("Robot Physical Parameters")
    mass_kg = st.sidebar.slider("Robot Weight / Mass (kg)", 5.0, 120.0, value=45.0, step=1.0)
    mu_static = st.sidebar.slider("Static Friction (mu_s)", 0.0, 0.5, value=0.08, step=0.01)
    viscous_drag = st.sidebar.slider("Viscous Drag", 0.0, 60.0, value=18.0, step=0.5)
    gravity = st.sidebar.slider("Gravity (m/s^2)", 0.0, 20.0, value=9.81, step=0.05)
    incline_deg = st.sidebar.slider("Incline / Tilt (deg)", -45.0, 90.0, value=0.0, step=1.0)
    voltage_per_n = st.sidebar.slider(
        "Voltage per Newton (V/N)", 0.005, 0.200, value=0.035, step=0.005, format="%.3f"
    )
    u_max = st.sidebar.slider("Max Voltage Limit (V)", 2.0, 24.0, value=12.0, step=0.5)

    st.sidebar.header("Trajectory & Time Step")
    target_pos = st.sidebar.slider("Target Position (rot)", 0.5, 20.0, value=5.0, step=0.5)
    duration = st.sidebar.slider("Duration (s)", 1.0, 10.0, value=2.5, step=0.25)
    dt = st.sidebar.select_slider("Time Step dt (s)", options=[0.005, 0.01, 0.02, 0.05], value=0.02)

    st.sidebar.header("PID Feedback Gains")
    kp = st.sidebar.slider("kP (Proportional)", 0.0, 20.0, value=4.0, step=0.1)
    ki = st.sidebar.slider("kI (Integral)", 0.0, 10.0, value=0.5, step=0.1)
    kd = st.sidebar.slider("kD (Derivative)", 0.0, 5.0, value=0.2, step=0.05)

    params = RobotParams(
        mass_kg=mass_kg,
        mu_static=mu_static,
        viscous_drag=viscous_drag,
        gravity=gravity,
        incline_deg=incline_deg,
        voltage_per_n=voltage_per_n,
        dt=dt,
        duration=duration,
        target_pos=target_pos,
        u_max=u_max,
    )

    results = simulate_sva_pid(params=params, kp=kp, ki=ki, kd=kd)

    m1, m2, m3, m4, m5 = st.columns(5)
    m1.metric("Regressed kS", f"{results['ks']:.3f}")
    m2.metric("Regressed kV", f"{results['kv']:.3f}")
    m3.metric("Regressed kA", f"{results['ka']:.3f}")
    m4.metric("Position RMSE", f"{results['rmse']:.4f} rot")
    m5.metric("Max Abs Error", f"{results['max_err']:.4f} rot")

    col_left, col_right = st.columns(2)
    with col_left:
        st.subheader("Position Tracking (Rotations)")
        st.line_chart(results["pos_chart"])
    with col_right:
        st.subheader("Control Effort Split (Volts)")
        st.line_chart(results["effort_chart"])

if __name__ == "__main__":
    main()