import streamlit as st

from controls.control import simulate_closed_loop, synthesize_lqr_gains
from controls.physics import MOTORS, PlantConfig, get_true_constants
from plot_graph import create_chart
from controls.sysid import fit_sva_gains, run_sysid_routine

def main() -> None:
    st.set_page_config(page_title="FRC SVA-PID Physics Simulator", layout="wide")

    st.title("FRC SVA-PID Physics Simulator")
    st.caption(
        "Simulate FRC mechanism controls, run WPILib-style SysId routines, fit SVA gains, "
        "and evaluate closed-loop trajectory tracking."
    )

    # Mechanism & Hardware Controls
    st.sidebar.header("Mechanism & Hardware")
    mechanism = st.sidebar.selectbox(
        "Mechanism Type",
        options=["Elevator", "Drivetrain", "Arm"],
        index=0,
    )
    motor_name = st.sidebar.selectbox(
        "Motor",
        options=list(MOTORS.keys()),
        index=0,
    )
    gear_ratio = st.sidebar.slider("Gear Ratio (G)", 1.0, 100.0, 10.0, 0.5)
    mass_kg = st.sidebar.slider("Mass (kg)", 2.0, 120.0, 20.0, 1.0)
    mu_static = st.sidebar.slider("Static Friction (mu_s)", 0.0, 0.6, 0.10, 0.01)

    radius_label = "Arm COM Length (m)" if mechanism == "Arm" else "Wheel / Spool Radius (m)"
    default_radius = 0.45 if mechanism == "Arm" else 0.05
    radius_m = st.sidebar.slider(radius_label, 0.01, 1.50, default_radius, 0.01)

    # Trajectory & Control Controls
    st.sidebar.header("Trajectory & Control")
    target_pos = st.sidebar.slider("Target Position", 0.25, 20.0, 2.0, 0.25)
    duration = st.sidebar.slider("Duration (s)", 1.0, 10.0, 2.5, 0.25)
    loop_type = st.sidebar.selectbox("Control Mode", options=["Position", "Velocity"], index=0)
    auto_lqr = st.sidebar.checkbox("Auto-synthesize LQR gains", value=True)

    cfg = PlantConfig(
        mechanism=mechanism,
        motor_name=motor_name,
        gear_ratio=gear_ratio,
        mass_kg=mass_kg,
        mu_static=mu_static,
        radius_m=radius_m,
    )

    sysid_df = run_sysid_routine(cfg)
    fitted = fit_sva_gains(sysid_df, mechanism)
    true_gains = get_true_constants(cfg)

    if auto_lqr:
        lqr = synthesize_lqr_gains(
            kv=fitted["kv"],
            ka=fitted["ka"],
            target_pos=target_pos,
            duration=duration,
            loop_type=loop_type,
        )
        default_kp = round(lqr["kp"], 2)
        default_kd = round(lqr["kd"], 3)
    else:
        default_kp = 4.0
        default_kd = 0.2

    kp = st.sidebar.slider("kP", 0.0, 50.0, float(min(default_kp, 50.0)), 0.1)
    kd = st.sidebar.slider("kD", 0.0, 10.0, float(min(default_kd, 10.0)), 0.05)

    sim_out = simulate_closed_loop(
        cfg=cfg,
        duration=duration,
        target_pos=target_pos,
        sva_gains=fitted,
        pid_gains={"kp": kp, "ki": 0.0, "kd": kd},
    )

    # Fitted SVA Metrics
    sva_cols = st.columns(4)
    sva_metrics = [
        ("Fitted kS (V)", f"{fitted['ks']:.3f}", f"Theory: {true_gains['ks']:.3f}"),
        ("Fitted kV", f"{fitted['kv']:.4f}", f"Theory: {true_gains['kv']:.4f}"),
        ("Fitted kA", f"{fitted['ka']:.4f}", f"Theory: {true_gains['ka']:.4f}"),
        ("Fitted kG (V)", f"{fitted['kg']:.3f}", f"Theory: {true_gains['kg']:.3f}"),
    ]
    for col, (label, val, delta) in zip(sva_cols, sva_metrics):
        col.metric(label, val, delta=delta)

    # Tracking Error Metrics
    err_cols = st.columns(2)
    err_cols[0].metric("Position RMSE", f"{sim_out['rmse']:.4f}")
    err_cols[1].metric("Max Abs Error", f"{sim_out['max_err']:.4f}")

    # Charts
    left, right = st.columns(2)
    with left:
        st.subheader("Position Trajectory")
        st.altair_chart(create_chart(sim_out["pos_chart"]), use_container_width=True, theme="streamlit")

    with right:
        st.subheader("Control Effort Split (Volts)")
        st.altair_chart(create_chart(sim_out["effort_chart"]), use_container_width=True, theme="streamlit")

if __name__ == "__main__":
    main()