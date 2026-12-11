import streamlit as st

from controls.control import simulate_closed_loop, synthesize_lqr_gains
from controls.physics import PlantConfig, get_true_constants
from controls.sysid import fit_sva_gains, run_sysid_routine
from plot_graph import create_chart

# Safe physical bounds per mechanism so SysId never stalls and units stay intuitive
LIMITS = {
    "Elevator": {
        "ratio": (4.0, 35.0, 12.0, 0.5),
        "mass": (2.0, 25.0, 10.0, 0.5),
        "radius_label": "Spool Radius (m)",
        "radius": (0.015, 0.06, 0.025, 0.005),
        "target_label": "Target Height (m)",
        "target": (0.1, 2.0, 1.0, 0.05),
    },
    "Drivetrain": {
        "ratio": (3.0, 16.0, 6.75, 0.05),
        "mass": (30.0, 80.0, 55.0, 1.0),
        "radius_label": "Wheel Radius (m)",
        "radius": (0.03, 0.10, 0.05, 0.005),
        "target_label": "Target Distance (m)",
        "target": (0.5, 10.0, 2.0, 0.25),
    },
    "Arm": {
        "ratio": (20.0, 150.0, 50.0, 1.0),
        "mass": (1.0, 20.0, 6.0, 0.5),
        "radius_label": "Arm COM Length (m)",
        "radius": (0.15, 0.80, 0.40, 0.01),
        "target_label": "Target Angle (rad)",
        "target": (0.2, 3.14, 1.57, 0.05),
    },
}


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
        filter_mode=None,
    )
    lim = LIMITS[mechanism]

    gear_ratio = st.sidebar.slider(
        "Gear Ratio (G)", *lim["ratio"], key=f"ratio_{mechanism}"
    )
    mass_kg = st.sidebar.slider(
        "Mass (kg)", *lim["mass"], key=f"mass_{mechanism}"
    )
    mu_static = st.sidebar.slider("Static Friction (mu_s)", 0.0, 0.35, 0.10, 0.01)
    radius_m = st.sidebar.slider(
        lim["radius_label"], *lim["radius"], key=f"radius_{mechanism}"
    )

    # Trajectory & Control Controls
    st.sidebar.header("Trajectory & Control")
    target_pos = st.sidebar.slider(
        lim["target_label"], *lim["target"], key=f"target_{mechanism}"
    )
    duration = st.sidebar.slider("Duration (s)", 1.0, 10.0, 2.5, 0.25)
    loop_type = st.sidebar.selectbox(
        "Control Mode", options=["Position"], index=0, filter_mode=None
    )
    auto_lqr = st.sidebar.checkbox("Auto-synthesize LQR gains", value=True)

    cfg = PlantConfig(
        mechanism=mechanism,
        motor_name="Kraken X60",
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

    kp = st.sidebar.slider("kP", 0.0, 150.0, float(min(default_kp, 150.0)), 0.1)
    kd = st.sidebar.slider("kD", 0.0, 25.0, float(min(default_kd, 25.0)), 0.05)

    sim_out = simulate_closed_loop(
        cfg=cfg,
        duration=duration,
        target_pos=target_pos,
        sva_gains=fitted,
        pid_gains={"kp": kp, "ki": 0.0, "kd": kd},
    )

    # Fitted SVA Metrics
    unit_suffix = " (rad)" if mechanism == "Arm" else " (m)"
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
    err_cols[0].metric(f"Position RMSE{unit_suffix}", f"{sim_out['rmse']:.4f}")
    err_cols[1].metric(f"Max Abs Error{unit_suffix}", f"{sim_out['max_err']:.4f}")

    # Charts
    left, right = st.columns(2)
    with left:
        st.subheader("Position Trajectory")
        st.altair_chart(create_chart(sim_out["pos_chart"]), width="stretch", theme="streamlit")

    with right:
        st.subheader("Control Effort Split (Volts)")
        st.altair_chart(create_chart(sim_out["effort_chart"]), width="stretch", theme="streamlit")


if __name__ == "__main__":
    main()