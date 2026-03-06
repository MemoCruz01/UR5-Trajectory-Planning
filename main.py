"""
Main entry point – demonstrates UR5 FK, IK, trajectory planning and
visualization in a short self-contained example.

Usage
-----
    python main.py
"""

import numpy as np
import matplotlib

matplotlib.use("Agg")  # non-interactive backend

from src.ur5_planning import UR5Kinematics, TrajectoryPlanner, TrajectoryVisualizer


def main() -> None:
    kin = UR5Kinematics()
    planner = TrajectoryPlanner()

    # ------------------------------------------------------------------
    # 1. Forward Kinematics
    # ------------------------------------------------------------------
    q_home = np.zeros(6)
    T_home = kin.fk(q_home)
    print("=== Forward Kinematics ===")
    print(f"Home configuration joint angles: {np.degrees(q_home)} deg")
    print(f"End-effector position (home): {kin.position(T_home)}")

    q_config = np.array([0, -np.pi / 4, np.pi / 2, -np.pi / 4, 0, 0])
    T_config = kin.fk(q_config)
    print(f"\nConfig joint angles: {np.degrees(q_config).round(1)} deg")
    print(f"End-effector position: {kin.position(T_config).round(4)}")

    # ------------------------------------------------------------------
    # 2. Inverse Kinematics
    # ------------------------------------------------------------------
    print("\n=== Inverse Kinematics ===")
    q_ik, converged = kin.ik(T_config, initial_guess=np.zeros(6))
    T_ik = kin.fk(q_ik)
    print(f"IK converged: {converged}")
    print(f"IK joint angles:         {np.degrees(q_ik).round(3)} deg")
    print(f"IK end-effector position: {kin.position(T_ik).round(4)}")
    print(f"Position error:          {np.linalg.norm(kin.position(T_ik) - kin.position(T_config)):.2e} m")

    # ------------------------------------------------------------------
    # 3. Trajectory Planning
    # ------------------------------------------------------------------
    print("\n=== Trajectory Planning ===")
    t, q_traj, qd_traj, qdd_traj = planner.joint_linear(q_home, q_config, n_steps=100)
    print(f"Linear trajectory: {len(t)} steps")
    print(f"Joint displacement: {planner.compute_joint_displacement(q_traj).round(4)} rad")

    via = np.array([
        [0, 0, 0, 0, 0, 0],
        [0, -np.pi / 4, 0, 0, 0, 0],
        [0, -np.pi / 4, np.pi / 2, 0, 0, 0],
        q_config,
    ], dtype=float)
    t_sp, q_sp, qd_sp, qdd_sp = planner.joint_spline(via, n_steps=200)
    print(f"Spline trajectory through {len(via)} via-points: {len(t_sp)} steps")

    # Cartesian straight-line
    t_c, positions, _ = planner.cartesian_linear(T_home, T_config, n_steps=100)
    path_len = planner.compute_path_length(positions)
    print(f"Cartesian path length: {path_len:.4f} m")

    # ------------------------------------------------------------------
    # 4. Visualization (saved to files – non-interactive)
    # ------------------------------------------------------------------
    print("\n=== Visualization ===")

    frames = kin.fk_all_frames(q_config)
    fig_robot = TrajectoryVisualizer.plot_robot(frames, title="UR5 Configuration")
    fig_robot.savefig("robot_config.png", dpi=100)
    print("Saved robot_config.png")

    fig_profiles = TrajectoryVisualizer.plot_joint_profiles(
        t, q_traj, qd_traj, qdd_traj, title="Linear Trajectory Profiles"
    )
    fig_profiles.savefig("joint_profiles.png", dpi=100)
    print("Saved joint_profiles.png")

    fig_overview = TrajectoryVisualizer.plot_trajectory_overview(
        t, q_traj, positions, title="Trajectory Overview"
    )
    fig_overview.savefig("trajectory_overview.png", dpi=100)
    print("Saved trajectory_overview.png")

    print("\nDone.")


if __name__ == "__main__":
    main()
