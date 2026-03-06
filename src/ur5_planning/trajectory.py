"""
Trajectory planning module for the UR5 manipulator.

Provides joint-space and Cartesian-space trajectory generation using
polynomial interpolation, linear interpolation, and trapezoidal velocity
profiles.
"""

import numpy as np
from scipy.interpolate import CubicSpline


class TrajectoryPlanner:
    """Trajectory generator for the UR5 manipulator.

    Supports:
    - Joint-space linear interpolation (LSPB / trapezoidal velocity profile)
    - Joint-space cubic-spline interpolation through via points
    - Cartesian-space straight-line interpolation
    """

    # ------------------------------------------------------------------
    # Joint-space trajectories
    # ------------------------------------------------------------------

    @staticmethod
    def joint_linear(
        q_start: np.ndarray,
        q_end: np.ndarray,
        n_steps: int = 100,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Generate a joint-space trajectory with a trapezoidal velocity profile.

        A symmetric trapezoidal (LSPB) profile is applied independently to
        each joint so that all joints start and finish simultaneously.

        Args:
            q_start: Starting joint configuration (6,) in radians.
            q_end:   Goal joint configuration (6,) in radians.
            n_steps: Number of time steps.

        Returns:
            Tuple ``(t, q, qd, qdd)`` where

            * ``t``   – normalised time vector of length *n_steps* in [0, 1].
            * ``q``   – (n_steps × 6) position array (rad).
            * ``qd``  – (n_steps × 6) velocity array (rad / step).
            * ``qdd`` – (n_steps × 6) acceleration array (rad / step²).
        """
        q_start = np.asarray(q_start, dtype=float)
        q_end = np.asarray(q_end, dtype=float)

        t = np.linspace(0.0, 1.0, n_steps)
        tb = 0.25  # blend time ratio

        s = np.where(
            t < tb,
            0.5 * t**2 / tb,
            np.where(
                t <= 1.0 - tb,
                t - tb / 2.0,
                1.0 - 0.5 * (1.0 - t) ** 2 / tb,
            ),
        )

        sd = np.where(
            t < tb,
            t / tb,
            np.where(t <= 1.0 - tb, 1.0, (1.0 - t) / tb),
        )

        sdd = np.where(
            t < tb,
            1.0 / tb,
            np.where(t <= 1.0 - tb, 0.0, -1.0 / tb),
        )

        dq = q_end - q_start
        q = q_start + np.outer(s, dq)
        qd = np.outer(sd, dq)
        qdd = np.outer(sdd, dq)

        return t, q, qd, qdd

    @staticmethod
    def joint_spline(
        via_points: np.ndarray,
        n_steps: int = 200,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Generate a smooth joint-space trajectory through a set of via points.

        A natural cubic spline is fitted through the via points for each joint.

        Args:
            via_points: (m × 6) array of m joint configurations (rad).
            n_steps:    Total number of output time steps.

        Returns:
            Tuple ``(t, q, qd, qdd)`` — same layout as :meth:`joint_linear`.

        Raises:
            ValueError: If fewer than two via points are provided.
        """
        via_points = np.asarray(via_points, dtype=float)
        if via_points.ndim != 2 or via_points.shape[0] < 2:
            raise ValueError("via_points must be an (m≥2) × 6 array.")

        m = via_points.shape[0]
        t_via = np.linspace(0.0, 1.0, m)
        t_fine = np.linspace(0.0, 1.0, n_steps)

        cs = CubicSpline(t_via, via_points, bc_type="natural")
        q = cs(t_fine)
        qd = cs(t_fine, 1)
        qdd = cs(t_fine, 2)

        return t_fine, q, qd, qdd

    # ------------------------------------------------------------------
    # Cartesian-space trajectory
    # ------------------------------------------------------------------

    @staticmethod
    def cartesian_linear(
        T_start: np.ndarray,
        T_end: np.ndarray,
        n_steps: int = 100,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Generate a straight-line Cartesian trajectory between two poses.

        Position is linearly interpolated; orientation is interpolated via
        SLERP (spherical linear interpolation).

        Args:
            T_start: Starting 4×4 homogeneous transform.
            T_end:   Goal 4×4 homogeneous transform.
            n_steps: Number of interpolation steps.

        Returns:
            Tuple ``(t, positions, rotations)`` where

            * ``t``         – normalised time vector of length *n_steps*.
            * ``positions`` – (n_steps × 3) position array (m).
            * ``rotations`` – (n_steps × 3 × 3) rotation matrix array.
        """
        T_start = np.asarray(T_start, dtype=float)
        T_end = np.asarray(T_end, dtype=float)

        t = np.linspace(0.0, 1.0, n_steps)
        p_start = T_start[:3, 3]
        p_end = T_end[:3, 3]
        positions = np.outer(1 - t, p_start) + np.outer(t, p_end)

        R_start = T_start[:3, :3]
        R_end = T_end[:3, :3]
        rotations = np.array(
            [_slerp(R_start, R_end, ti) for ti in t]
        )

        return t, positions, rotations

    # ------------------------------------------------------------------
    # Analysis utilities
    # ------------------------------------------------------------------

    @staticmethod
    def compute_path_length(positions: np.ndarray) -> float:
        """Compute the total Cartesian path length.

        Args:
            positions: (n × 3) array of Cartesian positions.

        Returns:
            Total path length in metres.
        """
        positions = np.asarray(positions, dtype=float)
        diffs = np.diff(positions, axis=0)
        return float(np.sum(np.linalg.norm(diffs, axis=1)))

    @staticmethod
    def compute_joint_displacement(q: np.ndarray) -> np.ndarray:
        """Compute per-joint total angular displacement along a trajectory.

        Args:
            q: (n × 6) joint angle array (rad).

        Returns:
            6-vector of total absolute angular displacement per joint (rad).
        """
        q = np.asarray(q, dtype=float)
        return np.sum(np.abs(np.diff(q, axis=0)), axis=0)


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _slerp(R0: np.ndarray, R1: np.ndarray, t: float) -> np.ndarray:
    """Spherical linear interpolation between two rotation matrices.

    Args:
        R0: Starting 3×3 rotation matrix.
        R1: Ending 3×3 rotation matrix.
        t:  Interpolation parameter in [0, 1].

    Returns:
        Interpolated 3×3 rotation matrix.
    """
    R_rel = R1 @ R0.T
    angle = np.arccos(np.clip((np.trace(R_rel) - 1.0) / 2.0, -1.0, 1.0))
    if abs(angle) < 1e-9:
        return R0.copy()
    axis = (
        1.0
        / (2.0 * np.sin(angle))
        * np.array(
            [
                R_rel[2, 1] - R_rel[1, 2],
                R_rel[0, 2] - R_rel[2, 0],
                R_rel[1, 0] - R_rel[0, 1],
            ]
        )
    )
    # Rodrigues' rotation formula
    K = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ]
    )
    R_interp = np.eye(3) + np.sin(t * angle) * K + (1 - np.cos(t * angle)) * K @ K
    return R_interp @ R0
