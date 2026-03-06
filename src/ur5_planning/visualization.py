"""
Visualization module for the UR5 trajectory planner.

Provides helper functions to plot:
- Robot arm configuration (stick figure)
- End-effector Cartesian path
- Joint angle / velocity / acceleration profiles over time
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 – registers 3-D projection


class TrajectoryVisualizer:
    """Collection of plotting utilities for UR5 trajectories."""

    # ------------------------------------------------------------------
    # Robot arm plot
    # ------------------------------------------------------------------

    @staticmethod
    def plot_robot(
        frames: list[np.ndarray],
        ax: plt.Axes | None = None,
        title: str = "UR5 Configuration",
    ) -> plt.Figure:
        """Draw a stick-figure representation of the UR5 in a given configuration.

        Args:
            frames: List of 4×4 homogeneous transforms (base → each joint frame),
                    as returned by :meth:`UR5Kinematics.fk_all_frames`.
            ax:     Existing 3-D Matplotlib axes to draw on.  If *None* a new
                    figure is created.
            title:  Plot title.

        Returns:
            The Matplotlib figure.
        """
        if ax is None:
            fig = plt.figure()
            ax = fig.add_subplot(111, projection="3d")
        else:
            fig = ax.get_figure()

        points = np.array([T[:3, 3] for T in frames])
        ax.plot(points[:, 0], points[:, 1], points[:, 2], "o-", lw=2)
        ax.scatter(*points[0], color="green", s=80, zorder=5, label="Base")
        ax.scatter(*points[-1], color="red", s=80, zorder=5, label="End-effector")

        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.set_title(title)
        ax.legend()
        return fig

    # ------------------------------------------------------------------
    # Cartesian path
    # ------------------------------------------------------------------

    @staticmethod
    def plot_cartesian_path(
        positions: np.ndarray,
        ax: plt.Axes | None = None,
        title: str = "End-Effector Cartesian Path",
        label: str = "Path",
    ) -> plt.Figure:
        """Plot the Cartesian path of the end-effector in 3-D.

        Args:
            positions: (n × 3) array of end-effector positions (m).
            ax:        Existing 3-D axes.  If *None* a new figure is created.
            title:     Plot title.
            label:     Legend label for the path.

        Returns:
            The Matplotlib figure.
        """
        positions = np.asarray(positions, dtype=float)
        if ax is None:
            fig = plt.figure()
            ax = fig.add_subplot(111, projection="3d")
        else:
            fig = ax.get_figure()

        ax.plot(positions[:, 0], positions[:, 1], positions[:, 2], label=label)
        ax.scatter(*positions[0], color="green", s=60, zorder=5, label="Start")
        ax.scatter(*positions[-1], color="red", s=60, zorder=5, label="End")

        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.set_title(title)
        ax.legend()
        return fig

    # ------------------------------------------------------------------
    # Joint-space profiles
    # ------------------------------------------------------------------

    @staticmethod
    def plot_joint_profiles(
        t: np.ndarray,
        q: np.ndarray,
        qd: np.ndarray | None = None,
        qdd: np.ndarray | None = None,
        joint_labels: list[str] | None = None,
        title: str = "Joint Trajectory Profiles",
    ) -> plt.Figure:
        """Plot joint position (and optionally velocity / acceleration) over time.

        Args:
            t:            1-D time vector of length n.
            q:            (n × 6) joint position array (rad).
            qd:           (n × 6) joint velocity array (rad/s).  Optional.
            qdd:          (n × 6) joint acceleration array (rad/s²).  Optional.
            joint_labels: Labels for each joint.  Defaults to J1 … J6.
            title:        Overall figure title (suptitle).

        Returns:
            The Matplotlib figure.
        """
        if joint_labels is None:
            joint_labels = [f"J{i + 1}" for i in range(q.shape[1])]

        n_plots = 1 + (qd is not None) + (qdd is not None)
        fig, axes = plt.subplots(n_plots, 1, figsize=(10, 3 * n_plots), sharex=True)
        if n_plots == 1:
            axes = [axes]

        axes[0].set_ylabel("Position (rad)")
        for i in range(q.shape[1]):
            axes[0].plot(t, q[:, i], label=joint_labels[i])
        axes[0].legend(loc="upper right", fontsize="small")
        axes[0].grid(True)

        idx = 1
        if qd is not None:
            axes[idx].set_ylabel("Velocity (rad/s)")
            for i in range(qd.shape[1]):
                axes[idx].plot(t, qd[:, i], label=joint_labels[i])
            axes[idx].legend(loc="upper right", fontsize="small")
            axes[idx].grid(True)
            idx += 1

        if qdd is not None:
            axes[idx].set_ylabel("Acceleration (rad/s²)")
            for i in range(qdd.shape[1]):
                axes[idx].plot(t, qdd[:, i], label=joint_labels[i])
            axes[idx].legend(loc="upper right", fontsize="small")
            axes[idx].grid(True)

        axes[-1].set_xlabel("Normalised time")
        fig.suptitle(title)
        fig.tight_layout()
        return fig

    # ------------------------------------------------------------------
    # Combined trajectory overview
    # ------------------------------------------------------------------

    @staticmethod
    def plot_trajectory_overview(
        t: np.ndarray,
        q: np.ndarray,
        positions: np.ndarray,
        title: str = "Trajectory Overview",
    ) -> plt.Figure:
        """Side-by-side Cartesian path and joint-position profile.

        Args:
            t:         1-D normalised time vector.
            q:         (n × 6) joint angle array (rad).
            positions: (n × 3) end-effector positions (m).
            title:     Overall figure title.

        Returns:
            The Matplotlib figure.
        """
        fig = plt.figure(figsize=(14, 5))
        fig.suptitle(title)

        # 3-D path
        ax3d = fig.add_subplot(121, projection="3d")
        TrajectoryVisualizer.plot_cartesian_path(positions, ax=ax3d)
        # Joint positions
        ax2d = fig.add_subplot(122)
        for i in range(q.shape[1]):
            ax2d.plot(t, q[:, i], label=f"J{i + 1}")
        ax2d.set_xlabel("Normalised time")
        ax2d.set_ylabel("Joint angle (rad)")
        ax2d.set_title("Joint Positions")
        ax2d.legend(loc="upper right", fontsize="small")
        ax2d.grid(True)

        fig.tight_layout()
        return fig
