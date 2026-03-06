"""
UR5 Kinematics module.

Implements Forward Kinematics (FK) and Inverse Kinematics (IK) for the
Universal Robots UR5 6-DOF manipulator using Denavit-Hartenberg (DH) parameters.

DH parameters sourced from Universal Robots documentation:
  https://www.universal-robots.com/articles/ur/application-installation/
  dh-parameters-for-calculations-of-kinematics-and-dynamics/
"""

import numpy as np


# UR5 Modified DH parameters: [a, d, alpha, theta_offset]
# a      – link length (m)
# d      – link offset (m)
# alpha  – link twist (rad)
# theta_offset – joint angle offset (rad)
UR5_DH_PARAMS = np.array(
    [
        #   a,        d,         alpha,     theta_offset
        [0.0,      0.089159,   np.pi / 2,  0.0],
        [-0.425,   0.0,        0.0,        0.0],
        [-0.39225, 0.0,        0.0,        0.0],
        [0.0,      0.10915,    np.pi / 2,  0.0],
        [0.0,      0.09465,   -np.pi / 2,  0.0],
        [0.0,      0.0823,     0.0,        0.0],
    ]
)

# Joint limits (rad)
JOINT_LIMITS = np.array(
    [
        [-2 * np.pi, 2 * np.pi],
        [-2 * np.pi, 2 * np.pi],
        [-2 * np.pi, 2 * np.pi],
        [-2 * np.pi, 2 * np.pi],
        [-2 * np.pi, 2 * np.pi],
        [-2 * np.pi, 2 * np.pi],
    ]
)


def _dh_transform(a: float, d: float, alpha: float, theta: float) -> np.ndarray:
    """Compute a single Denavit-Hartenberg homogeneous transformation matrix.

    Args:
        a:     Link length (m).
        d:     Link offset (m).
        alpha: Link twist (rad).
        theta: Joint angle (rad).

    Returns:
        4×4 homogeneous transformation matrix.
    """
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    return np.array(
        [
            [ct,       -st,        0.0,  a],
            [st * ca,   ct * ca,  -sa,  -sa * d],
            [st * sa,   ct * sa,   ca,   ca * d],
            [0.0,       0.0,       0.0,  1.0],
        ]
    )


class UR5Kinematics:
    """Forward and Inverse Kinematics solver for the UR5 manipulator.

    Attributes:
        dh_params:    6×4 array of DH parameters (a, d, alpha, theta_offset).
        joint_limits: 6×2 array of (min, max) joint angle limits in radians.
    """

    def __init__(
        self,
        dh_params: np.ndarray = UR5_DH_PARAMS,
        joint_limits: np.ndarray = JOINT_LIMITS,
    ) -> None:
        self.dh_params = np.asarray(dh_params, dtype=float)
        self.joint_limits = np.asarray(joint_limits, dtype=float)
        self.n_joints = self.dh_params.shape[0]

    # ------------------------------------------------------------------
    # Forward Kinematics
    # ------------------------------------------------------------------

    def fk(self, joint_angles: np.ndarray) -> np.ndarray:
        """Compute the end-effector pose from joint angles.

        Args:
            joint_angles: Array of 6 joint angles (rad).

        Returns:
            4×4 homogeneous transformation matrix representing the
            end-effector pose in the base frame.

        Raises:
            ValueError: If the length of *joint_angles* does not match the
                number of joints.
        """
        joint_angles = np.asarray(joint_angles, dtype=float)
        if joint_angles.shape != (self.n_joints,):
            raise ValueError(
                f"Expected {self.n_joints} joint angles, got {joint_angles.shape}."
            )

        T = np.eye(4)
        for i, (a, d, alpha, offset) in enumerate(self.dh_params):
            theta = joint_angles[i] + offset
            T = T @ _dh_transform(a, d, alpha, theta)
        return T

    def fk_all_frames(self, joint_angles: np.ndarray) -> list[np.ndarray]:
        """Compute transformation matrices for every joint frame.

        Args:
            joint_angles: Array of 6 joint angles (rad).

        Returns:
            List of 4×4 homogeneous matrices T_0i for i in [0, n_joints].
            The first element is the identity (base frame) and the last
            element is the end-effector frame.
        """
        joint_angles = np.asarray(joint_angles, dtype=float)
        if joint_angles.shape != (self.n_joints,):
            raise ValueError(
                f"Expected {self.n_joints} joint angles, got {joint_angles.shape}."
            )

        frames = [np.eye(4)]
        T = np.eye(4)
        for i, (a, d, alpha, offset) in enumerate(self.dh_params):
            theta = joint_angles[i] + offset
            T = T @ _dh_transform(a, d, alpha, theta)
            frames.append(T.copy())
        return frames

    # ------------------------------------------------------------------
    # Inverse Kinematics (numerical)
    # ------------------------------------------------------------------

    def ik(
        self,
        target_pose: np.ndarray,
        initial_guess: np.ndarray | None = None,
        max_iterations: int = 200,
        tolerance: float = 1e-6,
    ) -> tuple[np.ndarray, bool]:
        """Solve Inverse Kinematics numerically using the Jacobian pseudo-inverse.

        The solver iteratively refines an initial joint configuration to
        minimise the pose error between the current end-effector pose and the
        *target_pose*.  An Armijo backtracking line search is used to choose an
        appropriate step size each iteration.

        Args:
            target_pose:    4×4 desired end-effector homogeneous transform.
            initial_guess:  Initial joint angles (rad).  When *None*, the
                            home configuration (all zeros) is used.
            max_iterations: Maximum number of Newton–Raphson iterations.
            tolerance:      Convergence threshold on the pose error norm.

        Returns:
            Tuple ``(joint_angles, converged)`` where *joint_angles* is the
            solution array and *converged* is ``True`` if the solver reached
            the requested tolerance.
        """
        target_pose = np.asarray(target_pose, dtype=float)
        if target_pose.shape != (4, 4):
            raise ValueError("target_pose must be a 4×4 matrix.")

        if initial_guess is None:
            q = np.zeros(self.n_joints)
        else:
            q = np.asarray(initial_guess, dtype=float).copy()

        lam = 1e-4  # damping factor for pseudo-inverse

        for _ in range(max_iterations):
            T_current = self.fk(q)
            error = self._pose_error(T_current, target_pose)
            err_norm = np.linalg.norm(error)

            if err_norm < tolerance:
                return q, True

            J = self._jacobian(q)
            # Damped least-squares pseudo-inverse
            J_pinv = J.T @ np.linalg.inv(J @ J.T + lam * np.eye(6))
            dq = J_pinv @ error

            # Armijo backtracking line search
            step = 1.0
            for _ in range(20):
                q_new = np.clip(
                    q + step * dq,
                    self.joint_limits[:, 0],
                    self.joint_limits[:, 1],
                )
                new_err = np.linalg.norm(
                    self._pose_error(self.fk(q_new), target_pose)
                )
                if new_err < err_norm:
                    break
                step *= 0.5
            q = q_new

        return q, False

    # ------------------------------------------------------------------
    # Jacobian
    # ------------------------------------------------------------------

    def _jacobian(self, joint_angles: np.ndarray) -> np.ndarray:
        """Compute the 6×n geometric Jacobian at the given joint configuration.

        In the Craig modified DH convention the rotation axis of joint i
        (0-indexed) is the z-axis of frame i+1, so we index into ``frames``
        with ``i + 1``.

        Args:
            joint_angles: Array of n joint angles (rad).

        Returns:
            6×n Jacobian matrix.
        """
        frames = self.fk_all_frames(joint_angles)
        T_ee = frames[-1]
        p_ee = T_ee[:3, 3]

        J = np.zeros((6, self.n_joints))
        for i in range(self.n_joints):
            # frames[0] is the identity base frame; frames[i+1] is the frame
            # obtained after applying joint i's DH transform.  In the Craig
            # modified DH convention the z-axis stored in frames[i+1] is the
            # rotation axis for joint i.
            T_i = frames[i + 1]
            z_i = T_i[:3, 2]       # rotation axis of joint i
            p_i = T_i[:3, 3]       # origin of joint i frame
            J[:3, i] = np.cross(z_i, p_ee - p_i)
            J[3:, i] = z_i
        return J

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _pose_error(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
        """Compute a 6-vector pose error (position + orientation).

        Args:
            T_current: Current 4×4 homogeneous transform.
            T_target:  Target 4×4 homogeneous transform.

        Returns:
            6-vector [dx, dy, dz, drx, dry, drz].
        """
        pos_error = T_target[:3, 3] - T_current[:3, 3]

        R_current = T_current[:3, :3]
        R_target = T_target[:3, :3]
        R_error = R_target @ R_current.T
        # Extract axis-angle from rotation error
        angle = np.arccos(
            np.clip((np.trace(R_error) - 1.0) / 2.0, -1.0, 1.0)
        )
        if abs(angle) < 1e-9:
            ori_error = np.zeros(3)
        else:
            ori_error = angle / (2.0 * np.sin(angle)) * np.array(
                [
                    R_error[2, 1] - R_error[1, 2],
                    R_error[0, 2] - R_error[2, 0],
                    R_error[1, 0] - R_error[0, 1],
                ]
            )

        return np.concatenate([pos_error, ori_error])

    @staticmethod
    def position(T: np.ndarray) -> np.ndarray:
        """Extract the position vector from a homogeneous transform.

        Args:
            T: 4×4 homogeneous transformation matrix.

        Returns:
            3-vector [x, y, z] in metres.
        """
        return T[:3, 3]

    @staticmethod
    def rotation(T: np.ndarray) -> np.ndarray:
        """Extract the rotation matrix from a homogeneous transform.

        Args:
            T: 4×4 homogeneous transformation matrix.

        Returns:
            3×3 rotation matrix.
        """
        return T[:3, :3]
