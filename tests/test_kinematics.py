"""Tests for the UR5Kinematics module."""

import numpy as np
import pytest
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from src.ur5_planning.kinematics import UR5Kinematics, _dh_transform


class TestDHTransform:
    def test_identity_at_zero(self):
        """Zero-twist, zero-length DH link with theta=0 should yield identity."""
        T = _dh_transform(0.0, 0.0, 0.0, 0.0)
        np.testing.assert_allclose(T, np.eye(4), atol=1e-12)

    def test_shape(self):
        T = _dh_transform(0.1, 0.05, np.pi / 4, np.pi / 6)
        assert T.shape == (4, 4)

    def test_bottom_row(self):
        """Bottom row must always be [0, 0, 0, 1]."""
        T = _dh_transform(0.3, 0.1, np.pi / 3, np.pi / 2)
        np.testing.assert_allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=1e-12)

    def test_rotation_is_orthogonal(self):
        T = _dh_transform(0.1, 0.2, np.pi / 6, np.pi / 4)
        R = T[:3, :3]
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)


class TestForwardKinematics:
    def setup_method(self):
        self.kin = UR5Kinematics()

    def test_fk_returns_4x4(self):
        T = self.kin.fk(np.zeros(6))
        assert T.shape == (4, 4)

    def test_fk_bottom_row(self):
        T = self.kin.fk(np.array([0.1, -0.2, 0.3, -0.4, 0.5, -0.6]))
        np.testing.assert_allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=1e-12)

    def test_fk_rotation_orthogonal(self):
        q = np.array([0.1, -np.pi / 4, np.pi / 2, -np.pi / 4, 0.0, 0.0])
        T = self.kin.fk(q)
        R = T[:3, :3]
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-10)

    def test_fk_wrong_size_raises(self):
        with pytest.raises(ValueError):
            self.kin.fk(np.zeros(3))

    def test_fk_all_frames_length(self):
        frames = self.kin.fk_all_frames(np.zeros(6))
        assert len(frames) == 7  # base + 6 joint frames

    def test_fk_all_frames_last_equals_fk(self):
        q = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        frames = self.kin.fk_all_frames(q)
        T_fk = self.kin.fk(q)
        np.testing.assert_allclose(frames[-1], T_fk, atol=1e-12)

    def test_fk_home_position(self):
        """At home config (all zeros) the end-effector should reach a known pose."""
        T = self.kin.fk(np.zeros(6))
        p = UR5Kinematics.position(T)
        # At home config the arm extends in a specific direction determined by DH params
        assert np.linalg.norm(p) > 0.5, "End-effector should be away from base origin."

    def test_position_helper(self):
        T = self.kin.fk(np.zeros(6))
        p = UR5Kinematics.position(T)
        assert p.shape == (3,)
        np.testing.assert_allclose(p, T[:3, 3])

    def test_rotation_helper(self):
        T = self.kin.fk(np.zeros(6))
        R = UR5Kinematics.rotation(T)
        assert R.shape == (3, 3)
        np.testing.assert_allclose(R, T[:3, :3])


class TestInverseKinematics:
    def setup_method(self):
        self.kin = UR5Kinematics()

    def test_ik_convergence(self):
        q_target = np.array([0.0, -np.pi / 4, np.pi / 2, -np.pi / 4, 0.0, 0.0])
        T_target = self.kin.fk(q_target)
        q_sol, converged = self.kin.ik(T_target, initial_guess=np.zeros(6))
        assert converged, "IK should converge for a reachable target."

    def test_ik_position_error_small(self):
        q_target = np.array([0.1, -0.3, 0.5, -0.2, 0.1, 0.0])
        T_target = self.kin.fk(q_target)
        q_sol, _ = self.kin.ik(T_target, initial_guess=q_target + 0.1)
        T_sol = self.kin.fk(q_sol)
        pos_err = np.linalg.norm(
            UR5Kinematics.position(T_sol) - UR5Kinematics.position(T_target)
        )
        assert pos_err < 1e-4, f"Position error {pos_err:.2e} m too large."

    def test_ik_wrong_target_shape_raises(self):
        with pytest.raises(ValueError):
            self.kin.ik(np.eye(3))

    def test_jacobian_shape(self):
        J = self.kin._jacobian(np.zeros(6))
        assert J.shape == (6, 6)
