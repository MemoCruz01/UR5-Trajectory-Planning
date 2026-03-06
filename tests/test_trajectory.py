"""Tests for the TrajectoryPlanner module."""

import numpy as np
import pytest
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from src.ur5_planning.trajectory import TrajectoryPlanner
from src.ur5_planning.kinematics import UR5Kinematics


class TestJointLinear:
    def setup_method(self):
        self.planner = TrajectoryPlanner()
        self.q_start = np.zeros(6)
        self.q_end = np.array([0.0, -np.pi / 4, np.pi / 2, -np.pi / 4, 0.0, 0.0])

    def test_output_shapes(self):
        t, q, qd, qdd = self.planner.joint_linear(self.q_start, self.q_end, n_steps=50)
        assert t.shape == (50,)
        assert q.shape == (50, 6)
        assert qd.shape == (50, 6)
        assert qdd.shape == (50, 6)

    def test_start_and_end(self):
        t, q, qd, qdd = self.planner.joint_linear(self.q_start, self.q_end)
        np.testing.assert_allclose(q[0], self.q_start, atol=1e-12)
        np.testing.assert_allclose(q[-1], self.q_end, atol=1e-12)

    def test_time_normalised(self):
        t, *_ = self.planner.joint_linear(self.q_start, self.q_end, n_steps=100)
        assert abs(t[0]) < 1e-12
        assert abs(t[-1] - 1.0) < 1e-12

    def test_displacement(self):
        t, q, *_ = self.planner.joint_linear(self.q_start, self.q_end)
        disp = self.planner.compute_joint_displacement(q)
        expected = np.abs(self.q_end - self.q_start)
        np.testing.assert_allclose(disp, expected, atol=1e-10)


class TestJointSpline:
    def setup_method(self):
        self.planner = TrajectoryPlanner()

    def test_output_shapes(self):
        via = np.array([
            [0, 0, 0, 0, 0, 0],
            [0, -np.pi / 4, 0, 0, 0, 0],
            [0, -np.pi / 4, np.pi / 2, 0, 0, 0],
        ], dtype=float)
        t, q, qd, qdd = self.planner.joint_spline(via, n_steps=150)
        assert t.shape == (150,)
        assert q.shape == (150, 6)

    def test_start_and_end(self):
        via = np.array([
            [0.1, 0.2, 0.3, 0.0, 0.0, 0.0],
            [0.4, 0.5, 0.6, 0.0, 0.0, 0.0],
        ], dtype=float)
        t, q, *_ = self.planner.joint_spline(via, n_steps=100)
        np.testing.assert_allclose(q[0], via[0], atol=1e-10)
        np.testing.assert_allclose(q[-1], via[-1], atol=1e-10)

    def test_too_few_via_points_raises(self):
        with pytest.raises(ValueError):
            self.planner.joint_spline(np.array([[0, 0, 0, 0, 0, 0]]))


class TestCartesianLinear:
    def setup_method(self):
        self.kin = UR5Kinematics()
        self.planner = TrajectoryPlanner()
        self.T_start = self.kin.fk(np.zeros(6))
        self.T_end = self.kin.fk(
            np.array([0.0, -np.pi / 4, np.pi / 2, -np.pi / 4, 0.0, 0.0])
        )

    def test_output_shapes(self):
        t, pos, rot = self.planner.cartesian_linear(self.T_start, self.T_end, n_steps=80)
        assert t.shape == (80,)
        assert pos.shape == (80, 3)
        assert rot.shape == (80, 3, 3)

    def test_start_position(self):
        t, pos, _ = self.planner.cartesian_linear(self.T_start, self.T_end)
        np.testing.assert_allclose(pos[0], self.T_start[:3, 3], atol=1e-12)

    def test_end_position(self):
        t, pos, _ = self.planner.cartesian_linear(self.T_start, self.T_end)
        np.testing.assert_allclose(pos[-1], self.T_end[:3, 3], atol=1e-12)

    def test_path_length_positive(self):
        _, pos, _ = self.planner.cartesian_linear(self.T_start, self.T_end)
        length = self.planner.compute_path_length(pos)
        assert length > 0.0


class TestAnalysis:
    def test_path_length_zero_for_stationary(self):
        positions = np.tile([0.1, 0.2, 0.3], (50, 1))
        length = TrajectoryPlanner.compute_path_length(positions)
        assert abs(length) < 1e-12

    def test_joint_displacement_zero_stationary(self):
        q = np.tile([0.0, 0.1, 0.2, 0.3, 0.4, 0.5], (30, 1))
        disp = TrajectoryPlanner.compute_joint_displacement(q)
        np.testing.assert_allclose(disp, np.zeros(6), atol=1e-12)
