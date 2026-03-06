# UR5 Trajectory Planning

A Python library for trajectory planning of the Universal Robots UR5 6-DOF manipulator, with Forward Kinematics (FK), Inverse Kinematics (IK), trajectory generation, and visualization.

---

## Features

| Module | Capability |
|---|---|
| `kinematics` | FK via DH parameters, numerical IK (Jacobian + Armijo line search), geometric Jacobian |
| `trajectory` | Joint-space linear (trapezoidal velocity profile), joint-space cubic spline, Cartesian straight-line interpolation (SLERP orientation), path-length / displacement analysis |
| `visualization` | 3-D robot stick-figure, Cartesian path plot, joint position / velocity / acceleration profiles |

---

## Project Structure

```
UR5-Trajectory-Planning/
├── main.py                        # End-to-end demo script
├── requirements.txt
├── src/
│   └── ur5_planning/
│       ├── __init__.py
│       ├── kinematics.py          # FK, IK, Jacobian
│       ├── trajectory.py          # Trajectory generators & analysis
│       └── visualization.py       # Matplotlib plotting helpers
└── tests/
    ├── test_kinematics.py
    └── test_trajectory.py
```

---

## Installation

```bash
pip install -r requirements.txt
```

Dependencies: `numpy`, `scipy`, `matplotlib`.

---

## Quick Start

```python
import numpy as np
from src.ur5_planning import UR5Kinematics, TrajectoryPlanner, TrajectoryVisualizer

# Forward Kinematics
kin = UR5Kinematics()
q = np.array([0, -np.pi/4, np.pi/2, -np.pi/4, 0, 0])
T = kin.fk(q)
print("End-effector position:", kin.position(T))

# Inverse Kinematics
T_target = kin.fk(q)
q_sol, converged = kin.ik(T_target)
print("IK converged:", converged)

# Trajectory planning
planner = TrajectoryPlanner()
t, positions, rotations = planner.cartesian_linear(kin.fk(np.zeros(6)), T_target)
print("Path length:", planner.compute_path_length(positions), "m")

# Visualization (saved to PNG)
import matplotlib; matplotlib.use("Agg")
frames = kin.fk_all_frames(q)
fig = TrajectoryVisualizer.plot_robot(frames)
fig.savefig("robot.png")
```

Run the full demo:

```bash
python main.py
```

---

## Running Tests

```bash
python -m pytest tests/ -v
```

---

## UR5 DH Parameters

The library uses the official Universal Robots Modified DH parameters:

| Joint | a (m) | d (m) | α (rad) |
|---|---|---|---|
| 1 | 0 | 0.089159 | π/2 |
| 2 | −0.425 | 0 | 0 |
| 3 | −0.39225 | 0 | 0 |
| 4 | 0 | 0.10915 | π/2 |
| 5 | 0 | 0.09465 | −π/2 |
| 6 | 0 | 0.0823 | 0 |

Source: [Universal Robots DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)
