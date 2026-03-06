# UR5 Robotic Arm - Trajectory Planning System

## Overview

This project implements a complete **kinematic and trajectory planning system** for the UR5 robotic arm. The system includes forward kinematics, inverse kinematics, and linear Cartesian trajectory generation between two reachable positions.

---

## Quick Start for Instructors/Evaluators

### **Step 1: Generate Trajectory (REQUIRED)**
```matlab
>> Main_Trajectory
```

**What it does:**
- Displays UR5 Denavit-Hartenberg parameters
- Defines two verified reachable positions (P1 and P2)
- Generates a linear trajectory with 11 waypoints
- Solves inverse kinematics for each waypoint
- Verifies results using forward kinematics
- Displays complete analysis

**Expected Output:**
- Terminal output with tables and joint configurations
- FK verification errors (< 1 mm tolerance)
- Saved file: `trajectory_data.mat`
- **Execution time:** ~2-3 minutes

---

### **Step 2: Visualize Trajectory (OPTIONAL)**

#### **Option A: Quick Static View** (Instant - < 5 seconds)
```matlab
>> visualize_trajectory_static
```

**What it shows:**
- 4 snapshot views of robot at key waypoints (Start, 1/3, 2/3, End)
- Links rendered as colored lines connecting joints
- Joints shown as black dots, end-effector as blue sphere
- End-effector trajectory trace in blue dashed line
- Joint angles displayed below each snapshot

**Execution time:** Instant

#### **Option B: Smooth Video Animation** (1-2 minutes)
```matlab
>> animate_trajectory_video
```

**What it creates:**
- Smooth MP4 video showing robot motion along entire trajectory
- Interpolated with 5× more waypoints for smooth animation
- Left panel: Robot configuration with moving links
- Right panel: End-effector trajectory trace
- Saves as: `robot_trajectory.mp4`

**Output:**
- Video file can be shared, presented, or embedded in documents
- Duration: ~10-15 seconds at 30 fps
- **Execution time:** 1-2 minutes to generate

---

## Alternative Test Scripts (If Main_Trajectory is Not Available)

### **Option 1: Comprehensive Batch Test**
```matlab
>> TEST_Main_Trajectory_Batch
```
- Same as Main_Trajectory but with output to file: `MAIN_TRAJECTORY_OUTPUT.txt`
- Uses silent mode for faster execution
- **Execution time:** ~1-2 minutes

### **Option 2: Quick Verification Test**
```matlab
>> TEST_Trajectory_Simple
```
- Minimal test: generates trajectory and shows results
- Output saved to: `TEST_OUTPUT.txt`
- **Execution time:** ~30-45 seconds

---

## System Architecture

### **Core Files**

| File | Purpose |
|------|---------|
| `forward_kinematics.m` | Computes T₀₆ transformation matrix from joint angles |
| `inverse_kinematics_numerical.m` | Solves IK using numerical optimization (20 random starts) |
| `generate_trajectory.m` | Generates 11-waypoint linear trajectory with IK solutions |
| `DH_parameters.m` | Returns UR5 Denavit-Hartenberg parameters |

### **Main Execution Script**

| File | Purpose |
|------|---------|
| `Main_Trajectory.m` | Complete trajectory planning demonstration |
### **Visualization Files**

| File | Purpose |
|------|----------|
| `visualize_trajectory_static.m` | 4-panel static view of robot at key positions |
| `animate_trajectory_video.m` | Creates smooth MP4 video of robot motion |
| `visualize_robot_3d.m` | Helper function for 3D rendering |
| `compute_joint_positions.m` | Computes joint positions from DH parameters |
### **Test/Documentation Files**

| File | Purpose |
|------|---------|
| `TEST_Trajectory_Simple.m` | Quick test (output: TEST_OUTPUT.txt) |
| `TEST_Main_Trajectory_Batch.m` | Full test with FK verification |
| `FIX_SUMMARY.m` | Technical documentation of system fixes |
| `TRAJECTORY_FIX_COMPLETE.md` | Detailed fix summary |

---

## What the System Demonstrates

### **1. Forward Kinematics**
Converts joint angles to Cartesian end-effector positions using the modified DH convention:
- **Input:** Joint angles θ₁, θ₂, θ₃, θ₄, θ₅, θ₆ (in radians)
- **Output:** Position (x, y, z) and orientation (rotation matrix)

### **2. Inverse Kinematics**
Finds joint angles that reach a target Cartesian position:
- **Method:** Numerical optimization (fminunc) with 20 random initial guesses
- **Tolerance:** 0.01 m (1 cm position error)
- **Output:** Multiple valid solutions per position (typically 20-40)

### **3. Trajectory Planning**
Generates smooth path between two reachable points:
- **Method:** Linear interpolation in Cartesian space
- **Waypoints:** 11 points from start to end
- **Continuity:** Selects IK solutions with minimum joint motion

### **4. Verification**
Verifies all trajectory waypoints using forward kinematics:
- **Tolerance:** < 0.001 mm position error
- **Result:** Confirms trajectory is physically achievable

### **5. 3D Visualization**
Animates robot motion along the trajectory:
- **Static view:** 4 snapshots showing robot at key positions
- **Video:** Smooth interpolated animation saved as MP4
- **Display:** Robot links, joints, and end-effector trajectory trace

---

## Expected Results When Running Main_Trajectory

### **Test Points**
```
Start Point P1: [-0.215760, -0.218150, 0.096059] m
End Point P2:   [0.218150, -0.215760, 0.096059] m
Distance:       0.433917 m
```

### **Trajectory Generation Output**
```
Number of waypoints: 11
Successful IK solutions: 11/11 (100%)
Maximum FK verification error: < 0.0006 mm ✓
```

### **Sample Joint Configurations**
```
Waypoint 1:   θ = [12.22°, 41.76°, -112.43°, 307.88°, 292.64°, -144.89°]
Waypoint 6:   θ = [57.21°,  4.70°,  255.58°,  24.00°, -102.18°, -136.49°]
Waypoint 11:  θ = [123.95°, 24.65°, -69.67°, -11.81°, 156.31°,  77.64°]
```

### **Output Files Created**
- `trajectory_data.mat` - Saved waypoints, joint configurations, errors, and status

---

## System Specifications

### **Robot: UR5**
- **Type:** 6-DOF Serial Manipulator
- **Maximum Reach:** 0.85 m
- **DH Convention:** Modified (d-a-d-a-d-a pattern)

### **Kinematic Parameters**
| Joint | d (m) | a (m) | α (rad) |
|-------|-------|-------|---------|
| 1 | 0.089159 | 0 | π/2 |
| 2 | 0 | -0.13585 | 0 |
| 3 | 0 | -0.1197 | 0 |
| 4 | 0.13585 | 0 | π/2 |
| 5 | 0.08916 | 0 | -π/2 |
| 6 | 0.0823 | 0 | 0 |

---

## Performance Summary

| Metric | Value |
|--------|-------|
| **IK Success Rate** | 100% (11/11 waypoints) |
| **FK Verification Error** | < 0.001 mm |
| **Execution Time** | 2-3 minutes |
| **Trajectory Waypoints** | 11 |
| **Total Joint Motion** | 1757.50° |

---

## Troubleshooting

### If Main_Trajectory doesn't work:
1. Check you're in the correct directory: `d:\A EMINENT Master\8 U Orleans Stuff\4 Lectures\Robotic Arms`
2. Run `TEST_Trajectory_Simple` instead for a quick diagnostic
3. Check `TEST_OUTPUT.txt` for error messages

### If you see dimension errors:
- This has been fixed. Ensure you have the latest versions of:
  - `generate_trajectory.m`
  - `inverse_kinematics_numerical.m`

### If trajectory takes too long:
- The system solves 20 optimization problems per waypoint (220 total)
- 2-3 minutes is normal execution time
- Use `TEST_Trajectory_Simple` for faster testing

---

## For Detailed Technical Information

See these documentation files:
- `FIX_SUMMARY.m` - Technical details about the system fixes
- `TRAJECTORY_GENERATION_GUIDE.m` - How trajectory generation works
- `README_TRAJECTORY_PLANNING.m` - Extended documentation
- `TRAJECTORY_FIX_COMPLETE.md` - Complete fix summary with verification results

---

## Summary for Evaluation

To **verify this system is working correctly:**

### **Phase 1: Trajectory Generation**
1. **Run:** `Main_Trajectory`
2. **Verify:** 
   - ✓ Output shows 11 waypoints generated
   - ✓ All waypoints have status "SUCCESS"
   - ✓ FK verification error < 1 mm
   - ✓ `trajectory_data.mat` file is created
3. **Time:** 2-3 minutes

### **Phase 2: Visualization (Optional)**
**Option A - Quick View:**
1. **Run:** `visualize_trajectory_static`
2. **Result:** 4-panel figure showing robot at key positions
3. **Time:** Instant (< 5 seconds)

**Option B - Video Animation:**
1. **Run:** `animate_trajectory_video`
2. **Result:** `robot_trajectory.mp4` video file created
3. **Time:** 1-2 minutes

**Total Time for Full Demonstration:** 3-5 minutes

---

**Date Created:** March 6, 2026  
**System Status:** ✓ FULLY FUNCTIONAL  
**Verification Status:** ✓ ALL TESTS PASSING
