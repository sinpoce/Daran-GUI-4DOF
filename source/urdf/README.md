# Daran 4-DOF Robotic Arm — URDF Models

This directory contains the Skyward-`0°` motor-aligned URDF models and binary STL meshes (in metres) used by **Daran-GUI-4DOF** and external simulators (ROS 2 / RViz2, MuJoCo, PyBullet, Isaac Sim, MATLAB `importrobot`).

## Models

| Gripper Mode | URDF File | `J4` TCP `[lx, ly, lz]` (mm) | Motor Soft Limits `J1 / J2 / J3 / J4` (deg) |
| :--- | :--- | :--- | :--- |
| **`ps_cafr`** (`同轴行星涡旋自锁_三指手性超材料夹爪`) | `daran_4dof_ps_cafr.urdf` | `[140.5, 0.0, 59.4]` | `±160° / ±112° / ±145° / ±128°` |
| **`two_finger`** (`两指齿轮夹爪`) | `daran_4dof_two_finger.urdf` | `[180.0, 1.99, 59.4]` | `±160° / ±112° / ±145° / ±128°` |
| **`none`** (`无夹爪模式（仅腕部法兰）`) | `daran_4dof_no_gripper.urdf` | `[29.0, 0.0, 59.4]` | `±165° / ±122° / ±155° / ±360°` |

## Coordinate & Angle Conventions

- **Skyward `0°` Reference (`0点朝天`)**: Raw motor angles `m = [0°, 0°, 0°, 0°]` correspond directly to `q = [0, 0, 0, 0] rad` in all URDFs (arm pointing straight vertically upward along `+Z`).
- **1-to-1 Joint Mapping**: `joint3` uses `axis="0 0 -1"` to match `MOTOR_SIGNS = (+1, +1, -1, +1)`, so URDF joint coordinates `q1..q4` (`rad`) map 1:1 to GUI raw motor angles `m1..m4` (`deg × π/180`).
- **Height Reference**:
  - `world`: Table plane (`Z_world = 0`).
  - `base_link`: Bottom mounting face of the aluminium base (`+63.9 mm` above `world`).
  - `dh_base_link`: Shoulder `J2` pitch-axis elevation (`+204.0 mm` above `base_link`, `+267.9 mm` above `world`), matching `Z_model = 0` in `arm_gui.core.kinematics`.
- **Visual Meshes**: the arm (all modes) and the two-finger gripper use full-detail meshes, byte-identical to `robot/daran_4dof_cad/meshes`: `*_structure.stl` and `hsa*_stator/rotor.stl` are tessellated from the STEP files with 0.01 mm chord tolerance, `gripper_*.stl` keep every triangle of the original gripper STL. The three HSA-40 motors share one stator and one rotor file. `base_link.stl` and `link1..4.stl` are low-detail and only used for collision.
- **Two-Finger Gripper Actuation**: `gripper_joint` (`0 .. 0.872665 rad` = `0° .. 50°`, `0` = closed) equals the motor angle 1:1; the second finger follows via `<mimic>`.
- **PS-CAFR Gripper Actuation**: `gripper_scroll_joint` (`0 .. 4.712389 rad` = `0° .. 270°` scroll rotation = `0° .. 810°` motor angle via `3.0:1` coaxial planetary stage) drives the three `120°`-symmetric radial chiral-auxetic Fin-Ray fingers (`gripper_finger_1..3_joint`, `0 .. 26.0 mm` radial stroke) via `<mimic>`.
