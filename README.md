<div align="center">

<h1>UR5e manipulation cell 🦾</h1>

<p><b>A ROS 2 pick-and-place cell for a Universal Robots UR5e, written once and run against three
interchangeable backends — Gazebo, MuJoCo and Universal Robots' own controller — and verified by a
test suite that needs no robot, no screen and no GPU.</b></p>

<p><i>A personal project, built in the open.<br/>Matías López · Facultad de Ingeniería, UNLP</i></p>

<p>
<a href="https://github.com/MatiasLopezING/ur5e-cell/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/MatiasLopezING/ur5e-cell/actions/workflows/ci.yml/badge.svg"></a>
<a href="https://docs.ros.org/en/jazzy/"><img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white"></a>
<a href="https://gazebosim.org/docs/harmonic"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-FB7C42"></a>
<a href="https://moveit.ai/"><img alt="MoveIt 2" src="https://img.shields.io/badge/MoveIt-2-0B5ED7"></a>
<a href="https://control.ros.org/"><img alt="ros2_control" src="https://img.shields.io/badge/ros2__control-hardware__interface-5B2C8D"></a>
<img alt="C++17" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white">
<img alt="Python 3" src="https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white">
<a href="https://github.com/MatiasLopezING/ur5e-cell/wiki"><img alt="Wiki" src="https://img.shields.io/badge/docs-wiki-0969DA?logo=github&logoColor=white"></a>
<img alt="Apache 2.0" src="https://img.shields.io/badge/license-Apache--2.0-3DA639">
</p>

</div>

---

The point of this repository is not that a robot arm moves. It is that the layer which decides
*what* the arm does never learns *which* arm it is talking to — and that the parts worth being
right about are checked by tests that run in under two seconds.

<div align="center">
<img src="docs/img/gazebo.png" alt="The UR5e in Gazebo Harmonic, driven through ros2_control" width="520">
<br><sub>The arm in Gazebo Harmonic, its joints driven through <code>ros2_control</code>.</sub>
</div>

<div align="center">
<img src="docs/img/architecture.svg" alt="Architecture: one application over three interchangeable backends" width="860">
</div>

## Status

| Milestone | State |
|---|---|
| 1 — the robot exists, in RViz | ✅ done |
| 2 — the robot has physics, under `ros2_control` | ✅ done |
| 3 — MoveIt planning around an obstacle | ✅ done |
| 4 — the task layer driving a full pick and place | 🔸 next |
| 5 — the same application against URSim | pending |
| 6 — a camera, and the object located instead of hard-coded | pending |
| 7 — the MuJoCo backend, and a comparison of the three | pending |

**44 tests green** across three packages. The [wiki](https://github.com/MatiasLopezING/ur5e-cell/wiki)
holds the reasoning: architecture, the decision records, the course theory this is built on, and the
worklog. This file holds what you need to run it.

## The robot

Every number below comes from the Denavit-Hartenberg table in `cell_kinematics`, which is in turn
derived from Universal Robots' own `default_kinematics.yaml`. The drawing is generated from it, not
traced.

<div align="center">
<img src="docs/img/kinematics.svg" alt="UR5e kinematic skeleton at the home pose, drawn to scale" width="820">
</div>

## What reading the theory found

The course this project leans on teaches that a six-axis arm has a *wrist singularity* wherever axes
4 and 6 line up, which is axis 5 at zero. On a UR, axis 5 is `wrist_2`.

`gz_ros2_control` boots the arm with `wrist_2` at exactly zero.

<div align="center">
<img src="docs/img/manipulability.svg" alt="Manipulability along wrist_2: zero at the boot pose" width="860">
</div>

Nothing goes wrong while the trajectory controller is only tracking joint positions, which is why
the arm appears to work. It stops being free the moment anything Cartesian runs through the inverse
Jacobian — a straight-line approach, a descent onto a part, MoveIt Servo. So the cell defines its
own home pose, chosen by sweeping the tool-down region of the workspace for the highest
manipulability, and the tests pin both facts: that the boot configuration is singular, and that the
home pose is not.

Measured on the running simulation:

| | boot configuration | after a planned move | home pose |
|---|---|---|---|
| Yoshikawa measure | 0.00000 | 0.02050 | **0.10321** |
| condition number | 2.1 × 10¹¹ | 14.2 | **8.69** |

[ADR-005](https://github.com/MatiasLopezING/ur5e-cell/wiki/ADR-005-Home-pose) records the search and
the trade-offs.

## Why three backends

`ros2_control` sits between the controllers and whatever moves the joints. Swap what is underneath
and nothing above it changes — which is how a real robot driver is built, and what makes the
application testable.

| Backend | What it gives you | Package |
|---|---|---|
| Gazebo Harmonic | Gravity, inertia, contact, simulated cameras | `gz_ros2_control` |
| MuJoCo | Faster and more stable contact, for grasping | `mujoco_ros2_control` |
| URSim | The real UR controller, in a container | `ur_robot_driver` |

The third is the interesting one: URSim runs the same control software that ships on a physical UR,
and from the ROS 2 driver's side it is indistinguishable from hardware.

## Requirements

- Ubuntu 24.04 — native, or WSL2 on Windows
- ROS 2 Jazzy
- Gazebo Harmonic, the release officially paired with Jazzy
- Docker, for CI parity and for URSim later

## Quick start

```bash
git clone https://github.com/MatiasLopezING/ur5e-cell.git
cd ur5e-cell
colcon build --symlink-install
source install/setup.bash
```

**The robot, with physics and a planner:**

```bash
ros2 launch cell_bringup moveit.launch.py
```

RViz opens with a UR5e in Gazebo. Drag the interactive marker, then **Plan & Execute**.

**Put an obstacle in its way:**

```bash
ros2 run cell_task scene_builder
```

A wall appears in the planning scene and the planner routes around it.

**Watch how close the arm is to a singularity:**

```bash
ros2 launch cell_bringup manipulability.launch.py
ros2 topic echo /manipulability_node/manipulability
```

At start-up this reports `yoshikawa: 0.0` and `near_singular: true`. Move the arm and watch it climb.

## Layout

```
src/cell_bringup/        launch files and cell configuration, no logic
  config/cell.yaml       the home pose and the singularity threshold
src/cell_task/           the task layer
  cell_task/task.py      the pick-and-place sequence, pure Python, no ROS
  cell_task/scene.py     collision geometry, pure Python, no ROS
  cell_task/scene_node.py  the thin layer that talks to MoveIt
src/cell_kinematics/     C++: forward kinematics, the Jacobian, manipulability
  src/ur_kinematics.cpp  DH table, FK, geometric Jacobian
  src/metrics.cpp        determinant by LU, singular values by Jacobi rotations
  src/manipulability_node.cpp  publishes the measure from joint states
  msg/Manipulability.msg
docker/Dockerfile        the environment, built and verified by CI
.github/workflows/ci.yml builds the image, then colcon build + colcon test
```

Two rules shape that tree. **Logic that only depends on its inputs is separated from the framework**,
so `task.py`, `scene.py` and the `cell_kinematics` library can be tested without a robot, a
simulator or a ROS graph. And **the maths depends on nothing**: `cell_kinematics` includes no Eigen
and no ROS headers, so it compiles and its tests run anywhere.

## Tests

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

Or just the fast ones, while you work:

```bash
python3 -m pytest src/cell_task/test -q
```

The expected values in the kinematics tests are not a snapshot of this code's own output. They were
produced by an independent implementation — Peter Corke's Robotics Toolbox for Python, driven with
the same DH table — and the two agree to within 5 × 10⁻¹⁰.

## Conventions

- `main` is always in a runnable state.
- Commits: `<type>(<area>): <description in the imperative>`, with types
  `feat | fix | docs | test | chore`.
- Every decision that closed off an alternative gets an ADR in the wiki.

## License

Apache-2.0. The UR description, driver and simulation packages are the work of Universal Robots and
the ROS 2 community, used here under their own licenses.
