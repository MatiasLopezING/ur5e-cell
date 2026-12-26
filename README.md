<div align="center">

<h1>UR5e manipulation cell 🦾</h1>

<p><b>A ROS 2 pick-and-place cell for a Universal Robots UR5e, written once and run against three
interchangeable backends — Gazebo, MuJoCo and Universal Robots' own controller — with its own
gripper, and verified by a test suite that needs no robot, no screen and no GPU.</b></p>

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
*what* the arm does never learns *which* arm it is talking to, that every claim it makes about the
robot is measured rather than asserted, and that the parts worth being right about are checked by
tests that run in under two seconds.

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
| 4 — the task layer driving a full pick and place | 🔸 in progress |
| 5 — the same application against URSim | pending |
| 6 — a camera, and the object located instead of hard-coded | pending |
| 7 — the MuJoCo backend, and a comparison of the three | pending |

Milestone 4 runs. One command homes the arm to a pose chosen by measurement, establishes that the
planner knows where the workpiece is, approaches it, descends along a straight Cartesian line and
closes the gripper on it, checking its own configuration before each move that needs one. It then
attaches the cube to the robot and lifts it off the table: measured against Gazebo rather than
against the planner, the cube rises 99.997 mm of the 100 mm asked for and keeps its grasp geometry
to within four micrometres. From there it carries the cube across the cell, sets it down, lets go
and returns to the pose it started in. What is missing is the last of the milestone's conditions:
killing the plan part-way through should leave the task in `FAILED` with a readable reason rather
than a stuck arm.

**172 tests green** across five packages. The
[wiki](https://github.com/MatiasLopezING/ur5e-cell/wiki) holds the reasoning: the architecture, nine
decision records, the course theory this is built on, two audits and the worklog. This file holds
what you need to run it.

## The robot

Every number below comes from the Denavit-Hartenberg table in `cell_kinematics`, which is in turn
derived from Universal Robots' own `default_kinematics.yaml`. The drawing is generated from it, not
traced.

<div align="center">
<img src="docs/img/kinematics.svg" alt="UR5e kinematic skeleton at the home pose, drawn to scale" width="820">
</div>

## What measuring the robot found

The course this project leans on teaches that a six-axis arm has a *wrist singularity* wherever axes
4 and 6 line up, which is axis 5 at zero, and an *elbow singularity* wherever the arm is straight.
On a UR, axis 5 is `wrist_2` and the elbow is `elbow_joint`.

`gz_ros2_control` boots the arm with **both at zero**.

<div align="center">
<img src="docs/img/manipulability.svg" alt="Manipulability along wrist_2: zero at the boot pose" width="860">
</div>

At that configuration four of the six joint axes are mutually parallel and the remaining two are
parallel to each other, so six joints span two directions and the Jacobian's rank falls to **3 of
6**. Three Cartesian degrees of freedom are gone, not one. The wrist singularity alone costs rank 5;
the elbow singularity alone costs rank 4.

Nothing goes wrong while the trajectory controller is only tracking joint positions, which is why
the arm appears to work. It stops being free the moment anything Cartesian runs through the inverse
Jacobian. Measured on this cell, descending 11 cm at 5 cm/s costs about **3 % of the fastest joint's
limit** from the home pose; from the boot pose the same descent has no exact solution at all, and
the least-squares answer asks for roughly **136 000 rad/s**, some forty thousand times the limit.

| | boot configuration | after a planned move | home pose |
|---|---|---|---|
| Yoshikawa measure | 0.00000 | 0.02050 | **0.10321** |
| condition number | 2.1 × 10¹¹ | 14.2 | **8.69** |

That condition number is large and *finite* where a true singularity would give an infinite one, and
the reason is worth the detour: the stock description sets the initial positions to `-1.57`, which is
π/2 rounded to two decimals. The arm boots **0.0456° away** from the singularity rather than in it —
close enough for the determinant to vanish to five places, far enough for the ratio to stay
measurable.

So the cell defines its own home pose, chosen by sweeping the tool-down region of the workspace for
the highest manipulability, and it now **boots there**, because writing its own top-level description
made the initial positions its own to set. The tests pin both facts: that the stock configuration is
singular and that the home pose is not.

Two decisions came out of this.
[ADR-005](https://github.com/MatiasLopezING/ur5e-cell/wiki/ADR-005-Home-pose) records the search for
the pose and the trade-offs.
[ADR-009](https://github.com/MatiasLopezING/ur5e-cell/wiki/ADR-009-Refusing-near-a-singularity)
records why the cell *refuses* to start a straight-line motion below a manipulability floor instead
of damping the inverse, which is the remedy the course teaches.

## The gripper

<div align="center">
<img src="docs/img/grasp.png" alt="The gripper closed on the workpiece after the full sequence" width="520">
<br><sub>The jaws closed on a 0.125 kg cube with real inertia and friction, at the end of a sequence that homed, located, approached, descended and grasped on its own.</sub>
<br><br>
<img src="docs/img/lift.png" alt="The arm holding the workpiece clear of the ground" width="520">
<br><sub>The same cube 100 mm off the table, held by friction alone — DART builds no joint between the jaws and the part. Its shadow is the measurement the planner cannot give you: the planner counts the cube as held from the moment it is attached, whether or not the physics agrees.</sub>
</div>

A parallel-jaw gripper of the cell's own, in xacro, with two prismatic fingers. Not a Robotiq 2F-85,
for two independent reasons: `ros2_robotiq_gripper` has no Jazzy release, and the 2F-85's four-bar
linkage is a closed kinematic chain that `ros2_control` cannot represent without approximating it —
which is exactly what makes it jitter and pass through parts in simulation.

A finger's joint value is its half-opening in metres, measured to the gripping face, so the aperture
is twice it and holding a 50 mm cube is commanded as `0.025`. One finger is driven and the other is a
URDF `mimic` of it, because both gripper controllers in `ros2_controllers` take `joint` as a single
string.

Whether a `mimic` joint would work at all under DART, which is Gazebo Harmonic's default physics
engine and does not support mimic constraints, was the open risk. It was measured rather than
assumed: commanded to a half-opening of 0.010, both fingers read **0.0100**, a difference of 0.00 mm.
`gz_ros2_control` drives the follower at the plugin level and no engine change is needed.
[ADR-008](https://github.com/MatiasLopezING/ur5e-cell/wiki/ADR-008-The-gripper) has the reasoning and
the fallback.

The payload it adds is budgeted, as the course requires: the gripper weighs 0.450 kg and the cube
0.125 kg, so 0.575 kg of the UR5e's 5 kg rating, and the worst-loaded joint carries 2.21 % of its
torque limit.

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

**The cell, with its gripper, physics and a planner that can see both:**

```bash
ros2 launch cell_bringup cell_gazebo.launch.py          # terminal 1
ros2 launch cell_moveit_config cell_moveit.launch.py    # terminal 2
```

RViz opens with the UR5e and its gripper. The planning group is `cell_manipulator`, tipped at
`grasp_link` — the frame between the jaws, not the flange — so a goal pose means the pose of the
grasp rather than of the thing carrying it.

**Put the workpiece in both worlds:**

```bash
ros2 launch cell_bringup workpiece.launch.py   # a 0.125 kg cube, in Gazebo
ros2 run cell_task scene_builder               # the same cube, to the planner
```

Those two are not a duplication. One spawns a physical body with inertia and friction; the other
tells the planner a volume exists. A cell that runs only the first descends with collision avoidance
switched on against a world the planner believes is empty — which is a bug this repository had, and
the reason `scene_builder` is now the planning scene's only writer.

Add `-p with_obstacle:=true` to bring back the wall from milestone 3. It lives only in the planning
scene, because nothing spawns a wall in Gazebo.

**Run the sequence:**

```bash
ros2 launch cell_bringup manipulability.launch.py   # so the configuration is checked
ros2 launch cell_bringup task.launch.py
```

That homes, locates, approaches, descends, grasps, lifts, transfers, releases and retreats — the
whole cycle, ending at the pose it began in. `stop_after:=DESCEND` stops it earlier, and is how any
single step is reached.

Three of the steps also have a launch file of their own — `home.launch.py`, `approach.launch.py`,
`descent.launch.py` — from when they were built one at a time. They run the same code through the
same base class, which is why a step behaves identically alone or inside the sequence. `LOCATE`,
`GRASP` and `LIFT` have none, and should not: they are steps inside the task node rather than nodes
of their own, and `stop_after` already reaches them without a second copy of the sequence.

**Run it again:**

```bash
ros2 launch cell_bringup reset.launch.py
```

Grasping attaches the workpiece to the robot, and attaching removes it from the planner's world —
MoveIt working as designed. A second run of the sequence therefore finds an empty world and refuses
at `LOCATE`. After a whole cycle there is a second reason: the cube is at the place now, not where
the run expects to find it. The reset hands the workpiece back, opens the jaws, lets the body settle and puts it
back where `cell.yaml` says it starts, in Gazebo and in the planning scene both. Before it existed,
repeating a measurement meant restarting five processes, which in practice meant not repeating it.

Each refuses rather than guessing. The sequence will not plan if the planner does not know about the
workpiece; it will not descend from a poorly conditioned configuration, and it will not execute a
Cartesian path the service could only solve part of, reporting instead how many centimetres short of
the part it stops.

The grasp is read as evidence rather than as status. A gripper that reaches the position it was
commanded has closed on nothing, because the command is deliberately tighter than the part. What a
held object looks like is a stall:

```
Gripper at 0.0250 m per finger (49.9 mm aperture), 50.0 N, stalled=True, reached_goal=False
```

Commanded to 0.023 and stopped at 0.025, which is the cube's own half-width.

**Close the gripper:**

```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: 0.023, max_effort: 50.0}}"
```

**Watch how close the arm is to a singularity:**

```bash
ros2 topic echo /manipulability_node/manipulability
```

## Layout

```
src/cell_bringup/          launch files and cell configuration, no logic
  config/cell.yaml         the home pose, the workpiece, the thresholds
src/cell_description/      the robot: a UR5e with a gripper on its flange
  urdf/parallel_gripper.xacro   the gripper, as a reusable macro
  urdf/cell.urdf.xacro          the cell, booting at the home pose
src/cell_moveit_config/    the semantics the planner needs
  srdf/cell.srdf.xacro     the gripper's group, end effector and collision matrix
src/cell_task/             the task layer
  cell_task/task.py        the pick-and-place sequence, pure Python, no ROS
  cell_task/grasp.py       where to stop above a part, pure Python
  cell_task/straight_line.py  one straight line, travelled down or up, pure Python
  cell_task/gazebo.py      putting a body back, as Gazebo's own client wants it
  cell_task/cell_node.py   what the motion nodes share, in one place
  cell_task/*_node.py      the thin layers that talk to MoveIt
src/cell_kinematics/       C++: forward kinematics, the Jacobian, manipulability
  src/ur_kinematics.cpp    DH table, FK, geometric Jacobian
  src/metrics.cpp          determinant by LU, singular values by Jacobi rotations
docker/Dockerfile          the environment, built and verified by CI
.github/workflows/ci.yml   builds the image, then colcon build + colcon test
```

Three rules shape that tree. **Logic that only depends on its inputs is separated from the
framework**, so the pure modules and the `cell_kinematics` library can be tested without a robot, a
simulator or a ROS graph. **The maths depends on nothing**: `cell_kinematics` includes no Eigen and
no ROS headers. And **behaviour shared by more than one node lives in one place**, which is why
`cell_node.py` exists — the bug where a deadline computed from the node clock expired instantly
under simulated time had to be fixed twice, because the code existed twice.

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

Two of the suites exist because of specific afternoons. `cell_description` and `cell_moveit_config`
check every description for a colon followed by a space inside an XML comment, because the launch
files hand the expanded URDF straight to a node parameter and `launch_ros` works out that
parameter's type by reading the value as YAML first — so a comment that looks like the start of a
mapping kills the launch with an error that names the parameter and never the comment.

## Conventions

- `main` is always in a runnable state.
- Commits: `<type>(<area>): <description in the imperative>`, with types
  `feat | fix | docs | test | chore`.
- Every decision that closed off an alternative gets an ADR in the wiki.
- Every claim about the robot is measured before it is written down, and corrected in public when
  the measurement disagrees. The [course audit](https://github.com/MatiasLopezING/ur5e-cell/wiki/Course-audit)
  and the [project audit](https://github.com/MatiasLopezING/ur5e-cell/wiki/Project-audit) are where
  that happened last.

## License

Apache-2.0. The UR description, driver and simulation packages are the work of Universal Robots and
the ROS 2 community, used here under their own licenses.
