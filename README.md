# UR5e manipulation cell

A ROS 2 pick-and-place cell for a Universal Robots UR5e, built so that the
same application runs against three different backends — Gazebo, MuJoCo and
Universal Robots' own controller — and so that a test suite can verify it
without a robot, without a screen and without a GPU.

> **Status:** milestone 1. The robot model loads and CI is green.
> Nothing picks anything up yet.

---

## Why three backends

`ros2_control` sits between the controllers and whatever moves the joints.
Swap what is underneath and nothing above it changes — which is exactly how a
real robot driver is built, and what makes the application testable.

| Backend | What it gives you | Package |
|---|---|---|
| Gazebo Harmonic | Gravity, inertia, contact, simulated cameras | `gz_ros2_control` |
| MuJoCo | Faster and more stable contact, for grasping | `mujoco_ros2_control` |
| URSim | The real UR controller, in a container | `ur_robot_driver` |

The third one is the interesting one: URSim runs the same control software
that ships on a physical UR, and the ROS 2 driver treats it exactly like
hardware.

## Requirements

- Ubuntu 24.04 (native, or WSL2 on Windows)
- ROS 2 Jazzy
- Gazebo Harmonic — the release officially paired with Jazzy
- Docker, for CI parity and for URSim later

## Quick start

```bash
git clone <your-repo-url> ur5e-cell
cd ur5e-cell
colcon build --symlink-install
source install/setup.bash
```

**Milestone 1 — the robot exists:**

```bash
ros2 launch cell_bringup view_robot.launch.py
```

RViz opens with a UR5e. Drag the joint sliders and it moves. That is all this
does, and it is the right first thing to get working.

**Milestone 2 — the robot has physics:**

```bash
ros2 launch cell_bringup sim_gazebo.launch.py
```

Gazebo opens with the UR5e under `ros2_control`. Check the controllers came
up:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Headless, the way the tests will run it:

```bash
ros2 launch cell_bringup sim_gazebo.launch.py gazebo_gui:=false launch_rviz:=false
```

## Layout

```
docker/Dockerfile          the environment, built and verified by CI
compose.yaml               one-command bring-up; URSim service waits here
.github/workflows/ci.yml   builds the image, then colcon build + colcon test
src/cell_bringup/          launch files and controller configuration only
src/cell_task/             the task layer
  cell_task/task.py        the pick-and-place sequence, pure Python, no ROS
  test/test_task.py        its tests: no robot, no simulator, milliseconds
```

The split in `cell_task` is deliberate. The sequence is the part worth
testing, and testing it should never require a running robot. `task.py`
imports nothing from ROS; the node that drives MoveIt will be a thin layer on
top of it.

## Tests

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

Or just the fast ones, while you work:

```bash
python3 -m pytest src/cell_task/test -q
```

## Roadmap

- [x] 1 — UR5e in RViz, CI green
- [ ] 2 — UR5e in Gazebo under `ros2_control`
- [ ] 3 — MoveIt 2 planning around an obstacle
- [ ] 4 — the task layer executing a full pick and place
- [ ] 5 — URSim backend: the same application against the UR controller
- [ ] 6 — a camera, and the object located instead of hard-coded
- [ ] 7 — MuJoCo backend, and a comparison of the three

## License

Apache-2.0. The UR description, driver and simulation packages are the work
of Universal Robots and the ROS 2 community, used here under their own
licenses.
