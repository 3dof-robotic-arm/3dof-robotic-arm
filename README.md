[README.md](https://github.com/user-attachments/files/36188449/README.md)
# 3-DOF Robotic Arm — Stage 10: Launch & Integration

A three-degree-of-freedom robotic arm simulated in Gazebo using ROS Noetic, fuzzy logic effort control, gravity compensation, and joint-state feedback. Stage 10 integrates the existing robot model, controllers, ROS interfaces, and user commander into a runnable system and tunes the controller to improve motion stability.

## Requirements

- Ubuntu 20.04, ROS Noetic, and Gazebo Classic
- Catkin workspace, Python 3, and Git
- ROS dependencies declared in `arm_3dof_pkg/package.xml`
- `xterm` (optional, for automatically opening the interactive commander)

## Installation and execution

Clone the integrated branch into a catkin workspace (skip cloning if the package is already in your workspace):

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone -b final https://github.com/3dof-robotic-arm/3dof-robotic-arm.git
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

Start the simulation in the first terminal:

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch arm_3dof_pkg arm_simulation.launch commander:=false
```

After Gazebo and the effort controllers are ready, start the interactive commander in a second terminal:

```bash
source ~/catkin_ws/devel/setup.bash
rosrun arm_3dof_pkg user_commander_node.py
```

Available commands: `home`, `pick`, `place`, `list`, `status`, `help`, and `quit`.

Alternatively, install `xterm` (`sudo apt install xterm`) and run `roslaunch arm_3dof_pkg arm_simulation.launch` to start the simulation and commander through a single launch command. A working graphical display is required for this option.

## Project structure

```text
arm_3dof_pkg/
├── config/
│   ├── controllers.yaml
│   ├── fuzzy_config.yaml
│   └── poses.yaml
├── launch/arm_simulation.launch
├── msg/ArmStatus.msg
├── scripts/
│   ├── arm_controller_node.py
│   ├── fuzzy_controller.py
│   ├── joint_feedback.py
│   └── user_commander_node.py
├── srv/MoveToPose.srv
├── urdf/arm_3dof.xacro
├── CMakeLists.txt
└── package.xml
tests/test_user_commander_node.py
```

Only the essential source files are shown.

## Stage 10 implementation and modifications

### 1. ROS package organization

The robot description, launch file, YAML configurations, and Python scripts were organized inside `arm_3dof_pkg` using the standard catkin package layout.

**Reason:** Keep runtime resources in one package, make file resolution through `$(find arm_3dof_pkg)` reliable, and allow the nodes to be launched consistently with ROS tools.

### 2. Integrated launch file

`arm_3dof_pkg/launch/arm_simulation.launch` integrates the existing components:

- Generates `robot_description` from the XACRO model and loads the controller, pose, and fuzzy configuration files.
- Starts Gazebo, spawns the arm, and loads the joint-state controller and three effort controllers.
- Starts the robot state publisher and remaps its feedback topic to `/arm_3dof/joint_states`.
- Starts the main arm controller and optionally opens the user commander in `xterm`.

**Reason:** Replace multiple manual startup commands with a unified launch configuration, maintain consistent topic and parameter names, and simplify system integration. The controller checks feedback availability and effort-controller connections before accepting movement requests.

### 3. Controller tuning and vibration reduction

The initial integrated simulation exhibited oscillations and movement timeouts, particularly at Joint 3. The following parameters were modified during testing.

| Parameter | Original | Integrated version | Reason for modification |
|---|---:|---:|---|
| Fuzzy effort scale (all three joints) | 60.0 | 20.0 | Reduce aggressive corrective torque and the tendency to overshoot. |
| Fuzzy control update rate | 30 Hz | 100 Hz | Update corrective effort more frequently. |
| Joint-state feedback rate | 50 Hz | 100 Hz | Provide more frequent position and velocity measurements at the nominal control-loop rate. |
| Joint 3 viscous damping | 0.8 | 2.5 | Increase resistance to rapid joint motion and reduce oscillation at the most problematic joint. |

The effort scale and control rate are defined in `config/fuzzy_config.yaml`; the feedback rate is defined in `config/controllers.yaml`; joint damping is defined in `urdf/arm_3dof.xacro` (paths relative to `arm_3dof_pkg`).

The maximum configured joint effort remains 60 N·m, and Joint 1 and Joint 2 damping remain unchanged at 0.8. The existing fuzzy rule base and gravity-compensation approach are retained.

### 4. Unit-test compatibility

The Python import path in `tests/test_user_commander_node.py` was updated to use `arm_3dof_pkg/scripts` after reorganizing the package.

**Reason:** Ensure the tests import the actual commander implementation from its new location rather than the former repository-level `scripts` directory.

## Operation and ROS interfaces

The user commander sends a named pose to the main controller through `/move_to_pose`. The controller uses joint-state feedback and fuzzy logic to compute corrective effort, adds gravity compensation, and publishes torque commands to the effort controllers in Gazebo. The measured joint states close the feedback loop.

| Interface | Purpose |
|---|---|
| `/move_to_pose` | Named-pose movement service |
| `/arm_3dof/joint_states` | Measured joint positions, velocities, and efforts |
| `/arm_3dof/joint1_effort_controller/command` | Joint 1 torque command |
| `/arm_3dof/joint2_effort_controller/command` | Joint 2 torque command |
| `/arm_3dof/joint3_effort_controller/command` | Joint 3 torque command |
| `/arm_status` | Current joint positions and controller state |

Named poses, in joint order `[joint1, joint2, joint3]` and radians:

| Pose | Joint 1 | Joint 2 | Joint 3 |
|---|---:|---:|---:|
| home | 0.0 | 0.0 | 0.0 |
| pick | 0.0 | 1.2 | 0.8 |
| place | -0.8 | 1.0 | 0.5 |

A movement is reported as successful when all joint position errors are below 0.05 rad and absolute joint velocities are below 0.05 rad/s continuously for 0.5 seconds. The configured movement timeout is 20 simulation seconds.

## Testing and results

### Unit testing

From the repository root:

```bash
python3 -m unittest discover -s tests -v
```

Recorded result on Ubuntu:

```text
Ran 13 tests in 0.437s
OK
```

**Result: 13/13 passed.** The tests cover command handling, service failures, timeouts, missing feedback, and interruption handling using mocked ROS interfaces.

### Gazebo integration testing

With the simulation running, execute the built-in acceptance test:

```bash
source ~/catkin_ws/devel/setup.bash
rosrun arm_3dof_pkg user_commander_node.py --test
```

The test checks named-pose movements, return to home, invalid and empty commands, rejection of concurrent requests, and recovery. The target result is `8/8 passed`; the full automated integration result has not yet been recorded.

Manual testing showed that the arm could reach its requested poses and remain stationary after reaching the target following tuning. Some vibration during movement was still observed. Therefore, motion smoothness remains an area for further improvement; neither the unit tests nor the observed successful movements establish complete dynamic stability or repeatability.
