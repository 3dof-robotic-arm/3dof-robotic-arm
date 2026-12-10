[README.md](https://github.com/user-attachments/files/36188575/README.md)
# 3-DOF Robotic Arm

A three-degree-of-freedom robotic arm simulated in Gazebo using ROS Noetic, fuzzy logic effort control, gravity compensation, and joint-state feedback.

## Project Structure

```text
3dof-robotic-arm/
├── README.md
├── arm_3dof_pkg/
│   ├── config/
│   │   ├── controllers.yaml
│   │   ├── fuzzy_config.yaml
│   │   └── poses.yaml
│   ├── launch/
│   │   └── arm_simulation.launch
│   ├── msg/
│   │   └── ArmStatus.msg
│   ├── scripts/
│   │   ├── arm_controller_node.py
│   │   ├── fuzzy_controller.py
│   │   ├── joint_feedback.py
│   │   └── user_commander_node.py
│   ├── srv/
│   │   └── MoveToPose.srv
│   ├── urdf/
│   │   └── arm_3dof.xacro
│   ├── CMakeLists.txt
│   └── package.xml
└── tests/
    └── test_user_commander_node.py
```

Only source files and essential project resources are shown; generated caches and backup files are omitted.

## Requirements

Ubuntu 20.04, ROS Noetic, Gazebo Classic, Python 3, and catkin.

## Build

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

Skip cloning if the package is already in the workspace. These steps assume ROS and rosdep are installed and initialized.

## Run

Terminal 1:

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch arm_3dof_pkg arm_simulation.launch commander:=false
```

Terminal 2 (after the controllers are ready):

```bash
source ~/catkin_ws/devel/setup.bash
rosrun arm_3dof_pkg user_commander_node.py
```

Commands: `home`, `pick`, `place`, `list`, `status`, `help`, `quit`.

To launch the commander automatically, install `xterm` and run the launch command without `commander:=false` in a graphical session.

## Tests

From the repository root:

```bash
python3 -m unittest discover -s tests -v
```

With Gazebo and the controller running:

```bash
rosrun arm_3dof_pkg user_commander_node.py --test
```
