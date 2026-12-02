# Manipulator ROS 2 packages

This repository contains the project-owned ROS 2 packages for the manipulator
workspace. The packages are kept as separate `ament_cmake` packages so that
`colcon` can discover and build them independently.

The examples and current workspace notes target **ROS 2 Humble** on Ubuntu
22.04. Commands below assume the workspace is `~/arm_ws`.

## Packages

| Package | Purpose |
| --- | --- |
| [`arm_description2`](arm_description2/) | Koch arm URDF/Xacro, meshes, RViz configuration, display and hardware launch files, and the pick-and-place action server. |
| [`interfaces`](interfaces/) | Defines the `PickAndPlace` ROS action used by the arm's pick-and-place application. Build this package before consumers; `colcon` resolves the declared dependency automatically. |
| [`arm_moveit`](arm_moveit/) | MoveIt configuration and launch files for planning with the Koch arm. |
| [`dynamixel_moveit`](dynamixel_moveit/) | MoveIt and ros2_control configuration for the Dynamixel-driven Koch arm, including simulation and hardware launch entry points. |
| [`controller_arm`](controller_arm/) | ros2_control controller plugin, model, and Gazebo/RViz launch setup for a separate six-degree-of-freedom arm. |
| [`uf5_moveit`](uf5_moveit/) | MoveIt and ros2_control configuration for the UR5 setup, including the configured gripper joints. |

## Upstream packages used by the workspace

The following are external repositories, not packages maintained in this
repository. Clone/build them separately in the same ROS workspace when needed:

| Upstream repository | How it integrates |
| --- | --- |
| [ROBOTIS-GIT/dynamixel_hardware_interface](https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface) | Provides the ros2_control hardware plugin loaded by `arm_description2` and `dynamixel_moveit` when connecting to Dynamixel hardware. |
| [ROBOTIS-GIT/dynamixel_interfaces](https://github.com/ROBOTIS-GIT/dynamixel_interfaces) | Upstream interfaces dependency for the ROBOTIS hardware interface. This is separate from this repository's `interfaces` package. |
| [ROBOTIS-GIT/DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK) | Low-level SDK dependency used by the ROBOTIS hardware stack. |
| [UniversalRobots/Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) | Provides the `ur_description` package consumed by `uf5_moveit`. |
| [karansspk462000/urdf_tutorial](https://github.com/karansspk462000/urdf_tutorial) | Optional tutorial source in the original workspace; it is not required by the packages in this repository. |

The original workspace also contains a local `robotiq_description` package
under its `universal/` directory. That directory has no Git remote metadata, so
its upstream URL cannot be reliably identified from the checkout; it is not
copied into this repository. It provides the gripper macro and meshes used by
the UR5 description.

The current `uf5_moveit` configuration includes
`ur_description/urdf/fin.urdf`; the matching `fin.urdf` and `fin.urdf.xacro`
files in the original workspace are untracked custom files inside the upstream
UR description checkout. A clean clone of the upstream repository will not
include them. Preserve those files in your local `ur_description/urdf`
directory, or change the `uf5_moveit` Xacro include to the UR model you use.

The original checkout also has MediaPipe/TFLite model files under
`arm_description2/marker/`. They are not included here because their
redistribution terms are not recorded in the workspace. The `handpos.py`
script downloads its Hand Landmarker model to the user's cache when needed.

## Get the source and build

Install ROS 2 Humble and `colcon` first. In a new workspace, clone this
repository and the upstream packages needed for your chosen robot:

```bash
mkdir -p ~/arm_ws/src
cd ~/arm_ws/src
git clone https://github.com/nainamariev/manipulator.git
git clone https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface.git
git clone https://github.com/ROBOTIS-GIT/dynamixel_interfaces.git
git clone https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git
```

`urdf_tutorial` is optional. The ROBOTIS repositories should use a branch
compatible with the installed ROS distribution; use their Humble branch when
building on Humble if that branch is available.

Install package dependencies, build the workspace, then source the overlay:

```bash
source /opt/ros/humble/setup.bash
cd ~/arm_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

If `rosdep` has not been initialized on the machine, initialize it once with
`sudo rosdep init` before running `rosdep update`.

## Run

Run commands in a terminal after sourcing both `/opt/ros/humble/setup.bash` and
`~/arm_ws/install/setup.bash`.

### Koch arm

Display the arm in RViz with a joint-state GUI (no hardware connection):

```bash
ros2 launch arm_description2 display.launch.py
```

For the optional hand-camera demo (requires `v4l2_camera`, `rqt_image_view`,
and MediaPipe):

```bash
ros2 launch arm_description2 h_launch.py
```

If MediaPipe is installed in a Python virtual environment, set
`ARM_DESCRIPTION2_VENV` to that environment's path before launching.

Start the Koch arm's ros2_control stack on physical Dynamixel hardware:

```bash
ros2 launch arm_description2 arm.launch.py
```

Before launching on hardware, verify the serial device names in
`arm_description2/launch/arm.launch.py` (`/dev/ttyUSB0` and `/dev/ttyUSB1` by
default), connect the motors, and grant the ROS user access to the serial
devices. This launch can move real hardware.

### MoveIt configurations

Launch the Koch arm's MoveIt/Gazebo setup:

```bash
ros2 launch arm_moveit demo.launch.py
```

Launch the Dynamixel Koch arm's simulation:

```bash
ros2 launch dynamixel_moveit demo.launch.py
```

`dynamixel_moveit` also provides `hardware_launch.py` for hardware use. Check
its launch configuration and serial ports before starting it; it can command
physical motors.

Launch the UR5 MoveIt/Gazebo setup:

```bash
ros2 launch uf5_moveit demo.launch.py
```

### Six-degree-of-freedom controller example

```bash
ros2 launch controller_arm robot_6_dof.launch.py
```

### Action interface

`interfaces` has no launch file; it generates the action interface consumed by
the pick-and-place code. After building and sourcing the workspace, inspect it
with:

```bash
ros2 interface show interfaces/action/PickAndPlace
```

## Workspace integration at a glance

```text
interfaces ──> arm_description2 (pick-and-place action server)
arm_description2 ──> arm_moveit
arm_description2 ──> dynamixel_moveit
dynamixel_hardware_interface + dynamixel_interfaces ──> Dynamixel hardware
ur_description ──> uf5_moveit
```

`controller_arm` is an independent example package. `arm_moveit` and
`dynamixel_moveit` provide separate MoveIt configurations for the Koch arm;
`uf5_moveit` is the UR5 configuration. The upstream packages stay separate so
they can be updated from their maintainers without copying their source into
this repository.
