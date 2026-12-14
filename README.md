# ROS 2 Controller for Franka Panda

This repository is a fork of [multipanda_ros2](https://github.com/tenfoldpaper/multipanda_ros2.git). For the original documentation and installation guide, see [README_ORIGIN.md](./README_ORIGIN.md).


## Installation

Follow the guidance in [README_ORIGIN.md](./README_ORIGIN.md).

For this fork, clone the documented branch into a ROS 2 Humble workspace:

```bash
mkdir -p ~/dual_panda_ws/src
cd ~/dual_panda_ws/src
git clone --branch dev-jichuan https://github.com/jichuan-yu/multipanda_ros2.git
git -C multipanda_ros2 submodule update --init --recursive
```

The only submodule is [mujoco_ros_pkgs](https://github.com/jichuan-yu/mujoco_ros_pkgs/tree/dev-jichuan).
It tracks `dev-jichuan` on this fork. The command above checks out the exact commit
recorded by the parent repository. libfranka and MuJoCo are supplied through external
installation prefixes.

The local libfranka build uses Eigen 3.3.9. To install that header version:

```bash
mkdir -p ~/libraries
cd ~/libraries
wget https://gitlab.com/libeigen/eigen/-/archive/3.3.9/eigen-3.3.9.tar.gz
tar -xzf eigen-3.3.9.tar.gz
cd eigen-3.3.9

mkdir build && cd build
cmake ..
sudo make install
```

The Eigen headers will be installed to /usr/local/include/eigen3/Eigen

When building libfranka, use the following commands:

```bash
cd ~/libraries/libfranka
mkdir build && cd build

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTS=OFF \
  -DEigen3_DIR=/usr/local/share/eigen3/cmake \
  -DCMAKE_INSTALL_PREFIX=$HOME/libraries/libfranka

cmake --build . -j"$(nproc)"

cmake --install .
```

## Dual Panda Control

Both simulation and real-robot launch files use `dual_joint_impedance_controller`
by default. It is implemented by the plugin class
`franka_example_controllers/MultiJointImpedanceController`. Configured for two
arms (`arm_count: 2`), it applies joint impedance control to each arm independently.
It filters desired joint positions and velocities, clips the position error to
`e_q_max`, then commands joint effort:

$$
\tau = K_p\,\mathrm{clip}(q_d-q, -e_{q,max}, e_{q,max})
       + K_d(\dot q_d-\dot q) + \tau_{coriolis}
$$

`q_d` and `\dot q_d` are first-order filtered targets (`alpha_filt`). The default
control loop is `1000 Hz`, with per-arm feedback published at `100 Hz`.
Full controller, gripper, camera, and teleoperation documentation is in
[docs/panda_controllers.md](docs/panda_controllers.md).

### ROS Topics

`<arm_id>` is `mj_left` / `mj_right` in simulation and
`panda_left` / `panda_right` on real robots.

| Topic | Message type | Direction / meaning |
| :--- | :--- | :--- |
| `/<arm_id>/joints_desired` | `sensor_msgs/msg/JointState` | Input: desired joint positions and optional velocities. |
| `/<arm_id>/joint_states` | `sensor_msgs/msg/JointState` | Output: measured positions and velocities, nominal `100 Hz`. |
| `/<arm_id>/filtered_joint_states` | `sensor_msgs/msg/JointState` | Output: filtered position/velocity targets, nominal `100 Hz`. |
| `/<arm_id>/external_wrench` | `geometry_msgs/msg/WrenchStamped` | Output: external wrench in the arm base frame, nominal `100 Hz`. |
| `/joint_states` (simulation) / `/dual_arm/joint_states` (real) | `sensor_msgs/msg/JointState` | Joint-state broadcaster output for both arms, nominal `1000 Hz`. |
| `/<arm_id>_gripper/width_desired` | `std_msgs/msg/Float64` | Input: gripper opening width in metres. |
| `/<arm_id>_gripper/grasp_desired` | `std_msgs/msg/Float64MultiArray` | Input: grasp width, speed, force, and tolerances. |
| `/<arm_id>_gripper/homing_desired` | `std_msgs/msg/Bool` | Input: `true` requests gripper homing. |
| `/<arm_id>_gripper/stop_desired` | `std_msgs/msg/Bool` | Input: `true` requests stopping gripper motion. |
| `/<arm_id>_gripper/joint_states` | `sensor_msgs/msg/JointState` | Output: gripper joint-state feedback. |
| `/<arm_id>_gripper/grasp_status` | `std_msgs/msg/Float64MultiArray` | Output, simulation only: `[request_id, state]`. |

Arm joint commands must name `<arm_id>_joint1` through `<arm_id>_joint7`, with a
position for each name; omitted velocities are treated as zero. The arm
controller's per-arm feedback `JointState.effort` fields are zero-filled.

### MuJoCo Simulation

After building, source ROS and the workspace overlay in each terminal from the
workspace root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

For the base robot scene, start the simulator and controller together:

```bash
ros2 launch franka_bringup dual_franka_sim.launch.py \
  arm_id_1:=mj_left \
  arm_id_2:=mj_right \
  controller_name:=dual_joint_impedance_controller \
  use_rviz:=false
```

The launch automatically spawns `joint_state_broadcaster` and
`dual_joint_impedance_controller`; the spawners wait for `/controller_manager`.
It also starts the left and right `gripper_action_bridge` nodes, so gripper
topic commands are available without launching extra bridge processes.
Use `controller_name:=<name>` to select another controller configured in
[dual_sim_controllers.yaml](franka_bringup/config/sim/dual_sim_controllers.yaml).
Simulation starts paused; press Space in the MuJoCo viewer after the controller is active.


### Real Robot

In a sourced terminal, replace the example IPs with the two robot addresses:

```bash
ros2 launch franka_bringup dual_franka_control.launch.py \
  robot_ip_1:=172.16.0.3 \
  robot_ip_2:=172.16.0.2 \
  arm_id_1:=panda_left \
  arm_id_2:=panda_right \
  controller_name:=dual_joint_impedance_controller \
  use_rviz:=false
```

The launch starts the controller and `gripper_action_bridge_real` for each arm.
Defaults are `arm_id_1:=panda_left`, `arm_id_2:=panda_right`, both
`load_gripper_i:=true`, and `use_fake_hardware:=false`. Parameters come from
[dual_controllers.yaml](franka_bringup/config/real/dual_controllers.yaml);
changing arm IDs also requires matching YAML configuration.

### Gripper Commands

The simulation launch automatically starts both `gripper_action_bridge` nodes.
The real-robot launch starts `gripper_action_bridge_real` for each arm when
`load_gripper_1:=true` and `load_gripper_2:=true` (the defaults). Both use standard
ROS messages to request move, grasp, homing, and stop actions.

The gripper interfaces are included in the ROS Topics table above. Command
topics are inputs to the bridge; joint-state feedback comes from the gripper
server, and `grasp_status` is published by the simulation bridge.

`width_desired` specifies the total opening width in metres and uses a fixed
speed of `0.1 m/s`. `grasp_desired` accepts
`[width_m, speed_m_per_s, force_N, epsilon_inner_m, epsilon_outer_m]`.
Omitted trailing values use defaults `[0.0, 0.1, 10.0, 0.005, 0.005]`.
Homing and stop forward a request only when `Bool.data` is `true`.

With the launch running, issue individual commands from another sourced
terminal. For the real left gripper, set `GRIPPER=/panda_left_gripper`:

```bash
GRIPPER=/mj_left_gripper

# Open to 8 cm
ros2 topic pub --once "$GRIPPER/width_desired" std_msgs/msg/Float64 '{data: 0.08}'

# Request a grasp: width 2 cm, speed 0.05 m/s, force 20 N
ros2 topic pub --once "$GRIPPER/grasp_desired" std_msgs/msg/Float64MultiArray \
  '{data: [0.02, 0.05, 20.0, 0.005, 0.005]}'

# Request homing
ros2 topic pub --once "$GRIPPER/homing_desired" std_msgs/msg/Bool '{data: true}'

# Stop gripper motion
ros2 topic pub --once "$GRIPPER/stop_desired" std_msgs/msg/Bool '{data: true}'
```

Simulation grasp commands may append a sixth value, `request_id` (default `0`).
`grasp_status` contains `[request_id, state]`: `1=accepted`, `2=success`,
`-1=rejected/server unavailable`, `-2=execution failed`.
See [the gripper reference](docs/panda_controllers.md#gripper-control) for
action/service names and feedback-rate details.

### Default Control Parameters and Config Index

The values below are the configured YAML defaults, applied independently to
both arms. The base and task simulation YAML currently use the same values.

| Parameter | MuJoCo simulation | Real robot |
| :--- | :--- | :--- |
| `arm_count` | `2` | `2` |
| `controller_manager.update_rate` | `1000 Hz` | `1000 Hz` |
| `publish_rate` | `100.0` | `100.0` |
| `arm_i.k_gains` | `[600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 100.0]` | `[600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 100.0]` |
| `arm_i.d_gains` | `[30.0, 30.0, 30.0, 15.0, 12.0, 12.0, 9.0]` | `[32.0, 32.0, 32.0, 28.0, 16.0, 12.0, 10.0]` |
| `arm_i.e_q_max` (rad) | `[0.4, 0.4, 0.4, 0.4, 0.4, 0.4, 0.4]` | `[0.02, 0.02, 0.02, 0.02, 0.03, 0.03, 0.03]` |
| `arm_i.alpha_filt` | `0.01` | `0.05` |

`control_frequency` quantizes feedback publication intervals; it does not set
the controller loop rate. Topic rates are nominal and depend on actual updates.

| Configuration | Used by |
| :--- | :--- |
| [franka_bringup/config/sim/dual_sim_controllers.yaml](franka_bringup/config/sim/dual_sim_controllers.yaml) | Base `dual_franka_sim.launch.py`. |
| [franka_bringup/config/real/dual_controllers.yaml](franka_bringup/config/real/dual_controllers.yaml) | `dual_franka_control.launch.py`, including the RealSense wrapper. |
