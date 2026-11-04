# GELLO 遥操作速查（dual_panda_ws）

每个新终端先执行：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
```

下文每段终端指令都已包含这两行，可直接整段复制。

## 1. 脚本一览

| 脚本 | 发到 | 用途 |
|------|------|------|
| `gello_franka_safety_ros2.py` | `/dualarm_teleop_cmd`（`command_type=4`） | **双臂仿真/实验（推荐）**，经 `main_sim_node` 限幅/避障/QP |
| `gello_franka_safety_singlearm.py` | `/dualarm_teleop_cmd`（selector=1/2） | **只接一台 GELLO**，另一条臂保持实测姿态 |
| `gello_franka_ros2.py` | `/<arm_id>/joints_desired` | 双臂直连，绕过安全层，仅调试 |
| `gello_franka_singlearm.py` | `/<arm_id>/joints_desired` | 单臂直连，仅调试 |

辅助脚本：`gello_calibrate_offsets.py`（标定写回 YAML）、`gello_franka_singlearm_monitor.py`（纯读数打印）、`gello_smoother.py`（平滑器）。

脚本目录 `src/multipanda_ros2/gello_teleop/scripts/`，直接用 `python3` 运行，无需 colcon build。

## 2. 硬件与权限

```bash
# 查看串口
ls -l /dev/ttyUSB* 2>/dev/null

# 权限（或永久：sudo usermod -aG dialout $USER）
sudo chmod 666 /dev/ttyUSB0 /dev/ttyUSB1
```

端口配置：`gello_teleop/config/gello_arm1.yaml`（默认 `/dev/ttyUSB0`）、`gello_arm2.yaml`（`/dev/ttyUSB1`）。

## 3. 仿真

### 3.1 双臂（推荐，走安全层）

终端 1 — 起仿真（MuJoCo + 阻抗控制器 + 夹爪桥 + `main_sim_node`）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch dualarm_task_bringup tray_transport.launch.py \
  cmd_alpha:=1.0 joint_space_tracking_gain:=40.0
```

终端 2 — 双臂 GELLO 桥：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_ros2.py --control-mode 3
```

顺序：终端 1 出现 `Joint impedance controller is active` → 起终端 2 → MuJoCo 窗口按 **Space** 开始。

### 3.2 双臂（直连，调试用）

终端 1 — 关掉安全层：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch dualarm_task_bringup tray_transport.launch.py use_rviz:=false start_controller:=false
```

终端 2 — 直连桥：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_ros2.py --control-mode 3
```

### 3.3 只接一台 GELLO（推荐，走安全层）

终端 1 — 同 3.1 默认启动。

终端 2 — 只打开被控臂那台 GELLO（另一臂原地保持）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
# 左手 GELLO 控左臂
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_singlearm.py \
  --arm left --config gello_arm1.yaml
```

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
# 右手 GELLO 控右臂（--config 可省，默认 gello_arm2.yaml）
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_singlearm.py \
  --arm right
```

验证：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic echo /dualarm_teleop_cmd --once        # data[14]=4.0，data[15]=1.0（左）/ 2.0（右）
ros2 topic echo /mj_right/joints_desired --once   # 未控臂 = 实测关节，保持不变
```

- 必须先起仿真（`use_sim_time`，无 `/clock` 不发布）；
- GELLO 首帧偏差 > 1.0 rad 只 WARN，随后 0.1 rad/s 逼近；
- 日志出现 `Using fake Dynamixel driver` = 那台 GELLO 没连上，该臂会跑向固定位姿。

### 3.4 只接一台 GELLO（直连，调试用）

终端 1 — 关掉安全层（命令同 3.2 终端 1）。

终端 2 — 单臂直连（三个话题必须一起传，`--arm-id` 只改关节名前缀）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_singlearm.py \
  --config gello_arm1.yaml --arm-id mj_left \
  --target-topic /mj_left/joints_desired \
  --joint-state-topic /mj_left/joint_states \
  --gripper-topic /mj_left_gripper/width_desired
```

- 启动对齐检查：GELLO 首帧与当前关节最大差 ≤ 1.0 rad，超限直接退出；
- 先把 GELLO 摆到仿真初始位姿：`0 -0.785 0 -2.356 0 1.571 0.785`。

### 3.5 无硬件自检

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 \
  python3 src/multipanda_ros2/tools/tests/gello_bridge_smoke.py
```

期望 5 行 `PASS`：直连 ×2、安全层双臂 ×1、安全层单臂 ×2。必须用独立 `ROS_DOMAIN_ID`，否则会占用真实仿真的 `/joint_states`。

### 3.6 常用验证命令

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic hz /mj_left/joint_states                    # 反馈 ~100 Hz
ros2 topic echo /dualarm_teleop_cmd --once             # 安全层命令
ros2 topic echo /mj_left/joints_desired --once         # 直连/安全层最终目标
ros2 topic echo /mj_left_gripper/width_desired --once  # 夹爪宽度 = 0.08*(1-gello_gripper)
```

## 4. 真机

真机有两条**互斥**通路，区别只在有没有安全层：

| 通路 | 启动 | 遥操作脚本 | 安全层 |
| --- | --- | --- | --- |
| A 直连 | `franka_bringup dual_franka_control.launch.py` | `gello_franka_ros2.py --hardware-mode 1` | 无，GELLO 直接写 `/<arm_id>/joints_desired` |
| B 安全层 | `dualarm_task_bringup dual_franka_safety_real.launch.py` | `gello_franka_safety_ros2.py --hardware-mode 1` | `main_real`，与仿真同一二进制（QP/避障/限幅/看门狗） |

### 4.1 直连（无安全层）

终端 1 — 双臂启动（臂名 `panda_left` / `panda_right`）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch franka_bringup dual_franka_control.launch.py \
  robot_ip_1:=172.16.0.2 robot_ip_2:=172.16.0.3 \
  load_gripper_1:=true load_gripper_2:=true \
  controller_name:=dual_joint_impedance_controller use_rviz:=false
```

终端 2 — 双臂 GELLO：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_ros2.py --hardware-mode 1
```

### 4.2 经安全层（与仿真实验等价，推荐）

终端 1 — 硬件 + 安全层（内部已包含 4.1 的 bringup）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch dualarm_task_bringup dual_franka_safety_real.launch.py \
  robot_ip_1:=172.16.0.3 robot_ip_2:=172.16.0.4 use_rviz:=true
```

终端 2 — 双臂 GELLO（只发 `/dualarm_teleop_cmd`）：

```bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_ros2.py \
  --hardware-mode 1 --control-mode 3
```

链路：`GELLO → /dualarm_teleop_cmd → main_real → /panda_*/joints_desired → dual_joint_impedance_controller`。
`cmd_alpha` / `joint_space_tracking_gain` 可以边跑边调（参数名与仿真 `main_sim` 相同）：

```bash
ros2 param set /main_real cmd_alpha 0.0
ros2 param set /main_real joint_space_tracking_gain 40.0
```

细节（参数表、看门狗、障碍场景、排错）见
`src/dualarm_mprc/docs/REAL_SAFETY_LAYER.md`。

### 4.3 单臂（只接一台 GELLO）

直连（真机臂名 `panda_left`；仿真的 `mj_*` 写法见 3.4）：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_singlearm.py \
  --config gello_arm1.yaml --arm-id panda_left \
  --target-topic /panda_left/joints_desired \
  --joint-state-topic /panda_left/joint_states \
  --gripper-topic /panda_left_gripper/width_desired
```

- 安全层通路下单臂用 `gello_franka_safety_singlearm.py`（仅发 `/dualarm_teleop_cmd`）；
  直连与安全层脚本不能同时运行；

  ```bash
  python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_singlearm.py \
    --config gello_arm1.yaml --arm left --hardware-mode 1
  ```

- 启动前把 GELLO 与机械臂摆到同一姿态（对齐检查 ≤ 1.0 rad，否则退出）；
- 改臂名用 `--left-arm-id` / `--right-arm-id`。

## 5. 标定

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash

# 查看当前 GELLO 读数（不依赖 ROS）
python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_singlearm_monitor.py \
  --port /dev/ttyUSB0 --rate 5

# 摆成与机械臂一致的姿态后标定，结果写回 config/gello_arm{1,2}.yaml
python3 src/multipanda_ros2/gello_teleop/scripts/gello_calibrate_offsets.py --arm both
```

YAML 字段：

```yaml
agent:
  port: "/dev/ttyUSB0"
  dynamixel_config:
    joint_ids: [1, 2, 3, 4, 5, 6, 7]
    joint_offsets: [...]            # 零位偏移（rad）
    joint_signs: [...]              # 方向（±1）
    gripper_config: [8, 195, 152]   # [舵机ID, 张开角度, 闭合角度]
```

## 6. 参数速查

### 6.1 `gello_franka_ros2.py` / `gello_franka_safety_ros2.py`

| 参数 | 默认 | 说明 |
|------|------|------|
| `--left-config` / `--right-config` | `gello_arm1/2.yaml` | 左右 GELLO 配置 |
| `--control-mode` | `3` | `1`=左臂，`2`=右臂，`3`=双臂 |
| `--hardware-mode` | `0` | `0`=仿真（`mj_*`，`use_sim_time`），`1`=真机（`panda_*`） |
| `--publish-hz` | `50.0` | 发布频率 |
| `--left-arm-id` / `--right-arm-id` | 随模式 | 仅 `gello_franka_ros2.py` |
| `--arm-id` | 随模式 | 仅 `gello_franka_safety_ros2.py`（关节名前缀） |

### 6.2 `gello_franka_singlearm.py`

| 参数 | 默认 | 说明 |
|------|------|------|
| `--config` | `gello_arm1.yaml` | GELLO 配置（相对路径按 `gello_teleop/config/` 解析） |
| `--arm-id` | `panda` | 关节名前缀 |
| `--target-topic` | `/panda/joints_desired` | 关节目标话题 |
| `--joint-state-topic` | `/panda/joint_states` | 关节反馈话题 |
| `--gripper-topic` | `/panda_gripper/width_desired` | 夹爪话题 |
| `--publish-hz` | `50.0` | 发布频率 |
| `--no-smoother` | 关 | 关闭平滑，直接透传 |

### 6.3 `gello_franka_safety_singlearm.py`

| 参数 | 默认 | 说明 |
|------|------|------|
| `--arm` | `left` | 被控臂：`left` / `right` |
| `--control-mode` | — | `--arm` 的别名：`1`=左，`2`=右（`3` 报错） |
| `--config` | 按 `--arm` 取 `gello_arm1/2.yaml` | 单台 GELLO 配置 |
| `--arm-id` | 随 `--hardware-mode` | 关节名前缀（仿真 `mj`，真机 `panda`） |
| `--hardware-mode` | `0` | `0`=仿真，`1`=真机 |
| `--publish-hz` | `50.0` | `/dualarm_teleop_cmd` 频率 |
| `--joint-state-topic` | `/joint_states` | 反馈话题（另自动订阅 `/<arm_id>_{left,right}/joint_states`） |
| `--gripper-topic` | `/<arm_id>_<arm>_gripper/width_desired` | 只发被控臂那一路 |
| `--startup-threshold` | `1.0` | 首帧偏差阈值（超限只 WARN） |

### 6.4 控制模式

| 值 | 含义 | 说明 |
|----|------|------|
| `1` | 只控左臂 | 右臂不发指令 |
| `2` | 只控右臂 | 左臂不发指令 |
| `3` | 双臂 | 默认 |

## 7. 故障排查

| 现象 | 处理 |
|------|------|
| `Config file not found` / `Failed to initialize Gello Agent` | 检查 YAML 路径、`port` 与 `ls /dev/ttyUSB*` 一致、`python3 -c "import gello"` 可用 |
| 日志有 `Using fake Dynamixel driver` | 该口没打开：重试 3 次后回退假驱动，读数为常数，对应臂会跑向固定位姿；检查线缆/权限/端口号 |
| `Waiting for joint states to initialize smoothers...` | 没有关节反馈：`ros2 topic echo /mj_left/joint_states --once`；确认控制器已激活，或加 `--left-arm-id/--right-arm-id`（双臂）、`--joint-state-topic`（单臂） |
| 机械臂不动 / 抖动 | 直连模式下关掉 `main_sim_node`（`start_controller:=false`）；安全模式下看 `main_sim_node` 是否拒绝命令；关节 7 偏软可调 `dual_joint_impedance_controller` 的 `k_gains`/`d_gains` 第 7 项 |
| 启动瞬间大幅跳动 | 先摆 GELLO 与机械臂到相近姿态；平滑器需要 `/joint_states` 才初始化 |
| 夹爪不动 | `ros2 topic info /mj_left_gripper/width_desired` 看有无订阅者；真机需 `franka_gripper` 起来并 homing 成功（日志 `Gripper homing action server ... did not become available` 即未起）；单臂仿真 launch 无夹爪桥，属正常 |

USB 未识别：

```bash
lsusb
lsmod | grep ftdi
sudo modprobe ftdi_sio
```

夹爪桥离线自检：

```bash
cd ~/dual_panda_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 src/multipanda_ros2/tools/tests/gripper_bridge_panda_style_test.py            # 默认 Grasp 路径
python3 src/multipanda_ros2/tools/tests/gripper_bridge_panda_style_test.py --use-move # use_grasp:=false
```

