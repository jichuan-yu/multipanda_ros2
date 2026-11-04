#!/usr/bin/env python3
"""GELLO 单臂遥操作桥接（经双手臂安全控制器 main_sim_node）。

只打开 **一台** GELLO 的串口，只驱动一条臂；另一条臂在每条命令里都填"当前实测关节
位置"，因此等价于"保持初始姿态"。

与 ``gello_franka_safety_ros2.py``（双臂版）的区别：
    - 只加载一个 GELLO 配置/串口（``--config``），不需要第二台舵机臂；
    - ``arm_selector`` 固定为 1（左）或 2（右），另一侧永远不下发目标；
    - 另一侧仍然出现在报文的 14 个关节槽里，但填的是实测值（见下）。

与 ``gello_franka_singlearm.py``（单臂直连版）的区别：
    - 不直接写 ``/<arm_id>/joints_desired``，而是以 ``command_type=4``（JOINT_POSITION）
      发到 ``/dualarm_teleop_cmd``，由 ``main_sim_node`` 完成限幅、碰撞规避、相对位姿约束
      和 QP 后再下发给关节阻抗控制器，因此可以和 ``tray_transport.launch.py`` 的默认启动
      （含 main_sim_node）共存；
    - 启动时不做"必须对齐"的硬检查：平滑器以实测关节为起点，差太多只打印 WARN。

数据流（仿真）：
    GELLO(单台) -> 平滑器 -> /dualarm_teleop_cmd (type=4, arm_selector=1|2)
               -> main_sim_node（安全控制器）
               -> /mj_{left,right}/joints_desired
               -> dual_joint_impedance_controller（MuJoCo 仿真）
    夹爪        -> /mj_{left|right}_gripper/width_desired

消息格式（Float64MultiArray，17 维，见 dualarm_task_tools/base_teleop.py）：
    [left_q(7), right_q(7), command_type=4, arm_selector, allow_safety_violation]
    未被遥操作的那一侧：填当前实测关节位置（= 保持不动）；若该侧 joint_states 还没收到，
    则填 0.0——``DualArmSafeControllerSim::processJointPosition`` 每个周期都会先用
    ``q_teleop_target_ << q1_, q2_``（当前实测）覆盖未选中臂的目标，所以两种情况都不会让它动。

用法：
    # 仿真：左手 GELLO 控左臂，右臂保持；main_sim_node 正常启动
    python3 src/multipanda_ros2/gello_teleop/scripts/gello_franka_safety_singlearm.py \
        --arm left --config gello_arm1.yaml

    # 只接了右手 GELLO，用第二条臂的配置（/dev/ttyUSB1）
    python3 .../gello_franka_safety_singlearm.py --arm right --config gello_arm2.yaml

    # 真机
    python3 .../gello_franka_safety_singlearm.py --arm left --hardware-mode 1
"""

from dataclasses import dataclass, field
import argparse
import sys
from pathlib import Path

import numpy as np
import rclpy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

# 遥操作基类（发布 /dualarm_teleop_cmd，提供 create_teleop_command）
try:
    from dualarm_task_tools.base_teleop import BaseTeleopNode
except ImportError:
    # 源码树直接运行时（未 source install/setup.bash）回退到工作空间源码路径
    _SRC_DIR = SCRIPT_DIR.parents[2]
    _TASK_TOOLS_DIR = _SRC_DIR / 'dualarm_mprc' / 'dualarm_task_tools'
    if _TASK_TOOLS_DIR.exists() and str(_TASK_TOOLS_DIR) not in sys.path:
        sys.path.insert(0, str(_TASK_TOOLS_DIR))
    from dualarm_task_tools.base_teleop import BaseTeleopNode

# 与双臂桥接脚本共享的 GELLO I/O 助手与常量
from gello_franka_ros2 import (  # noqa: E402
    load_gello_config,
    MAX_GRIPPER_OPEN,
    LEFT_ARM,
    RIGHT_ARM,
    SIM_MODE,
    REAL_MODE,
)
from gello_smoother import Smoother  # noqa: E402


@dataclass
class GelloFrankaSafetySingleArmConfig:
    """Configuration for the safety-routed single-GELLO bridge."""

    # 关节名前缀：仿真 mj（mj_left_joint1..7）-> 'mj'；真机 panda -> 'panda'
    # 留空时由 hardware_mode 推导（见 main()）
    arm_id: str = ''
    # 被遥操作的臂：'left' 或 'right'
    controlled_arm: str = 'left'
    joint_state_topic: str = '/joint_states'
    # 留空：/<arm_id>_<controlled_arm>_gripper/width_desired
    gripper_topic: str = ''
    # 相对路径按 <repo>/gello_teleop/config/ 解析；留空时按被控臂取 gello_arm1/2.yaml
    gello_config_path: str = ''
    publish_hz: float = 50.0
    hardware_mode: int = SIM_MODE  # 0: 仿真模式, 1: 真机模式
    # GELLO 首帧与实测关节的最大差超过该值只打印警告（不退出）
    startup_joint_threshold: float = 1.0
    joint_limits: np.ndarray = field(
        default_factory=lambda: np.array([
            [-2.8973, 2.8973],
            [-1.7628, 1.7628],
            [-2.8973, 2.8973],
            [-3.0718, -0.0698],
            [-2.8973, 2.8973],
            [-0.0175, 3.7525],
            [-2.8973, 2.8973],
        ], dtype=float)
    )
    default_joint_target: np.ndarray = field(
        default_factory=lambda: np.array([
            0.0,
            -0.785398,
            0.0,
            -2.35619,
            0.0,
            1.5708,
            0.785398,
        ], dtype=float)
    )


class GelloFrankaSafetySingleArmNode(BaseTeleopNode):
    """单台 GELLO 经安全控制器驱动一条臂；另一条臂保持实测姿态。"""

    def __init__(self, config: GelloFrankaSafetySingleArmConfig = None):
        self.config = config if config is not None else GelloFrankaSafetySingleArmConfig()

        super().__init__(
            'gello_franka_safety_singlearm_bridge',
            publish_rate=self.config.publish_hz,
            use_sim_time=(self.config.hardware_mode == SIM_MODE),
        )

        self.controlled_arm = str(self.config.controlled_arm).lower()
        if self.controlled_arm not in ('left', 'right'):
            raise RuntimeError(
                f"controlled_arm must be 'left' or 'right', got {self.config.controlled_arm!r}")
        self.arm_selector = LEFT_ARM if self.controlled_arm == 'left' else RIGHT_ARM
        self.other_arm = 'right' if self.controlled_arm == 'left' else 'left'

        self.arm_id = self.config.arm_id
        self.hardware_mode = self.config.hardware_mode
        self.publish_hz = float(self.config.publish_hz)
        self.startup_joint_threshold = float(self.config.startup_joint_threshold)
        self.joint_limits = np.asarray(self.config.joint_limits, dtype=float)
        self.default_joint_target = np.asarray(self.config.default_joint_target, dtype=float)

        self.controlled_joint_names = [
            f'{self.arm_id}_{self.controlled_arm}_joint{i + 1}' for i in range(7)]
        self.other_joint_names = [
            f'{self.arm_id}_{self.other_arm}_joint{i + 1}' for i in range(7)]

        self.q_controlled_current = None
        self.q_other_current = None
        self.joint_states_received = False
        self._missing_controlled_logged = False
        self._missing_other_logged = False
        self._startup_alignment_logged = False

        # 单个平滑器：起点锚定到被控臂的实测关节（与双臂版参数一致）
        self.smoother = Smoother(
            publish_hz=self.publish_hz,
            max_velocity=0.1,
            position_tolerance=0.05,
            joint_limits=self.joint_limits,
            logger=self.get_logger()
        )
        self.smoother_initialized = False
        self.latest_raw_target = None
        self.latest_smoothed = None
        self.startup_gello_joints = None

        # 关节反馈：聚合话题 + 两条臂各自的 joint_states，任一存在即可
        # （被控臂用于平滑器初始化，另一侧用于"保持"填充）
        feedback_topics = [self.config.joint_state_topic]
        for candidate in (f'/{self.arm_id}_left/joint_states',
                          f'/{self.arm_id}_right/joint_states'):
            if candidate not in feedback_topics:
                feedback_topics.append(candidate)
        self.joint_state_subs = [
            self.create_subscription(JointState, topic, self.joint_state_callback, 10)
            for topic in feedback_topics
        ]

        # 夹爪发布器（只发被控臂那一路）
        default_gripper_topic = (
            f'/{self.arm_id}_{self.controlled_arm}_gripper/width_desired')
        self.gripper_topic = self.config.gripper_topic or default_gripper_topic
        self.gripper_publisher = self.create_publisher(Float64, self.gripper_topic, 10)

        # 加载 GELLO 配置（默认 config/ 目录，可命令行覆盖）
        if self.config.gello_config_path:
            gello_config_path = Path(self.config.gello_config_path).expanduser()
            if not gello_config_path.is_absolute():
                gello_config_path = SCRIPT_DIR.parent / 'config' / gello_config_path
        else:
            default_name = ('gello_arm1.yaml' if self.controlled_arm == 'left'
                            else 'gello_arm2.yaml')
            gello_config_path = SCRIPT_DIR.parent / 'config' / default_name

        self.get_logger().info(f'Loading GELLO config from: {gello_config_path}')
        gello_config = load_gello_config(str(gello_config_path))

        from gello.agents.gello_agent import GelloAgent, DynamixelRobotConfig

        dynamixel_config = DynamixelRobotConfig(
            joint_ids=gello_config["joint_ids"],
            joint_offsets=gello_config["joint_offsets"],
            joint_signs=gello_config["joint_signs"],
            gripper_config=gello_config["gripper_config"],
        )

        try:
            self.gello_agent = GelloAgent(
                port=gello_config["port"],
                dynamixel_config=dynamixel_config,
                real=True,
            )
        except Exception as exc:
            raise RuntimeError(f'Failed to initialize Gello Agent: {exc}')

        self.get_logger().info(
            f'{self.controlled_arm.capitalize()} arm GELLO Port: {gello_config["port"]}')
        self.get_logger().info(f"Joint offsets: {gello_config['joint_offsets']}")
        self.get_logger().info(f"Joint signs: {gello_config['joint_signs']}")

        gello_joints = self.gello_agent.act({})
        if gello_joints is None or len(gello_joints) < 7:
            raise RuntimeError('Failed to read initial Gello joint positions')
        self.startup_gello_joints = np.asarray(gello_joints[:7], dtype=float)
        self.get_logger().info(
            'First Gello joint read (after offset correction): ' +
            ', '.join(f'{float(val):.4f}' for val in self.startup_gello_joints)
        )

        self.create_timer(1.0 / max(self.publish_hz, 1.0), self.timer_callback)
        self.joint_print_timer = self.create_timer(1.0, self.joint_print_callback)

        self.get_logger().info(
            'Gello Franka safety single-arm bridge initialized '
            f'(controlled_arm={self.controlled_arm}, arm_selector={self.arm_selector}, '
            f'publish_hz={self.publish_hz}, topic=/dualarm_teleop_cmd)'
        )
        self.get_logger().info(
            f'Other arm ({self.other_arm}) is held at its measured joint positions.')
        self.get_logger().info(f'Gripper topic: {self.gripper_topic}')

    # ------------------------------------------------------------------ #
    # 关节状态回调：初始化平滑器（起点锚定到被控臂的实际位置）+ 记录另一臂
    # ------------------------------------------------------------------ #
    def joint_state_callback(self, msg: JointState):
        try:
            name_to_pos = dict(zip(msg.name, msg.position))

            controlled_positions = [name_to_pos.get(name) for name in self.controlled_joint_names]
            other_positions = [name_to_pos.get(name) for name in self.other_joint_names]

            if all(pos is not None for pos in controlled_positions):
                self.q_controlled_current = np.array(controlled_positions, dtype=float)
                self._missing_controlled_logged = False

                if not self.smoother_initialized:
                    self.smoother.set_actual_position(self.q_controlled_current)
                    self.smoother.set_initial_position(self.q_controlled_current)
                    initial_target = (
                        self.latest_raw_target
                        if self.latest_raw_target is not None
                        else self.q_controlled_current.copy()
                    )
                    self.smoother.set_target(initial_target)
                    self.smoother.set_follower_enabled(True)
                    self.smoother_initialized = True
                    self.get_logger().info(
                        f'{self.controlled_arm.capitalize()} arm smoother initialized '
                        'from actual robot joint positions.')
                    self._log_startup_alignment()
            elif not self._missing_controlled_logged:
                self.get_logger().warn(
                    f'{self.controlled_arm.capitalize()} arm joint state missing: '
                    f'{self.controlled_joint_names}')
                self._missing_controlled_logged = True

            if all(pos is not None for pos in other_positions):
                self.q_other_current = np.array(other_positions, dtype=float)
                self._missing_other_logged = False
                if not self.joint_states_received:
                    self.get_logger().info(
                        f'Other arm ({self.other_arm}) measured joints acquired; '
                        'it will be commanded to hold there.')
            elif not self._missing_other_logged:
                self.get_logger().warn(
                    f'{self.other_arm.capitalize()} arm joint state missing: '
                    f'{self.other_joint_names} (other-arm slots will be left empty)')
                self._missing_other_logged = True

            if not self.joint_states_received and self.q_controlled_current is not None:
                self.joint_states_received = True

        except Exception as exc:
            self.get_logger().warn(f'Failed to parse joint_states: {exc}')

    def _log_startup_alignment(self):
        """GELLO 首帧与实测关节差太多只警告（平滑器会限制变化速度）。"""
        if self._startup_alignment_logged or self.startup_gello_joints is None:
            return
        if self.q_controlled_current is None:
            return
        self._startup_alignment_logged = True
        max_delta = float(np.max(np.abs(self.q_controlled_current - self.startup_gello_joints)))
        if max_delta > self.startup_joint_threshold:
            self.get_logger().warn(
                'Startup alignment delta is large: '
                f'max {max_delta:.4f} rad > {self.startup_joint_threshold:.4f} rad. '
                f'robot={np.round(self.q_controlled_current, 4).tolist()}, '
                f'gello={np.round(self.startup_gello_joints, 4).tolist()}. '
                'The smoother will move the arm from its current pose towards the '
                'GELLO pose (max 0.1 rad/s); re-pose the GELLO near the robot pose '
                'to avoid unexpected motion.')
        else:
            self.get_logger().info(
                'Startup alignment check passed: '
                f'max joint delta {max_delta:.4f} rad <= threshold '
                f'{self.startup_joint_threshold:.4f} rad.')

    # ------------------------------------------------------------------ #
    # 主循环：读 GELLO -> 平滑 -> 发 /dualarm_teleop_cmd (type=4)
    # ------------------------------------------------------------------ #
    def timer_callback(self):
        try:
            gello_joints = self.gello_agent.act({})

            smoothed = None
            gripper_val = None

            if gello_joints is not None and len(gello_joints) >= 7:
                q_target_raw = np.asarray(gello_joints[:7], dtype=float)
                self.latest_raw_target = q_target_raw

                if self.smoother_initialized and self.q_controlled_current is not None:
                    self.smoother.set_actual_position(self.q_controlled_current)
                    self.smoother.set_target(q_target_raw)
                    smoothed = self.smoother.update()
                    self.latest_smoothed = smoothed

                if len(gello_joints) >= 8:
                    gripper_val = gello_joints[7]
            else:
                # 读取失败：保持上一拍平滑输出，避免控制器超时或目标跳变
                smoothed = self.latest_smoothed

            # 尚未初始化/读取失败时的兜底：优先保持实际位置，其次默认位姿
            if smoothed is None:
                smoothed = (
                    self.q_controlled_current.copy()
                    if self.q_controlled_current is not None
                    else self.default_joint_target
                )

            # 另一条臂：填实测关节位置（= 保持不动）；未知时留空（基类填 0.0，
            # 安全控制器 processJointPosition 会用当前实测位置覆盖未选中臂的目标）
            other_cmd = self.q_other_current.copy() if self.q_other_current is not None else None

            if self.controlled_arm == 'left':
                left_cmd, right_cmd = smoothed, other_cmd
            else:
                left_cmd, right_cmd = other_cmd, smoothed

            # 通过安全控制器发布绝对关节位置 (command_type=4 JOINT_POSITION)
            if self.joint_states_received:
                msg = self.create_teleop_command(
                    arm_selector=self.arm_selector,
                    command_type=self.JOINT_POSITION,
                    left_joint_delta=left_cmd,
                    right_joint_delta=right_cmd,
                    allow_safety_violation=False,
                )
                self.teleop_pub.publish(msg)

            # 夹爪指令（width_desired，单位：米），只发被控臂那一路
            if gripper_val is not None:
                gripper_width = MAX_GRIPPER_OPEN * (1 - gripper_val)
                gripper_width = np.clip(gripper_width, 0.0, MAX_GRIPPER_OPEN)
                msg_gripper = Float64()
                msg_gripper.data = float(gripper_width)
                self.gripper_publisher.publish(msg_gripper)

        except Exception as exc:
            self.get_logger().error(f'Error publishing joint command: {exc}')

    # ------------------------------------------------------------------ #
    # 1Hz 调试打印
    # ------------------------------------------------------------------ #
    def joint_print_callback(self):
        try:
            if not self.joint_states_received:
                self.get_logger().info('Waiting for joint states to initialize smoother...')
                return

            raw_str = 'N/A'
            if self.latest_raw_target is not None:
                raw_str = ', '.join(f'{j:.4f}' for j in self.latest_raw_target[:7])
            hold_str = 'N/A'
            if self.q_other_current is not None:
                hold_str = ', '.join(f'{j:.4f}' for j in self.q_other_current[:7])

            self.get_logger().info(
                f'[arm: {self.controlled_arm}] GELLO raw: [{raw_str}] | '
                f'{self.other_arm} hold: [{hold_str}]'
            )
        except Exception as exc:
            self.get_logger().warn(f'joint_print_callback error: {exc}')

    def destroy_node(self):
        if hasattr(self, 'gello_agent') and hasattr(self.gello_agent, '_robot'):
            try:
                self.gello_agent._robot.set_torque_mode(False)
            except Exception:
                pass

        super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(
        description='GELLO single-arm ROS2 bridge routed through the dual-arm safety '
                    'controller (main_sim_node); the other arm is held still.')
    parser.add_argument('--config', type=str, default=None,
                        help='Path to the GELLO YAML config of the connected device '
                             '(default: config/gello_arm1.yaml for --arm left, '
                             'config/gello_arm2.yaml for --arm right)')
    parser.add_argument('--arm', type=str, default=None, choices=['left', 'right'],
                        help='Which arm the GELLO drives (default: left)')
    parser.add_argument('--control-mode', type=int, default=None,
                        help='Alias of --arm for consistency with the dual scripts: '
                             '1=LEFT_ARM, 2=RIGHT_ARM')
    parser.add_argument('--arm-id', type=str, default=None,
                        help='Arm id prefix used in joint names/topics '
                             '(default: mj for sim, panda for real)')
    parser.add_argument('--hardware-mode', type=int, default=SIM_MODE,
                        help='Hardware mode: 0=SIM_MODE (simulation), 1=REAL_MODE (real hardware)')
    parser.add_argument('--publish-hz', type=float, default=50.0,
                        help='Command publish rate in Hz (default: 50.0)')
    parser.add_argument('--joint-state-topic', type=str, default=None,
                        help='Joint feedback topic (default: /joint_states)')
    parser.add_argument('--gripper-topic', type=str, default=None,
                        help='Gripper width topic '
                             '(default: /<arm_id>_<arm>_gripper/width_desired)')
    parser.add_argument('--startup-threshold', type=float, default=1.0,
                        help='Warn (do not abort) when the first GELLO reading differs from '
                             'the measured joints by more than this many radians '
                             '(default: 1.0)')
    parser_args = parser.parse_args(args)

    # --arm 优先；其次 --control-mode（与双臂脚本一致的 1/2）；都没有则默认左臂
    if parser_args.arm:
        controlled_arm = parser_args.arm
    elif parser_args.control_mode == LEFT_ARM:
        controlled_arm = 'left'
    elif parser_args.control_mode == RIGHT_ARM:
        controlled_arm = 'right'
    elif parser_args.control_mode is not None:
        raise SystemExit(
            f'--control-mode must be {LEFT_ARM} (left) or {RIGHT_ARM} (right) for the '
            'single-arm bridge')
    else:
        controlled_arm = 'left'

    rclpy.init(args=args)
    node = None

    try:
        config_kwargs = {
            'controlled_arm': controlled_arm,
            'hardware_mode': parser_args.hardware_mode,
            'publish_hz': parser_args.publish_hz,
            'startup_joint_threshold': parser_args.startup_threshold,
            'arm_id': parser_args.arm_id or (
                'panda' if parser_args.hardware_mode == REAL_MODE else 'mj'),
        }
        if parser_args.config:
            config_kwargs['gello_config_path'] = parser_args.config
        if parser_args.joint_state_topic:
            config_kwargs['joint_state_topic'] = parser_args.joint_state_topic
        if parser_args.gripper_topic:
            config_kwargs['gripper_topic'] = parser_args.gripper_topic

        config = GelloFrankaSafetySingleArmConfig(**config_kwargs)
        node = GelloFrankaSafetySingleArmNode(config=config)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        print(f'Error: {exc}')
        sys.exit(1)
    except FileNotFoundError as exc:
        print(f'Error: {exc}')
        sys.exit(1)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
