"""Python 示例共用配置与辅助函数。"""

from __future__ import annotations

import argparse
from pathlib import Path

import span_sdk as sdk

ARM_JOINT_NAMES = [
    "arm_joint1",
    "arm_joint2",
    "arm_joint3",
    "arm_joint4",
    "arm_joint5",
    "arm_joint6",
]


def add_arm_arguments(parser: argparse.ArgumentParser) -> None:
    """为机械臂示例添加通用命令行参数。"""

    parser.add_argument(
        "--can",
        default="can1",
        help="CAN 接口名，例如 can0 或 can1",
    )
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path("/tmp/span_sdk_py_example"),
        help="SDK 和 arm_control 日志根目录",
    )


def build_config(
    args: argparse.Namespace,
    gripper_type: sdk.GripperType = sdk.GripperType.ArtiXonGGripperV1,
) -> sdk.Config:
    """按 SpanV2 与指定夹爪类型构建加载 YAML 参数和组合 URDF 的示例配置。

    输入：
        args：包含 ``can`` 与 ``log_dir`` 的示例命令行参数。
        gripper_type：示例夹爪型号，支持无夹爪或 ArtiXonGGripperV1。

    返回：
        包含 YAML 参数、避障 SRDF、组合 URDF 和示例覆盖项的配置。

    失败：
        YAML 加载或 URDF 拼接失败时抛出 RuntimeError；夹爪型号不受支持时抛出
        ValueError。
    """

    config = sdk.Config()
    # 先加载 wheel 内的 SDK 层默认配置，再追加 arm_control 参数和运行期覆盖。
    require_ok(
        config.load_sdk_from_yaml(sdk.default_sdk_config()),
        "load_sdk_from_yaml",
    )
    if gripper_type == sdk.GripperType.None_:
        gripper_yaml = ""
        gripper_urdf = ""
    elif gripper_type == sdk.GripperType.ArtiXonGGripperV1:
        gripper_yaml = sdk.default_gripper_config()
        gripper_urdf = sdk.default_gripper_urdf()
    else:
        raise ValueError(f"不支持的示例夹爪类型: {gripper_type}")

    # 先提交 URDF 型号和构型，再加载同型号 YAML；后续 load_arm_control_from_yaml() 会校验两者型号一致。
    require_ok(
        config.combine_urdf(
            sdk.ArmType.SpanV2,
            sdk.default_arm_urdf(),
            gripper_type,
            gripper_urdf,
        ),
        "combine_urdf",
    )
    # 频率必须与示例控制频率保持一致；YAML 同时提供参数和避障 SRDF。
    require_ok(
        config.load_arm_control_from_yaml(
            sdk.default_arm_config(),
            gripper_yaml,
            200,
        ),
        "load_arm_control_from_yaml",
    )
    config.arm.interface_name = args.can
    config.arm.log_path = str(args.log_dir)
    config.log_dir = str(args.log_dir / "sdk")

    # 保留示例的求解预算覆盖项，其余驱动和计算器参数使用 YAML 中的型号配置。
    config.cartesian_params.max_solve_time = 0.5
    config.cartesian_line_params.max_solve_time = 0.01
    config.cartesian_line_params.max_total_solve_time = 3.0
    return config


def require_ok(result: sdk.SDKResult[object], operation: str) -> None:
    """SDK 调用失败时抛出带稳定错误名的异常。"""

    if not result.is_success:
        message = sdk.error_info(result)
        code = int(result.error) if result.error is not None else 0
        raise RuntimeError(f"{operation} 失败: {message} (0x{code:04X})")


def read_state(arm: sdk.ArmController) -> list[sdk.JointState]:
    """读取关节状态。"""

    result = arm.get_joint_states()
    if not result.is_success or result.data is None:
        message = sdk.error_info(result)
        code = int(result.error) if result.error is not None else 0
        raise RuntimeError(f"state 读取失败: {message} (0x{code:04X})")
    return result.data


def print_state(arm: sdk.ArmController, joints: list[sdk.JointState]) -> None:
    """以一行文本打印当前关节位置。"""

    names = arm.joint_names()
    values = []
    for index, joint in enumerate(joints):
        name = names[index] if index < len(names) else joint.joint_name
        values.append(f"{name}={joint.position:.4f}")
    print("state:", " ".join(values), flush=True)


def read_endpose(arm: sdk.ArmController) -> sdk.Pose:
    """读取当前末端位姿。"""

    result = arm.get_end_pose()
    if not result.is_success or result.data is None:
        message = sdk.error_info(result)
        code = int(result.error) if result.error is not None else 0
        raise RuntimeError(f"get_end_pose 失败: {message} (0x{code:04X})")
    return result.data


def print_pose(pose: sdk.Pose) -> None:
    """以一行的形式打印末端位姿。"""

    print(
        f"pose: x={pose.x:.4f} y={pose.y:.4f} z={pose.z:.4f} "
        f"qx={pose.qx:.4f} qy={pose.qy:.4f} "
        f"qz={pose.qz:.4f} qw={pose.qw:.4f}",
        flush=True,
    )


def line_target_from_pose(
    pose: sdk.Pose,
) -> sdk.CartesianLineTrajectoryTarget:
    """从普通位姿创建带默认速度约束的笛卡尔直线目标。"""

    target = sdk.CartesianLineTrajectoryTarget()
    target.x = pose.x
    target.y = pose.y
    target.z = pose.z
    target.qx = pose.qx
    target.qy = pose.qy
    target.qz = pose.qz
    target.qw = pose.qw
    return target


def stop_and_close(arm: sdk.ArmController) -> None:
    """在退出路径中依次停止控制线程并关闭驱动。"""

    try:
        arm.stop()
    finally:
        arm.close()

