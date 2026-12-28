"""与 C++ dual_arm_sim 一致的双臂仿真循环，关闭 MuJoCo 窗口退出。"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from contextlib import ExitStack
import math
import sys
import time

import span_sdk as sdk

from common import require_ok


class SimulationStopped(Exception):
    """关窗中断了运动或反馈读取，退出时仍检查两侧 close 的结果。"""


def checked(arm: sdk.ArmController, result: sdk.SDKResult, operation: str):
    """返回成功结果的数据，区分仿真停止和运行中的指令错误。"""
    if (
        result.error
        in (
            sdk.SDKError.NOT_STARTED,
            sdk.SDKError.READ_FAILED,
            sdk.SDKError.TASK_CANCELLED,
        )
        and not arm.is_running()
    ):
        raise SimulationStopped
    require_ok(result, operation)
    return result.data


def wait_for(
    arm: sdk.ArmController,
    reached: Callable[[list[sdk.JointState]], bool],
    operation: str,
) -> None:
    """按 C++ 示例的周期检查六轴和夹爪反馈，超时或状态不完整时终止。"""
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        state = checked(arm, arm.get_joint_states(), operation)
        if len(state) != 7:
            raise RuntimeError(f"{operation} 需要六轴和夹爪反馈")
        if reached(state):
            return
        time.sleep(0.02)
    raise RuntimeError(f"{operation} 等待仿真反馈超时")


def wait_for_pose(arm: sdk.ArmController, target: sdk.Pose) -> None:
    """等待关节停稳，并检查末端位置和旋转，四元数正负号等价。"""

    def reached(state: list[sdk.JointState]) -> bool:
        if any(abs(j.velocity) >= 0.05 for j in state[:6]):
            return False
        pose = checked(arm, arm.get_end_pose(), "读取末端位姿")
        distance = math.hypot(pose.x - target.x, pose.y - target.y, pose.z - target.z)
        dot = (
            pose.qx * target.qx
            + pose.qy * target.qy
            + pose.qz * target.qz
            + pose.qw * target.qw
        )
        return distance < 0.003 and abs(dot) > math.cos(0.02)

    wait_for(arm, reached, "末端到位")


def run_cycle(left: sdk.ArmController, right: sdk.ArmController) -> None:
    """依次完成两臂的关节、末端、夹爪和回零动作，任一侧失败即结束。"""
    arms = (left, right)

    def wait_pair(first: sdk.MoveFuture, second: sdk.MoveFuture, action: str) -> None:
        """调用前两侧已各自提交，在这里才等待执行结果。"""
        checked(left, first.result(), f"左臂{action}")
        checked(right, second.result(), f"右臂{action}")

    print("1. 双臂移动到不同关节目标", flush=True)
    for arm in arms:
        checked(arm, arm.set_mode(sdk.Mode.MOVE_JOINT).result(), "进入关节模式")
    left_goal = [0.32, 0.50, -0.85, 0.75, 0.15, 0.12]
    right_goal = [-0.25, 0.40, -0.70, 0.60, 0.25, -0.15]
    strategy = sdk.TimeLimitedStrategy(2.0)
    wait_pair(
        left.move_joint(left_goal, strategy),
        right.move_joint(right_goal, strategy),
        "关节运动",
    )
    for arm, goal in zip(arms, (left_goal, right_goal)):
        wait_for(
            arm,
            lambda state, goal=goal: all(
                abs(j.position - q) <= 0.02 and abs(j.velocity) <= 0.06
                for j, q in zip(state, goal)
            ),
            "关节到位",
        )

    print("2. 左臂上抬 3 cm，右臂沿自身基座 Y 轴负方向移动 2.5 cm", flush=True)
    left_pose = checked(left, left.get_end_pose(), "读取左臂位姿")
    right_pose = checked(right, right.get_end_pose(), "读取右臂位姿")
    left_pose.z += 0.03
    right_pose.y -= 0.025
    for arm in arms:
        checked(arm, arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "进入笛卡尔模式")
    strategy = sdk.TimeLimitedStrategy(1.0)
    wait_pair(
        left.move_cartesian_ptp(left_pose, strategy),
        right.move_cartesian_ptp(right_pose, strategy),
        "末端运动",
    )
    wait_for_pose(left, left_pose)
    wait_for_pose(right, right_pose)

    print("3. 夹爪交替开合", flush=True)
    for openings in ((0.4, 0.0), (0.0, 0.4)):
        wait_pair(
            left.set_gripper_target(openings[0]),
            right.set_gripper_target(openings[1]),
            "夹爪开合",
        )
        for arm, opening in zip(arms, openings):
            wait_for(
                arm,
                lambda state, opening=opening: abs(state[-1].position - opening) < 0.06,
                "夹爪到位",
            )

    print("4. 双臂回零", flush=True)
    wait_pair(left.homing(), right.homing(), "回零")
    for arm in arms:
        checked(arm, arm.set_mode(sdk.Mode.IDLE).result(), "进入空闲模式")
        wait_for(
            arm,
            lambda state: all(
                abs(j.position) < 0.02 and abs(j.velocity) < 0.05 for j in state[:6]
            ),
            "回零停稳",
        )
        checked(arm, arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "恢复笛卡尔模式")


def main() -> None:
    """加载 SpanV2 和 G 夹爪参数，绑定共享仿真场景，退出时释放已启动的控制器。"""
    argparse.ArgumentParser(description=__doc__, allow_abbrev=False).parse_args()
    left_cfg, right_cfg = sdk.Config(), sdk.Config()
    for cfg in (left_cfg, right_cfg):
        # 两侧都在组合模型前读取同一份 wheel 默认配置。
        require_ok(
            cfg.load_sdk_from_yaml(sdk.default_sdk_config()),
            "加载 SDK 默认配置",
        )
        require_ok(
            cfg.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                sdk.default_gripper_urdf(),
            ),
            "组合双臂仿真 URDF",
        )
        require_ok(
            cfg.load_arm_control_from_yaml(
                sdk.default_arm_config(), sdk.default_gripper_config(), 200
            ),
            "加载双臂仿真参数",
        )
    require_ok(sdk.configure_dual_arm_simulation(left_cfg, right_cfg), "配置双臂仿真")

    left, right = sdk.ArmController(left_cfg), sdk.ArmController(right_cfg)
    with ExitStack() as session:
        for arm, name in ((left, "左臂"), (right, "右臂")):
            session.callback(
                lambda arm=arm, name=name: require_ok(arm.close(), f"关闭{name}")
            )
            require_ok(arm.start(), f"启动{name}")
        try:
            while True:
                run_cycle(left, right)
        except SimulationStopped:
            return


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        sys.exit(str(error))
