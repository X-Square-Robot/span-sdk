"""关节阻抗移动示例。"""

from __future__ import annotations

import argparse
import time

import span_sdk as sdk

from common import (
    add_arm_arguments,
    build_config,
    print_state,
    read_state,
    require_ok,
    stop_and_close,
)

MOVE_DURATION_S = 2.0
STATE_INTERVAL_S = 0.5


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="执行关节阻抗移动和回零")
    add_arm_arguments(parser)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    arm = sdk.ArmController(build_config(args))

    try:
        require_ok(arm.start(), "start")
        require_ok(arm.set_mode(sdk.Mode.MOVE_JOINT).result(), "set_mode")

        # 使用 Config 默认运动学限值执行 6 关节移动，随后回零。
        require_ok(
            arm.move_joint(
                [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002]
            ).result(),
            "move_joint",
        )
        require_ok(arm.homing().result(), "home")

        # 使用显式时间策略移动到第二个目标，随后使用默认运动学限值回零。
        require_ok(
            arm.move_joint(
                [-0.035, 0.25, -0.55, 0.05, -0.03, 0.001],
                sdk.TimeLimitedStrategy(MOVE_DURATION_S),
            ).result(),
            "move_joint",
        )
        require_ok(arm.homing().result(), "home")

        # 使用时间约束策略执行两段多点位移动，并按固定时间回零。
        require_ok(
            arm.move_joint(
                [
                    [-0.02, 0.15, -0.3, 0.05, -0.03, 0.001],
                    [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002],
                ],
                sdk.TimeLimitedStrategy(MOVE_DURATION_S),
            ).result(),
            "move_joint",
        )
        require_ok(
            arm.homing(sdk.TimeLimitedStrategy(MOVE_DURATION_S)).result(),
            "home",
        )

        # duration_s=0.0 时按配置中的速度和加速度限制进行单点避障移动。
        require_ok(
            arm.move_joint(
                [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002],
                sdk.CollisionAvoidanceStrategy(),
            ).result(),
            "move_joint",
        )

        # 指定 5.0 秒时在两个 waypoint 间均分总时长，并优先满足指定时长。
        require_ok(
            arm.move_joint(
                [
                    [-0.02, 0.15, -0.3, 0.05, -0.03, 0.001],
                    [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002],
                ],
                sdk.CollisionAvoidanceStrategy(5.0),
            ).result(),
            "move_joint",
        )
        require_ok(
            arm.homing(sdk.CollisionAvoidanceStrategy()).result(), "home"
        )

        # 空闲期间持续打印关节状态 5 秒，随后正常退出。
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and arm.is_running():
            time.sleep(STATE_INTERVAL_S)
            print_state(arm, read_state(arm))
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，准备停止机械臂")
    finally:
        stop_and_close(arm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

