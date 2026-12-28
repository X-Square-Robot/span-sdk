"""零力模式下控制第 7 个夹爪关节的示例。"""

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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="零力模式下依次设置夹爪目标位置"
    )
    add_arm_arguments(parser)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    arm = sdk.ArmController(build_config(args))

    try:
        require_ok(arm.start(), "start")
        require_ok(
            arm.switch_to_zero_force_mode().result(),
            "switch_to_zero_force_mode",
        )
        for target in (0.0, 0.1, 0.2, 0.3):
            require_ok(
                arm.set_gripper_target(target).result(),
                f"set_gripper_target({target})",
            )
            print(f"夹爪目标位置: {target:.3f}", flush=True)
            time.sleep(1.0)

        # 持续打印关节状态，收到 Ctrl-C 后正常退出。
        while arm.is_running():
            print_state(arm, read_state(arm))
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，准备停止机械臂")
    finally:
        stop_and_close(arm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

