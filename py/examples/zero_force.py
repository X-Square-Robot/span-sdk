"""零力重力补偿示例，可用手拖动机械臂。"""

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
    parser = argparse.ArgumentParser(description="进入零力模式并持续打印状态")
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

        print("已进入零力模式，按 Ctrl-C 退出", flush=True)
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

