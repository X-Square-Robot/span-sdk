"""笛卡尔点到点运动示例。"""

from __future__ import annotations

import argparse
import time

import span_sdk as sdk

from common import (
    add_arm_arguments,
    build_config,
    print_pose,
    read_endpose,
    require_ok,
    stop_and_close,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="执行笛卡尔点到点移动")
    add_arm_arguments(parser)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    arm = sdk.ArmController(build_config(args))

    try:
        require_ok(arm.start(), "start")
        require_ok(arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "set_mode")
        # 等待控制线程执行完模式切换任务后打印实际生效模式。
        time.sleep(0.1)
        print(
            f"current mode: {int(arm.get_mode())} / {int(sdk.Mode.MOVE_CARTESIAN)}",
            flush=True,
        )

        # 先回零，再读取当前末端位姿作为相对移动起点。
        require_ok(arm.homing().result(), "home")

        # 显式时间策略点到点移动。
        pose = read_endpose(arm)
        pose.z += 0.2
        require_ok(
            arm.move_cartesian_ptp(
                pose, sdk.TimeLimitedStrategy(1.0)
            ).result(),
            "move_cartesian_ptp",
        )

        # 默认运动学限值点到点移动。
        pose = read_endpose(arm)
        pose.y += 0.2
        require_ok(
            arm.move_cartesian_ptp(pose).result(), "move_cartesian_ptp"
        )

        # 默认 duration_s=0.0 时按配置中的速度和加速度进行避障点到点移动。
        pose = read_endpose(arm)
        pose.z -= 0.2
        require_ok(
            arm.move_cartesian_ptp(
                pose, sdk.CollisionAvoidanceStrategy()
            ).result(),
            "move_cartesian_ptp",
        )

        # 使用避障策略回零，再执行固定目标位姿移动。
        require_ok(
            arm.homing(sdk.CollisionAvoidanceStrategy()).result(), "home"
        )
        require_ok(arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "set_mode")
        fixed_pose = sdk.Pose(
            x=0.3685,
            y=0.0,
            z=0.431,
            qx=0.25,
            qy=-0.066987,
            qz=-0.25,
            qw=0.933013,
        )
        require_ok(
            arm.move_cartesian_ptp(fixed_pose).result(),
            "move_cartesian_ptp",
        )

        # 回零后持续打印末端位姿 5 秒，随后正常退出。
        require_ok(arm.homing().result(), "home")
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and arm.is_running():
            time.sleep(1.0)
            print_pose(read_endpose(arm))
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，准备停止机械臂")
    finally:
        stop_and_close(arm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

