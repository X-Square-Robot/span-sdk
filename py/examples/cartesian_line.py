"""笛卡尔直线运动示例。"""

from __future__ import annotations

import argparse
import time

import span_sdk as sdk

from common import (
    add_arm_arguments,
    build_config,
    line_target_from_pose,
    print_pose,
    read_endpose,
    require_ok,
    stop_and_close,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="执行多段笛卡尔直线运动")
    add_arm_arguments(parser)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = build_config(args)
    config.cartesian_line_params.max_solve_time = 1.0
    config.cartesian_line_params.max_total_solve_time = 3.0
    arm = sdk.ArmController(config)

    try:
        require_ok(arm.start(), "start")
        require_ok(
            arm.homing(sdk.CollisionAvoidanceStrategy()).result(), "home"
        )
        require_ok(arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "set_mode")

        start_pose = read_endpose(arm)

        def make_target(
            dx: float = 0.0,
            dy: float = 0.0,
            dz: float = 0.0,
        ) -> sdk.CartesianLineTrajectoryTarget:
            target = line_target_from_pose(start_pose)
            target.x += dx
            target.y += dy
            target.z += dz
            return target

        # 多段笛卡尔直线运动，随后单段直线返回起点。
        targets = [
            make_target(),
            make_target(dz=0.2),
            make_target(dy=0.2, dz=0.2),
            make_target(dx=0.2, dy=0.2, dz=0.2),
        ]
        require_ok(
            arm.move_cartesian_line(targets).result(),
            "move_cartesian_line",
        )

        require_ok(
            arm.move_cartesian_line(
                line_target_from_pose(start_pose)
            ).result(),
            "move_cartesian_line",
        )

        # 持续打印末端位姿 5 秒，随后正常退出。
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

