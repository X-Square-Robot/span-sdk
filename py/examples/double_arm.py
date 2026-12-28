"""双臂真机控制，并使用两台相机后台循环拍照。"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from pathlib import Path
import sys
import threading
import time
from typing import Optional

import span_sdk as sdk

from common import build_config, read_endpose, require_ok, stop_and_close

MAX_CAMERA_PHOTOS = 50
CAMERA_TIMEOUT_MS = 1000
POSE_PRINT_DURATION_S = 5.0


def parse_args() -> argparse.Namespace:
    """解析双臂 CAN、模型、日志和双相机参数。"""

    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--can", default="can1", help="左臂 CAN 接口")
    parser.add_argument("--can2", default="can2", help="右臂 CAN 接口")
    parser.add_argument("--camera", default="/dev/video0", help="第一台相机设备 ID")
    parser.add_argument("--camera2", default="/dev/video2", help="第二台相机设备 ID")
    parser.add_argument(
        "--camera-interval-ms",
        type=int,
        default=500,
        help="双相机采集间隔，单位毫秒",
    )
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path("/tmp/span_sdk_py_example"),
        help="日志和相机照片根目录",
    )
    args = parser.parse_args()
    if args.camera_interval_ms <= 0:
        parser.error("--camera-interval-ms 必须大于 0")
    return args


def build_arm_config(args: argparse.Namespace, can_interface: str) -> sdk.Config:
    """按双 CAN 中一路构建完整控制器配置。"""

    config_args = argparse.Namespace(
        can=can_interface,
        log_dir=args.log_dir,
    )
    config = build_config(config_args)
    config.cartesian_line_params.max_solve_time = 1.0
    config.cartesian_line_params.max_total_solve_time = 3.0
    return config


def open_camera(camera: sdk.Camera, name: str) -> bool:
    """打开相机；失败时打印原因并返回 False。"""

    result = camera.open()
    if not result.is_success:
        print(
            f"{name} 打开失败: {sdk.error_info(result)}；继续运行双臂示例",
            file=sys.stderr,
            flush=True,
        )
        return False
    print(f"{name} 已打开", flush=True)
    return True


def capture_loop(
    cameras: tuple[sdk.Camera, sdk.Camera],
    opened: tuple[bool, bool],
    output_dir: Path,
    stop_event: threading.Event,
    interval_ms: int,
) -> None:
    """按间隔采集双相机，并循环覆盖 50 个文件。"""

    photo_index = 1
    while not stop_event.is_set():
        for camera, camera_opened, name in zip(
            cameras, opened, ("camera1", "camera2")
        ):
            if not camera_opened:
                continue
            output = output_dir / f"{name}_{photo_index}.jpg"
            result = camera.take_photo(output, timeout_ms=CAMERA_TIMEOUT_MS)
            if not result.is_success:
                print(
                    f"{name} 拍照失败: {sdk.error_info(result)}；继续采集",
                    file=sys.stderr,
                    flush=True,
                )
        photo_index = photo_index % MAX_CAMERA_PHOTOS + 1
        stop_event.wait(interval_ms / 1000.0)


def print_pose(name: str, pose: sdk.Pose) -> None:
    """以单行形式打印一侧末端位姿。"""

    print(
        f"{name}: x={pose.x:.6f} y={pose.y:.6f} z={pose.z:.6f} "
        f"qx={pose.qx:.6f} qy={pose.qy:.6f} "
        f"qz={pose.qz:.6f} qw={pose.qw:.6f}",
        flush=True,
    )


def run_arm_demo(left: sdk.ArmController, right: sdk.ArmController) -> None:
    """执行与 C++ double_arm 一致的双臂运动流程。"""

    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.start(), f"{name}启动")
    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.homing().result(), f"{name}回零")

    target = [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002]
    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.set_mode(sdk.Mode.MOVE_JOINT).result(), f"{name}进入关节模式")
    move_futures = [
        (arm.move_joint(target), name)
        for arm, name in ((left, "左臂"), (right, "右臂"))
    ]
    for future, name in move_futures:
        require_ok(future.result(), f"{name}默认限值运动")
    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.homing().result(), f"{name}回零")

    strategy = sdk.TimeLimitedStrategy(3.0)
    timed_futures = [
        (arm.move_joint(target, strategy), name)
        for arm, name in ((left, "左臂"), (right, "右臂"))
    ]
    for future, name in timed_futures:
        require_ok(future.result(), f"{name}时间约束运动")
    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.homing().result(), f"{name}回零")

    for arm, name in ((left, "左臂"), (right, "右臂")):
        require_ok(arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), f"{name}进入笛卡尔模式")
    left_pose = read_endpose(left)
    right_pose = read_endpose(right)
    left_pose.z += 0.1
    right_pose.z += 0.1
    cartesian_strategy = sdk.TimeLimitedStrategy(2.0)
    cartesian_futures = (
        (left.move_cartesian_ptp(left_pose, cartesian_strategy), "左臂笛卡尔运动"),
        (right.move_cartesian_ptp(right_pose, cartesian_strategy), "右臂笛卡尔运动"),
    )
    for future, operation in cartesian_futures:
        require_ok(future.result(), operation)

    left_gripper = left.set_gripper_target(0.3)
    right_gripper = right.set_gripper_target(0.3)
    require_ok(left_gripper.result(), "左夹爪目标")
    require_ok(right_gripper.result(), "右夹爪目标")
    time.sleep(5.0)

    require_ok(left.homing().result(), "左臂回零")
    require_ok(right.homing().result(), "右臂回零")
    require_ok(left.switch_to_zero_force_mode().result(), "左臂进入零力模式")
    require_ok(right.switch_to_zero_force_mode().result(), "右臂进入零力模式")


def main() -> int:
    """创建双控制器和双相机，执行完运动后关闭全部资源。"""

    args = parse_args()
    left = sdk.ArmController(build_arm_config(args, args.can))
    right = sdk.ArmController(build_arm_config(args, args.can2))

    camera_log_dir = str(args.log_dir / "sdk")
    # 先加载 wheel 内的相机 YAML 配置，再覆盖设备 ID 和示例日志目录。
    camera_config = sdk.CameraParam()
    require_ok(camera_config.load_from_yaml(sdk.default_camera_config()), "load_from_yaml")
    camera_config.log_dir = camera_log_dir
    camera_config.device = args.camera
    camera1 = sdk.Camera(camera_config)
    camera_config.device = args.camera2
    camera2 = sdk.Camera(camera_config)

    stop_capture = threading.Event()
    capture_thread: Optional[threading.Thread] = None
    with ExitStack() as session:
        session.callback(stop_and_close, left)
        session.callback(stop_and_close, right)
        session.callback(camera1.close)
        session.callback(camera2.close)

        camera1_opened = open_camera(camera1, "camera1")
        camera2_opened = open_camera(camera2, "camera2")
        if camera1_opened or camera2_opened:
            capture_thread = threading.Thread(
                target=capture_loop,
                args=(
                    (camera1, camera2),
                    (camera1_opened, camera2_opened),
                    args.log_dir,
                    stop_capture,
                    args.camera_interval_ms,
                ),
            )
            capture_thread.start()

        try:
            run_arm_demo(left, right)
        finally:
            stop_capture.set()
            if capture_thread is not None:
                capture_thread.join()

        deadline = time.monotonic() + POSE_PRINT_DURATION_S
        while (
            time.monotonic() < deadline
            and left.is_running()
            and right.is_running()
        ):
            time.sleep(0.5)
            print_pose("arm1", read_endpose(left))
            print_pose("arm2", read_endpose(right))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    except RuntimeError as error:
        print(error, file=sys.stderr)
        raise SystemExit(1) from None
