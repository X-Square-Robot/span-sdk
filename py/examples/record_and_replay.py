"""录制与回放示例（支持单臂或双臂）：
1. 启动并回零；2. 切换为零力模式并按固定频率录制关节与末端位姿；3. 输入 ok 停止录制；
4. set_joint_position 回放；5. 回零；6. set_cartesian_pose 回放并再次回零。
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import dataclass, field
from pathlib import Path
import sys
import threading
import time
from typing import Callable, Optional

import span_sdk as sdk

from common import ARM_JOINT_NAMES, build_config, stop_and_close

GRIPPER_TYPES = {
    "None": sdk.GripperType.None_,
    "ArtiXonGGripperV1": sdk.GripperType.ArtiXonGGripperV1,
}


@dataclass
class Frame:
    """单帧录制数据：6 轴位置、可选夹爪位置与末端位姿。"""

    joints: list[float]
    gripper: Optional[float]
    pose: sdk.Pose


@dataclass
class ArmCtx:
    """单条机械臂上下文；单臂为 1 项，双臂为 2 项。"""

    name: str
    ctrl: sdk.ArmController
    frames: list[Frame] = field(default_factory=list)


def parse_args() -> argparse.Namespace:
    """解析单/双臂 CAN、频率、夹爪型号与 URDF 参数。"""

    parser = argparse.ArgumentParser(
        description="单/双臂录制与回放示例（省略 --can2 为单臂，提供 --can2 为双臂）",
        allow_abbrev=False,
    )
    parser.add_argument("--can", default="can1", help="第一条机械臂 SocketCAN 接口")
    parser.add_argument("--can2", default=None, help="可选；第二条机械臂 SocketCAN 接口")
    parser.add_argument("--freq", type=int, default=100, help="录制与回放频率（Hz）")
    parser.add_argument(
        "--gripper-type",
        choices=tuple(GRIPPER_TYPES),
        default="ArtiXonGGripperV1",
        help="夹爪型号，None 表示无夹爪",
    )
    parser.add_argument(
        "--log-dir",
        type=Path,
        default=Path("/tmp/span_sdk_py_example"),
        help="SDK 和 arm_control 日志根目录",
    )
    args = parser.parse_args()
    if args.freq <= 0:
        parser.error("--freq 必须为正整数")
    if args.can2 is not None and args.can2 == args.can:
        parser.error("--can2 必须与 --can 不同")
    return args


def sleep_tick(next_time: float, period: float) -> float:
    """推进固定节拍并休眠到下一拍。"""

    next_time += period
    now = time.monotonic()
    if next_time <= now:
        next_time = now + period
    time.sleep(max(0.0, next_time - now))
    return next_time


def submit(arm: ArmCtx, tag: str, fn: Callable[[], sdk.SDKResult[object]]) -> bool:
    """对单臂提交任务，队列满时最多重试 1 秒。"""

    deadline = time.monotonic() + 1.0
    while True:
        if not arm.ctrl.is_running():
            print(f"[{arm.name}] {tag} 失败: 控制器已停止", file=sys.stderr, flush=True)
            return False
        result = fn()
        if result.is_success:
            return True
        if result.error != sdk.SDKError.QUEUE_FULL or time.monotonic() >= deadline:
            print(
                f"[{arm.name}] {tag} 失败: {sdk.error_info(result)}",
                file=sys.stderr,
                flush=True,
            )
            return False
        time.sleep(0.001)


def for_all(
    arms: list[ArmCtx], tag: str, fn: Callable[[ArmCtx], sdk.SDKResult[object]]
) -> bool:
    """对全部机械臂提交同一类控制任务。"""

    return all(submit(arm, tag, lambda a=arm: fn(a)) for arm in arms)


def wait_mode(arms: list[ArmCtx], mode: sdk.Mode) -> bool:
    """等待全部机械臂到达目标模式（兼作 FIFO 队列完成屏障）。"""

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline:
        if any(not arm.ctrl.is_running() for arm in arms):
            print(f"等待模式 {mode} 时控制器已停止", file=sys.stderr, flush=True)
            return False
        if all(arm.ctrl.get_mode() == mode for arm in arms):
            return True
        time.sleep(0.01)
    print(f"等待模式 {mode} 超时", file=sys.stderr, flush=True)
    return False


def set_mode(arms: list[ArmCtx], mode: sdk.Mode) -> bool:
    """切换全部机械臂模式并等待生效。"""

    return for_all(arms, "set_mode", lambda a: a.ctrl.set_mode(mode).result()) and wait_mode(
        arms, mode
    )


def home_all(arms: list[ArmCtx], after: sdk.Mode) -> bool:
    """执行全部机械臂回零，并通过模式屏障确认回零完成。"""

    guard = sdk.Mode.MOVE_JOINT if after == sdk.Mode.IDLE else sdk.Mode.IDLE
    return (
        set_mode(arms, guard)
        and for_all(arms, "home", lambda a: a.ctrl.homing().result())
        and set_mode(arms, after)
    )


def sample(arm: ArmCtx, gripper_name: str) -> Optional[Frame]:
    """采集单臂当前 6 轴关节、可选夹爪位置和末端位姿。"""

    state_res = arm.ctrl.get_joint_states()
    if not state_res.is_success or state_res.data is None:
        print(
            f"[{arm.name}] state 失败: {sdk.error_info(state_res)}",
            file=sys.stderr,
            flush=True,
        )
        return None
    states = state_res.data
    by_name = {item.joint_name: item.position for item in states}
    if any(name not in by_name for name in ARM_JOINT_NAMES):
        return None
    joints = [by_name[name] for name in ARM_JOINT_NAMES]
    gripper = by_name.get(gripper_name) if len(states) > len(ARM_JOINT_NAMES) else None
    pose_res = arm.ctrl.get_end_pose()
    if not pose_res.is_success or pose_res.data is None:
        print(
            f"[{arm.name}] get_end_pose 失败: {sdk.error_info(pose_res)}",
            file=sys.stderr,
            flush=True,
        )
        return None
    return Frame(joints=joints, gripper=gripper, pose=pose_res.data)


def replay(arms: list[ArmCtx], period: float, cartesian: bool) -> bool:
    """平滑过渡到第 0 帧后，按录制频率使用 set_joint_position 或 set_cartesian_pose 逐帧回放。"""

    move_mode = sdk.Mode.MOVE_CARTESIAN if cartesian else sdk.Mode.MOVE_JOINT
    replay_mode = sdk.Mode.SERVO_CARTESIAN if cartesian else sdk.Mode.SERVO_JOINT
    tag = "set_cartesian_pose" if cartesian else "set_joint_position"

    def send_gripper(arm: ArmCtx, frame: Frame) -> bool:
        return frame.gripper is None or submit(
            arm,
            "set_gripper_target",
            lambda: arm.ctrl.set_gripper_target(frame.gripper).result(),
        )

    print(f"[{tag}] 移动到起点...", flush=True)
    if not set_mode(arms, move_mode):
        return False
    move_tag = "move_cartesian_ptp" if cartesian else "move_joint"
    if not for_all(
        arms,
        move_tag,
        lambda a: a.ctrl.move_cartesian_ptp(a.frames[0].pose).result()
        if cartesian
        else a.ctrl.move_joint(a.frames[0].joints).result(),
    ):
        return False
    if not all(send_gripper(arm, arm.frames[0]) for arm in arms):
        return False
    if not set_mode(arms, sdk.Mode.IDLE) or not set_mode(arms, replay_mode):
        return False

    frame_count = len(arms[0].frames)
    print(f"[{tag}] 回放 {frame_count} 帧...", flush=True)
    next_time = time.monotonic()
    for idx in range(frame_count):
        # 先为全部机械臂提交本帧目标（含可选夹爪），再统一等待执行结果，保证双臂同拍执行且每帧结果均被检查。
        pending: list[tuple[ArmCtx, str, sdk.MoveFuture]] = []
        for arm in arms:
            frame = arm.frames[idx]
            future = (
                arm.ctrl.set_cartesian_pose(frame.pose)
                if cartesian
                else arm.ctrl.set_joint_position(frame.joints)
            )
            pending.append((arm, tag, future))
            if frame.gripper is not None:
                pending.append(
                    (
                        arm,
                        "set_gripper_target",
                        arm.ctrl.set_gripper_target(frame.gripper),
                    )
                )
        for arm, op, future in pending:
            result = future.result()
            if not result.is_success:
                print(
                    f"[{arm.name}] {op} 失败: {sdk.error_info(result)}",
                    file=sys.stderr,
                    flush=True,
                )
                return False
        next_time = sleep_tick(next_time, period)
    return set_mode(arms, sdk.Mode.IDLE)


def main() -> int:
    """执行完整 6 步单/双臂录制与回放流程。"""

    args = parse_args()
    gripper_type = GRIPPER_TYPES[args.gripper_type]
    cans = [args.can] + ([args.can2] if args.can2 else [])

    arms: list[ArmCtx] = []
    gripper_name = "gripper"
    for idx, can in enumerate(cans, start=1):
        cfg = build_config(
            argparse.Namespace(
                can=can,
                log_dir=args.log_dir,
            ),
            gripper_type=gripper_type,
        )
        cfg.cartesian_params.max_solve_time = min(0.01, 0.8 / args.freq)
        if args.freq > cfg.arm.frequency_hz:
            print(
                f"--freq ({args.freq}) 不能大于控制频率 ({cfg.arm.frequency_hz})",
                file=sys.stderr,
            )
            return 1
        gripper_name = cfg.gripper_params.joint_name
        arms.append(ArmCtx(name=f"arm{idx}", ctrl=sdk.ArmController(cfg)))

    with ExitStack() as stack:
        for arm in arms:
            stack.callback(stop_and_close, arm.ctrl)

        # 1. 启动并回零。
        print(f"[1/6] 启动({'单臂' if len(arms) == 1 else '双臂'})并回零...", flush=True)
        for arm in arms:
            res = arm.ctrl.start()
            if not res.is_success:
                print(
                    f"[{arm.name}] start 失败: {sdk.error_info(res)}",
                    file=sys.stderr,
                    flush=True,
                )
                return 1
        if not home_all(arms, sdk.Mode.IDLE):
            return 1

        # 2. 切换零力模式，打印日志并拉起独立线程按固定频率录制。
        print("[2/6] 切换为零力模式...", flush=True)
        if not for_all(
            arms, "switch_to_zero_force_mode", lambda a: a.ctrl.switch_to_zero_force_mode().result()
        ) or not wait_mode(arms, sdk.Mode.GRAVITY_COMPENSATION):
            return 1
        print(
            f"[2/6] 已进入零力模式，开始录制({args.freq} Hz)。\n"
            "[3/6] 拖动完成后输入 ok（忽略大小写）并回车停止录制：",
            flush=True,
        )

        period = 1.0 / args.freq
        stop_event = threading.Event()
        record_ok = True

        def record_loop() -> None:
            nonlocal record_ok
            next_time = time.monotonic()
            while not stop_event.is_set():
                batch = [sample(arm, gripper_name) for arm in arms]
                if any(item is None for item in batch):
                    record_ok = False
                    return
                for arm, frame in zip(arms, batch):
                    assert frame is not None
                    arm.frames.append(frame)
                next_time = sleep_tick(next_time, period)

        recorder = threading.Thread(target=record_loop)
        recorder.start()
        confirmed = False
        try:
            # 3. 主线程等待用户输入 ok（忽略大小写）后停止录制；EOF 未确认时取消回放直接退出。
            while True:
                try:
                    line = input()
                except EOFError:
                    break
                if line.strip().lower() == "ok":
                    confirmed = True
                    break
                print("请输入 ok（忽略大小写）停止录制：", flush=True)
        finally:
            stop_event.set()
            recorder.join()

        if not record_ok:
            return 1
        if not confirmed:
            print(
                "[3/6] 未收到 ok 确认（输入已结束），取消回放并退出。",
                file=sys.stderr,
                flush=True,
            )
            return 1
        if not arms[0].frames:
            print("[3/6] 未采集到帧，退出。", flush=True)
            return 0
        print(f"[3/6] 录制结束，共 {len(arms[0].frames)} 帧。", flush=True)

        # 4. set_joint_position 回放 -> 5. 回零 -> 6. set_cartesian_pose 回放 -> 回零。
        print("[4/6] set_joint_position 回放...", flush=True)
        if not replay(arms, period, cartesian=False):
            return 1
        print("[5/6] 回零...", flush=True)
        if not home_all(arms, sdk.Mode.MOVE_CARTESIAN):
            return 1
        print("[6/6] set_cartesian_pose 回放...", flush=True)
        if not replay(arms, period, cartesian=True):
            return 1
        if not home_all(arms, sdk.Mode.MOVE_CARTESIAN):
            return 1
        time.sleep(0.003)

    print("录制与回放完成。", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，准备停止机械臂", flush=True)
        raise SystemExit(130) from None
