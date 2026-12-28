"""应用层监控示例：采样关节反馈、记录预期目标并生成 JSON。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import threading
import time

import span_sdk as sdk

from common import (
    add_arm_arguments,
    build_config,
    read_endpose,
    read_state,
    require_ok,
    stop_and_close,
)


class Monitor:
    """应用层监控器，采样线程和预期目标记录都由示例自行维护。"""

    def __init__(self, arm: sdk.ArmController) -> None:
        self._arm = arm
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._reads: list[tuple[int, list[sdk.JointState]]] = []
        self._writes: list[tuple[int, list[tuple[str, float]]]] = []
        self._events: list[tuple[int, str]] = []

    def start(self) -> None:
        """启动状态采样线程。"""

        self._thread = threading.Thread(target=self._sample_loop, daemon=True)
        self._thread.start()

    def stop_sampling(self) -> None:
        """停止状态采样线程。"""

        self._stop.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def stop(self) -> tuple[
        list[tuple[int, list[sdk.JointState]]],
        list[tuple[int, list[tuple[str, float]]]],
        list[tuple[int, str]],
    ]:
        """停止采样并返回数据快照。"""

        self.stop_sampling()
        with self._lock:
            return list(self._reads), list(self._writes), list(self._events)

    def event(self, name: str) -> None:
        """记录应用层控制事件。"""

        with self._lock:
            self._events.append((time.monotonic_ns(), name))

    def record_joint_target(
        self,
        name: str,
        positions: list[float] | None = None,
    ) -> None:
        """记录机械臂预期目标；未显式给出的关节沿用当前反馈。"""

        state = self._arm.get_joint_states()
        if not state.is_success or not state.data:
            raise RuntimeError("记录预期目标前读取 state 失败")
        names = self._arm.joint_names()
        values = [joint.position for joint in state.data]
        if positions is not None:
            for index in range(min(6, len(values), len(positions))):
                values[index] = positions[index]
        observed = time.monotonic_ns()
        with self._lock:
            self._events.append((observed, name))
            self._writes.append((observed, list(zip(names, values))))

    def record_gripper_target(
        self,
        name: str,
        position: float,
    ) -> None:
        """记录夹爪预期目标，机械臂关节沿用当前反馈。"""

        state = self._arm.get_joint_states()
        if not state.is_success or not state.data:
            raise RuntimeError("记录夹爪目标前读取 state 失败")
        names = self._arm.joint_names()
        values = [joint.position for joint in state.data]
        if values:
            values[-1] = position
        observed = time.monotonic_ns()
        with self._lock:
            self._events.append((observed, name))
            self._writes.append((observed, list(zip(names, values))))

    def _sample_loop(self) -> None:
        """按固定周期读取状态，直到调用方停止监控。"""

        next_time = time.monotonic()
        while not self._stop.is_set():
            result = self._arm.get_joint_states()
            if result.is_success and result.data:
                with self._lock:
                    self._reads.append((time.monotonic_ns(), result.data))
            next_time += 0.01
            time.sleep(max(0.0, next_time - time.monotonic()))


def parse_args() -> argparse.Namespace:
    """解析模型、CAN、日志与 HTML 输出路径参数。"""

    parser = argparse.ArgumentParser(description="执行应用层监控并生成 JSON 和 HTML 图表")
    add_arm_arguments(parser)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("log/monitor.json"),
        help="JSON 输出路径",
    )
    return parser.parse_args()


def write_json(
    output_path: Path,
    reads: list[tuple[int, list[sdk.JointState]]],
    writes: list[tuple[int, list[tuple[str, float]]]],
    events: list[tuple[int, str]],
) -> Path:
    """校验采样数据并写出 JSON 文件。"""

    if not reads and not writes:
        raise RuntimeError("监控没有采集到有效数据")

    def names_of(frame: list[sdk.JointState]) -> list[str]:
        return [item.joint_name for item in frame]

    joint_names = names_of(reads[0][1]) if reads else [name for name, _ in writes[0][1]]
    if not joint_names:
        raise RuntimeError("监控数据的关节名为空")
    for _, states in reads:
        if names_of(states) != joint_names:
            raise RuntimeError("读采样之间的关节名或顺序不一致")
    for _, commands in writes:
        if [name for name, _ in commands] != joint_names:
            raise RuntimeError("写帧与读采样的关节名或顺序不一致")

    timestamps = [timestamp for timestamp, _ in reads]
    timestamps.extend(timestamp for timestamp, _ in writes)
    timestamps.extend(timestamp for timestamp, _ in events)
    origin = min(timestamps)

    def seconds(timestamp: int) -> float:
        return (timestamp - origin) / 1_000_000_000

    ordered_reads = sorted(reads, key=lambda item: item[0])
    ordered_writes = sorted(writes, key=lambda item: item[0])
    ordered_events = sorted(events, key=lambda item: item[0])
    data = {
        "joints": joint_names,
        "reads": {
            "t": [seconds(timestamp) for timestamp, _ in ordered_reads],
            "p": [
                [states[index].position for _, states in ordered_reads]
                for index in range(len(joint_names))
            ],
        },
        "writes": {
            "t": [seconds(timestamp) for timestamp, _ in ordered_writes],
            "p": [
                [commands[index][1] for _, commands in ordered_writes]
                for index in range(len(joint_names))
            ],
        },
        "events": [
            {"t": seconds(timestamp), "name": name}
            for timestamp, name in ordered_events
        ],
    }

    json_path = output_path if output_path.suffix else output_path.with_suffix(".json")
    if json_path.suffix != ".json":
        raise RuntimeError("--output 必须使用 .json")
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(
        json.dumps(data, ensure_ascii=False, separators=(",", ":")),
        encoding="utf-8",
    )
    return json_path


def main() -> int:
    """执行控制流程，由示例自身采集数据并生成输出文件。"""

    args = parse_args()
    config = build_config(args)
    config.cartesian_line_params.max_solve_time = 1.0
    config.cartesian_line_params.max_total_solve_time = 3.0

    arm = sdk.ArmController(config)
    monitor = Monitor(arm)
    try:
        require_ok(arm.start(), "start")
        monitor.start()
        require_ok(arm.set_mode(sdk.Mode.MOVE_JOINT).result(), "set_mode")
        monitor.event("set_mode(joint_impedance)")

        target = [-0.04, 0.30, -0.6, 0.1, -0.06, 0.002]
        home = list(config.home_positions) if config.home_positions else [0.0] * 6
        monitor.record_joint_target("homing(kinematic)", home)
        require_ok(arm.homing().result(), "home")
        monitor.record_joint_target("move_joint(kinematic)", target)
        require_ok(arm.move_joint(target).result(), "move_joint")

        monitor.record_joint_target("move_joint(time_limited)", target)
        require_ok(
            arm.move_joint(target, sdk.TimeLimitedStrategy(3.0)).result(),
            "move_joint",
        )
        monitor.record_joint_target("homing(kinematic)", home)
        require_ok(arm.homing().result(), "home")

        require_ok(arm.set_mode(sdk.Mode.MOVE_CARTESIAN).result(), "set_mode")
        monitor.event("set_mode(cartesian)")
        pose = read_endpose(arm)
        pose.z += 0.1
        monitor.event("move_cartesian_ptp(time_limited)")
        require_ok(
            arm.move_cartesian_ptp(
                pose, sdk.TimeLimitedStrategy(2.0)
            ).result(),
            "move_cartesian_ptp",
        )

        monitor.record_gripper_target("set_gripper_target", 0.3)
        require_ok(arm.set_gripper_target(0.3).result(), "set_gripper_target")
        time.sleep(5.0)

        monitor.record_joint_target("homing(kinematic)", home)
        require_ok(arm.homing().result(), "home")
        current = read_state(arm)
        monitor.record_joint_target(
            "zero_force",
            [joint.position for joint in current[:6]],
        )
        require_ok(arm.switch_to_zero_force_mode().result(), "switch_to_zero_force_mode")
        time.sleep(2.0)

        monitor.stop_sampling()
        stop_and_close(arm)
        reads, writes, events = monitor.stop()
        json_path = write_json(args.output, reads, writes, events)
        print(
            f"monitor reads: {len(reads)}, writes: {len(writes)}, events: {len(events)}",
            flush=True,
        )
        print(f"monitor json: {json_path}", flush=True)
        print("monitor viewer: examples/monitor.html", flush=True)
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，准备停止机械臂", flush=True)
    finally:
        try:
            monitor.stop()
        finally:
            stop_and_close(arm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
