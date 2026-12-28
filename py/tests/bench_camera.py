"""相机启动预热首帧稳定性测试脚本。

用法：python bench_camera.py <device> <rounds> <enable_warmup>
每轮重新打开相机，取一帧后关闭；重复 rounds 轮。
任意一轮打开或取帧失败时打印错误并返回非零，用于验证启动首帧预热是否稳定。
"""

from __future__ import annotations

import sys

import span_sdk as sdk


def main(argv: list[str]) -> int:
    """按命令行参数执行多轮打开、取一帧、关闭流程。"""

    if len(argv) != 4:
        print(f"usage: {argv[0]} DEVICE ROUNDS ENABLE_WARMUP", file=sys.stderr)
        return 1

    device = argv[1]
    rounds = int(argv[2])
    enable_warmup = int(argv[3]) != 0

    config = sdk.CameraParam(
        device=device,
        width=640,
        height=480,
        fps=30,
        log_dir="log/bench_camera",
        enable_warmup=enable_warmup,
    )

    # 单次取帧等待上限；与 C++ bench_camera 保持一致。
    frame_timeout_ms = 2000
    total_frames = 0
    for round_index in range(1, rounds + 1):
        # 每轮创建全新的 Camera 并重新 open，复现每次启动时的首帧场景。
        camera = sdk.Camera(config)
        open_result = camera.open()
        if not open_result.is_success:
            print(
                f"round {round_index}/{rounds}: open failed: {sdk.error_info(open_result)}",
                file=sys.stderr,
            )
            return 1

        try:
            frame_result = camera.take_frame(timeout_ms=frame_timeout_ms)
            if not frame_result.is_success:
                print(
                    f"round {round_index}/{rounds}: take_frame failed: "
                    f"{sdk.error_info(frame_result)}",
                    file=sys.stderr,
                )
                return 1
            frame = frame_result.data
            print(
                f"round {round_index}/{rounds}: ok bytes={frame.size if frame is not None else 0}"
            )
            total_frames += 1
        finally:
            camera.close()

    print(f"bench_camera passed: rounds={rounds} frames={total_frames}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
