"""多相机并发开流与周期拍照稳定性测试脚本（支持 1~3 路设备）。

用法：python bench_multi_camera.py <device1> [device2] [device3]
打开所有传入设备后，每轮依次调用 take_photo() 拍照并按固定间隔重复固定轮数。
任意相机打开或拍照失败时打印错误并返回非零，用于多路 USB 相机并发验证。
"""

from __future__ import annotations

import sys
import time

import span_sdk as sdk

# 测试轮数、拍照周期（ms）与每路循环覆盖上限直接内置于脚本；
# 与 C++ bench_multi_camera 保持一致。
ROUNDS = 10
INTERVAL_MS = 500
MAX_CAMERA_PHOTOS = 50


def main(argv: list[str]) -> int:
    """按位置参数数量打开 1~3 路相机并执行周期拍照。

    @param argv 命令行参数列表，顺序为 DEVICE1 [DEVICE2] [DEVICE3]。
    @return 全部拍照成功返回 0，否则返回 1。
    """
    # 直接通过参数个数判断是否传入第 2、3 路设备。
    if len(argv) < 2 or len(argv) > 4:
        print(f"usage: {argv[0]} DEVICE1 [DEVICE2] [DEVICE3]", file=sys.stderr)
        return 1

    cameras: list[sdk.Camera] = []
    try:
        for index, device in enumerate(argv[1:], start=1):
            config = sdk.CameraParam(
                device=device,
                width=640,
                height=480,
                fps=30,
                log_dir="log",
            )
            camera = sdk.Camera(config)
            open_result = camera.open()
            if not open_result.is_success:
                print(
                    f"camera{index} ({device}) open failed: {sdk.error_info(open_result)}",
                    file=sys.stderr,
                )
                return 1
            print(f"camera{index} opened: {device}")
            cameras.append(camera)

        photo_timeout_ms = 1000
        total_photos = 0
        failed_photos = 0
        for round_index in range(1, ROUNDS + 1):
            photo_index = (round_index - 1) % MAX_CAMERA_PHOTOS + 1
            for idx, camera in enumerate(cameras, start=1):
                save_path = f"log/camera{idx}_{photo_index}.jpg"
                photo_result = camera.take_photo(save_path, timeout_ms=photo_timeout_ms)
                if not photo_result.is_success:
                    print(
                        f"round {round_index}/{ROUNDS} camera{idx} failed: "
                        f"{sdk.error_info(photo_result)}",
                        file=sys.stderr,
                    )
                    failed_photos += 1
                    continue
                total_photos += 1
            print(f"round {round_index}/{ROUNDS} done")
            if round_index < ROUNDS:
                time.sleep(INTERVAL_MS / 1000.0)
    finally:
        for camera in cameras:
            camera.close()

    if failed_photos > 0:
        print(
            f"bench_multi_camera failed: cameras={len(cameras)} rounds={ROUNDS} "
            f"ok={total_photos} failed={failed_photos}",
            file=sys.stderr,
        )
        return 1

    print(
        f"bench_multi_camera passed: cameras={len(cameras)} rounds={ROUNDS} "
        f"photos={total_photos}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
