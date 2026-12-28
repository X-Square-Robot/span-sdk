"""USB UVC 相机拍照示例。"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import span_sdk as sdk

from common import require_ok


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="打开 USB 相机并保存一帧 JPEG")
    parser.add_argument(
        "--mode",
        choices=("photo", "frame"),
        default="photo",
        help="photo 使用 take_photo；frame 使用 take_frame 后写入 bytes",
    )
    parser.add_argument(
        "--device",
        default="",
        help="平台相机 ID；Linux 为 /dev/videoN，macOS 为 uniqueID；留空使用平台默认相机",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("/tmp/span_sdk_photo.jpg"),
        help="JPEG 输出路径",
    )
    parser.add_argument(
        "--timeout-ms",
        type=int,
        default=2000,
        help="每次等待新帧的超时时间，单位毫秒",
    )
    parser.add_argument(
        "--attempts",
        type=int,
        default=3,
        help="连续拍照次数，用于等待自动曝光稳定",
    )
    parser.add_argument(
        "--retry-delay-ms",
        type=int,
        default=0,
        help="两次拍照之间的等待时间，单位毫秒",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=None,
        help="请求宽度；未指定时使用 SDK 相机 YAML 配置",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=None,
        help="请求高度；未指定时使用 SDK 相机 YAML 配置",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=None,
        help="请求帧率；未指定时使用 SDK 相机 YAML 配置",
    )
    parser.add_argument(
        "--buffers",
        type=int,
        default=None,
        help="V4L2 mmap 缓冲区数量；未指定时使用 SDK 相机 YAML 配置，macOS 忽略",
    )
    args = parser.parse_args()
    if args.attempts <= 0:
        parser.error("--attempts 必须大于 0")
    if args.retry_delay_ms < 0:
        parser.error("--retry-delay-ms 不能为负数")
    return args


def main() -> int:
    args = parse_args()
    # 先加载 wheel 内的相机 YAML 配置，再应用命令行和示例运行期覆盖。
    config = sdk.CameraParam()
    require_ok(config.load_from_yaml(sdk.default_camera_config()), "load_from_yaml")
    config.device = args.device
    if args.width is not None:
        config.width = args.width
    if args.height is not None:
        config.height = args.height
    if args.fps is not None:
        config.fps = args.fps
    if args.buffers is not None:
        config.buffer_count_for_linux = args.buffers
    config.log_dir = "/tmp/span_sdk_py_example/camera"

    camera = sdk.Camera(config)
    saved = False
    try:
        print(
            f"打开相机 {args.device}: "
            f"{config.width}x{config.height}@{config.fps}, "
            f"连续拍照 {args.attempts} 次",
            flush=True,
        )
        result = camera.open()
        if not result.is_success:
            code = int(result.error) if result.error is not None else 0
            raise RuntimeError(
                f"camera.open 失败: {sdk.error_info(result)} (0x{code:04X})"
            )

        result = sdk.SDKResult(False, None, sdk.SDKError.CAMERA_TIMEOUT)
        for attempt in range(1, args.attempts + 1):
            detail = ""
            if args.mode == "frame":
                result = camera.take_frame(timeout_ms=args.timeout_ms)
                if result.is_success and result.data is not None:
                    frame = result.data
                    args.output.parent.mkdir(parents=True, exist_ok=True)
                    args.output.write_bytes(frame.bytes)
                    saved = True
                    detail = f", {frame.size} bytes"
            else:
                result = camera.take_photo(
                    args.output, timeout_ms=args.timeout_ms
                )
                if result.is_success:
                    saved = True
            print(
                f"第 {attempt}/{args.attempts} 次: "
                f"{sdk.error_info(result)}{detail}",
                flush=True,
            )
            if not result.is_success and result.error != sdk.SDKError.CAMERA_TIMEOUT:
                break
            if attempt < args.attempts and args.retry_delay_ms > 0:
                time.sleep(args.retry_delay_ms / 1000.0)

        if not saved:
            code = int(result.error) if result.error is not None else 0
            raise RuntimeError(
                f"take_photo 失败: {sdk.error_info(result)} (0x{code:04X})"
            )
        print(f"JPEG 已保存: {args.output}")
    finally:
        camera.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
