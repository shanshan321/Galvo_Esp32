"""用原生 USB CDC 发送默认 200,000 B/s 的单点帧，测试固件接收和输出负载。"""

import argparse
import struct
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="运行固件后的 CDC 端口，例如 COM9")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--bytes-per-second", type=int, default=200_000)
    args = parser.parse_args()
    if args.seconds <= 0 or args.bytes_per_second < 8 or args.bytes_per_second % 8:
        parser.error("时长必须大于零，速率必须是 8 的正整数倍")

    # 小幅度交替点便于示波器观察。时序由板上统计，不假定 Windows 逐点准时发送。
    frames = (
        struct.pack(">HHHH", 0xffff, 1, 0x7fc0, 0x8040),
        struct.pack(">HHHH", 0xffff, 1, 0x8040, 0x7fc0),
    )
    frames_per_second = args.bytes_per_second // 8
    target_frames = round(args.seconds * frames_per_second)
    sent = 0
    burst = 0
    with serial.Serial(args.port, 921600, write_timeout=2) as port:
        start = time.perf_counter()
        while sent < target_frames:
            count = min(max(1, frames_per_second // 100), target_frames - sent)
            due = start + sent / frames_per_second
            remaining = due - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            packet = frames[burst % 2] * count
            if port.write(packet) != len(packet):
                raise RuntimeError("CDC 只接收了部分待发送数据")
            sent += count
            burst += 1
        port.flush()
        remaining = start + sent / frames_per_second - time.perf_counter()
        if remaining > 0:
            time.sleep(remaining)
        elapsed = time.perf_counter() - start
    print(f"主机提交 {sent} 帧，{sent * 8 / elapsed:.0f} B/s，耗时 {elapsed:.3f} s。")


if __name__ == "__main__":
    main()
