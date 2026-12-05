"""将轨迹 HEX 文本解码为一个二进制坐标帧，通过应用 USB CDC 发送。"""

import argparse
from pathlib import Path
import struct
import time

import serial


def read_xy_frame(path):
    frame = bytes.fromhex(path.read_text(encoding="utf-8-sig"))
    if len(frame) < 4:
        raise ValueError("缺少坐标帧头")
    header, count = struct.unpack_from(">HH", frame)
    if header != 0xFFFF or not 1 <= count <= 25000:
        raise ValueError("坐标帧必须以 FF FF 开头，点数范围为 1～25000")
    expected = 4 + 4 * count
    if len(frame) != expected:
        raise ValueError(f"帧长度不符：{count} 个点需要 {expected} 字节，实际 {len(frame)} 字节")
    return frame, count


def send_frame(port_name, frame):
    # 一次提交原始字节，由 USB 驱动分包；不要在应用层分段加延时。
    with serial.Serial(port_name, 921600, write_timeout=5) as port:
        sent = port.write(frame)
        if sent != len(frame):
            raise OSError(f"串口只提交了 {sent}/{len(frame)} 字节")
        port.flush()
        # 留出回调处理时间，再关闭串口；关闭时的 DTR 变化会清理未完成帧。
        time.sleep(0.3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="应用 USB CDC 端口，例如 COM32")
    parser.add_argument("file", type=Path, help="包含一个坐标帧的 HEX 文本文件")
    args = parser.parse_args()
    try:
        frame, count = read_xy_frame(args.file)
        send_frame(args.port, frame)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"发送失败：{exc}\n")
    print(f"{args.port} 已提交 {len(frame)} 字节（{count} 点）。板端是否收齐请查看 UART0 的 frames。")


if __name__ == "__main__":
    main()
