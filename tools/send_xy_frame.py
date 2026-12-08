"""将轨迹 HEX 文本解码为一个二进制坐标帧，通过应用 USB CDC 发送。"""

import argparse
from binascii import crc_hqx
from pathlib import Path
import struct
import time

import serial


def read_xy_frame(path):
    frame = bytes.fromhex(path.read_text(encoding="utf-8-sig"))
    if len(frame) < 4:
        raise ValueError("缺少坐标帧头")
    header, count = struct.unpack_from(">HH", frame)
    if header != 0xFFFF:
        raise ValueError("坐标帧必须以 FF FF 开头")
    if count == 0xFFFE:
        if len(frame) < 10:
            raise ValueError("逐点出光帧头或 CRC 不完整")
        count = struct.unpack_from(">H", frame, 4)[0]
        if not 1 <= count <= 25000 or len(frame) != 10 + 5 * count:
            raise ValueError("逐点出光帧要求 1～25000 点，每点 5 字节")
        if any(flag > 1 for flag in frame[12:-2:5]):
            raise ValueError("逐点出光标记只允许 00 或 01")
        if crc_hqx(frame[2:-2], 0xFFFF) != int.from_bytes(frame[-2:], "big"):
            raise ValueError("逐点出光帧 CRC 错误")
        return frame, count
    if not 1 <= count <= 25000:
        raise ValueError("点数范围为 1～25000")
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
