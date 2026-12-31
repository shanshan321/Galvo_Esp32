"""GalvoBridge USB CDC 模式控制示例。仅 --port 指定时连接串口。"""
import argparse
from binascii import crc_hqx
import secrets
import struct
import time

MODES = {"idle": 0, "draw": 1, "aim": 2, "track": 3}
GROUPS = {"pi": 5, "limits": 6, "matrix": 7}
HEADER = bytes.fromhex("FF FF FD 81")


def command(opcode, seq, data=b""):
    if len(data) > 16:
        raise ValueError("参数区超过 16 字节")
    body = struct.pack(">HBB16s", 0xFD01, opcode, seq, data)
    return b"\xff\xff" + body + struct.pack(">H", crc_hqx(body, 0xFFFF))


def target_data(x, y):
    values = [round(v * 128) for v in (x, y)]
    if not all(0 <= v < 51200 for v in values):
        raise ValueError("目标坐标超出 400×400 靶面")
    return struct.pack(">HH", *values)


WINDOWS = (400, 128, 64)


def window_data(size, x, y):
    if size not in WINDOWS or x % 4 or not (0 <= x <= 400-size and 0 <= y <= 400-size):
        raise ValueError("尺寸仅支持 400/128/64，X 必须为 4 的倍数，窗口不能超出靶面")
    return struct.pack(">BHH", WINDOWS.index(size), x, y)


def replies(buffer, include_hex=False):
    """传入跨 USB 读取保留的 bytearray，跳过噪声和损坏包。"""
    while True:
        start = buffer.find(HEADER)
        if start < 0:
            del buffer[:-3]
            return
        del buffer[:start]
        if len(buffer) < 40:
            return
        if crc_hqx(buffer[2:38], 0xFFFF) != int.from_bytes(buffer[38:40], "big"):
            del buffer[0]
            continue
        packet = bytes(buffer[:40])
        del buffer[:40]
        if packet[4] == 11:
            raw = packet[6:38] if packet[6:8] == b"\xa5\xb4" else None
            if raw and raw[19:] == bytes(13):
                raw = raw[:19]
            yield dict(op=11, seq=packet[5], rc=0 if raw else packet[6], raw=raw)
            continue
        x, y, dx, dy = struct.unpack_from(">4H", packet, 10)
        result = dict(op=packet[4], seq=packet[5], rc=packet[6], mode=packet[7],
                      tracking=packet[8], flags=packet[9], target=(x/128, y/128),
                      dac=(dx, dy), level=packet[18], sync=bool(packet[19]))
        result["camera_online"] = bool(packet[9] & 0x10)
        result["spot_valid"] = bool(packet[9] & 0x20)
        if packet[21] == 1 and packet[4] in (0, 1):
            cx, cy, seq, energy, frames, bad, gaps = struct.unpack_from(">HHBBIIH", packet, 22)
            result.update(centroid=(cx/128, cy/128) if result["spot_valid"] else None,
                          energy_dbm=-energy if result["spot_valid"] else None,
                          camera_seq=seq, camera_frames=frames, bad_checks=bad, seq_breaks=gaps)
        if packet[20] == 10:
            mode, left, top, cmd, rc, fps, frame, cmd_frame = struct.unpack_from(">BHHBBHIH", packet, 22)
            result.update(window=(WINDOWS[mode], left, top) if packet[21] & 1 and mode < 3 else None,
                          window_frame=frame, command_frame16=cmd_frame,
                          camera_command=(cmd, rc) if packet[21] & 2 else None,
                          fps=fps if packet[21] & 2 else None)
        if packet[20] in GROUPS.values():
            fmt = ">4H" if packet[20] == 6 else ">4f"
            result["group"] = packet[20]
            result["values"] = struct.unpack_from(fmt, packet, 22)
        if include_hex:
            result["hex"] = packet.hex(" ").upper()
        yield result


def capture_raw(port, count):
    """每次查询只取一个未读候选帧，连续查询可能跳帧。"""
    buffer = bytearray()
    received = valid = 0
    end = time.monotonic() + 2 + count * 0.05
    seq = secrets.randbelow(256)
    while received < count and time.monotonic() < end:
        seq = (seq + 1) % 256
        port.write(command(11, seq))
        deadline = time.monotonic() + 0.2
        match = None
        while match is None and time.monotonic() < deadline:
            buffer.extend(port.read(port.in_waiting or 1))
            for r in replies(buffer):
                if r["op"] == 11 and r["seq"] == seq:
                    match = r
        if match is None or match["rc"] == 6:
            time.sleep(0.003)
            continue
        if match["rc"]:
            raise SystemExit(f"CMD 0B rc={match['rc']} (1 = firmware lacks raw capture)")
        data = match["raw"]
        expected = (~sum(data[:-1])) & 255
        received += 1
        valid += expected == data[-1]
        print(f"{data.hex(' ').upper()}  expected={expected:02X} sum={sum(data)&255:02X}")
    print(f"raw={received} valid={valid} bad={received-valid}")
    return int(received != count)


def monitor(port):
    """只查询状态，不切换模式。收包间隔按主机读取时间统计。"""
    buffer = bytearray()
    start = last = summary = time.monotonic()
    count = total = 0
    longest = 0.0
    expired = False
    latest = None
    seq = 0

    def query():
        nonlocal seq
        seq = (seq + 1) % 256
        port.write(command(1, seq))

    query()
    while True:
        chunk = port.read(port.in_waiting or 1)
        now = time.monotonic()
        buffer.extend(chunk)
        if not expired and now - last >= 0.1:
            print(f"[{now-start:.3f}s] GAP {1000*(now-last):.1f} ms, CMD=00 timeout", flush=True)
            expired = True
            query()
        for r in replies(buffer, include_hex=True):
            if r["op"] == 1:
                print(f"STATUS mode={r['mode']} online={r['camera_online']} "
                      f"frames={r.get('camera_frames')} bad={r.get('bad_checks')} "
                      f"breaks={r.get('seq_breaks')}", flush=True)
            if r["op"] != 0 or "camera_frames" not in r:
                continue
            if total:
                longest = max(longest, now - last)
            last, latest, expired = now, r, False
            total += 1
            count += 1
        if now - summary >= 1:
            print(f"RX={count/(now-summary):.1f} fps max_gap={1000*longest:.1f} ms "
                  f"age={1000*(now-last):.1f} ms", flush=True)
            if latest:
                print(f"seq={latest['camera_seq']} frames={latest['camera_frames']} "
                      f"online={latest['camera_online']} spot={latest['spot_valid']} "
                      f"xy={latest['centroid']} bad={latest['bad_checks']} "
                      f"breaks={latest['seq_breaks']}\n{latest['hex']}", flush=True)
            if expired:
                query()
            summary, count, longest, latest = now, 0, 0.0, None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", help="应用 CDC，例如 COM32。省略时只显示 HEX")
    actions = ap.add_mutually_exclusive_group()
    actions.add_argument("--raw", type=int, metavar="N", help="抓取 N 个相机原始候选帧")
    actions.add_argument("--monitor", action="store_true", help="监视同步包，每秒显示最新 HEX")
    actions.add_argument("--mode", choices=MODES)
    actions.add_argument("--target", nargs=2, type=float)
    actions.add_argument("--run", type=int, choices=[0, 1])
    actions.add_argument("--window", nargs=3, type=int, metavar=("SIZE", "X", "Y"))
    actions.add_argument("--pi", nargs=4, type=float)
    actions.add_argument("--matrix", nargs=4, type=float)
    actions.add_argument("--limits", nargs=4, type=int)
    actions.add_argument("--read", choices=[*GROUPS, "window"])
    args = ap.parse_args()
    if args.monitor or args.raw is not None:
        if args.raw is not None and args.raw <= 0:
            ap.error("--raw N 要求 N 为正整数")
        if not args.port:
            ap.error("--monitor / --raw 需要指定 --port")
        import serial
        try:
            with serial.Serial(args.port, 921600, timeout=0.005, write_timeout=1) as port:
                if args.raw is not None:
                    return capture_raw(port, args.raw)
                monitor(port)
        except KeyboardInterrupt:
            return 0
        except serial.SerialException as exc:
            ap.exit(1, str(exc) + "\n")
        return
    op, data = 1, b""
    if args.mode:
        op, data = 2, bytes([MODES[args.mode]])
    elif args.target:
        op, data = 3, target_data(*args.target)
    elif args.run is not None:
        op, data = 4, bytes([args.run])
    elif args.window:
        try:
            op, data = 10, window_data(*args.window)
        except ValueError as exc:
            ap.error(str(exc))
    elif args.read == "window":
        op, data = 9, bytes([10])
    elif args.read:
        op, data = 9, bytes([GROUPS[args.read]])
    else:
        for name, code in GROUPS.items():
            values = getattr(args, name)
            if values:
                op, data = code, struct.pack(">4H" if code == 6 else ">4f", *values)
    seq = secrets.randbelow(256) if args.port else 1
    packet = command(op, seq, data)
    print(packet.hex(" ").upper())
    if not args.port:
        return
    import serial
    with serial.Serial(args.port, 921600, timeout=0.05, write_timeout=1) as port:
        port.write(packet)
        end = time.monotonic() + 1
        buffer = bytearray()
        while time.monotonic() < end:
            buffer.extend(port.read(port.in_waiting or 1))
            for reply in replies(buffer):
                if reply["op"] == op and reply["seq"] == seq:
                    if op == 10 and not reply["rc"]:
                        print("已提交，请用 --read window 核对新帧。以下为发送前快照")
                    print(reply)
                    return int(reply["rc"] != 0)
    ap.exit(1, "未收到匹配的应答，请查询当前状态。\n")


if __name__ == "__main__":
    raise SystemExit(main())
