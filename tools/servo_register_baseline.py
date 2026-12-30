"""只读查询 M27–M29 的 STS 舵机基线寄存器。请先退出占用该串口的程序。

用法：
    python tools/servo_register_baseline.py --port COM13
    python tools/servo_register_baseline.py --port COM13 --motors 27,28,29

依赖固件新增的 CMD_SERVO_REGISTER_READ (0xF1)。该命令只发 READ，
不会改舵机任何寄存器；P4 侧仅回填 4+8 字节固定回执。

输出一张表：电机号 → 各寄存器值 + 换算后的物理量，可直接存档用于回滚。
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wrist.hardware.p4.generated_upper_protocol import (  # noqa: E402
    CMD_SERVO_REGISTER_READ,
    PACKET_TYPE_SERVO_REGISTER,
    PROTOCOL_HEADER,
    PROTOCOL_TAIL,
    SERVO_REGISTER_READ_MAX_BYTES,
)
from wrist.hardware.p4.protocol import BAUDRATE  # noqa: E402

# (地址, 名称, 字节数, 换算说明)；地址取自 FEETECH FD 官方内存表 STSXX 段。
# 顺序即读取顺序，相邻地址会合并成一次 READ，减少总线事务。
BASELINE_FIELDS = [
    (0, "固件主版本", 1, None),
    (1, "固件次版本", 1, None),
    (3, "型号主版本", 1, None),
    (4, "型号次版本", 1, "9/3=STS3215"),
    (6, "波特率档位", 1, "0=1M 1=500k 2=250k 3=128k 4=115200 5=76800 6=57600 7=38400"),
    (8, "应答级别", 1, None),
    (13, "温度上限", 1, "℃"),
    (14, "电压上限", 1, "0.1V"),
    (15, "电压下限", 1, "0.1V"),
    (18, "相位", 1, "BIT2=速度单位 BIT3=速度0含义 B4=角度反馈 B7=位置反向"),
    (19, "卸载条件", 1, "BIT0 电压 BIT1 磁编 BIT2 温度 BIT3 电流 BIT5 负载"),
    (20, "LED报警", 1, "同位定义"),
    (21, "位置环P", 1, None),
    (22, "位置环D", 1, None),
    (23, "位置环I", 1, None),
    (25, "积分限制", 1, None),
    (26, "正向死区", 1, "0.0879°/格"),
    (27, "负向死区", 1, "0.0879°/格"),
    (28, "保护电流", 2, "6.5mA/格"),
    (30, "角度分辨率", 1, "满量程=K圈，1=单圈4096格"),
    (33, "运行模式", 1, "0 位置 1 恒速 2 PWM 3 步进"),
    (34, "保护扭矩", 1, "1%"),
    (35, "保护时间", 1, "10ms"),
    (36, "过载扭矩", 1, "1%"),
    (37, "速度环P", 1, None),
    (38, "过流时间", 1, "10ms"),
    (39, "速度环I", 1, None),
    (80, "移动速度阈值", 1, None),
    (81, "DTs(ms)", 1, "内部控周期"),
    (82, "速度单位系数", 1, "出厂50"),
    (83, "最小速度限制", 1, None),
    (84, "最大速度限制", 1, None),
    (85, "加速度限制", 1, "与 ACC=0 联动"),
    (86, "加速度倍数", 1, "与 ACC=0 联动"),
]


def build_read_frame(motor: int, addr: int, length: int) -> bytes:
    """按固件 HOST 协议编码一条只读寄存器诊断命令。"""
    payload = bytes([motor & 0xFF, addr & 0xFF, length & 0xFF])
    frame_len = 1 + len(payload) + 1
    return (
        bytes([PROTOCOL_HEADER, frame_len, CMD_SERVO_REGISTER_READ])
        + payload
        + bytes([PROTOCOL_TAIL])
    )


def iter_chunks(fields):
    """把连续地址合并成不超过 SERVO_REGISTER_READ_MAX_BYTES 的读取块。"""
    chunk = []
    for addr, name, size, note in fields:
        chunk_end = addr + size
        if chunk and (chunk_end - chunk[0][0]) > SERVO_REGISTER_READ_MAX_BYTES:
            yield chunk
            chunk = []
        chunk.append((addr, name, size, note))
    if chunk:
        yield chunk


def decode_chunk(chunk, raw: bytes) -> dict:
    """按字段切分一次 READ 回包；返回 {名称: 整数}。"""
    base = chunk[0][0]
    out = {}
    for addr, name, size, _note in chunk:
        start = addr - base
        piece = raw[start : start + size]
        if len(piece) != size:
            out[name] = None
        elif size == 1:
            out[name] = piece[0]
        else:
            out[name] = struct.unpack("<H", piece)[0]
    return out


def read_motor(ser, motor: int, timeout_s: float = 0.6) -> dict:
    """读一台舵机的全部基线字段；失败字段保留 None。"""
    values: dict = {}
    for chunk in iter_chunks(BASELINE_FIELDS):
        base = chunk[0][0]
        length = (chunk[-1][0] + chunk[-1][2]) - base
        ser.reset_input_buffer()
        ser.write(build_read_frame(motor, base, length))
        ser.flush()

        parsed = None
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while time.monotonic() < deadline and parsed is None:
            buf.extend(ser.read(ser.in_waiting or 1))
            parsed = _extract_register_packet(buf)
        if parsed is None:
            values.update({name: None for _a, name, _s, _n in chunk})
            continue
        _motor, _addr, _len, status, data = parsed
        if status != 0:
            values.update({name: None for _a, name, _s, _n in chunk})
            continue
        values.update(decode_chunk(chunk, data))
    return values


def _extract_register_packet(buf: bytes):
    """在接收缓冲中定位一帧 SERVO_REGISTER 包并返回解析结果。"""
    from wrist.hardware.p4.protocol import parse_servo_register_packet

    idx = 0
    while True:
        start = buf.find(bytes([PROTOCOL_HEADER]), idx)
        if start < 0 or start + 2 > len(buf):
            return None
        length = buf[start + 1]
        end = start + 2 + length
        if end > len(buf):
            return None
        pkt_type = buf[start + 2] if start + 2 < len(buf) else None
        if pkt_type == PACKET_TYPE_SERVO_REGISTER and buf[end - 1] == PROTOCOL_TAIL:
            payload = bytes(buf[start + 3 : end - 1])
            if len(payload) >= 4:
                payload = payload[:-4]  # 去掉 4 字节 P4 时间戳
            return parse_servo_register_packet(payload)
        idx = start + 1


def format_value(field_note, value) -> str:
    """把原始值附上单位，便于直接抄进基线表。"""
    if value is None:
        return "读失败"
    if field_note is None:
        return str(value)
    if field_note.startswith("6.5mA"):
        return f"{value} ({value * 6.5:.1f} mA)"
    if field_note.startswith("0.1V"):
        return f"{value} ({value / 10:.1f} V)"
    if field_note.startswith("0.0879"):
        return f"{value} ({value * 0.0879:.2f}°)"
    if field_note.startswith("10ms"):
        return f"{value} ({value * 10} ms)"
    if field_note.startswith("1%"):
        return f"{value} ({value}%)"
    return f"{value}  [{field_note}]"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="P4 串口，例如 COM13")
    parser.add_argument("--motors", default="27,28,29", help="读取 M27、M28、M29 中的指定电机")
    parser.add_argument("--out", default="", help="可选：把结果写成 Markdown 文件")
    args = parser.parse_args()

    import serial  # 延迟导入，便于 --help 在无串口环境使用

    try:
        motors = [int(v) for v in args.motors.split(",")]
    except ValueError:
        parser.error("电机号必须用逗号分隔")
    if not set(motors) <= {27, 28, 29}:
        parser.error("腕部诊断只支持 M27、M28、M29")
    ser = serial.Serial(args.port, BAUDRATE, timeout=0.1)
    try:
        lines = ["# STS 舵机参数基线", "", f"端口：{args.port}", ""]
        header = "| 电机 | " + " | ".join(name for _a, name, _s, _n in BASELINE_FIELDS) + " |"
        lines.append(header)
        lines.append("|" + "---|" * (len(BASELINE_FIELDS) + 1))

        for motor in motors:
            values = read_motor(ser, motor)
            if all(v is None for v in values.values()):
                print(f"M{motor:02d}: 离线或读失败，跳过")
                continue
            row = [f"M{motor:02d}"] + [
                format_value(note, values.get(name)) for _a, name, _s, note in BASELINE_FIELDS
            ]
            lines.append("| " + " | ".join(row) + " |")
            print(
                f"M{motor:02d}: "
                + ", ".join(f"{name}={values.get(name)}" for _a, name, _s, _n in BASELINE_FIELDS)
            )

        if args.out:
            Path(args.out).write_text("\n".join(lines) + "\n", encoding="utf-8")
            print(f"\n基线表已写入 {args.out}")
        return 0
    finally:
        ser.close()


if __name__ == "__main__":
    raise SystemExit(main())
