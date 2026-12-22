"""验证 65 号硬件状态与 0xF1 只读寄存器诊断的编码/解析闭环。

覆盖三件本机可验证的事实：
1. FAULT_STATUS 尾部 30 字节硬件状态与旧版 4+60 字节帧的兼容读取；
2. SERVO_REGISTER 回执的固定长度编解码；
3. 过载阈值不得超出 STS 负载 10 bit 幅值量程。

运行：python tests/test_servo_diag_protocol.py
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "desktop"))

from core.generated_upper_protocol import (  # noqa: E402
    MOTOR_COUNT,
    PACKET_TYPE_SERVO_REGISTER,
    SERVO_REGISTER_READ_MAX_BYTES,
)
from core.protocol import (  # noqa: E402
    parse_fault_status_packet,
    parse_servo_register_packet,
)

# STS 舵机 60 号负载是 BIT10 方向位 + 低 10 位幅值，物理上限 1023。
SERVO_LOAD_MAGNITUDE_MAX = 1023

# 与 ESP32-P4/ServoBoardMain/src/config/ControlConfig.h 保持一致。
OVERLOAD_THRESHOLDS = {
    "direct": 1000,
    "wrist_direct": 1010,
    "feedback": 1000,
}


def _fault_payload(fault_bitmap: int, loads, hardware_status) -> bytes:
    out = struct.pack(">I", fault_bitmap)
    out += b"".join(struct.pack(">h", int(v)) for v in loads)
    out += bytes(hardware_status)
    return out


def check_overload_thresholds_reachable() -> None:
    """过载阈值必须能被 10 bit 负载触发，否则保护形同关闭。"""
    for name, threshold in OVERLOAD_THRESHOLDS.items():
        assert 0 < threshold <= SERVO_LOAD_MAGNITUDE_MAX, (
            f"{name} overload threshold {threshold} unreachable "
            f"(load magnitude max {SERVO_LOAD_MAGNITUDE_MAX})"
        )


def check_fault_packet_with_hardware_status() -> None:
    """新版帧必须还原每路 65 号状态，且负载方向位不污染幅值。"""
    loads = [0] * MOTOR_COUNT
    loads[3] = 1023
    loads[7] = -512  # BIT10 方向位置 1 的负向负载
    hw = [0] * MOTOR_COUNT
    hw[3] = 0x04  # 温度告警
    hw[7] = 0x08  # 过流告警
    payload = _fault_payload((1 << 3) | (1 << 7), loads, hw)

    parsed = parse_fault_status_packet(payload)
    assert parsed is not None, "new-format fault packet must parse"
    fault_bitmap, trigger_loads, hardware_status = parsed

    assert fault_bitmap == (1 << 3) | (1 << 7)
    assert trigger_loads[3] == 1023
    assert trigger_loads[7] == -512
    assert hardware_status[3] == 0x04
    assert hardware_status[7] == 0x08
    assert len(hardware_status) == MOTOR_COUNT


def check_fault_packet_legacy_compat() -> None:
    """旧固件只发 4+60 字节时不能抛异常，硬件状态应全 0。"""
    payload = struct.pack(">I", 1) + b"\x00" * (MOTOR_COUNT * 2)
    parsed = parse_fault_status_packet(payload)
    assert parsed is not None
    fault_bitmap, _trigger_loads, hardware_status = parsed
    assert fault_bitmap == 1
    assert hardware_status == [0] * MOTOR_COUNT


def check_servo_register_roundtrip() -> None:
    """0xF1 回执固定 4+8 字节；有效字节数由 len 决定。"""
    addr, length, status = 21, 3, 0
    raw = bytes([32, 32, 0]) + b"\x00" * (SERVO_REGISTER_READ_MAX_BYTES - 3)
    payload = bytes([5, addr, length, status]) + raw

    parsed = parse_servo_register_packet(payload)
    assert parsed is not None, "register packet must parse"
    motor, got_addr, got_len, got_status, data = parsed
    assert motor == 5
    assert got_addr == addr
    assert got_len == length
    assert got_status == status
    # 位置环 P=32、D=32、I=0 是 STS3215 出厂基线。
    assert data == bytes([32, 32, 0]), f"unexpected payload bytes {data!r}"


def check_servo_register_rejects_bad_length() -> None:
    """长度不符必须拒绝，避免上位机把截断帧当有效数据。"""
    short = bytes([5, 21, 3, 0]) + b"\x00" * 2
    assert parse_servo_register_packet(short) is None
    over = bytes([5, 21, 255, 0]) + b"\x00" * SERVO_REGISTER_READ_MAX_BYTES
    assert parse_servo_register_packet(over) is None


def check_packet_id() -> None:
    """新增包号不得与既有协议冲突。"""
    assert PACKET_TYPE_SERVO_REGISTER == 0x1A


def demo() -> None:
    check_overload_thresholds_reachable()
    check_fault_packet_with_hardware_status()
    check_fault_packet_legacy_compat()
    check_servo_register_roundtrip()
    check_servo_register_rejects_bad_length()
    check_packet_id()
    print("servo diag protocol checks passed")


if __name__ == "__main__":
    demo()
