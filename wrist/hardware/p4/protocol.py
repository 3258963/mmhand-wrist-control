# SPDX-License-Identifier: Apache-2.0
# MM-Hand © 2026 The University of Hong Kong and Shenzhen Loop Area Institute (SLAI).
# Adapted for wrist masks, register feedback and position commands. See NOTICE.md.

"""腕部使用的 P4 指令和反馈编解码，保留固件要求的完整 21/30 路帧宽。"""

import struct
from typing import List, Optional, Tuple

from wrist.channels import WRIST_MASK

from .generated_upper_protocol import (
    CMD_ACTIVE_SCOPE,
    CMD_HOST_HEARTBEAT,
    CMD_RESET,
    CMD_SERVO_RESET_ZERO,
    CMD_START,
    CMD_STATE_SYNC_REQUEST,
    CMD_STOP,
    COMMAND_PAYLOAD_LENGTHS,
    MOTOR_COUNT,
    PROTOCOL_HEADER,
    PROTOCOL_TAIL,
    SERVO_REGISTER_READ_MAX_BYTES,
    STATE_SYNC_ALL,
)
from .generated_upper_protocol import CMD_ANGLE_CTRL as CMD_ANGLE_CTRL
from .generated_upper_protocol import CMD_MOTOR_POS_ABS as CMD_MOTOR_POS_ABS
from .generated_upper_protocol import DISCONNECT_SENTINEL as DISCONNECT_SENTINEL
from .generated_upper_protocol import ENCODER_COUNT as ENCODER_COUNT

SYSTEM_STATE_UNCONTROLLABLE = 0

SYSTEM_STATE_IDLE = 1

SYSTEM_STATE_READY = 5

SYSTEM_STATE_RUN_DIRECT = 6

SYSTEM_STATE_RECOVERY_REQUIRED = 9

ROPE_INIT_STATUS_IDLE = 0

ROPE_INIT_REASON_NONE = 0

FEEDBACK_ADMISSION_IDLE = 0

FEEDBACK_REJECT_NONE = 0

SYSTEM_FAULT_OVERLOAD = 1 << 2

BAUDRATE = 921600


def _build_command_frame(cmd: int, payload: bytes = b"") -> bytes:
    """按 P4 下行帧格式编码命令，并用生成长度表阻止协议漂移。

    帧格式为 FE | LEN | CMD | PAYLOAD | FF；LEN 统计 CMD、PAYLOAD 和尾字节，
    不包含帧头与 LEN 自身。所有当前下行命令均为定长 payload。
    """
    payload = bytes(payload)
    # 下行命令全部是定长协议。这里使用同一份 schema 生成的长度表做最后校验，
    # 可在串口发送前发现 C++/Python 字段增删不同步，而不是等 P4 静默拒绝。
    expected_payload_bytes = COMMAND_PAYLOAD_LENGTHS.get(int(cmd))
    if expected_payload_bytes is None:
        raise ValueError(f"unknown upper command: 0x{int(cmd) & 0xFF:02X}")
    if len(payload) != expected_payload_bytes:
        raise ValueError(
            f"command 0x{int(cmd) & 0xFF:02X} payload length mismatch: "
            f"expected {expected_payload_bytes}, got {len(payload)}"
        )
    # Symmetric downstream frame: [0xFE][LEN][CMD][PAYLOAD][0xFF]
    # LEN = CMD byte + payload + tail byte.
    frame_len = 1 + len(payload) + 1
    return bytes([PROTOCOL_HEADER, frame_len & 0xFF, cmd & 0xFF]) + payload + bytes([PROTOCOL_TAIL])


def parse_proto_ack(payload: bytes) -> Optional[Tuple[int, int, int]]:
    if len(payload) < 3:
        return None
    return payload[0], payload[1], payload[2]


def parse_system_status_packet(payload: bytes) -> Optional[tuple]:
    if len(payload) < 13:
        return None
    system_state = payload[0]
    control_enabled = payload[1]
    servo_target_owner = payload[2]
    control_mode = payload[3]
    calib_status = payload[4]
    system_fault_bitmap = struct.unpack(">I", payload[5:9])[0]
    state_transition_count = struct.unpack(">I", payload[9:13])[0]
    multi_turn_unknown_bitmap = struct.unpack(">I", payload[13:17])[0] if len(payload) >= 17 else 0
    has_active_scope_status = len(payload) >= 26
    active_motor_mask = struct.unpack(">I", payload[17:21])[0] if has_active_scope_status else 0
    active_joint_mask = struct.unpack(">I", payload[21:25])[0] if has_active_scope_status else 0
    require_can_feedback = payload[25] if has_active_scope_status else 0
    has_connectivity_status = len(payload) >= 35
    servo_online_bitmap = struct.unpack(">I", payload[26:30])[0] if has_connectivity_status else 0
    encoder_online_bitmap = struct.unpack(">I", payload[30:34])[0] if has_connectivity_status else 0
    can_link_online = payload[34] if has_connectivity_status else 0
    has_encoder_health_status = len(payload) >= 43
    encoder_warn_bitmap = struct.unpack(">I", payload[35:39])[0] if has_encoder_health_status else 0
    encoder_fault_bitmap = (
        struct.unpack(">I", payload[39:43])[0] if has_encoder_health_status else 0
    )
    has_manual_reference_status = len(payload) >= 56
    manual_reference_valid_bitmap = (
        struct.unpack(">I", payload[43:47])[0] if has_manual_reference_status else 0
    )
    manual_reference_crc = (
        struct.unpack(">I", payload[47:51])[0] if has_manual_reference_status else 0
    )
    manual_reference_revision = (
        struct.unpack(">I", payload[51:55])[0] if has_manual_reference_status else 0
    )
    manual_reference_committed = payload[55] if has_manual_reference_status else 0
    has_manual_commit_status = len(payload) >= 61
    auto_calibration_valid_bitmap = (
        struct.unpack(">I", payload[56:60])[0] if has_manual_commit_status else 0
    )
    manual_reference_commit_status = payload[60] if has_manual_commit_status else 0
    has_motion_result_status = len(payload) >= 84
    rope_init_status = payload[61] if has_motion_result_status else ROPE_INIT_STATUS_IDLE
    rope_init_reason = payload[62] if has_motion_result_status else ROPE_INIT_REASON_NONE
    rope_init_sequence = struct.unpack(">I", payload[63:67])[0] if has_motion_result_status else 0
    rope_init_joint_mask = struct.unpack(">I", payload[67:71])[0] if has_motion_result_status else 0
    rope_init_timestamp_ms = (
        struct.unpack(">I", payload[71:75])[0] if has_motion_result_status else 0
    )
    pending_direct_generation = (
        struct.unpack(">I", payload[75:79])[0] if has_motion_result_status else 0
    )
    applied_direct_generation = (
        struct.unpack(">I", payload[79:83])[0] if has_motion_result_status else 0
    )
    direct_reject_reason = payload[83] if has_motion_result_status else 0
    has_calibration_warning_status = len(payload) >= 130
    calibration_warning_bitmap = (
        struct.unpack(">I", payload[84:88])[0] if has_calibration_warning_status else 0
    )
    calibration_auto_min_offset_counts = (
        [struct.unpack(">h", payload[88 + 2 * i : 90 + 2 * i])[0] for i in range(ENCODER_COUNT)]
        if has_calibration_warning_status
        else [0] * ENCODER_COUNT
    )
    has_feedback_admission_status = len(payload) >= 136
    feedback_admission_sequence = (
        struct.unpack(">I", payload[130:134])[0] if has_feedback_admission_status else 0
    )
    feedback_admission_status = (
        payload[134] if has_feedback_admission_status else FEEDBACK_ADMISSION_IDLE
    )
    feedback_reject_reason = payload[135] if has_feedback_admission_status else FEEDBACK_REJECT_NONE
    has_feedback_collision_status = len(payload) >= 148
    feedback_collision_hold_bitmap = (
        struct.unpack(">I", payload[136:140])[0] if has_feedback_collision_status else 0
    )
    feedback_collision_transition_count = (
        struct.unpack(">I", payload[140:144])[0] if has_feedback_collision_status else 0
    )
    feedback_collision_armed_bitmap = (
        struct.unpack(">I", payload[144:148])[0] if has_feedback_collision_status else 0
    )
    has_servo_reset_zero_status = len(payload) >= 173
    servo_turn_overflow_bitmap = (
        struct.unpack(">I", payload[148:152])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_request_token = (
        struct.unpack(">I", payload[152:156])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_result_token = (
        struct.unpack(">I", payload[156:160])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_success_mask = (
        struct.unpack(">I", payload[160:164])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_failed_mask = (
        struct.unpack(">I", payload[164:168])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_invalidated_joint_mask = (
        struct.unpack(">I", payload[168:172])[0] if has_servo_reset_zero_status else 0
    )
    servo_reset_zero_status = payload[172] if has_servo_reset_zero_status else 0
    return (
        system_state,
        control_enabled,
        servo_target_owner,
        control_mode,
        calib_status,
        system_fault_bitmap,
        state_transition_count,
        multi_turn_unknown_bitmap,
        active_motor_mask,
        active_joint_mask,
        require_can_feedback,
        has_active_scope_status,
        servo_online_bitmap,
        encoder_online_bitmap,
        can_link_online,
        has_connectivity_status,
        encoder_warn_bitmap,
        encoder_fault_bitmap,
        has_encoder_health_status,
        manual_reference_valid_bitmap,
        manual_reference_crc,
        manual_reference_revision,
        manual_reference_committed,
        has_manual_reference_status,
        auto_calibration_valid_bitmap,
        manual_reference_commit_status,
        has_manual_commit_status,
        rope_init_status,
        rope_init_reason,
        rope_init_sequence,
        rope_init_joint_mask,
        rope_init_timestamp_ms,
        pending_direct_generation,
        applied_direct_generation,
        direct_reject_reason,
        has_motion_result_status,
        servo_turn_overflow_bitmap,
        servo_reset_zero_request_token,
        servo_reset_zero_result_token,
        servo_reset_zero_success_mask,
        servo_reset_zero_failed_mask,
        servo_reset_zero_invalidated_joint_mask,
        servo_reset_zero_status,
        has_servo_reset_zero_status,
        feedback_admission_sequence,
        feedback_admission_status,
        feedback_reject_reason,
        has_feedback_admission_status,
        feedback_collision_armed_bitmap,
        feedback_collision_hold_bitmap,
        feedback_collision_transition_count,
        has_feedback_collision_status,
        calibration_warning_bitmap,
        calibration_auto_min_offset_counts,
        has_calibration_warning_status,
    )


def parse_servo_logical_range_packet(
    payload: bytes,
) -> Optional[Tuple[int, List[int], List[int]]]:
    """解析30路舵机当前上电会话的独立逻辑行程。"""
    required = 4 + MOTOR_COUNT * 8
    if len(payload) < required:
        return None
    valid_bitmap = struct.unpack(">I", payload[:4])[0]
    offset = 4
    mins: List[int] = []
    maxs: List[int] = []
    for _ in range(MOTOR_COUNT):
        mins.append(struct.unpack(">i", payload[offset : offset + 4])[0])
        maxs.append(struct.unpack(">i", payload[offset + 4 : offset + 8])[0])
        offset += 8
    return valid_bitmap, mins, maxs


def parse_servo_route_status_packet(payload: bytes) -> Optional[dict]:
    """解析 30 台舵机在四路 BUS 上的动态发现结果。

    P4 只上报已经完成提交的路由快照。扫描过程中 ``controllable_bitmap``
    会被清零，因此 UI 不得退回使用旧的固定 BUS 映射。
    """
    if len(payload) != 23 + 2 * MOTOR_COUNT:
        return None
    generation, valid_bitmap, controllable_bitmap, conflict_bitmap = struct.unpack(
        ">IIII", payload[:16]
    )
    return {
        "generation": int(generation),
        "valid_bitmap": int(valid_bitmap),
        "controllable_bitmap": int(controllable_bitmap),
        "conflict_bitmap": int(conflict_bitmap),
        "bus_overload_mask": int(payload[16]),
        "scan_state": int(payload[17]),
        "scan_progress": int(payload[18]),
        "bus_device_count": [int(value) for value in payload[19:23]],
        "route_bus": [int(value) for value in payload[23 : 23 + MOTOR_COUNT]],
        "route_state": [int(value) for value in payload[23 + MOTOR_COUNT : 23 + 2 * MOTOR_COUNT]],
    }


def parse_servo_angle_packet(payload: bytes) -> Optional[List[int]]:
    """解析 30 路 logical ABS；在线状态统一来自 SYSTEM_STATUS。"""
    if len(payload) != MOTOR_COUNT * 4:
        return None

    channel_count = MOTOR_COUNT

    angles: List[int] = []
    for i in range(channel_count):
        start = i * 4
        angles.append(struct.unpack(">i", payload[start : start + 4])[0])

    return angles


def parse_servo_telem_packet(
    payload: bytes,
) -> Optional[Tuple[List[int], List[int], List[int], List[int], List[int]]]:
    # 每路固定 8 字节；在线状态不在 100 Hz 遥测中重复发送。
    if len(payload) != MOTOR_COUNT * 8:
        return None

    channel_count = MOTOR_COUNT

    speeds: List[int] = []
    loads: List[int] = []
    currents: List[int] = []
    volts: List[int] = []
    temps: List[int] = []

    for i in range(channel_count):
        base = i * 8
        speeds.append(struct.unpack(">h", payload[base : base + 2])[0])
        loads.append(struct.unpack(">h", payload[base + 2 : base + 4])[0])
        currents.append(struct.unpack(">h", payload[base + 4 : base + 6])[0])
        volts.append(payload[base + 6])
        temps.append(payload[base + 7])
    return speeds, loads, currents, volts, temps


def parse_servo_raw_packet(payload: bytes) -> Optional[List[int]]:
    """解析当前单圈 RawNow；FlashRaw 改由保存结果事件上报。"""
    if len(payload) != MOTOR_COUNT * 2:
        return None

    channel_count = MOTOR_COUNT

    raw_positions: List[int] = []
    for i in range(channel_count):
        start = i * 2
        raw_positions.append(struct.unpack(">h", payload[start : start + 2])[0])

    return raw_positions


def parse_servo_register_packet(
    payload: bytes,
) -> Optional[Tuple[int, int, int, int, bytes]]:
    """解析只读寄存器诊断回执：电机号、起始地址、长度、状态、有效字节。

    负载固定 4 + 8 字节；status 非 0 时 data 全部补 0，调用方不应使用。
    """
    expected = 4 + SERVO_REGISTER_READ_MAX_BYTES
    if len(payload) != expected:
        return None
    motor, addr, length, status = payload[0], payload[1], payload[2], payload[3]
    if length > SERVO_REGISTER_READ_MAX_BYTES:
        return None
    return motor, addr, length, status, bytes(payload[4 : 4 + length])


def parse_fault_status_packet(
    payload: bytes,
) -> Optional[Tuple[int, List[Optional[int]], List[int]]]:
    """解析过载位图、每路锁存触发负载，以及 65 号硬件状态位图。

    尾部 30 字节硬件状态是 追加字段；旧固件只发 4+60 字节时
    返回全 0，调用方据此跳过硬件状态显示。
    """
    if len(payload) < 4:
        return None
    fault_bitmap = struct.unpack(">I", payload[:4])[0]
    trigger_loads: List[Optional[int]] = [None] * MOTOR_COUNT
    hardware_status: List[int] = [0] * MOTOR_COUNT
    if len(payload) >= 4 + MOTOR_COUNT * 2:
        offset = 4
        for i in range(MOTOR_COUNT):
            trigger_loads[i] = struct.unpack(">h", payload[offset : offset + 2])[0]
            offset += 2
    if len(payload) >= 4 + MOTOR_COUNT * 3:
        offset = 4 + MOTOR_COUNT * 2
        for i in range(MOTOR_COUNT):
            hardware_status[i] = payload[offset + i]
    return fault_bitmap, trigger_loads, hardware_status


def build_start_cmd() -> bytes:
    return _build_command_frame(CMD_START)


def build_stop_cmd() -> bytes:
    return _build_command_frame(CMD_STOP)


def build_reset_cmd() -> bytes:
    return _build_command_frame(CMD_RESET)


def build_active_scope_cmd(
    active_motor_mask: int, active_joint_mask: int, require_can_feedback: bool
) -> bytes:
    """腕部只申请指定电机的直控权限，不申请全手关节控制。"""
    if int(active_motor_mask) & ~WRIST_MASK or int(active_joint_mask):
        raise ValueError("活动域只能包含 M27、M28、M29，关节掩码必须为 0")
    payload = struct.pack(
        ">IIB",
        int(active_motor_mask) & 0xFFFFFFFF,
        int(active_joint_mask) & 0xFFFFFFFF,
        1 if require_can_feedback else 0,
    )
    return _build_command_frame(CMD_ACTIVE_SCOPE, payload)


def build_host_heartbeat_cmd() -> bytes:
    """界面打开时维持下位机 host-online 计时器。"""
    return _build_command_frame(CMD_HOST_HEARTBEAT, b"")


def build_servo_reset_zero_cmd(motor_mask: int) -> bytes:
    """标定前请求 P4 归零所选舵机的硬件圈计数。"""
    motor_mask = int(motor_mask)
    if motor_mask & ~WRIST_MASK:
        raise ValueError("硬件计数归零只能选择腕部电机")
    if motor_mask == 0:
        raise ValueError("calibration turn reset requires a non-zero motor mask")
    return _build_command_frame(
        CMD_SERVO_RESET_ZERO,
        struct.pack(">I", motor_mask),
    )


def build_state_sync_request_cmd(sync_mask: int = STATE_SYNC_ALL) -> bytes:
    """请求 P4 发送指定静态状态；用于连接握手和用户显式刷新。"""
    mask = int(sync_mask)
    if mask < 0 or (mask & ~int(STATE_SYNC_ALL)) != 0:
        raise ValueError(f"invalid state sync mask: 0x{mask:X}")
    return _build_command_frame(CMD_STATE_SYNC_REQUEST, struct.pack(">I", mask))


def build_motor_pos_abs_cmd(motor_abs: List[int]) -> bytes:
    if len(motor_abs) != MOTOR_COUNT:
        raise ValueError(f"need exactly {MOTOR_COUNT} motor absolute values")
    payload = bytearray()
    for value in motor_abs:
        payload.extend(struct.pack(">i", int(value)))
    return _build_command_frame(CMD_MOTOR_POS_ABS, bytes(payload))
