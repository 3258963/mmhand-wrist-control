"""闭环的一拍反馈。主机时钟使用 perf_counter 秒，P4 原始毫秒仅用于诊断。"""

from dataclasses import dataclass
from math import isfinite

from wrist.channels import ENCODER_MASK, MOTOR_FOR_CABLE, WRIST_MASK
from wrist.control.force import F_SENSOR_MIN_N, STALE_MS
from wrist.hardware.p4.generated_upper_protocol import MOTOR_COUNT

POSE_MAX_S = 0.150
P4_MAX_S = 0.300


@dataclass(frozen=True)
class Feedback:
    now: float
    encoder: tuple  # ((timestamp, raw16, filtered16), ...)
    motor: tuple  # ((timestamp, abs27), ...)
    tension: tuple | None
    status_at: float
    status: dict  # 当前帧独有副本
    abs_all: tuple
    speed: tuple = ()  # 与位置一起快照的 (主机收帧时间, counts/s)
    abs_seq: int = 0
    enc_seq: int = 0
    abs_p4_ms: int | None = None
    enc_p4_ms: int | None = None
    rx_fault: str = ""

    def motor_error(self, motors, expected_mask=None):
        if self.rx_fault:
            return self.rx_fault
        if not 0 <= self.now - self.status_at <= P4_MAX_S:
            return "P4 状态过期"
        info = self.status
        active = info.get("active_motor_mask", 0)
        required = sum(1 << m for m in motors)
        if (
            not required
            or active & required != required
            or active & ~WRIST_MASK
            or (expected_mask is not None and active != expected_mask)
        ):
            return "P4 活动域变化或缺少腕部电机"
        if info.get("direct_reject") or info.get("control_mode") != 1:
            return "P4 直控被拒绝或已退出"
        if len(self.abs_all) < MOTOR_COUNT or not all(map(isfinite, self.abs_all)):
            return "缺少有效 ABS 全帧"
        for i, m in enumerate(MOTOR_FOR_CABLE):
            if not active & (1 << m):
                continue
            ts, pos = self.motor[i]
            if (
                not 0 <= self.now - ts <= POSE_MAX_S
                or not isfinite(pos)
                or not info.get("servo_online", 0) & (1 << m)
                or info.get("multiturn_unknown", 0) & (1 << m)
            ):
                return f"m{m}_abs 反馈无效或已过期"
        return None

    def pose_error(self):
        if self.status.get("encoder_online", 0) & ENCODER_MASK != ENCODER_MASK:
            return "J16/J17 磁编离线"
        for j, (ts, raw, filtered) in enumerate(self.encoder, 16):
            if (
                not 0 <= self.now - ts <= POSE_MAX_S
                or not 0 <= raw < 16384
                or filtered is None
                or not isfinite(filtered)
            ):
                return f"enc_raw_{j} 反馈无效或已过期"
        return None

    def tension_error(self):
        if self.tension is None or not 0 <= self.now - self.tension[0] <= STALE_MS / 1000:
            return "张力无数据或已过期"
        f = self.tension[1]
        if len(f) != 3:
            return "张力读数无效"
        for i, v in enumerate(f):
            if not isfinite(v) or v < F_SENSOR_MIN_N:
                return f"C{i + 1} 张力读数无效"
        return None


class GenerationGuard:
    """允许 P4 合并帧及 uint32 回绕，不允许代次回退或待执行命令长期无进展。"""

    def __init__(self):
        self.applied = None
        self.wait_since = None

    def check(self, info, now):
        applied = info.get("applied_generation")
        pending = info.get("pending_generation")
        if applied is None or pending is None:
            return "P4 执行代次丢失" if self.applied is not None else None
        if self.applied is not None and (applied - self.applied) % (1 << 32) >= 1 << 31:
            return "P4 执行代次回退"
        if pending == applied:
            self.wait_since = None
        elif self.wait_since is None or applied != self.applied:
            self.wait_since = now
        elif now - self.wait_since > P4_MAX_S:
            return "P4 执行代次停滞"
        self.applied = applied
        return None
