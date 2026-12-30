"""设备接线、方向、控制周期和运行开关。时间单位为秒，角度单位为度。"""

from __future__ import annotations

import os

from wrist.channels import MOTOR_FOR_CABLE
from wrist.control.position import MODEL_AXIS_SIGN
from wrist.hardware.p4.generated_upper_protocol import (
    UPLINK_MASK_ENCODER_RAW,
    UPLINK_MASK_SERVO_ANGLE,
    UPLINK_MASK_SERVO_RAW,
    UPLINK_MASK_SERVO_ROUTE,
    UPLINK_MASK_SERVO_TELEM,
)

TELEMETRY_PATH = (os.environ.get("MMHAND_TELEMETRY") or "").strip()
SAFETY_LOG_ON = os.environ.get("MMHAND_SAFETY_LOG", "1") != "0"
DIRECT_LOG_ON = os.environ.get("MMHAND_DIRECT_LOG", "0") == "1"
EXPERIMENT_LOG_ON = os.environ.get("MMHAND_EXPERIMENT_LOG", "1") != "0"

# P4 帧宽保持不变，只将腕部的两个磁编和三台电机接入控制。
SERVO_TARGETS = MOTOR_FOR_CABLE
AXIS_SIGN = {16: 1.0, 17: -1.0}
PITCH_MODEL_SIGN = MODEL_AXIS_SIGN[1]
# 直控按钮与闭环标定是两套方向。正 k 表示放绳时编码计数增大。
DIRECT_SIGN = {27: -1.0, 28: -1.0, 29: 1.0}
K_DEFAULT_SIGN = (+1.0, +1.0, -1.0)
RELEASE_COUNTS = 2500
MOTOR_SOFT_LIMIT = 2000000  # 只防数值溢出，不代表安全机械行程
SERVO_MAX_COUNTS_PER_S = 3400.0
CL_LOOP_PERIOD_S = 0.010
SERIAL_WRITE_TIMEOUT_S = 0.050
ALPHA_WARN = 0.5  # 可交付力矩比例低于此值时提示
FORCE_NULL_MIN_SHARE = 0.05  # 避免某一根绳在预紧方向上的份额过小
TAU_TRIM_MAX = 0.3  # 力矩慢积分修正上限，N·m

# 通道号从 1 起，受拉为正。换接线或传感器后应逐缆复核。
TENSION_CH_FOR_CABLE = (1, 2, 3)
TENSION_N_PER_RAW = (-0.00980665, -0.00980665, -0.00980665)
TENSION_MODBUS_ADDRESS = 1
TENSION_POLL_HZ = 200.0
TENSION_POLL_HZ_CHOICES = ("50", "100", "125", "150", "200", "250")
TENSION_POLL_HZ_WARN = 220.0
SCOPE_UPLINK_MASK = (
    UPLINK_MASK_SERVO_ANGLE
    | UPLINK_MASK_SERVO_TELEM
    | UPLINK_MASK_SERVO_RAW
    | UPLINK_MASK_ENCODER_RAW
    | UPLINK_MASK_SERVO_ROUTE
)
