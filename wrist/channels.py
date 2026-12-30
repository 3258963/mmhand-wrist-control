"""腕部物理通道。编号也是 P4 帧中的零基下标，不能压缩成从零开始的两路或三路。"""

WRIST_ENCODERS = (16, 17)  # roll、pitch
MOTOR_FOR_CABLE = (27, 28, 29)  # C1、C2、C3
ENCODER_MASK = sum(1 << index for index in WRIST_ENCODERS)
WRIST_MASK = sum(1 << index for index in MOTOR_FOR_CABLE)
