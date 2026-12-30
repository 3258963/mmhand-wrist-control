"""六个闭环共用的标识与显示名。标识用于存档和实验目录，须保持兼容。"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Mode:
    key: str
    name: str
    description: str

    @property
    def label(self) -> str:
        return f"{self.name}控制（{self.description}）"


MODES = (
    Mode("position", "位置", "双轴角度闭环"),
    Mode("tension", "张力", "逐缆张力闭环"),
    Mode("tight", "张紧", "零空间预紧"),
    Mode("force", "力矩", "力矩分配与张力闭环"),
    Mode("impedance", "阻抗", "角度误差转力矩"),
    Mode("c1_position", "混合", "复位绳张力与双轴角度"),
)
MODE_NAMES = {mode.key: mode.name for mode in MODES}
# 同组模式共用增量张力环。混合模式有自己的复位绳控制器。
FORCE_MODES = frozenset(("tension", "tight", "force", "impedance"))
TORQUE_MODES = frozenset(("force", "impedance"))
