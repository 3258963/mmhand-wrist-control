"""腕部张力参数。保留旧直停值，工作上限只约束目标和收绳方向。"""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class TensionLimits:
    minimum: float
    working: float
    stop: float

    @classmethod
    def parse(cls, minimum, work, stop, *, guard_min="", global_stop=None):
        """旧布局未填写工作上限时，继承原力矩分配的超调余量。"""

        def number(text):
            value = float(str(text).strip().replace("−", "-"))
            if not isfinite(value):
                raise ValueError("张力界限必须是有限数")
            return value

        low = max(0.0, number(minimum or 0), number(guard_min or 0))
        hard = number(stop)
        if global_stop is not None:
            hard = min(hard, number(global_stop))
        high = number(work) if str(work).strip() else hard - min(1.0, hard * 0.1)
        if not 0 <= low < high < hard <= 200:
            raise ValueError("需满足 0 ≤ 张力下限 < 张力上限 < 直停上限 ≤ 200 N")
        return cls(low, high, hard)

    def exceeded(self, forces):
        return tuple(i for i, f in enumerate(forces) if isfinite(f) and f > self.stop)
