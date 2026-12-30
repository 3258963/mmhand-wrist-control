"""腕部磁编滤波。先解绕 14 位原始读数，再用中值和 EMA 抑制尖峰与噪声。"""

from __future__ import annotations

FILTER_MEDIAN_N = 5
FILTER_ALPHA = 0.10  # 由 0.05 上调（方案 B）：τ 150→76ms@131Hz
ENCODER_COUNTS_PER_TURN = 16384.0


def unwrap_counts(raw: float, prev: float, period: float = ENCODER_COUNTS_PER_TURN) -> float:
    """把 raw 解绕到 prev 附近（同一圈表示）：raw + period·k，k 取与 prev 最近。

    单圈编码器 raw 过圈时跳变 ±period；|raw−prev| < period/2 时（相邻两拍
    物理角差小于半圈）解绕结果唯一且连续，可直接进中值/EMA 与角度差。
    prev 为上一拍滤波输出（解绕域）；首轮无 prev 时调用方直接用原 raw。
    """
    return raw + period * round((prev - raw) / period)


class WristAxisFilter:
    """单轴滤波器：中值 FILTER_MEDIAN_N + EMA FILTER_ALPHA。

    预热期（窗口未满）输出原值且 EMA 跟随原值；窗口满后
    ema += ALPHA·(median−ema)（EMA 由预热期最后一个原值种子）。
    状态全部在实例内，reset 回到预热态。
    """

    __slots__ = ("_buf", "_ema")

    def __init__(self) -> None:
        self._buf: list[float] = []
        self._ema: float | None = None

    def reset(self) -> None:
        self._buf = []
        self._ema = None

    def update(self, raw: float) -> float:
        buf = self._buf
        buf.append(raw)
        if len(buf) > FILTER_MEDIAN_N:
            del buf[0]
        if len(buf) < FILTER_MEDIAN_N:
            self._ema = raw  # 预热期直接用原值
            return raw
        med = sorted(buf)[FILTER_MEDIAN_N // 2]
        cur = self._ema
        self._ema = med if cur is None else cur + FILTER_ALPHA * (med - cur)
        return self._ema
