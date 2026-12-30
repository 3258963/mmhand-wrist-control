"""窗口生命周期内的防滚轮误触与平台计时设置。"""

from __future__ import annotations

import sys

from PySide6.QtCore import QEvent, QObject
from PySide6.QtWidgets import QAbstractSpinBox, QApplication, QComboBox


class _NoWheelValueGuard(QObject):
    """全局滚轮守卫：禁止滚轮改变下拉框/数值框的值。

    Qt 默认行为：QComboBox / QAbstractSpinBox 获得焦点后，鼠标滚轮会直接切换
    当前项 / 加减数值。控制模式（位置·张力·张紧·力矩）被滚轮误改会触发停环，
    波特率、步长、斜坡速率同理——都是"手滑一下就改设备行为"的事故级误操作。
    这里只吞 Wheel 事件，不影响键盘、点击，也不影响滚动区（滚动区不是这两类控件）。
    """

    def eventFilter(self, obj, ev):
        if ev.type() == QEvent.Wheel and isinstance(obj, (QComboBox, QAbstractSpinBox)):
            ev.ignore()
            return True  # 吞掉：不改值、不误触
        return False


_TIMER_PERIOD_LOCKED = []  # 是否已 timeBeginPeriod，退出时对称释放


def harden_process_timing() -> None:
    """为当前进程请求高精度计时，避免 Windows 在窗口不可见时忽略该请求。

    为什么需要：
      1) Windows 默认时钟节拍 15.6ms，1ms 定时器会被量化成 ~64Hz；
      2) Windows 11 还会给“用户看不见的”进程套 EcoQoS 节能调度，
         窗口最小化后线程调度被压低 —— 实测采样从 910Hz 掉到 69Hz，
         且还原窗口后也不回升。
    张力采集要求 200Hz（5ms 一帧），任何一项都能把它压到 60Hz 以下。
    代价是稍高的耗电/占用；这是常驻采集程序，可以接受。
    """
    if _TIMER_PERIOD_LOCKED or not sys.platform.startswith("win"):
        return
    import ctypes

    try:
        if ctypes.WinDLL("winmm").timeBeginPeriod(1) == 0:
            _TIMER_PERIOD_LOCKED.append(1)
    except Exception:
        pass
    try:

        class _State(ctypes.Structure):
            _fields_ = [
                ("Version", ctypes.c_uint),
                ("ControlMask", ctypes.c_uint),
                ("StateMask", ctypes.c_uint),
            ]

        # 仅当前进程。Win11 遮挡窗口后仍可能忽略上面的 timeBeginPeriod，
        # 使短等待变成约 15.6 ms。老系统不识别该位时仍沿用原有设置。
        execution_speed = 0x1
        ignore_timer_resolution = 0x4
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        for mask in (execution_speed | ignore_timer_resolution, execution_speed):
            state = _State(1, mask, 0)
            if kernel32.SetProcessInformation(
                ctypes.c_void_p(-1), 4, ctypes.byref(state), ctypes.sizeof(state)
            ):
                break
    except Exception:
        pass  # 老系统没有该 API，忽略


def release_process_timing() -> None:
    """退出时对称释放时钟精度锁。"""
    if not _TIMER_PERIOD_LOCKED or not sys.platform.startswith("win"):
        return
    import ctypes

    try:
        ctypes.WinDLL("winmm").timeEndPeriod(_TIMER_PERIOD_LOCKED.pop())
    except Exception:
        pass


def install_no_wheel_guard(app=None) -> None:
    """给应用装一次滚轮守卫（幂等；之后新建的窗口也自动覆盖）。"""
    app = app or QApplication.instance()
    if app is None or getattr(app, "_no_wheel_guard", None) is not None:
        return
    guard = _NoWheelValueGuard(app)
    app.installEventFilter(guard)
    app._no_wheel_guard = guard
