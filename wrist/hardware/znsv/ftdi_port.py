"""张力口可选的 FTDI D2XX 会话。只在 Windows 对已核实端口尝试，不改注册表。"""

import ctypes as ct
import re
import sys

import serial
from serial.tools import list_ports

_FT232 = (0x0403, 0x6001)
_DWORD = ct.c_uint32
_HANDLE = ct.c_void_p


class _Node(ct.Structure):
    _fields_ = [
        ("flags", _DWORD),
        ("type", _DWORD),
        ("id", _DWORD),
        ("location", _DWORD),
        ("serial", ct.c_char * 16),
        ("description", ct.c_char * 64),
        ("handle", _HANDLE),
    ]


def _driver():
    # LOAD_LIBRARY_SEARCH_SYSTEM32，避免从工作目录加载同名 DLL。
    lib = ct.WinDLL("ftd2xx.dll", winmode=0x800)
    pword = ct.POINTER(_DWORD)
    byte = ct.c_ubyte
    signatures = {
        "CreateDeviceInfoList": [pword],
        "GetDeviceInfoList": [ct.POINTER(_Node), pword],
        "OpenEx": [ct.c_char_p, _DWORD, ct.POINTER(_HANDLE)],
        "GetComPortNumber": [_HANDLE, ct.POINTER(ct.c_int32)],
        "GetLatencyTimer": [_HANDLE, ct.POINTER(byte)],
        "SetLatencyTimer": [_HANDLE, byte],
        "SetBaudRate": [_HANDLE, _DWORD],
        "SetDataCharacteristics": [_HANDLE, byte, byte, byte],
        "SetFlowControl": [_HANDLE, ct.c_ushort, byte, byte],
        "SetTimeouts": [_HANDLE, _DWORD, _DWORD],
        "ClrRts": [_HANDLE],
        "ClrDtr": [_HANDLE],
        "GetQueueStatus": [_HANDLE, pword],
        "Read": [_HANDLE, ct.c_void_p, _DWORD, pword],
        "Write": [_HANDLE, ct.c_void_p, _DWORD, pword],
        "Purge": [_HANDLE, _DWORD],
        "Close": [_HANDLE],
    }
    for name, types in signatures.items():
        fn = getattr(lib, "FT_" + name)
        fn.argtypes, fn.restype = types, _DWORD
    return lib


def _check(fn, *args):
    status = fn(*args)
    if status:
        raise OSError(f"{fn.__name__} 状态码 {status}")


def _device_serial(lib, serial_number):
    # 单口 FT232 的 Windows FTDIBUS 实例号可能比 D2XX 多一个接口后缀 A。
    candidates = {serial_number}
    if serial_number.endswith("A") and len(serial_number) > 1:
        candidates.add(serial_number[:-1])
    count = _DWORD()
    _check(lib.FT_CreateDeviceInfoList, ct.byref(count))
    if not count.value:
        raise OSError("未找到 FTDI 设备")
    nodes = (_Node * count.value)()
    _check(lib.FT_GetDeviceInfoList, nodes, ct.byref(count))
    matches = [
        node
        for node in nodes[: count.value]
        if node.serial.decode("ascii", errors="replace").upper() in candidates
    ]
    if len(matches) != 1 or matches[0].flags & 1 or matches[0].id != (_FT232[0] << 16 | _FT232[1]):
        raise OSError("FTDI 序列号不匹配、不唯一或被占用")
    return matches[0].serial


class _FtdiPort:
    """仅提供 ZnsvTransmitter 使用的串口操作。FT_Read 只读当前可用字节。"""

    def __init__(self, lib, device, com, baudrate, write_timeout):
        self._lib = lib
        self._handle = _HANDLE()
        self._restore_ms = None
        _check(lib.FT_OpenEx, device, 1, ct.byref(self._handle))  # FT_OPEN_BY_SERIAL_NUMBER
        try:
            actual = ct.c_int32(-1)
            _check(lib.FT_GetComPortNumber, self._handle, ct.byref(actual))
            if actual.value != com:
                raise OSError("D2XX 回读的 COM 号不符")
            _check(lib.FT_SetBaudRate, self._handle, baudrate)
            _check(lib.FT_SetDataCharacteristics, self._handle, 8, 0, 0)
            _check(lib.FT_SetFlowControl, self._handle, 0, 0, 0)
            _check(lib.FT_SetTimeouts, self._handle, 5, round(write_timeout * 1000))
            self.release_lines()
            old = self._latency()
            if old != 1:
                self._restore_ms = old
                _check(lib.FT_SetLatencyTimer, self._handle, 1)
            self.latency_ms = self._latency()
            if self.latency_ms != 1:
                raise OSError(f"FTDI 延迟回读为 {self.latency_ms} ms")
        except Exception:
            self.close()
            raise

    def _latency(self):
        value = ct.c_ubyte()
        _check(self._lib.FT_GetLatencyTimer, self._handle, ct.byref(value))
        return value.value

    def release_lines(self):
        _check(self._lib.FT_ClrRts, self._handle)
        _check(self._lib.FT_ClrDtr, self._handle)

    @property
    def is_open(self):
        return bool(self._handle)

    @property
    def in_waiting(self):
        size = _DWORD()
        _check(self._lib.FT_GetQueueStatus, self._handle, ct.byref(size))
        return size.value

    def reset_input_buffer(self):
        _check(self._lib.FT_Purge, self._handle, 1)  # FT_PURGE_RX

    def read(self, size):
        data, used = ct.create_string_buffer(size), _DWORD()
        _check(self._lib.FT_Read, self._handle, data, size, ct.byref(used))
        return data.raw[: used.value]

    def write(self, data):
        used = _DWORD()
        _check(self._lib.FT_Write, self._handle, data, len(data), ct.byref(used))
        return used.value

    def close(self):
        if self.is_open:
            handle, self._handle = self._handle, None
            try:
                if self._restore_ms is not None:
                    _check(self._lib.FT_SetLatencyTimer, handle, self._restore_ms)
            finally:
                _check(self._lib.FT_Close, handle)


def open_tension_port(*, port, baudrate, timeout, write_timeout):
    """匹配失败或不支持 1 ms 时使用原 COM 口。绝不按设备枚举顺序选口。"""
    match = re.fullmatch(r"COM([1-9]\d*)", port, re.IGNORECASE)
    reason = ""
    if sys.platform == "win32" and match:
        try:
            ports = list(list_ports.comports())
            selected = [p for p in ports if p.device.upper() == port.upper()]
            if len(selected) == 1 and (selected[0].vid, selected[0].pid) == _FT232:
                sn = (selected[0].serial_number or "").upper()
                if not sn or sum((p.serial_number or "").upper() == sn for p in ports) != 1:
                    raise OSError("COM 口序列号为空或不唯一")
                lib = _driver()
                return _FtdiPort(
                    lib, _device_serial(lib, sn), int(match[1]), baudrate, write_timeout
                )
        except (OSError, AttributeError, ValueError, ct.ArgumentError) as exc:
            reason = str(exc)
    link = serial.Serial(port=port, baudrate=baudrate, timeout=timeout, write_timeout=write_timeout)
    link.fallback_reason = reason
    return link
