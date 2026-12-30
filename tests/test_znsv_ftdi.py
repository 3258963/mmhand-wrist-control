"""仅用模拟 DLL、模拟 COM 和手动时钟，禁止打开真实设备。"""

import ctypes as ct
from types import SimpleNamespace

import pytest

from wrist.hardware.znsv import ftdi_port as ft
from wrist.hardware.znsv.crc16 import crc16
from wrist.hardware.znsv.transmitter import ZnsvTransmitter


class FakeD2xx:
    def __init__(self):
        self.nodes = [(b"second", 0), (b"00000000", 0)]
        self.calls = []
        self.com = 23
        self.rx = b""
        self.tx = []
        self.latency = 16
        self.ignore_latency = self.write_short = False
        self.fail = None

    def __getattr__(self, name):
        assert name.startswith("FT_")

        def run(*args):
            self.calls.append(name)
            if self.fail == name:
                return 4
            if name == "FT_CreateDeviceInfoList":
                args[0]._obj.value = len(self.nodes)
            elif name == "FT_GetDeviceInfoList":
                for i, (sn, flags) in enumerate(self.nodes):
                    node = args[0][i]
                    node.serial, node.flags, node.id = sn, flags, 0x04036001
            elif name == "FT_OpenEx":
                assert args[:2] == (b"00000000", 1)
                args[2]._obj.value = 0x12345678
            elif name == "FT_GetComPortNumber":
                args[1]._obj.value = self.com
            elif name == "FT_GetLatencyTimer":
                args[1]._obj.value = self.latency
            elif name == "FT_SetLatencyTimer" and not self.ignore_latency:
                self.latency = args[1]
            elif name == "FT_SetBaudRate":
                assert args[1] == 600000
            elif name == "FT_SetTimeouts":
                assert args[1:] == (5, 100)
            elif name == "FT_Purge":
                assert args[1] == 1
                self.rx = b""
            elif name == "FT_Write":
                data = bytes(args[1])
                self.tx.append(data)
                args[3]._obj.value = len(data) - int(self.write_short)
                assert data[1] == 3
                payload = bytes([1, 3, 32]) + bytes(32)
                self.rx = payload + crc16(payload).to_bytes(2, "little")
            elif name == "FT_GetQueueStatus":
                args[1]._obj.value = len(self.rx)
            elif name == "FT_Read":
                size = min(args[2], len(self.rx), 10)
                ct.memmove(args[1], self.rx, size)
                self.rx = self.rx[size:]
                args[3]._obj.value = size
            return 0

        run.__name__ = name
        return run


@pytest.fixture
def rig(monkeypatch):
    lib = FakeD2xx()
    ports = [
        SimpleNamespace(device="COM23", serial_number="00000000A", vid=0x403, pid=0x6001),
        SimpleNamespace(device="COM24", serial_number="second", vid=0x403, pid=0x6001),
    ]
    monkeypatch.setattr(ft, "sys", SimpleNamespace(platform="win32"))
    monkeypatch.setattr(ft.list_ports, "comports", lambda: ports)
    monkeypatch.setattr(ft, "_driver", lambda: lib)
    monkeypatch.setattr(ft.serial, "Serial", lambda **kw: SimpleNamespace(**kw))
    return lib, ports


def connect():
    return ft.open_tension_port(port="COM23", baudrate=600000, timeout=0, write_timeout=0.1)


def test_validated_com_session_reads_partial_responses_and_restores(rig):
    lib, _ = rig
    t = 0.0
    sensor = ZnsvTransmitter(hz=200, serial_factory=ft.open_tension_port, clock=lambda: t)
    sensor.connect("COM23", 600000)
    assert lib.latency == 1
    sensor._next_info = 10.0
    for i in range(2):
        t = i * 0.005
        sensor.poll()
        for j in range(4):
            t += 0.0005
            answer = sensor.poll()
        assert answer == (0,) * 8
        t += 0.0025
        sensor.poll()
        assert len(lib.tx) == i + 1
    stats = sensor.link_stats()
    assert stats["tension_transport"] == "D2XX" and stats["tension_latency_ms"] == 1
    assert stats["tension_rx_hz"] == 2 and stats["tension_target_hz"] == 200
    assert stats["tension_gap_max_ms"] == 5 and stats["tension_rtt_p95_ms"] == 2
    assert lib.calls.count("FT_Purge") == 1
    t += 2.0
    assert sensor.link_stats()["tension_rx_hz"] == 0
    sensor.disconnect()
    sensor.disconnect()
    assert lib.latency == 16 and lib.calls.count("FT_Close") == 1
    assert lib.calls.count("FT_ClrDtr") == lib.calls.count("FT_ClrRts") == 2
    sensor.connect("COM23", 600000)
    assert sensor.sequence == 0 and lib.latency == 1
    sensor.disconnect()


@pytest.mark.parametrize(
    "case",
    [
        "duplicate",
        "ambiguous",
        "empty",
        "busy",
        "wrong_com",
        "no_device",
        "latency_mismatch",
        "io_error",
        "no_dll",
    ],
)
def test_fallback_is_scoped_to_selected_port_and_releases_handles(rig, case, monkeypatch):
    lib, ports = rig
    if case == "duplicate":
        ports[1].serial_number = ports[0].serial_number
    elif case == "ambiguous":
        lib.nodes.append((b"00000000A", 0))
    elif case == "empty":
        ports[0].serial_number = None
    elif case == "busy":
        lib.nodes[1] = (b"00000000", 1)
    elif case == "wrong_com":
        lib.com = 24
    elif case == "no_device":
        lib.nodes = []
    elif case == "latency_mismatch":
        lib.ignore_latency = True
    elif case == "io_error":
        lib.fail = "FT_SetTimeouts"
    elif case == "no_dll":

        def missing():
            raise OSError("unavailable")

        monkeypatch.setattr(ft, "_driver", missing)
    fallback = connect()
    assert fallback.port == "COM23" and fallback.baudrate == 600000 and fallback.fallback_reason
    assert not lib.tx and lib.latency == 16
    assert lib.calls.count("FT_OpenEx") == lib.calls.count("FT_Close")
    if case not in ("latency_mismatch", "io_error"):
        assert "FT_SetBaudRate" not in lib.calls and "FT_SetLatencyTimer" not in lib.calls


def test_plain_port_never_enumerates_d2xx(rig):
    lib, ports = rig
    ports[0].vid = 0x1234
    assert connect().port == "COM23" and lib.calls == []


def test_short_write_disconnects_without_replaying_and_restores_latency(rig):
    lib, _ = rig
    lib.write_short = True
    sensor = ZnsvTransmitter(hz=200, serial_factory=ft.open_tension_port)
    sensor.connect("COM23", 600000)
    with pytest.raises(IOError, match="未完整写入"):
        sensor.poll()
    assert not sensor.connected and len(lib.tx) == 1 and lib.latency == 16
    assert lib.calls[-1] == "FT_Close"
