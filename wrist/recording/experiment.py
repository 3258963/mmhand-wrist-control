"""每轮闭环独立记录。生产者只投递快照，文件和序列化只在写线程中处理。"""

import csv
import json
import queue
import threading
import time
from collections import Counter
from contextlib import ExitStack
from datetime import datetime

import wrist.recording.trace as trace
from wrist.channels import WRIST_ENCODERS
from wrist.modes import MODE_NAMES as MODES
from wrist.paths import RUN_DATA

ROOT = RUN_DATA / "experiments"
POSITION = (
    "roll_deg",
    "pitch_deg",
    "tgt_roll_deg",
    "tgt_pitch_deg",
    "tgt27_c",
    "tgt28_c",
    "tgt29_c",
    "meas27_c",
    "meas28_c",
    "meas29_c",
)
HYBRID = (
    "roll_deg",
    "pitch_deg",
    "tgt_roll_deg",
    "tgt_pitch_deg",
    "c1_n",
    "c1_target_n",
    "tgt_c1_c",
    "tgt_c2_c",
    "tgt_c3_c",
    "meas_c1_c",
    "meas_c2_c",
    "meas_c3_c",
    "c1_pid_c",
    "c1_ff_c",
    "angle_ff_gain",
    "c1_ff_gain",
    "angle_flags",
    "c1_step_limited",
    "c1_travel_limited",
    "c23_step_limited",
    "c1_age_ms",
    "command_sent",
    "c2_n",
    "c3_n",
    "return_cable",
    "return_n",
    "return_target_n",
    "return_pid_c",
    "return_ff_c",
    "return_ff_gain",
    "return_step_limited",
    "return_travel_limited",
    "angle_step_limited",
    "return_age_ms",
    "roll_ff_on",
    "pitch_ff_on",
    "roll_ff_gain",
    "pitch_ff_gain",
)
SERVO_FIELDS = ("abs", "raw", "speed", "load", "current", "volt", "temp")
RAW_HEADERS = {
    "servo": (
        "p4_ms",
        "kind",
        "abs_rx_seq",
        *(f"M{m}_{k}" for k in SERVO_FIELDS for m in (27, 28, 29)),
    ),
    "encoder": ("p4_ms", "enc_rx_seq", *(f"J{j:02d}" for j in WRIST_ENCODERS)),
    "tension": (*(f"ch{i}_raw" for i in range(1, 9)), "f1_N", "f2_N", "f3_N"),
}
_TIMES = [
    i
    for i, name in enumerate(trace.EXTRA_HEADER)
    if name.endswith("_rx_s") or name in ("queued_s", "written_s")
]


def control_header(mode):
    if mode in ("force", "impedance"):
        return trace.BASE_HEADER + trace.EXTRA_HEADER
    columns = {"position": POSITION, "c1_position": HYBRID}.get(mode, trace.BASE_HEADER)
    extra = (
        ("dt_ms", "f1_N", "f2_N", "f3_N")
        if mode in ("position", "c1_position")
        else ("f1_target_N", "f2_target_N", "f3_target_N", "m27_cmd", "m28_cmd", "m29_cmd")
    )
    return (
        *columns,
        *extra,
        "tick",
        "valid_step",
        "stop_requested",
        "abs_rx_s",
        "encoder_rx_s",
        "tension_rx_s",
        "abs_rx_seq",
        "enc_rx_seq",
        "abs_p4_ms",
        "enc_p4_ms",
        "tx_state",
        "queued_s",
        "written_s",
    )


def _control_values(mode, origin, sample):
    fb, index, dt_ms, stopped, row, targets, commands, write = sample
    # 通常几个毫秒内完成。仅写线程等候串口结果，超时保留 1（仍在排队）。
    if write is not None:
        while write.result == 1 and time.perf_counter() - write.queued < 0.1:
            time.sleep(0.001)
    if mode in ("force", "impedance") and row is not None:
        detail = row[-1]
        values = list(detail.export())
        for i in _TIMES:
            values[i] += detail.origin - origin
        return (*row[1:-1], *values)
    # 保护拒绝的拍次也留一行，禁止沿用上一拍的指令和 PI 值。
    force = fb.tension[1] if fb.tension and len(fb.tension[1]) == 3 else (None,) * 3
    if mode in ("position", "c1_position"):
        fields = POSITION if mode == "position" else HYBRID
        values = row[1:] if row else (None,) * len(fields)
        values = (*values, dt_ms, *force)
    else:
        if row:
            values = row[1:]
        else:
            values = [None] * len(trace.BASE_HEADER)
            values[3:6] = force
            values[trace.BASE_HEADER.index("dt_ms")] = dt_ms
        if mode in ("force", "impedance"):
            # 例如控制线程在生成正常诊断前抛出异常。
            detail = dict(tick=index, valid_step=0, stop_requested=1)
            return (*values, *(detail.get(k) for k in trace.EXTRA_HEADER))
        values = (*values, *targets, *commands)
    tx = (write.result, write.queued - origin, write.written - origin) if write else (0, None, None)
    return (
        *values,
        index,
        int(row is not None),
        int(stopped),
        fb.motor[0][0] - origin,
        fb.encoder[0][0] - origin,
        fb.tension[0] - origin if fb.tension else None,
        fb.abs_seq,
        fb.enc_seq,
        fb.abs_p4_ms,
        fb.enc_p4_ms,
        *tx,
    )


class Experiment:
    """一轮一个有限队列。停止原因独立于队列容量，停环无需等待文件系统。"""

    def __init__(self, mode, parameters, notify, *, capacity=8192):
        self.mode = mode
        self.origin = time.perf_counter()
        wall = datetime.now()
        self.path = ROOT / f"{wall:%Y%m%d_%H%M%S_%f}_{MODES[mode]}"
        self.parameters = dict(
            parameters,
            mode=mode,
            started_at=wall.isoformat(),
            origin_perf_counter_s=self.origin,
            schema_version=2,  # encoder.csv 从全手 21 路缩减为腕部 J16/J17。
        )
        self.notify = notify
        self._lock = threading.Lock()
        self._queue = queue.Queue(maxsize=capacity)
        self._stop = None
        self._failed = False
        self.dropped = Counter()
        self.thread = threading.Thread(target=self._run, name="wrist-experiment", daemon=True)
        self.thread.start()

    def put(self, stream, stamp, values):
        if stamp < self.origin:
            return
        with self._lock:
            if self._stop or self._failed:
                return
            try:
                self._queue.put_nowait((stream, stamp - self.origin, values))
            except queue.Full:
                self.dropped[stream] += 1

    def event(self, action, fields):
        self.put("event", time.perf_counter(), (action, fields))

    def servo(self, stamp, p4_ms, kind, values, abs_seq=None):
        # 三种报文有各自的时刻，未上报的列留空，不能用最近值拼成一帧。
        offset = {"abs": 0, "raw": 3, "telem": 6}[kind]
        fields = [None] * (3 * len(SERVO_FIELDS))
        fields[offset : offset + len(values)] = values
        self.put("servo", stamp, (p4_ms, kind, abs_seq, *fields))

    def stop(self, reason):
        with self._lock:
            if self._stop is None:
                self._stop = (time.perf_counter() - self.origin, reason)

    def _run(self):
        try:
            with ExitStack() as stack:
                self.path.mkdir(parents=True, exist_ok=False)
                with (self.path / "parameters.json").open("x", encoding="utf-8") as out:
                    json.dump(self.parameters, out, ensure_ascii=False, indent=2, allow_nan=False)
                events = stack.enter_context((self.path / "events.log").open("x", encoding="utf-8"))
                files, writers = {}, {}
                headers = dict(RAW_HEADERS, control=control_header(self.mode))
                for key, columns in headers.items():
                    file = stack.enter_context(
                        (self.path / f"{key}.csv").open("x", encoding="utf-8-sig", newline="")
                    )
                    files[key] = file
                    writers[key] = csv.writer(file)
                    writers[key].writerow(("t_s", *columns))
                    file.flush()

                def log(t, action, details):
                    events.write(
                        json.dumps(
                            dict(t_s=t, event=action, data=details), ensure_ascii=False, default=str
                        )
                        + "\n"
                    )
                    events.flush()

                log(0.0, "CL_START", {"mode": self.mode})
                self.notify(f"自动记录已启动 → {self.path.name}")
                counts = Counter(dict.fromkeys(headers, 0))
                flushed = time.perf_counter()
                warned = False
                while True:
                    if self._stop and self._queue.empty():
                        break
                    try:
                        stream, t, payload = self._queue.get(timeout=0.05)
                    except queue.Empty:
                        stream = None
                    if stream == "event":
                        log(t, *payload)
                    elif stream:
                        if stream == "control":
                            payload = _control_values(self.mode, self.origin, payload)
                        if len(payload) != len(headers[stream]):
                            raise ValueError(f"{stream} 字段数量不匹配")
                        writers[stream].writerow((t, *payload))
                        counts[stream] += 1
                    if self.dropped and not warned:
                        warned = True
                        self.notify("⚠ 自动记录队列已满，部分数据丢失，详见 events.log")
                        log(time.perf_counter() - self.origin, "QUEUE_FULL", {})
                    now = time.perf_counter()
                    if now - flushed >= 0.25:
                        for file in files.values():
                            file.flush()
                        flushed = now
                for file in files.values():
                    file.flush()
                t, reason = self._stop
                log(
                    t,
                    "CL_STOP",
                    {"reason": reason, "rows": dict(counts), "dropped": dict(self.dropped)},
                )
            status = "⚠ 记录不完整" if self.dropped else "自动记录已保存"
            self.notify(f"{status} → {self.path.name}（控制 {counts['control']} 拍）")
        except Exception as exc:
            self._failed = True
            self.notify(f"⚠ 自动记录失败 {self.path.name}：{exc}")
