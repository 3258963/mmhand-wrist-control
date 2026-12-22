from pathlib import Path
import os
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

# 会话级密闭（2026-11-09 审阅 Important#3）：测试绝不写真取证日志。
# mmhand_scope 在 import 时读该环境变量；conftest 先于所有测试模块加载，
# 所以这里 setdefault 对整个会话生效（含 connected=True 的老测试经
# _reject→_safety 写 GATE_REJECT 的路径）。要看日志行为的测试请直接
# monkeypatch mmhand_scope.safety_log（见 test_scope_reject_dialog.cap_safety）。
os.environ.setdefault("MMHAND_SAFETY_LOG", "0")
# 兼容表测试显式启用，路径重定向到临时目录。
os.environ["MMHAND_DIRECT_LOG"] = "0"
os.environ["MMHAND_EXPERIMENT_LOG"] = "0"  # 记录测试显式指向临时目录


def fresh_wrist_feedback(w):
    """Populate an actual timestamped feedback set, including the P4 lease domain."""
    import time
    w.t0 = w._status_rx_at = time.perf_counter()
    w.status_info.update(active_motor_mask=0x38000000, servo_online=0x38000000,
                         encoder_online=0x30000, control_mode=1, direct_reject=0)
    w.last_servo_abs_all = [0] * 30
    for j in (16, 17):
        w.channels[f"enc_raw_{j}"].buf.append(0, w._enc_filt_raw[j])
    for m, v in w._motor_origin.items():
        w.channels[f"m{m}_abs"].buf.append(0, v or 0)
        w.last_servo_abs_all[m] = v or 0
    w._cl_stop_request = None
