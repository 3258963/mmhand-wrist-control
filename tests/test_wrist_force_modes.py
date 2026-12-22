"""张力环（`wrist_tension_step`）与张紧新结构的联合测试。

2026-11-19 清理：老张紧律 `wrist_tight_step` / `WristTightState` 已从生产路径退役
（张紧改为「逐缆绝对目标 f_d = t*·n̂ + 同一个张力环」），对应测试一并删除；
只保留 `WristTightParams` 的校验用例（该参数类仍在用）。
"""
import math
import pytest

from wrist_force_law import (FORCE_OK, FORCE_OVERLOAD, FORCE_STALE, STALE_MS,
                              WristTensionParams, WristTensionState,
                              WristTightParams,
                              wrist_tension_step)
from wrist_model import wrist_eval, positive_null_direction

_out = wrist_eval(0.0, 0.0)
_R = _out.r_m
_N = positive_null_direction(0.0, 0.0)
assert _N is not None

T_BASE = dict(f_target=(2.0, 2.0, 2.0), kp=10.0, ki=5.0,
              trim_sign=(1.0, 1.0, 1.0), max_trim=3000.0,
              f_max=30.0, deadband=0.05)


class TestTensionMode:
    def test_hold_at_target(self):
        p = WristTensionParams(**T_BASE)
        st = WristTensionState()
        trim, fl = wrist_tension_step(p, st, (2.0, 2.0, 2.0), 10.0, 0.01)
        assert trim is not None and fl == FORCE_OK
        assert all(abs(t) < 0.5 for t in trim)          # 误差在死区内→trim≈0

    def test_error_direction(self):
        p = WristTensionParams(**T_BASE)
        trim, fl = wrist_tension_step(p, WristTensionState(),
                                      (1.0, 2.0, 3.0), 10.0, 0.01)
        assert fl == FORCE_OK
        assert trim[0] > 0 and trim[1] == pytest.approx(0, abs=0.5) and trim[2] < 0

    def test_sign_flip(self):
        p_pos = WristTensionParams(**T_BASE)
        p_neg = WristTensionParams(**{**T_BASE, 'trim_sign': (-1.0, 1.0, -1.0)})
        t_pos, _ = wrist_tension_step(p_pos, WristTensionState(),
                                      (1.0, 2.0, 3.0), 10.0, 0.01)
        t_neg, _ = wrist_tension_step(p_neg, WristTensionState(),
                                      (1.0, 2.0, 3.0), 10.0, 0.01)
        assert t_neg[0] == -t_pos[0] and t_neg[1] == t_pos[1] and t_neg[2] == -t_pos[2]

    def test_params_validation(self):
        with pytest.raises(ValueError):
            WristTensionParams(**{**T_BASE, 'f_target': (2.0, 2.0)})
        with pytest.raises(ValueError):
            WristTensionParams(**{**T_BASE, 'trim_sign': (0, 1, 1)})
        with pytest.raises(ValueError):
            WristTensionParams(**{**T_BASE, 'kp': -1.0})
        with pytest.raises(ValueError):
            WristTensionParams(**{**T_BASE, 'max_step': 0.0})

    def test_step_capped_by_max_step(self):
        """增益巨大时每拍步长被 max_step 封顶（限速语义）。"""
        p = WristTensionParams(**{**T_BASE, 'kp': 10000.0, 'ki': 0.0,
                                   'max_step': 3.0})
        st = WristTensionState()
        for _ in range(50):
            trim, fl = wrist_tension_step(p, st, (0.0, 2.0, 2.0), 10.0, 0.01)
            assert trim is not None and abs(trim[0]) <= 3

    def test_resid_carry_exact(self):
        """小数步长靠残差进位不丢：du=0.4c/拍 × 10 拍 → Σstep=4（精确）。"""
        p = WristTensionParams(**{**T_BASE, 'kp': 0.4, 'ki': 0.0})
        st = WristTensionState()
        total = 0
        for _ in range(10):
            trim, fl = wrist_tension_step(p, st, (1.0, 2.0, 2.0), 10.0, 0.01)
            total += trim[0]                # e=1N 恒定 → du=0.4c/拍
        assert total == 4, total

    def test_stale_and_overload(self):
        p = WristTensionParams(**T_BASE)
        st = WristTensionState()
        trim, fl = wrist_tension_step(p, st, (2.0, 2.0, 2.0), STALE_MS + 50.0, 0.01)
        assert trim is None and fl == FORCE_STALE
        trim, fl = wrist_tension_step(p, st, (2.0, 2.0, 40.0), 10.0, 0.01)
        assert trim is None and fl == FORCE_OVERLOAD

    def test_negative_clamped(self):
        p = WristTensionParams(**T_BASE)
        trim, fl = wrist_tension_step(p, WristTensionState(),
                                      (-1.0, 2.0, 2.0), 10.0, 0.01)
        assert trim is not None and fl == FORCE_OK     # 钳0继续控，不再冻结

    def test_reverse_reset_criterion(self):
        """换向判据必须**带记忆**：误差跨零会经过死区，单拍判据几乎不触发。

        2026-12-10 用真实数据统计：
          门槛 0.1 N → 单拍判据 1 次 / 带记忆 22 次
          门槛 0.15 N → 单拍判据 0 次 / 带记忆 22 次
        """
        from wrist_force_law import reverse_reset_integ
        # 首次明确在一侧：只建记忆，不清零
        side, reset = reverse_reset_integ(0, +0.5, 0.15)
        assert (side, reset) == (+1, False)
        # 同一侧：不动
        assert reverse_reset_integ(+1, +0.5, 0.15) == (+1, False)
        # 穿过门槛内（死区附近）：记忆保持，不清零
        assert reverse_reset_integ(+1, +0.02, 0.15) == (+1, False)
        assert reverse_reset_integ(+1, -0.02, 0.15) == (+1, False)
        # 明确翻到另一侧：清零一次
        assert reverse_reset_integ(+1, -0.5, 0.15) == (-1, True)
        # 门槛 0 = 关闭
        assert reverse_reset_integ(+1, -0.5, 0.0) == (0, False)

    def test_reverse_reset_clears_integral(self):
        """开启后：误差翻向的当拍积分被清零；关闭时继续累积。"""
        common = {**T_BASE, 'kp': 20.0, 'ki': 20.0, 'i_term_lim': 40.0,
                  'max_step': 100.0, 'f_target': (5.0, 5.0, 5.0)}  # 未饱和，单独测换向

        def buildup(reset_n):
            p = WristTensionParams(**{**common, 'reverse_reset_n': reset_n})
            st = WristTensionState()
            for _ in range(30):                      # 误差 +3，攒 30 拍
                wrist_tension_step(p, st, (2.0, 2.0, 2.0), 0.0, 0.01)
            before = st.integ[0]
            wrist_tension_step(p, st, (8.0, 8.0, 8.0), 0.0, 0.01)  # 翻向
            return before, st.integ[0]

        b_off, after_off = buildup(0.0)
        assert b_off > 0.5                           # 确实攒起来了
        assert after_off > 0.5                       # 关闭：不清，继续攒

        b_on, after_on = buildup(0.15)
        assert b_on == pytest.approx(b_off)          # 翻向前完全一样
        assert abs(after_on) <= 0.05                 # 清零后只剩当拍一点点
        assert after_on < after_off                  # 明显更小

    def test_reverse_reset_off_by_default(self):
        """默认 0 = 关闭，等同于旧行为。"""
        p = WristTensionParams(**T_BASE)
        assert p.reverse_reset_n == 0.0

    def test_direction_split_gains(self):
        """收绳（e>0）与放绳（e<0）可用两套 PI 增益。

        物理：收绳要克服摩擦，放绳靠绳张力自己松 —— 特性不同，一套增益
        必然一头偏硬一头偏软。留空（None）时两侧相同 = 旧行为。
        """
        # max_step 必须放大，否则两侧都被 ±5 截平、看不出差异
        common = {**T_BASE, 'kp': 20.0, 'ki': 0.0, 'i_term_lim': 0.0,
                  'max_step': 500.0, 'f_target': (5.0, 5.0, 5.0)}

        # 留空：两侧对称
        p0 = WristTensionParams(**common)
        assert p0.kp3_neg is None and p0.ki_neg is None
        st0 = WristTensionState()
        up = wrist_tension_step(p0, st0, (4.0, 4.0, 4.0), 0.0, 0.01)[0][0]
        st1 = WristTensionState()
        dn = wrist_tension_step(p0, st1, (6.0, 6.0, 6.0), 0.0, 0.01)[0][0]
        assert up == pytest.approx(-dn, abs=1.0)

        # 放绳侧给小增益：收绳不变，放绳变小
        p1 = WristTensionParams(**{**common, 'kp3_neg': [5.0, 5.0, 5.0]})
        st2 = WristTensionState()
        up2 = wrist_tension_step(p1, st2, (4.0, 4.0, 4.0), 0.0, 0.01)[0][0]
        st3 = WristTensionState()
        dn2 = wrist_tension_step(p1, st3, (6.0, 6.0, 6.0), 0.0, 0.01)[0][0]
        assert up2 == pytest.approx(up, abs=1.0)        # 收绳不受影响
        assert abs(dn2) < abs(dn)                        # 放绳变小

    def test_direction_split_per_cable(self):
        """放绳增益支持逐缆（1 个或 3 个）。"""
        p = WristTensionParams(**{**T_BASE, 'kp3_neg': [8.0, 7.0, 9.0]})
        assert p.kp3_neg == [8.0, 7.0, 9.0]
        with pytest.raises(ValueError):
            WristTensionParams(**{**T_BASE, 'kp3_neg': [8.0, 7.0]})

    def test_target_velocity_feedforward(self):
        """速度前馈：ff = gain × Δf*，单位 counts/N，开环、不进闭环极点。

        只对「目标变化」出力；目标不变时 Δf*=0 → 前馈恒 0（保持工况无影响）。
        """
        common = {**T_BASE, 'kp': 0.0, 'ki': 0.0, 'i_term_lim': 0.0,
                  'max_step': 500.0, 'f_target': (5.0, 5.0, 5.0)}

        # gain=0（默认）→ 前馈不参与
        p0 = WristTensionParams(**common)
        assert p0.ff_gain == 0.0

        # gain=20，目标 5.0 → 5.1：ff = 20 × 0.1 = 2 counts
        p1 = WristTensionParams(**{**common, 'ff_gain': 20.0})
        st = WristTensionState()
        wrist_tension_step(p1, st, (7.0, 7.0, 7.0), 0.0, 0.01)  # 首拍只建 tgt_prev
        assert st.ff_counts[0] == pytest.approx(0.0, abs=1e-9)
        p1.f_target = [5.1, 5.1, 5.1]
        trim, _ = wrist_tension_step(p1, st, (7.0, 7.0, 7.0), 0.0, 0.01)
        assert st.ff_counts[0] == pytest.approx(2.0, abs=0.1)
        assert trim[0] == pytest.approx(2.0, abs=1.0)

        # 目标不变 → 前馈归零
        trim2, _ = wrist_tension_step(p1, st, (7.0, 7.0, 7.0), 0.0, 0.01)
        assert st.ff_counts[0] == pytest.approx(0.0, abs=1e-9)
        assert trim2[0] == pytest.approx(0.0, abs=1.0)

    def test_feedforward_reset_clears_target_memory(self):
        """reset() 必须清掉 tgt_prev，否则下一轮首拍会拿旧目标算出一个假 Δf*。"""
        st = WristTensionState()
        st.tgt_prev = [1.0, 2.0, 3.0]
        st.ff_counts = [9.0, 9.0, 9.0]
        st.reset()
        assert st.tgt_prev is None
        assert st.ff_counts == [0.0, 0.0, 0.0]

    def test_convergence_sim(self):
        """一阶张力植物 + 逐缆 PI → 收敛到目标。"""
        p = WristTensionParams(**{**T_BASE, 'kp': 200.0, 'ki': 40.0,
                                   'f_target': (3.0, 1.5, 2.5)})
        st = WristTensionState()
        f = [2.0, 2.0, 2.0]
        for _ in range(800):
            trim, fl = wrist_tension_step(p, st, f, 10.0, 0.01)
            assert trim is not None
            for i in range(3):
                f[i] = max(0.0, f[i] + p.trim_sign[i] * trim[i] * 0.001)
        for i in range(3):
            assert abs(f[i] - p.f_target[i]) < 0.1, (i, f[i])


class TestTightParamsValidation:
    """`WristTightParams` 仍在生产路径（张紧模式的参数容器），保留校验用例。"""

    def test_fmin_validation(self):
        n = positive_null_direction(0.0, 0.0)
        base = dict(kp=50, ki=10, trim_sign=(1, 1, 1), max_trim=3000,
                    f_max=30, deadband=0.05, null_dir=tuple(n))
        WristTightParams(3.0, f_min=0.5, **base)
        WristTightParams(3.0, f_min=0.0, **base)
        with pytest.raises(ValueError):
            WristTightParams(3.0, f_min=30.0, **base)     # ≥f_max 非法
        with pytest.raises(ValueError):
            WristTightParams(3.0, f_min=-0.1, **base)     # 负值非法


class TestTightAsPerCableTargets:
    """2026-11-17 新结构：张紧 = f_d = t*·n̂ + 三缆各自 PID（复用张力环）。

    旧结构（合成 1 个标量 t 再按 n̂ 分配）反馈秩只有 1，n̂_i 小的绳看不见；
    新结构每缆有绝对目标 → 误差 3 维 → 可观测。
    """

    def test_fd_preload_and_zero_torque(self):
        n = _N
        fd = [5.0 * v for v in n]
        # 预紧仍为 t*：n̂·f_d = 5
        assert sum(fd[i] * n[i] for i in range(3)) == pytest.approx(5.0, abs=1e-9)
        # 目标分布零力矩：R·f_d = 0
        for row in (_R[0], _R[1]):
            assert abs(sum(row[i] * fd[i] for i in range(3))) < 1e-12

    def test_c3_error_is_seen(self):
        """V4 下 C3 权重最小的位姿：C3 比目标紧 2.8 N，能被看见并纠回。

        2026-12-09：V4 下 n̂₂ 最小的是 (+25°,−25°)（n=[0.977,0.156,0.147]）。
        V4 全域零空间都成立，C3 权重最小仍 ≈0.147（1.0 时代曾低到 0.017 的"盲区"
        已不存在）—— 本测试守的是「C3 的误差能传到 trim 并纠回」这条机制。
        """
        n = positive_null_direction(math.radians(25.0), math.radians(-25.0))
        assert n is not None
        assert n[2] < 0.20                      # 该位姿 C3 权重最小（V4 实测 ≈0.147）
        fd = [5.0 * v for v in n]
        p = WristTensionParams(f_target=tuple(fd), kp=10.0, ki=20.0,
                               trim_sign=(1.0, 1.0, 1.0), max_trim=5000.0,
                               max_step=20.0, f_max=25.0, deadband=0.05)
        st = WristTensionState()
        f = [fd[0], fd[1], fd[2] + 2.8]
        for _ in range(50):
            trim, fl = wrist_tension_step(p, st, tuple(f), 0.0, 0.01)
            assert trim is not None and fl == FORCE_OK
            f = [max(0.0, f[i] + 0.0464029 * trim[i]) for i in range(3)]
        assert f[2] == pytest.approx(fd[2], abs=0.1)
