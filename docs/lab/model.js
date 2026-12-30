/* 与 Python 同一套坐标。仅静力学与控制器单步示例，无设备接口。 */
"use strict";
const Wrist = (() => {
  const rad = Math.PI / 180;
  const {
    bounds: [min, max],
    countsPerM,
    sign,
  } = V4_DATA;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const sub = (a, b) => a.map((x, i) => x - b[i]);
  const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
  const scale = (a, k) => a.map((x) => x * k);
  const swap = (a) => a.map((x, i) => x * sign[i]);
  const zero = [0, 0, 0];

  // 原点为两轴交点。先在腕环局部坐标绕 +X 转掌部，再绕 −Z 转腕环。
  function transform(roll, pitch) {
    const cr = Math.cos(roll * rad),
      sr = Math.sin(roll * rad);
    const cp = Math.cos(pitch * rad),
      sp = Math.sin(pitch * rad);
    return (body, [x, y, z]) => {
      if (body === 0) return { p: [x, y, z], dr: zero, dp: zero };
      if (body === 2) [y, z] = [y * cp - z * sp, y * sp + z * cp];
      const dp = body === 2 ? [-z * sr, -z * cr, y] : zero;
      [x, y] = [x * cr + y * sr, -x * sr + y * cr];
      return { p: [x, y, z], dr: [y, -x, 0], dp };
    };
  }

  function pose(roll, pitch) {
    if (
      ![roll, pitch].every(
        (v, i) => Number.isFinite(v) && v >= V4_DATA.angles[i][0] && v <= V4_DATA.angles[i][1]
      )
    ) {
      throw new RangeError("角度超出 V4 模型范围");
    }
    const project = transform(roll, pitch);
    const points = V4_DATA.routes.map((route) =>
      route.map(([body, p]) => project(body, sub(p, V4_DATA.pivot)))
    );
    const length = [],
      r = [[], []];
    points.forEach((route, i) => {
      let total = 0,
        mr = 0,
        mp = 0;
      for (let j = 1; j < route.length; j++) {
        const a = route[j - 1],
          b = route[j],
          d = sub(b.p, a.p);
        const l = Math.hypot(...d);
        if (!(l > 1e-9)) throw new Error("绳路有重合端点");
        total += l;
        if (V4_DATA.routes[i][j][0] === V4_DATA.routes[i][j - 1][0]) continue;
        mr -= dot(d, sub(b.dr, a.dr)) / l;
        mp -= dot(d, sub(b.dp, a.dp)) / l;
      }
      length.push(total);
      r[0].push(mr / 1000);
      r[1].push(mp / 1000);
    });
    const [[a, b, c], [d, e, f]] = r;
    const cross = [b * f - c * e, c * d - a * f, a * e - b * d];
    const magnitude = Math.hypot(...cross);
    const n = scale(cross, Math.sign(cross[0]) / magnitude);
    if (
      !(magnitude > 1e-6 * Math.hypot(...r[0]) * Math.hypot(...r[1])) ||
      !n.every((x) => x > 1e-6)
    )
      throw new Error("当前姿态不存在全正预紧方向");
    const low = Math.max(...n.map((x) => min / x));
    const high = Math.min(...n.map((x) => max / x));
    return { length, r, n, low, high, points, project, ui: swap([roll, pitch]) };
  }

  function torque(g, f) {
    return swap(g.r.map((row) => dot(row, f)));
  }

  // 先算与 n 正交的特解 Rᵀ(RRᵀ)⁻¹τ，再在 f=αc+tn 上求交。
  // 独立的区间二分实现，便于和 allocation_step 的闭式解交叉核对。
  function allocate(g, request, floor, cap = 1) {
    if (
      ![...request, floor, cap].every(Number.isFinite) ||
      floor < 0 ||
      cap < 0 ||
      cap > 1 ||
      Math.max(floor, g.low) > g.high
    )
      return null;
    const [x, y] = swap(request),
      [u, v] = g.r;
    const a = dot(u, u),
      b = dot(u, v),
      d = dot(v, v);
    const det = a * d - b * b;
    if (!(det > 0)) return null;
    const c = u.map((z, i) => (z * (d * x - b * y) + v[i] * (a * y - b * x)) / det);
    function windowAt(alpha) {
      const lo = Math.max(floor, ...c.map((z, i) => (min - alpha * z) / g.n[i]));
      const hi = Math.min(...c.map((z, i) => (max - alpha * z) / g.n[i]));
      return lo <= hi ? lo : null;
    }
    let alpha = Math.hypot(x, y) < 1e-12 ? 1 : cap;
    if (windowAt(alpha) === null) {
      let left = 0,
        right = alpha;
      for (let step = 0; step < 54; step++) {
        const mid = (left + right) / 2;
        if (windowAt(mid) === null) right = mid;
        else left = mid;
      }
      alpha = left;
    }
    const t = windowAt(alpha);
    if (t === null || (cap > 0 && alpha === 0)) return null;
    const f = c.map((z, i) => alpha * z + t * g.n[i]);
    return { request, alpha, t, f, achieved: torque(g, f) };
  }

  // 与 Python round 的半数取偶规则一致。
  function rounded(x) {
    return x % 1 === 0.5 || x % 1 === -0.5 ? 2 * Math.round(x / 2) : Math.round(x);
  }

  function position(g, p) {
    const target = [p.targetR, Math.max(V4_DATA.pitchTargetMin, p.targetP)];
    const dq = scale(swap(sub(target, g.ui)), rad * p.gain);
    const raw = countsPerM.map((k, i) => rounded(-k * (dq[0] * g.r[0][i] + dq[1] * g.r[1][i])));
    return { raw, step: raw.map((x) => clamp(x, -20, 20)), target };
  }

  function solve(mode, p) {
    const g = pose(p.roll, p.pitch);
    const fail = (reason) => ({ g, reason });
    let result;
    if (mode === "position") {
      result = position(g, p);
    } else if (mode === "tension") {
      const f = [p.f1, p.f2, p.f3];
      const measured = [4, 1, 1];
      const raw = sub(f, measured).map((e, i) =>
        Math.abs(e) <= 0.05 ? 0 : -Math.sign(countsPerM[i]) * rounded(4 * e)
      );
      result = { f, raw, step: raw.map((x) => clamp(x, -5, 5)) };
    } else if (mode === "tight") {
      if (p.t < g.low || p.t > g.high) return fail("预紧目标越界，请在下方可行区间内取值。");
      result = { f: scale(g.n, p.t) };
    } else if (mode === "force" || mode === "impedance") {
      const request =
        mode === "force"
          ? [p.tr, p.tp]
          : sub([p.targetR, p.targetP], g.ui).map(
              (e, i) => rad * (p.k * e - p.d * [p.wr, p.wp][i])
            );
      result = allocate(g, request, p.floor, p.cap);
      if (!result) return fail("预紧下限与示例张力范围冲突，无法分配。");
    } else if (mode === "c1_position") {
      // 零外力矩、n 全正时，另两路的静力估计等价于 (fᵣ/nᵣ)n。
      const i = p.returnCable;
      const lo = g.low * g.n[i],
        hi = g.high * g.n[i];
      if (lo > hi) return fail("没有满足三路边界的复位绳目标。");
      const used = clamp(p.returnN, lo, hi);
      result = { ...position(g, p), f: scale(g.n, used / g.n[i]), lo, hi, used };
      result.step[i] = null;
      result.raw[i] = null;
    } else {
      throw new Error("未知控制模式");
    }
    if (result.f) {
      result.achieved = torque(g, result.f);
      result.t = dot(g.n, result.f);
    }
    return { g, ...result };
  }

  return { pose, solve, allocate, torque, clamp, transform };
})();
