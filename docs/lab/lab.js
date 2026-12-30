"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const colors = ["#008270", "#3064c5", "#be530c"];
  const scene = makeScene($("scene"), colors);
  const fmt = (x, n = 3) => (x == null ? "—" : (Math.abs(x) < 0.5 * 10 ** -n ? 0 : x).toFixed(n));
  const pair = (a) => (a ? a.map((x) => fmt(x)).join(" / ") : "—");
  const bounds = V4_DATA.angles;
  const [min, max] = V4_DATA.bounds;
  const neutral = Wrist.pose(0, 0);
  const fields = {
    roll: ["横滚 ROLL", ...bounds[0], 0.5, "°"],
    pitch: ["俯仰 PITCH", ...bounds[1], 0.5, "°"],
    tr: ["ROLL 请求", -2, 2, 0.01, " N·m"],
    tp: ["PITCH 请求", -3, 3, 0.01, " N·m"],
    floor: ["预紧下限", 0, 36, 0.1, " N"],
    cap: ["比例上限", 0.05, 1, 0.01, ""],
    t: ["预紧目标", 0, 36, 0.1, " N"],
    targetR: ["目标 ROLL", ...bounds[0], 0.5, "°"],
    targetP: ["目标 PITCH", V4_DATA.pitchTargetMin, bounds[1][1], 0.5, "°"],
    gain: ["角度比例增益", 0, 1, 0.01, ""],
    f1: ["C1 目标", min, max, 0.1, " N"],
    f2: ["C2 目标", min, max, 0.1, " N"],
    f3: ["C3 目标", min, max, 0.1, " N"],
    k: ["刚度 K", 0, 5, 0.1, " N·m/rad"],
    d: ["阻尼 D", 0, 0.5, 0.01, " N·m·s/rad"],
    wr: ["ROLL 速度", -80, 80, 1, "°/s"],
    wp: ["PITCH 速度", -80, 80, 1, "°/s"],
    returnN: ["复位目标", min, max, 0.1, " N"],
  };
  const base = {
    roll: 0,
    pitch: 0,
    tr: 0.1,
    tp: 0,
    floor: V4_DATA.floor,
    cap: 1,
    t: 5,
    targetR: 2,
    targetP: 1.5,
    gain: 0.3,
    f1: 5,
    f2: 1.5,
    f3: 2,
    k: 1.2,
    d: 0.1,
    wr: 0,
    wp: 0,
    returnCable: 0,
    returnN: 5,
  };
  const configs = {
    position: {
      keys: ["targetR", "targetP", "gain"],
      title: "界面目标角",
      chain: "位置　角度误差 → 绳长的一阶变化 → 电机增量",
      note: "只算一拍比例项。使用标称卷筒和零偏 0，关闭积分、微分与前馈，逐绳限制为 ±20 counts。没有张力预测。原程序缺张力时可告警降级。",
      presets: [
        ["零误差", { targetR: 0, targetP: 0 }],
        ["较大偏差", { targetR: 18, targetP: 10 }],
      ],
    },
    tension: {
      keys: ["f1", "f2", "f3"],
      title: "逐绳目标",
      chain: "张力　三路张力误差 → 逐绳比例修正 → 电机增量",
      note: "假设反馈为 [4, 1, 1] N。初始积分与残差为零，Kp = 4 counts/N，死区 0.05 N，步长限幅 ±5 counts。回算力矩基于目标。",
      presets: [
        ["三绳同力", { f1: 5, f2: 5, f3: 5 }],
        ["贴合反馈", { f1: 4, f2: 1, f3: 1 }],
      ],
    },
    tight: {
      keys: ["t"],
      title: "整体预紧",
      chain: "张紧　给定 t → 查当前预紧方向 n → 得到零合力矩目标 f = tn",
      note: "t 是沿单位方向 n 的分量。每根绳都要落入 0.5 至 29 N。越界时显示原因，不自动提高输入。",
      presets: [
        ["零位 5 N", { t: 5 }],
        ["越界 1 N", { t: 1 }],
        ["改变姿态", { roll: 12, pitch: 18, t: 5 }],
      ],
    },
    force: {
      keys: ["tr", "tp", "floor", "cap"],
      title: "界面请求力矩",
      chain: "力矩　指定两轴力矩 → 求可实现比例 α → 在约束内分配三绳张力",
      note: "分配器可取高于下限的预紧量。α 取决于请求方向、张力边界和比例上限。比较三组算例，观察何时触及单绳下限或上限。",
      presets: [
        ["零位 0.1", {}],
        ["饱和 2.0", { roll: 10, pitch: 15, tr: 2 }],
        ["反向 −0.1", { tr: -0.1 }],
      ],
    },
    impedance: {
      keys: ["targetR", "targetP", "k", "d", "wr", "wp", "floor"],
      title: "界面目标与实测速度",
      chain: "阻抗　角度偏差和实测速度 → 回正力矩 KΔq − Dω → 张力分配",
      note: "两轴共用 K、D。设重力补偿、死区、慢积分和额外单轴限幅为零。速度是独立的模拟读数，目标跳变不会增加阻尼。",
      presets: [
        ["弹簧回正", { roll: -10, targetR: 0, targetP: 0 }],
        ["纯阻尼", { targetR: 0, targetP: 0, k: 0, wr: 10 }],
      ],
    },
    c1_position: {
      keys: ["returnCable", "returnN", "targetR", "targetP", "gain"],
      title: "复位绳与界面角",
      chain: "混合　复位绳目标 → 静力区间校验 · 其他两绳按角度误差计算",
      note: "假定外力矩为零、解算限幅开启。复位绳取裁剪后的目标，另两根的张力仅为静力估计。它们按位置模式算一拍，复位绳的独立 PID 不在这里模拟。",
      presets: [
        ["C1 复位", { returnCable: 0 }],
        ["C2 限幅", { returnCable: 1, returnN: 12 }],
      ],
    },
  };
  let mode = "force",
    p = { ...base },
    focus = -1;
  V4_DATA.modes.forEach(([key, name]) => {
    const b = document.createElement("button");
    b.textContent = name;
    b.dataset.mode = key;
    b.addEventListener("click", () => show(key, { roll: p.roll, pitch: p.pitch }));
    $("modes").append(b);
  });
  colors.forEach((color, i) => {
    const b = document.createElement("button");
    b.textContent = "C" + (i + 1) + " · M" + (27 + i);
    b.style.setProperty("--line", color);
    b.addEventListener("click", () => highlight(focus === i ? -1 : i));
    $("legend").append(b);
  });
  function highlight(i) {
    focus = i;
    [...$("legend").children].forEach((el, j) => el.setAttribute("aria-pressed", String(i === j)));
    scene.highlight(i);
  }
  function field(key) {
    const div = document.createElement("div");
    div.className = "slider";
    if (key === "returnCable") {
      div.innerHTML =
        '<label for="returnCable">复位绳</label><select id="returnCable">' +
        [0, 1, 2].map((i) => `<option value="${i}">C${i + 1} · M${27 + i}</option>`).join("") +
        "</select>";
    } else {
      const [name, lo, hi, step] = fields[key];
      div.innerHTML = `<label for="${key}">${name}<output id="out-${key}" for="${key}"></output></label>
        <input id="${key}" type="range" min="${lo}" max="${hi}" step="${step}">`;
    }
    const control = div.querySelector("input,select");
    control.addEventListener("input", () => {
      p[key] = Number(control.value);
      render();
    });
    return div;
  }
  $("pose-controls").append(field("roll"), field("pitch"));
  function show(key, preset) {
    mode = key;
    const cfg = configs[key];
    [...$("modes").children].forEach((b) =>
      b.setAttribute("aria-pressed", String(b.dataset.mode === key))
    );
    $("explain").textContent = cfg.chain;
    $("param-title").textContent = cfg.title;
    $("mode-controls").replaceChildren(...cfg.keys.map(field));
    $("guide").textContent = cfg.note;
    $("presets").replaceChildren(
      ...cfg.presets.map(([text, values]) => {
        const b = document.createElement("button");
        b.textContent = text;
        b.onclick = () => apply(values);
        return b;
      })
    );
    apply(preset);
  }
  function apply(preset) {
    p = { ...base, ...preset };
    for (const key of ["roll", "pitch", ...configs[mode].keys]) $(key).value = p[key];
    render();
  }
  $("reset").onclick = () => {
    highlight(-1);
    scene.reset();
    apply({});
  };

  function bars(z) {
    const steps = mode === "position";
    const title = steps ? "位置增量" : mode === "c1_position" ? "静力平衡估计" : "三绳张力目标";
    $("result-title").innerHTML = title + "<span>" + (steps ? "counts" : "N") + "</span>";
    $("bars").innerHTML = colors
      .map((color, i) => {
        const num = (steps ? z.step : z.f)?.[i],
          v = num ?? 0;
        const left = steps ? 50 + Math.min(v, 0) * 2.5 : 0;
        const w = steps ? Math.abs(v) * 2.5 : (v / max) * 100;
        const active = mode === "c1_position" && p.returnCable === i;
        return `<div style="--line:${color}"><div class="bar-label">
          <span><i class="dot"></i>C${i + 1}${active ? " · 复位" : ""}</span>
          <b>${fmt(num, steps ? 0 : 3)}</b></div>
          <div class="track ${steps ? "bipolar" : ""}"><i style="width:${w}%;left:${left}%"></i></div></div>`;
      })
      .join("");
  }

  function summary(z) {
    let numbers = z.reason
      ? [
          ["预紧下界 / N", fmt(z.g.low)],
          ["预紧上界 / N", fmt(z.g.high)],
        ]
      : [
          ["分配预紧 t / N", fmt(z.t)],
          ["实现比例 α", fmt(z.alpha)],
        ];
    let status = z.reason,
      kind = status ? "error" : "";
    if (!status) {
      if (mode === "position" || mode === "tension") {
        const count = z.raw.filter((x, i) => x !== z.step[i]).length;
        numbers = [
          ["触及步长限制", count + " / 3"],
          ["最大增量 / counts", Math.max(...z.step.map(Math.abs))],
        ];
        status = count ? "本拍增量被裁剪，见表中计数。" : "本拍增量未被裁剪。";
        if (count) kind = "warn";
      } else if (mode === "tight") {
        numbers = [
          ["预紧 t / N", fmt(z.t)],
          ["绳合力矩 / N·m", fmt(Math.hypot(...z.achieved))],
        ];
        status = "两轴绳力矩相互抵消。外载仍可能改变姿态。";
      } else if (mode === "c1_position") {
        numbers = [
          ["实际采用 / N", fmt(z.used)],
          ["复位绳", "C" + (p.returnCable + 1)],
        ];
        const limited = Math.abs(z.used - p.returnN) > 1e-8;
        status =
          `复位可行区间 ${fmt(z.lo, 2)} 至 ${fmt(z.hi, 2)} N。` + (limited ? "目标已裁剪。" : "");
        if (limited) kind = "warn";
      } else {
        const why = [];
        if (z.alpha < p.cap - 1e-8) why.push("触及张力边界");
        else if (z.alpha < 1 - 1e-8) why.push("比例上限生效");
        if (z.t > p.floor + 1e-8) why.push("预紧已抬高");
        status = (why.join("，") || "目标位于可行域内") + "。";
        if (z.alpha < 1 - 1e-8) kind = "warn";
      }
    }
    $("numbers").innerHTML = numbers
      .map(([title, value]) => `<div><span>${title}</span><strong>${value}</strong></div>`)
      .join("");
    $("status").className = kind;
    $("status").textContent = status;
  }

  // 三维张力盒与预紧平面的交点投影到两个力矩轴，取二维凸包。
  function envelope(g, floor) {
    const corners = Array.from({ length: 8 }, (_, i) =>
      [1, 2, 4].map((bit) => (i & bit ? max : min))
    );
    const t = corners.map((f) => f.reduce((s, v, i) => s + g.n[i] * v, 0));
    const points = [];
    corners.forEach((f, i) => {
      if (t[i] >= floor) points.push(Wrist.torque(g, f));
      for (const bit of [1, 2, 4]) {
        const j = i | bit;
        if (t[i] < floor && t[j] > floor) {
          const frac = (floor - t[i]) / (t[j] - t[i]);
          points.push(
            Wrist.torque(
              g,
              f.map((v, k) => v + frac * (corners[j][k] - v))
            )
          );
        }
      }
    });
    points.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const half = (pts) => {
      const hull = [];
      for (const c of pts) {
        while (hull.length >= 2) {
          const [a, b] = hull.slice(-2);
          if ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 1e-12) break;
          hull.pop();
        }
        hull.push(c);
      }
      return hull.slice(0, -1);
    };
    return half(points).concat(half([...points].reverse()));
  }
  function plot(z) {
    const svg = $("plot");
    svg.setAttribute(
      "aria-label",
      mode === "position" ? "当前与目标姿态，单位为度" : "横轴 ROLL，纵轴 PITCH，单位为牛米"
    );
    if (mode === "position") {
      $("plot-title").innerHTML = "角度误差 <span>界面坐标 / °</span>";
      const extent = Math.max(5, ...z.g.ui.map(Math.abs), ...z.target.map(Math.abs));
      const x = (v) => 158 + (v / extent) * 108;
      svg.innerHTML =
        `<path d="M158 48V72M158 122V146" stroke="#a6bbc2"/>` +
        ["ROLL", "PITCH"]
          .map((name, i) => {
            const y = 34 + i * 74,
              a = x(z.g.ui[i]),
              b = x(z.target[i]);
            return `<text x="10" y="${y}" fill="#3f606d" font-size="12">${name}　${fmt(z.g.ui[i], 1)}° → ${fmt(z.target[i], 1)}°</text>
            <path d="M48 ${y + 26}H268" stroke="#becfd3"/><path d="M${a} ${y + 26}H${b}" stroke="#007b70" stroke-width="3"/>
            <circle cx="${b}" cy="${y + 26}" r="7" fill="white" stroke="#bc580c" stroke-width="2"/>
            <circle cx="${a}" cy="${y + 26}" r="4" fill="#007b70"/>`;
          })
          .join("");
      $("plot-key").textContent = "● 当前姿态　○ 目标姿态";
      return;
    }
    $("plot-title").innerHTML = "可行力矩 <span>界面坐标 / N·m</span>";
    const floor = ["force", "impedance"].includes(mode) ? p.floor : 0;
    // Python 分配器要求零力矩预紧先可行，高于上界时不显示可用区域。
    const hull = floor > z.g.high ? [] : envelope(z.g, floor);
    const points = [...hull, [0, 0], z.request, z.achieved].filter(Boolean);
    function axis(i) {
      const all = points.map((a) => a[i]);
      const lo = Math.min(-0.1, ...all),
        hi = Math.max(0.1, ...all);
      return { lo, hi, unit: (v) => (v - lo) / (hi - lo) };
    }
    const scaleX = axis(0),
      scaleY = axis(1);
    const x = (v) => 45 + 218 * scaleX.unit(v),
      y = (v) => 143 - 118 * scaleY.unit(v);
    const xy = ([a, b]) => `${x(a)},${y(b)}`;
    function dot(v, r, fill, stroke) {
      return `<circle cx="${x(v[0])}" cy="${y(v[1])}" r="${r}" fill="${fill}" stroke="${stroke}" stroke-width="2"/>`;
    }
    svg.innerHTML = `<rect x="35" y="14" width="241" height="140" rx="6" fill="#f6f9fa"/>
      <polygon points="${hull.map(xy).join(" ")}" fill="#c7e9e0" stroke="#359987" stroke-width="1.4"/>
      <path d="M35 ${y(0)}H277M${x(0)} 13V154" stroke="#68808b" stroke-dasharray="4 3"/>
      <g fill="#47636e" font-size="11" font-weight="600">
        <text x="${x(0)}" y="10" text-anchor="middle">PITCH</text>
        <text x="313" y="${y(0) + 3}" text-anchor="end">ROLL</text>
        <text x="32" y="28" text-anchor="end">${fmt(scaleY.hi, 2)}</text>
        <text x="32" y="146" text-anchor="end">${fmt(scaleY.lo, 2)}</text>
        <text x="45" y="169" text-anchor="middle">${fmt(scaleX.lo, 2)}</text>
        <text x="263" y="169" text-anchor="middle">${fmt(scaleX.hi, 2)}</text>
      </g>`;
    if (z.request)
      svg.innerHTML +=
        `<path d="M${xy([0, 0])} L${xy(z.request)}" stroke="#ba530a" stroke-width="1.5"/>` +
        dot(z.request, 7, "white", "#bc580c");
    if (z.achieved) svg.innerHTML += dot(z.achieved, 4, "#006d63", "#006d63");
    $("plot-key").textContent = z.reason
      ? "无有效分配。"
      : (z.request ? "○ 请求 " + pair(z.request) + "　" : "") + "● 回算 " + pair(z.achieved);
  }

  function render() {
    for (const key of ["roll", "pitch", ...configs[mode].keys]) {
      if (fields[key]) $("out-" + key).value = String(p[key]) + fields[key][4];
    }
    const z = Wrist.solve(mode, p),
      g = z.g;
    $("ui-pose").textContent = "界面姿态　" + g.ui[0] + "° / " + g.ui[1] + "°";
    $("range").textContent = `零力矩预紧区间　${fmt(g.low)} 至 ${fmt(g.high)} N`;
    const rows = [
      ["总长 L / mm", g.length, 3],
      ["ΔL / mm", g.length.map((v, i) => v - neutral.length[i]), 3],
      ["ROLL / mm·rad⁻¹", g.r[0].map((x) => x * 1000), 3],
      ["PITCH / mm·rad⁻¹", g.r[1].map((x) => x * 1000), 3],
      ["预紧方向 n", g.n, 5],
    ];
    if (z.step) rows.push(["Δ计数 / counts", z.step, 0]);
    $("geometry").innerHTML = rows
      .map(
        ([label, values, n]) =>
          `<tr><th scope="row">${label}</th>` +
          values.map((x) => `<td>${fmt(x, n)}</td>`).join("") +
          "</tr>"
      )
      .join("");
    scene.update(z);
    bars(z);
    summary(z);
    plot(z);
  }
  highlight(-1);
  show("force", {});
})();
