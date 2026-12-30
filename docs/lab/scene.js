/* 正交投影。导向点来自 V4，底座、轴承和掌板仅辅助辨认相对运动。 */
"use strict";
function makeScene(canvas, colors) {
  const ctx = canvas.getContext("2d");
  const views = { iso: [-0.63, 0.2], front: [0, 0], side: [Math.PI / 2, 0] };
  let [yaw, tilt] = views.iso;
  let drag,
    state,
    focus = -1;
  const viewButtons = [...document.querySelectorAll("#views button")];
  function selectView(name) {
    if (views[name]) [yaw, tilt] = views[name];
    viewButtons.forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.view === name)));
    draw();
  }
  viewButtons.forEach((b) => b.addEventListener("click", () => selectView(b.dataset.view)));
  canvas.addEventListener("pointerdown", (e) => {
    if (!e.isPrimary) return;
    canvas.setPointerCapture(e.pointerId);
    drag = [e.clientX, e.clientY, yaw, tilt];
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!drag || !e.isPrimary) return;
    yaw = drag[2] + (e.clientX - drag[0]) * 0.012;
    tilt = Wrist.clamp(drag[3] + (e.clientY - drag[1]) * 0.008, -0.65, 0.9);
    selectView(null);
  });
  canvas.addEventListener("lostpointercapture", () => {
    drag = null;
  });
  new ResizeObserver(draw).observe(canvas);

  function draw() {
    if (!state) return;
    const g = state.g;
    const width = canvas.clientWidth,
      height = canvas.clientHeight;
    if (!width || !height) return;
    const dpi = Math.min(3, window.devicePixelRatio || 1);
    if (canvas.width !== Math.round(width * dpi) || canvas.height !== Math.round(height * dpi)) {
      canvas.width = Math.round(width * dpi);
      canvas.height = Math.round(height * dpi);
    }
    ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.lineCap = ctx.lineJoin = "round";
    const scale = Math.min((width - 42) / 215, (height - 34) / 346);
    const cs = Math.cos(yaw),
      sn = Math.sin(yaw),
      c = Math.cos(tilt),
      s = Math.sin(tilt);
    const center = [width / 2, height / 2 - 65 * scale * c];
    function project([x, y, z]) {
      const depth = sn * x + cs * z;
      return [
        center[0] + scale * (cs * x - sn * z),
        center[1] - scale * (c * y - s * depth),
        s * y + c * depth,
      ];
    }
    const body = (id, p) => g.project(id, p).p;
    function line(points, color, w = 1, fill = "") {
      ctx.beginPath();
      points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
      if (fill) {
        ctx.closePath();
        ctx.fillStyle = fill;
        ctx.fill();
      }
      if (w) {
        ctx.strokeStyle = color;
        ctx.lineWidth = w;
        ctx.stroke();
      }
    }
    function circle([x, y], r, fill, stroke = "", w = 1) {
      ctx.beginPath();
      ctx.arc(x, y, r, 0, 2 * Math.PI);
      ctx.fillStyle = fill;
      ctx.fill();
      if (stroke) {
        ctx.strokeStyle = stroke;
        ctx.lineWidth = w;
        ctx.stroke();
      }
    }
    function label(text, x, y, align = "left", color = "#3d606d", size = 12) {
      ctx.textAlign = align;
      ctx.textBaseline = "middle";
      ctx.font = "600 " + size + "px system-ui, Microsoft YaHei, sans-serif";
      ctx.fillStyle = color;
      ctx.fillText(text, x, y);
    }
    const primitives = [];
    function enqueue(points, paint, bias = 0) {
      const screen = points.map(project);
      primitives.push([
        screen.reduce((sum, p) => sum + p[2], 0) / screen.length + bias,
        () => paint(screen),
      ]);
    }
    function bar(a, b, w, edge, color) {
      enqueue([a, b], (xy) => {
        line(xy, edge, w + 1.6);
        line(xy, color, w);
        line(
          xy.map(([x, y]) => [x - 0.7, y - 0.6]),
          "#ffffff80",
          w * 0.22
        );
      });
    }
    function plate(id, shape, y, h, top, face) {
      const upper = shape.map(([x, z]) => body(id, [x, y + h, z]));
      const lower = shape.map(([x, z]) => body(id, [x, y, z]));
      enqueue(lower, (xy) => line(xy, "#547989", 1, "#c8dae2b8"));
      upper.forEach((p, i) => {
        const j = (i + 1) % shape.length;
        enqueue([p, upper[j], lower[j], lower[i]], (xy) =>
          line(xy, "#688899", 0.8, i % 2 ? "#aac4cfce" : face)
        );
      });
      enqueue(upper, (xy) => line(xy, "#476c7f", 1.25, top), 1);
    }
    const floor = -224;
    for (let i = -90; i <= 90; i += 15) {
      line(
        [
          [i, floor, -90],
          [i, floor, 90],
        ].map(project),
        "#dfebed",
        0.8
      );
      line(
        [
          [-90, floor, i],
          [90, floor, i],
        ].map(project),
        "#dfebed",
        0.8
      );
    }
    const post = [
      [-20, -22],
      [20, -22],
      [20, 22],
      [-20, 22],
    ];
    const base = [
      [-40, -60],
      [42, -60],
      [42, 62],
      [-40, 62],
    ];
    plate(0, base, -220, 6, "#ccdde8cc", "#94afbe");
    // 框架与可转动的掌板。用分段圆管绘腕环，前后段按深度排列。
    post.forEach(([x, z]) => {
      bar([x, -211, z], [x, -55, z], 3.5, "#839faf", "#c9dae3");
      bar([x, -55, z], [x / 2, -6, z / 2], 4.5, "#718c9b", "#c7d9e1");
    });
    plate(
      0,
      [
        [-32, -32],
        [32, -32],
        [34, 56],
        [-34, 56],
      ],
      -55,
      5,
      "#ddebf0bd",
      "#9fbcc9"
    );
    const ring = Array.from({ length: 49 }, (_, i) =>
      body(1, [31 * Math.cos((i * Math.PI) / 24), 0, 31 * Math.sin((i * Math.PI) / 24)])
    );
    for (let i = 0; i < 48; i += 6) {
      enqueue(ring.slice(i, i + 7), (xy) => {
        line(xy, "#486975", 6);
        line(xy, "#82abb3", 4.5);
        line(
          xy.map(([x, y]) => [x, y - 1]),
          "#d2ebf1",
          1.2
        );
      });
    }
    const palm = [
      [-19, -39],
      [19, -39],
      [51, 26],
      [45, 50],
      [-41, 50],
      [-46, 30],
    ];
    plate(2, palm, 51, 6, "#daefeaec", "#8eb9ba");
    for (const dir of [-1, 1]) {
      const hinge = body(1, [dir * 29, 0, 0]);
      bar(hinge, body(2, [dir * 26, 51, 4]), 7, "#385969", "#92b1ba");
      enqueue([hinge], ([xy]) => {
        circle(xy, 7, "#254955", "#fff", 1.6);
        circle(xy, 3, "#b9d5d5");
      });
    }
    const origin = project([0, 0, 0]);
    ctx.setLineDash([4, 4]);
    line([project([0, -205, 0]), origin, project(body(2, [0, 77, 0]))], "#8aa6b0", 1);
    ctx.setLineDash([]);
    g.points.forEach((route, i) => {
      const active = focus < 0 || focus === i;
      const color = active ? colors[i] : "#afc2c6";
      const w = focus === i ? 4.3 : active ? 2.8 : 1.3;
      const [x, y, z] = route[0].p;
      bar([x, -213, z], [x, y, z], 14, "#345566", "#648493");
      route.forEach(({ p }, j) => {
        if (j) {
          const prev = route[j - 1].p;
          // 把长绳段拆开排序，绕视角时能看清前后关系。
          const count = Math.ceil(Math.hypot(...p.map((v, k) => v - prev[k])) / 16);
          const point = (n) => prev.map((v, k) => v + ((p[k] - v) * n) / count);
          for (let n = 0; n < count; n++)
            enqueue(
              [point(n), point(n + 1)],
              (xy) => {
                line(xy, color, w);
              },
              focus === i ? 220 : 1.2
            );
        }
        enqueue(
          [p],
          ([xy]) => {
            const radius = j === 0 ? 6.8 : j === route.length - 1 ? 5 : 3.1;
            circle(xy, radius, "#fff", color, 1.7);
            if (radius > 4) circle(xy, radius * 0.48, color);
          },
          focus === i ? 223 : 2
        );
      });
    });
    primitives.sort((a, b) => a[0] - b[0]).forEach((x) => x[1]());
    // 引线在屏幕空间排版，不改变模型坐标。
    const flags = [
      [body(2, [0, 54, 0]), "掌板", 0.09],
      [[0, 0, 0], "腕环", 0.3],
      [[0, -52, 0], "导向座", 0.51],
      [[0, -215, 0], "底座", 0.88],
    ];
    flags.forEach(([p, text, t]) => {
      const [x, y] = project(p),
        end = width - 8,
        row = height * t;
      line(
        [
          [x, y],
          [end - 61, row],
          [end - 43, row],
        ],
        "#819da5",
        1
      );
      circle([x, y], 2.1, "#456678");
      label(text, end, row, "right");
    });
    const ids = g.points
      .map((route, i) => ({ i, xy: project(route[0].p) }))
      .sort((a, b) => a.xy[1] - b.xy[1]);
    ids.forEach(({ i, xy }, order) => {
      const y = height * (0.61 + order * 0.123);
      line([[39, y], [55, y], xy], colors[i], 1.15);
      circle(xy, 2.6, colors[i]);
      label("M" + (27 + i), 4, y, "left", colors[i]);
    });
    const pin = [40, 43];
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ].forEach((axis, i) => {
      const q = project(axis.map((v) => (25 * v) / scale));
      const dx = q[0] - origin[0],
        dy = q[1] - origin[1];
      if (Math.hypot(dx, dy) < 6) return;
      const pt = [pin[0] + dx, pin[1] + dy],
        color = ["#a75c24", "#007968", "#3861a4"][i];
      line([pin, pt], color, 1.7);
      circle(pt, 2.3, color);
      label("XYZ"[i], pin[0] + 1.4 * dx, pin[1] + 1.4 * dy, "center", color, 11);
    });
  }
  return {
    update(next) {
      state = next;
      draw();
    },
    highlight(i) {
      focus = i;
      draw();
    },
    reset() {
      selectView("iso");
    },
  };
}
