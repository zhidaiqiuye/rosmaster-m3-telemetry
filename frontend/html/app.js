// ROSMASTER-M3 实时监控前端
(() => {
  const CAR_L = 0.32, CAR_W = 0.26;   // 车身尺寸（m），仅用于绘制
  const BAT_MIN = 9.6, BAT_MAX = 12.6; // 电压显示范围（文档：工作电压 9.6~12V，<10.3V 报警）

  const $ = id => document.getElementById(id);
  const canvas = $("map"), ctx = canvas.getContext("2d");

  // 视图：world(m) -> screen(px)。scale 为每米像素数，(ox, oy) 为屏幕中心对应的世界坐标
  const view = { scale: 120, ox: 0, oy: 0 };
  let trail = [];
  let pose = null;
  let distance = 0;
  let lastXY = null;
  const speedHist = [], batHist = [];
  const rxTimes = [];

  // ---------- 地图绘制 ----------
  function resize() {
    const r = canvas.getBoundingClientRect(), d = window.devicePixelRatio || 1;
    canvas.width = r.width * d; canvas.height = r.height * d;
    ctx.setTransform(d, 0, 0, d, 0, 0);
  }
  const W = () => canvas.clientWidth, H = () => canvas.clientHeight;
  // odom 坐标：x 向前、y 向左；屏幕上 x 向右、y 向上
  const toScreen = (x, y) => [W() / 2 + (x - view.ox) * view.scale, H() / 2 - (y - view.oy) * view.scale];
  const toWorld = (sx, sy) => [view.ox + (sx - W() / 2) / view.scale, view.oy - (sy - H() / 2) / view.scale];

  function niceStep(px) {
    const raw = px / view.scale, p = Math.pow(10, Math.floor(Math.log10(raw)));
    for (const m of [1, 2, 5, 10]) if (m * p >= raw) return m * p;
    return 10 * p;
  }

  function drawGrid() {
    const step = niceStep(60);
    const [x0, y1] = toWorld(0, 0), [x1, y0] = toWorld(W(), H());
    ctx.lineWidth = 1;
    ctx.font = "11px Consolas, monospace";
    ctx.fillStyle = "#9ca3af";
    for (let x = Math.floor(x0 / step) * step; x <= x1; x += step) {
      const [sx] = toScreen(x, 0);
      ctx.strokeStyle = Math.abs(x) < 1e-9 ? "#9ca3af" : "#eef0f3";
      ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, H()); ctx.stroke();
      ctx.fillText(+x.toFixed(2), sx + 3, H() - 22);
    }
    for (let y = Math.floor(y0 / step) * step; y <= y1; y += step) {
      const [, sy] = toScreen(0, y);
      ctx.strokeStyle = Math.abs(y) < 1e-9 ? "#9ca3af" : "#eef0f3";
      ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(W(), sy); ctx.stroke();
      ctx.fillText(+y.toFixed(2), 4, sy - 3);
    }
    $("scaleText").textContent = `网格 ${step} m`;
    // 原点标记
    const [ox, oy] = toScreen(0, 0);
    ctx.fillStyle = "#6b7280";
    ctx.beginPath(); ctx.arc(ox, oy, 3, 0, Math.PI * 2); ctx.fill();
    ctx.fillText("起点", ox + 5, oy + 13);
  }

  function drawTrail() {
    if (trail.length < 2) return;
    ctx.strokeStyle = "#3b82f6"; ctx.lineWidth = 2; ctx.lineJoin = "round";
    ctx.beginPath();
    trail.forEach(([x, y], i) => { const [sx, sy] = toScreen(x, y); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    if (pose) { const [sx, sy] = toScreen(pose.x, pose.y); ctx.lineTo(sx, sy); }
    ctx.stroke();
  }

  function drawCar() {
    if (!pose) return;
    const [sx, sy] = toScreen(pose.x, pose.y);
    const L = Math.max(CAR_L * view.scale, 18), Wd = Math.max(CAR_W * view.scale, 14);
    ctx.save();
    ctx.translate(sx, sy);
    ctx.rotate(-pose.yaw);
    // 速度矢量（车体坐标）
    const vs = view.scale;
    if (Math.hypot(pose.vx, pose.vy) > 0.01) {
      ctx.strokeStyle = "#ef4444"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(pose.vx * vs * 2, -pose.vy * vs * 2); ctx.stroke();
    }
    // 车身
    ctx.fillStyle = "#111827"; ctx.strokeStyle = "#111827"; ctx.lineWidth = 1;
    const wl = L * 0.28, ww = Wd * 0.18;   // 麦轮
    for (const [x, y] of [[L/2 - wl/2, Wd/2], [L/2 - wl/2, -Wd/2], [-L/2 + wl/2, Wd/2], [-L/2 + wl/2, -Wd/2]])
      ctx.fillRect(x - wl / 2, y - ww / 2, wl, ww);
    ctx.fillStyle = "#f59e0b";
    ctx.beginPath(); ctx.roundRect(-L / 2, -Wd / 2 + ww / 2, L, Wd - ww, 3); ctx.fill(); ctx.stroke();
    // 车头三角
    ctx.fillStyle = "#111827";
    ctx.beginPath(); ctx.moveTo(L / 2 - 2, 0); ctx.lineTo(L / 2 - L * 0.3, -Wd * 0.22); ctx.lineTo(L / 2 - L * 0.3, Wd * 0.22); ctx.fill();
    ctx.restore();
  }

  function render() {
    if (pose && $("follow").checked) {
      // 小车离开视图中心区域时平滑跟随
      view.ox += (pose.x - view.ox) * 0.08;
      view.oy += (pose.y - view.oy) * 0.08;
    }
    ctx.clearRect(0, 0, W(), H());
    drawGrid(); drawTrail(); drawCar();
    requestAnimationFrame(render);
  }

  // 交互：拖动、缩放
  let drag = null;
  canvas.addEventListener("mousedown", e => { drag = [e.clientX, e.clientY]; $("follow").checked = false; });
  window.addEventListener("mouseup", () => drag = null);
  window.addEventListener("mousemove", e => {
    if (!drag) return;
    view.ox -= (e.clientX - drag[0]) / view.scale;
    view.oy += (e.clientY - drag[1]) / view.scale;
    drag = [e.clientX, e.clientY];
  });
  canvas.addEventListener("wheel", e => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    const [wx, wy] = toWorld(e.clientX - r.left, e.clientY - r.top);
    view.scale = Math.min(2000, Math.max(5, view.scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
    const [nx, ny] = toWorld(e.clientX - r.left, e.clientY - r.top);
    view.ox += wx - nx; view.oy += wy - ny;
  }, { passive: false });
  $("btnCenter").onclick = () => { view.ox = 0; view.oy = 0; $("follow").checked = false; };
  $("btnClear").onclick = () => { fetch("/api/trail/clear", { method: "POST" }); trail = []; distance = 0; };

  // ---------- 折线小图 ----------
  // zeroCenter：纵轴以 0 为中心对称，并至少显示 ±0.1，避免静止时噪声被放大
  function spark(id, series, colors, fixed, zeroCenter) {
    const c = $(id), g = c.getContext("2d"), d = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight || +c.getAttribute("height");
    if (c.width !== w * d) { c.width = w * d; c.height = h * d; }
    g.setTransform(d, 0, 0, d, 0, 0);
    g.clearRect(0, 0, w, h);
    const all = series.flat();
    if (!all.length) return;
    let lo = fixed ? fixed[0] : Math.min(...all), hi = fixed ? fixed[1] : Math.max(...all);
    if (zeroCenter) { const m = Math.max(0.1, Math.abs(lo), Math.abs(hi)); lo = -m; hi = m; }
    if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
    g.strokeStyle = "#f0f0f0"; g.beginPath(); g.moveTo(0, h - 0.5); g.lineTo(w, h - 0.5); g.stroke();
    if (zeroCenter) {
      g.strokeStyle = "#e5e7eb"; g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke(); g.setLineDash([]);
    }
    g.fillStyle = "#9ca3af"; g.font = "10px Consolas, monospace";
    g.fillText(hi.toFixed(2), 2, 10); g.fillText(lo.toFixed(2), 2, h - 3);
    series.forEach((s, k) => {
      g.strokeStyle = colors[k]; g.lineWidth = 1.5; g.beginPath();
      s.forEach((v, i) => {
        const x = (i / Math.max(1, s.length - 1)) * w, y = h - 2 - ((v - lo) / (hi - lo)) * (h - 4);
        i ? g.lineTo(x, y) : g.moveTo(x, y);
      });
      g.stroke();
    });
  }

  // ---------- 数据面板 ----------
  const f = (v, n = 3) => (v === null || v === undefined || Number.isNaN(v)) ? "-" : (+v).toFixed(n);
  const push = (arr, v, n) => { arr.push(v); if (arr.length > n) arr.shift(); };

  function onState(d) {
    const now = performance.now();
    rxTimes.push(now);
    while (rxTimes.length && now - rxTimes[0] > 1000) rxTimes.shift();

    $("srcText").textContent = ({ odom: "/odom (EKF融合)", odom_raw: "/odom_raw (轮式)",
      integrate: "速度积分 (/odom_raw+IMU)", none: "无位姿" })[d.source] || d.source;
    $("v_seq").textContent = d.seq;
    if (d.t && d.rx_time) $("v_lat").textContent = Math.round((d.rx_time - d.t) * 1000) + " ms";

    const p = d.pose;
    if (p) {
      pose = p;
      if (lastXY) distance += Math.hypot(p.x - lastXY[0], p.y - lastXY[1]);
      lastXY = [p.x, p.y];
      const last = trail[trail.length - 1];
      if (!last || Math.abs(last[0] - p.x) + Math.abs(last[1] - p.y) > 0.01) trail.push([p.x, p.y]);
      if (trail.length > 5000) trail.shift();
      $("v_x").textContent = f(p.x); $("v_y").textContent = f(p.y);
      $("v_yaw").textContent = f(p.yaw * 180 / Math.PI, 1);
      $("v_dist").textContent = f(distance, 2);
      $("v_vx").textContent = f(p.vx); $("v_vy").textContent = f(p.vy);
      $("v_v").textContent = f(Math.hypot(p.vx, p.vy)); $("v_wz").textContent = f(p.wz);
      push(speedHist, [p.vx, p.vy, p.wz], 200);
      spark("sp_vx", [speedHist.map(s => s[0])], ["#3b82f6"], null, true);
      spark("sp_vy", [speedHist.map(s => s[1])], ["#10b981"], null, true);
      spark("sp_wz", [speedHist.map(s => s[2])], ["#f59e0b"], null, true);
    }
    const m = d.imu;
    if (m) for (const k of ["ax", "ay", "az", "gx", "gy", "gz"]) $("v_" + k).textContent = f(m[k]);
    if (d.battery !== null && d.battery !== undefined) {
      $("v_bat").textContent = f(d.battery, 2);
      const pct = Math.min(1, Math.max(0, (d.battery - BAT_MIN) / (BAT_MAX - BAT_MIN)));
      const bar = $("batBar");
      bar.style.width = (pct * 100) + "%";
      bar.style.background = d.battery < 10.3 ? "#ef4444" : d.battery < 11 ? "#f59e0b" : "#22c55e";
      if (!batHist.length || now - batHist.t > 1000) { push(batHist, d.battery, 300); batHist.t = now; }
      spark("sp_bat", [batHist], ["#22c55e"]);
    }
    const c = d.cmd;
    $("v_cmd").textContent = c ? `${f(c.vx, 2)} / ${f(c.vy, 2)} / ${f(c.wz, 2)}` : "-";
  }

  function onStatus(s) {
    const dot = $("connDot"), txt = $("connText");
    if (!ws || ws.readyState !== 1) { dot.className = "dot off"; txt.textContent = "后端未连接"; return; }
    if (s && s.online) { dot.className = "dot on"; txt.textContent = "小车在线"; }
    else { dot.className = "dot warn"; txt.textContent = "等待小车数据"; }
    $("v_ip").textContent = (s && s.sender) || "-";
    $("hzText").textContent = s && s.online ? rxTimes.length : 0;
  }

  // ---------- WebSocket ----------
  let ws = null;
  function connect() {
    ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
    ws.onopen = () => onStatus(null);
    ws.onmessage = ev => {
      const msg = JSON.parse(ev.data);
      if (msg.kind === "trail") { trail = msg.points; }
      else if (msg.kind === "state") onState(msg.data);
      onStatus(msg.status);
    };
    ws.onclose = () => { onStatus(null); setTimeout(connect, 1500); };
  }

  window.addEventListener("resize", resize);
  resize();
  requestAnimationFrame(render);
  connect();
})();
