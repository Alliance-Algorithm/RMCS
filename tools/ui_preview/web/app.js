// RMCS C++ UI 实时预览前端：直接渲染后端真实 C++ 0x0301 字节流解码结果。

const RM_COLORS = [
  null,        // 0: SELF (红/蓝切换)
  "#facc15",   // 1: YELLOW
  "#4ade80",   // 2: GREEN
  "#fb923c",   // 3: ORANGE
  "#c084fc",   // 4: PURPLE
  "#f472b6",   // 5: PINK
  "#22d3ee",   // 6: CYAN
  "#111827",   // 7: BLACK
  "#f8fafc",   // 8: WHITE
];

const state = {
  scene: "",
  team: "red",
  showGrid: true,
  bgImage: null,
  bgOpacity: 0.45,
  zoom: 0.55,
  panX: 0,
  panY: 0,
  autoDemo: false,
  simEnabled: false,
  enabledLayers: new Set([0, 1, 2, 3, 4, 5, 6, 7, 8, 9]),
  startMs: performance.now(),
  lastFrame: null,
  displayedById: new Map(),
  inFlightQueue: [],
  bytesWindow: [],
  drag: null,
  fetching: false,
  packetsTotal: 0,
};

const canvas = document.getElementById("preview-canvas");
const ctx = canvas.getContext("2d");

function setStatus(msg) {
  document.getElementById("status-msg").textContent = msg;
}

function resolveColor(colorId) {
  if (colorId === 0) return state.team === "blue" ? "#38bdf8" : "#ff3b5c";
  return RM_COLORS[colorId] || "#f8fafc";
}

function toCanvasY(rmY) {
  return 1080 - rmY;
}

function rmDegToCanvasRad(deg) {
  return ((deg - 90) * Math.PI) / 180;
}

function fitViewport() {
  const rect = canvas.parentElement.getBoundingClientRect();
  canvas.width = Math.max(1, Math.floor(rect.width * devicePixelRatio));
  canvas.height = Math.max(1, Math.floor(rect.height * devicePixelRatio));
  const margin = 32;
  const zx = (rect.width - margin * 2) / 1920;
  const zy = (rect.height - margin * 2) / 1080;
  state.zoom = Math.max(0.2, Math.min(1.6, Math.min(zx, zy)));
  state.panX = (rect.width - 1920 * state.zoom) * 0.5;
  state.panY = (rect.height - 1080 * state.zoom) * 0.5;
  document.getElementById("hud-zoom").textContent = `${Math.round(state.zoom * 100)}%`;
}

function screenToRm(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  return {
    x: (clientX - rect.left - state.panX) / state.zoom,
    y: 1080 - (clientY - rect.top - state.panY) / state.zoom,
  };
}

function collectInputParams(nowMs) {
  const tMs = Math.round(nowMs - state.startMs);
  if (state.autoDemo) {
    const s = tMs / 1000;
    const ctrl = Math.floor(s / 2.2) % 2 === 1;
    const autoAim = Math.floor(s / 3.0) % 2 === 1;
    const spinFast = Math.floor(s / 4.0) % 2 === 1;
    const activeSusp = spinFast;
    const chassisDeg = Math.round(((s * 60) % 360) - 180);
    const legDeg = Math.round(33 + 22 * Math.sin(s * 1.4));
    const capV = Number((16 + 7.5 * Math.sin(s * 0.9)).toFixed(1));
    const frictionV = Math.round(420 + 160 * (0.5 + 0.5 * Math.sin(s * 0.7)));
    const bullets = Math.round(150 + 130 * Math.sin(s * 0.5));
    return {
      scene: state.scene,
      t_ms: tMs,
      ctrl,
      auto_aim: autoAim,
      spin_fast: spinFast,
      active_susp: activeSusp,
      use_vector: document.getElementById("in-vector-font").checked,
      friction_on: document.getElementById("in-friction-on").checked,
      chassis_deg: chassisDeg,
      chassis_yaw_rpm: Math.round(160 * Math.sin(s * 0.75)),
      chassis_pitch_deg: Number((18 * Math.sin(s * 1.1)).toFixed(1)),
      chassis_roll_deg: Number((22 * Math.cos(s * 0.85)).toFixed(1)),
      gimbal_pitch_deg: Number((9 * Math.sin(s * 0.7 + 0.6)).toFixed(1)),
      gimbal_roll_deg: Number((5 * Math.cos(s * 0.6)).toFixed(1)),
      leg_deg: legDeg,
      cap_v: capV,
      bat_v: Number(document.getElementById("in-bat-v").value),
      buf_cap_v: Number((22 + 5.5 * Math.sin(s * 0.8 + 1.0)).toFixed(1)),
      tof_m: Number((2.5 + 1.8 * Math.sin(s * 0.6)).toFixed(1)),
      power_w: Math.round(55 + 35 * Math.sin(s * 1.1)),
      friction_v: frictionV,
      bullets,
      base_hp: Number(document.getElementById("sim-base-hp").value),
      max_hz: Number(document.getElementById("sim-max-hz").value),
    };
  }

  return {
    scene: state.scene,
    t_ms: tMs,
    ctrl: document.getElementById("in-ctrl").checked,
    auto_aim: document.getElementById("in-auto-aim").checked,
    spin_fast: document.getElementById("in-spin").checked,
    active_susp: document.getElementById("in-susp").checked,
    use_vector: document.getElementById("in-vector-font").checked,
    friction_on: document.getElementById("in-friction-on").checked,
    chassis_deg: Number(document.getElementById("in-chassis-deg").value),
    chassis_yaw_rpm: Number(document.getElementById("in-chassis-yaw-rpm").value),
    chassis_pitch_deg: Number(document.getElementById("in-chassis-pitch").value),
    chassis_roll_deg: Number(document.getElementById("in-chassis-roll").value),
    gimbal_pitch_deg: Number(document.getElementById("in-gimbal-pitch").value),
    gimbal_roll_deg: Number(document.getElementById("in-gimbal-roll").value),
    leg_deg: Number(document.getElementById("in-leg-deg").value),
    cap_v: Number(document.getElementById("in-cap-v").value),
    bat_v: Number(document.getElementById("in-bat-v").value),
    buf_cap_v: Number(document.getElementById("in-buf-cap-v").value),
    tof_m: Number(document.getElementById("in-tof-m").value),
    power_w: Number(document.getElementById("in-power-w").value),
    friction_v: Number(document.getElementById("in-friction-v").value),
    bullets: Number(document.getElementById("in-bullets").value),
    base_hp: Number(document.getElementById("sim-base-hp").value),
    max_hz: Number(document.getElementById("sim-max-hz").value),
  };
}

function updateMeters(frame, nowMs) {
  const slots = frame.slots_used || 0;
  const maxSlots = frame.max_slots || 201;
  const slotPct = Math.min(100, (slots / maxSlots) * 100);
  const lambda = Number(frame.lambda ?? 1.0);
  const effBps = Number(frame.eff_bps ?? 3720);
  const effHz = Number(frame.eff_hz ?? 25);
  const textNodes = Number(frame.text_nodes ?? 0);

  const lamEl = document.getElementById("hud-lambda");
  lamEl.textContent = `λ=${lambda.toFixed(2)}`;
  lamEl.style.color = lambda < 0.65 ? "var(--danger)" : (lambda < 0.85 ? "var(--warn)" : "var(--ok)");

  const setFill = (id, pct) => {
    const el = document.getElementById(id);
    el.style.width = `${pct.toFixed(1)}%`;
    el.classList.remove("warn", "danger");
    if (pct > 95) el.classList.add("danger");
    else if (pct > 75) el.classList.add("warn");
  };

  document.getElementById("meter-slots-text").textContent = `${slots} / ${maxSlots}`;
  setFill("meter-slots-fill", slotPct);

  const cutoff = nowMs - 1000;
  while (state.bytesWindow.length && state.bytesWindow[0].t < cutoff) state.bytesWindow.shift();
  const liveBps = state.bytesWindow.reduce((acc, it) => acc + it.bytes, 0);
  document.getElementById("meter-bps-text").textContent = `${state.simEnabled ? liveBps : effBps} / ${effBps} B/s`;
  setFill("meter-bps-fill", state.simEnabled ? Math.min(100, (liveBps / Math.max(1, effBps)) * 100) : (lambda * 100));

  document.getElementById("meter-hz-text").textContent = `${effHz.toFixed(1)} Hz · ${textNodes} 文本`;
  setFill("meter-hz-fill", Math.min(100, (effHz / 30) * 100));

  document.getElementById("wire-count-text").textContent = `${frame.wire_count || 0} 图元`;

  const protoEl = document.getElementById("proto-status");
  if (slots > maxSlots) {
    protoEl.style.color = "var(--danger)";
    protoEl.textContent = `⚠ 超出远端槽位上限：${slots} / ${maxSlots}`;
  } else if (lambda < 0.6) {
    protoEl.style.color = "var(--warn)";
    protoEl.textContent = `⚠ 基地严重受损 (λ=${lambda.toFixed(2)})：装饰动效自动瞬切`;
  } else {
    protoEl.style.color = "var(--ok)";
    protoEl.textContent = `✓ 符合 2027 0x0301 上限（${Math.round(effHz * 7)} 图元/s）`;
  }
}

// RoboMaster referee client renders native numbers with a squared 7-segment digital-tube font.
// Segment bitmask: a=top(1), b=top-right(2), c=bot-right(4), d=bot(8), e=bot-left(16), f=top-left(32), g=mid(64)
const SEG7_MASK = {
  "0": 0x3f,
  "1": 0x06,
  "2": 0x5b,
  "3": 0x4f,
  "4": 0x66,
  "5": 0x6d,
  "6": 0x7d,
  "7": 0x07,
  "8": 0x7f,
  "9": 0x6f,
  "-": 0x40,
};

function drawDigitalText(ctx, text, x, y, fontSize, strokeWidth) {
  const h = Math.max(8, fontSize || 18);
  const w = h * 0.56;
  const adv = h * 0.78;
  const halfH = h * 0.5;
  const sw = Math.max(1, strokeWidth || 2);
  let cx = x;

  ctx.save();
  ctx.lineWidth = sw;
  ctx.lineCap = "square";
  ctx.lineJoin = "miter";

  for (const ch of String(text)) {
    const mask = SEG7_MASK[ch];
    if (mask !== undefined) {
      ctx.beginPath();
      if (mask & 0x01) { ctx.moveTo(cx, y); ctx.lineTo(cx + w, y); }
      if (mask & 0x02) { ctx.moveTo(cx + w, y); ctx.lineTo(cx + w, y + halfH); }
      if (mask & 0x04) { ctx.moveTo(cx + w, y + halfH); ctx.lineTo(cx + w, y + h); }
      if (mask & 0x08) { ctx.moveTo(cx, y + h); ctx.lineTo(cx + w, y + h); }
      if (mask & 0x10) { ctx.moveTo(cx, y + halfH); ctx.lineTo(cx, y + h); }
      if (mask & 0x20) { ctx.moveTo(cx, y); ctx.lineTo(cx, y + halfH); }
      if (mask & 0x40) { ctx.moveTo(cx, y + halfH); ctx.lineTo(cx + w, y + halfH); }
      ctx.stroke();
      cx += adv;
    } else if (ch === ".") {
      const dot = Math.max(2, sw * 1.15);
      ctx.fillRect(cx, y + h - dot, dot, dot);
      cx += adv * 0.55;
    } else if (ch === " ") {
      cx += adv * 0.6;
    } else {
      ctx.font = `600 ${h}px "JetBrains Mono", monospace`;
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.fillText(ch, cx, y - h * 0.08);
      cx += adv;
    }
  }
  ctx.restore();
}

function drawWireShape(s) {
  if (!state.enabledLayers.has(s.layer) || s.w <= 0) return;
  const color = resolveColor(s.color);
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = Math.max(1, s.w);
  ctx.lineCap = "butt";

  const x = s.x;
  const y = toCanvasY(s.y);

  switch (s.type) {
    case 0: { // LINE
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(s.d, toCanvasY(s.e));
      ctx.stroke();
      break;
    }
    case 1: { // RECTANGLE
      const x2 = s.d;
      const y2 = toCanvasY(s.e);
      ctx.strokeRect(Math.min(x, x2), Math.min(y, y2), Math.abs(x2 - x), Math.abs(y2 - y));
      break;
    }
    case 2: { // CIRCLE
      ctx.beginPath();
      ctx.arc(x, y, Math.max(0.5, s.c), 0, Math.PI * 2);
      ctx.stroke();
      break;
    }
    case 3: { // ELLIPSE
      ctx.beginPath();
      ctx.ellipse(x, y, Math.max(0.5, s.d), Math.max(0.5, s.e), 0, 0, Math.PI * 2);
      ctx.stroke();
      break;
    }
    case 4: { // ARC (0 deg = 12 o'clock, clockwise)
      const startRad = rmDegToCanvasRad(s.a);
      const endRad = rmDegToCanvasRad(s.b);
      ctx.beginPath();
      ctx.ellipse(x, y, Math.max(0.5, s.d), Math.max(0.5, s.e), 0, startRad, endRad, false);
      ctx.stroke();
      break;
    }
    case 5: { // FLOAT (i32 / 1000)
      const str = (s.i32 / 1000).toFixed(3).replace(/\.?0+$/, "");
      drawDigitalText(ctx, str, x, y, s.a || 18, s.w || 2);
      break;
    }
    case 6: { // INTEGER
      drawDigitalText(ctx, String(s.i32), x, y, s.a || 18, s.w || 2);
      break;
    }
    case 7: { // TEXT
      drawDigitalText(ctx, s.text || "", x, y, s.a || 18, s.w || 2);
      break;
    }
    default:
      break;
  }
}

function applyLinkSim(frame, nowMs) {
  // Drain arrived delayed packets.
  while (state.inFlightQueue.length && state.inFlightQueue[0].at <= nowMs) {
    const pkt = state.inFlightQueue.shift();
    if (!pkt.dropped) {
      for (const s of pkt.shapes) state.displayedById.set(s.id, s);
    }
  }

  const lossRate = Number(document.getElementById("sim-loss").value) / 100;
  const latencyMs = Number(document.getElementById("sim-latency").value);
  const changed = [];
  for (const s of frame.shapes || []) {
    const prev = state.displayedById.get(s.id);
    if (!prev || JSON.stringify(prev) !== JSON.stringify(s)) changed.push(s);
  }
  if (changed.length > 0) {
    const pkts = Math.ceil(changed.length / 7);
    for (let i = 0; i < pkts; i++) {
      state.bytesWindow.push({ t: nowMs, bytes: 120 });
      state.inFlightQueue.push({
        at: nowMs + latencyMs,
        dropped: Math.random() < lossRate,
        shapes: changed.slice(i * 7, (i + 1) * 7),
      });
    }
  }
  return [...state.displayedById.values()];
}

async function pollCppFrame(nowMs) {
  if (state.fetching || !state.scene) return;
  state.fetching = true;
  try {
    const params = collectInputParams(nowMs);
    const resp = await fetch("/api/render", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(params),
    });
    const frame = await resp.json();
    if (params.scene !== state.scene) return;
    if (!resp.ok) {
      setStatus(`加载/编译失败：${frame.error || resp.status}`);
      return;
    }
    state.lastFrame = frame;
    updateMeters(frame, nowMs);
  } catch (err) {
    setStatus(`无法连接预览服务：${err.message}`);
  } finally {
    state.fetching = false;
  }
}

function drawLoop(nowMs) {
  const rect = canvas.parentElement.getBoundingClientRect();
  const tw = Math.max(1, Math.floor(rect.width * devicePixelRatio));
  const th = Math.max(1, Math.floor(rect.height * devicePixelRatio));
  if (canvas.width !== tw || canvas.height !== th) {
    canvas.width = tw;
    canvas.height = th;
  }

  pollCppFrame(nowMs);

  ctx.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
  ctx.clearRect(0, 0, rect.width, rect.height);
  ctx.save();
  ctx.translate(state.panX, state.panY);
  ctx.scale(state.zoom, state.zoom);

  ctx.fillStyle = "#080b11";
  ctx.fillRect(0, 0, 1920, 1080);

  if (state.bgImage) {
    ctx.save();
    ctx.globalAlpha = state.bgOpacity;
    ctx.drawImage(state.bgImage, 0, 0, 1920, 1080);
    ctx.restore();
  }

  if (state.showGrid) {
    ctx.strokeStyle = "rgba(148, 163, 184, 0.08)";
    ctx.lineWidth = 1;
    for (let x = 0; x <= 1920; x += 60) {
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, 1080); ctx.stroke();
    }
    for (let y = 0; y <= 1080; y += 60) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(1920, y); ctx.stroke();
    }
    ctx.strokeStyle = "rgba(56, 189, 248, 0.24)";
    ctx.setLineDash([6, 6]);
    ctx.beginPath();
    ctx.moveTo(960, 0); ctx.lineTo(960, 1080);
    ctx.moveTo(0, 540); ctx.lineTo(1920, 540);
    ctx.stroke();
    ctx.strokeStyle = "rgba(52, 211, 153, 0.16)";
    ctx.strokeRect(96, 54, 1728, 972);
    ctx.setLineDash([]);
  }

  ctx.strokeStyle = "#334155";
  ctx.lineWidth = 2;
  ctx.strokeRect(0, 0, 1920, 1080);

  if (state.lastFrame) {
    const shapes = state.simEnabled
      ? applyLinkSim(state.lastFrame, nowMs)
      : (state.lastFrame.shapes || []);
    const sorted = [...shapes].sort((a, b) => a.layer - b.layer);
    for (const s of sorted) drawWireShape(s);
  }

  ctx.restore();
  requestAnimationFrame(drawLoop);
}

function buildLayerGrid() {
  const grid = document.getElementById("layer-grid");
  for (let i = 0; i <= 9; i++) {
    const btn = document.createElement("button");
    btn.className = "layer-btn active";
    btn.textContent = `L${i}`;
    btn.addEventListener("click", () => {
      if (state.enabledLayers.has(i)) state.enabledLayers.delete(i);
      else state.enabledLayers.add(i);
      btn.classList.toggle("active", state.enabledLayers.has(i));
    });
    grid.appendChild(btn);
  }
}

async function refreshFileList(preserveCurrent = true) {
  const resp = await fetch("/api/scenes");
  const data = await resp.json();
  const sel = document.getElementById("scene-select");
  const prev = preserveCurrent ? state.scene : "";
  sel.innerHTML = "";
  for (const sc of data.scenes || []) {
    const opt = document.createElement("option");
    opt.value = sc.id;
    opt.textContent = sc.name;
    sel.appendChild(opt);
  }
  const available = (data.scenes || []).map((s) => s.id);
  if (prev && available.includes(prev)) {
    state.scene = prev;
  } else if (available.includes("infantry.cpp")) {
    state.scene = "infantry.cpp";
  } else if (available.length > 0) {
    state.scene = available[0];
  } else {
    state.scene = "";
  }
  sel.value = state.scene;
  setStatus(state.scene ? `已加载 ${state.scene}（首次切换将自动编译）` : "未在 referee/app/ui/ 下找到 UI .cpp 文件");
}

// 绑定 UI 控件
document.getElementById("scene-select").addEventListener("change", (e) => {
  state.scene = e.target.value;
  state.lastFrame = null;
  state.displayedById.clear();
  state.inFlightQueue = [];
  setStatus(`正在编译并加载 ${state.scene}...`);
});
document.getElementById("btn-refresh-files").addEventListener("click", () => refreshFileList(true));
document.getElementById("btn-team").addEventListener("click", (e) => {
  state.team = state.team === "red" ? "blue" : "red";
  e.target.textContent = `阵营：${state.team === "red" ? "红方" : "蓝方"}`;
});
document.getElementById("btn-grid").addEventListener("click", (e) => {
  state.showGrid = !state.showGrid;
  e.target.classList.toggle("active", state.showGrid);
});
document.getElementById("btn-bg-upload").addEventListener("click", () => document.getElementById("file-bg-upload").click());
document.getElementById("file-bg-upload").addEventListener("change", (e) => {
  const f = e.target.files[0];
  if (!f) return;
  const img = new Image();
  img.onload = () => { state.bgImage = img; setStatus(`已加载 FPV 底图：${f.name}`); };
  img.src = URL.createObjectURL(f);
});
document.getElementById("bg-opacity").addEventListener("input", (e) => { state.bgOpacity = Number(e.target.value) / 100; });
document.getElementById("btn-fit").addEventListener("click", fitViewport);
document.getElementById("btn-auto-demo").addEventListener("click", (e) => {
  state.autoDemo = !state.autoDemo;
  e.target.classList.toggle("active", state.autoDemo);
  e.target.textContent = state.autoDemo ? "停止自动演示" : "自动演示动效";
});
document.getElementById("sim-enable").addEventListener("change", (e) => {
  state.simEnabled = e.target.checked;
  state.displayedById.clear();
  state.inFlightQueue = [];
  const badge = document.getElementById("hud-mode");
  badge.classList.toggle("sim-live", state.simEnabled);
  badge.innerHTML = state.simEnabled
    ? `来源：<strong>真实 C++ + 丢包延迟仿真</strong>`
    : `来源：<strong>真实 C++ 0x0301 字节流</strong>`;
});

document.getElementById("btn-rebuild").addEventListener("click", async () => {
  if (!state.scene) return;
  setStatus(`正在重新编译 ${state.scene}...`);
  const resp = await fetch("/api/rebuild", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ scene: state.scene }),
  });
  const data = await resp.json();
  if (resp.ok && data.ok) {
    state.displayedById.clear();
    state.inFlightQueue = [];
    setStatus(`${state.scene} 编译成功，已热重启预览进程`);
  } else {
    setStatus(`编译失败：${data.error || "未知错误"}`);
    alert("C++ 编译失败：\n" + (data.error || "未知错误"));
  }
});

for (const [id, outId, fmt] of [
  ["in-chassis-deg", "val-chassis-deg", (v) => `${v}°`],
  ["in-chassis-yaw-rpm", "val-chassis-yaw-rpm", (v) => `${v} rpm`],
  ["in-chassis-pitch", "val-chassis-pitch", (v) => `${v}°`],
  ["in-chassis-roll", "val-chassis-roll", (v) => `${v}°`],
  ["in-gimbal-pitch", "val-gimbal-pitch", (v) => `${v}°`],
  ["in-gimbal-roll", "val-gimbal-roll", (v) => `${v}°`],
  ["in-leg-deg", "val-leg-deg", (v) => `${v}°`],
  ["in-cap-v", "val-cap-v", (v) => `${Number(v).toFixed(1)} V`],
  ["in-bat-v", "val-bat-v", (v) => `${Number(v).toFixed(1)} V`],
  ["in-buf-cap-v", "val-buf-cap-v", (v) => `${Number(v).toFixed(1)} V`],
  ["in-tof-m", "val-tof-m", (v) => `${Number(v).toFixed(1)} m`],
  ["in-power-w", "val-power-w", (v) => `${v} W`],
  ["in-friction-v", "val-friction-v", (v) => `${v}`],
  ["in-bullets", "val-bullets", (v) => `${v}`],
  ["sim-base-hp", "val-base-hp", (v) => `${v}`],
  ["sim-max-hz", "val-max-hz", (v) => `${v} Hz`],
  ["sim-loss", "val-loss", (v) => `${v}%`],
  ["sim-latency", "val-latency", (v) => `${v} ms`],
]) {
  document.getElementById(id).addEventListener("input", (e) => {
    document.getElementById(outId).textContent = fmt(e.target.value);
  });
}

// 画布缩放与平移
canvas.addEventListener("mousedown", (e) => {
  state.drag = { x: e.clientX, y: e.clientY, px: state.panX, py: state.panY };
});
window.addEventListener("mousemove", (e) => {
  const rm = screenToRm(e.clientX, e.clientY);
  document.getElementById("hud-cursor").textContent = `${Math.round(rm.x)}, ${Math.round(rm.y)}`;
  if (!state.drag) return;
  state.panX = state.drag.px + (e.clientX - state.drag.x);
  state.panY = state.drag.py + (e.clientY - state.drag.y);
});
window.addEventListener("mouseup", () => { state.drag = null; });
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const rect = canvas.getBoundingClientRect();
  const mx = e.clientX - rect.left;
  const my = e.clientY - rect.top;
  const next = Math.max(0.2, Math.min(3.0, state.zoom * (e.deltaY < 0 ? 1.12 : 0.89)));
  state.panX = mx - ((mx - state.panX) / state.zoom) * next;
  state.panY = my - ((my - state.panY) / state.zoom) * next;
  state.zoom = next;
  document.getElementById("hud-zoom").textContent = `${Math.round(state.zoom * 100)}%`;
}, { passive: false });
window.addEventListener("resize", fitViewport);

async function boot() {
  buildLayerGrid();
  await refreshFileList(false);
  fitViewport();
  requestAnimationFrame(drawLoop);
}

boot();
