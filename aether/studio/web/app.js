// AETHER Studio view. Polls /api/state and draws it. No physics here: every number shown
// comes from the server, which runs the AETHER chain (aether/sim/flight.py).
"use strict";

const $ = (s) => document.querySelector(s);
let S = null;              // latest state from the server
let shown = { tilt: 0, wind: 0 };   // smoothed for drawing only
let phase = 0, lastFrame = performance.now();
const particles = [];
let plots = null, lastPlot = 0;

const SLIDERS = [
  ["payload_kg", "Payload", 0, 2.5, 0.05, (v) => `${v.toFixed(2)} kg`],
  ["dry_mass_kg", "Airframe (dry)", 0.3, 1.5, 0.01, (v) => `${v.toFixed(2)} kg`],
  ["wind_ms", "Mean wind", 0, 20, 0.5, (v) => `${v.toFixed(1)} m/s`],
  ["gust", "Gusts", 0, 1, 0.05, (v) => `+-${Math.round(v * 100)} %`],
  ["altitude_m", "Altitude", 0, 4000, 50, (v) => `${v.toFixed(0)} m`],
  ["temp_c", "Air temperature", -20, 45, 1, (v) => `${v.toFixed(0)} degC`],
  ["cda_m2", "Drag area CdA", 0.005, 0.1, 0.001, (v) => `${v.toFixed(3)} m2`],
];
const PRESETS = {
  "Calm hover": { wind_ms: 0, gust: 0, payload_kg: 0, altitude_m: 0, temp_c: 15 },
  "Windy survey": { wind_ms: 10, gust: 0.35, payload_kg: 0.2, altitude_m: 0, temp_c: 15 },
  "Storm": { wind_ms: 18, gust: 0.5, payload_kg: 0, altitude_m: 0, temp_c: 10 },
  "Hot and high": { wind_ms: 4, gust: 0.2, payload_kg: 0, altitude_m: 3500, temp_c: 35 },
  "Heavy payload": { wind_ms: 3, gust: 0.1, payload_kg: 1.8, altitude_m: 0, temp_c: 15 },
};

// ------------------------------------------------------------------ helpers
function h(tag, attrs = {}, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") el.className = v; else if (k.startsWith("on")) el.addEventListener(k.slice(2), v); else el.setAttribute(k, v);
  }
  for (const c of kids.flat()) if (c != null) el.append(c);
  return el;
}
const f1 = (v, d = 1) => (v == null ? "-" : Number(v).toFixed(d));
const mmss = (s) => (s == null ? "-" : `${Math.floor(s / 60)} min ${String(Math.floor(s % 60)).padStart(2, "0")} s`);
const kv = (rows) => rows.flatMap(([k, v]) => [h("span", {}, k), h("b", {}, v)]);
async function post(path, body = {}) {
  await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
}

// ------------------------------------------------------------------ controls
function buildControls() {
  const box = $("#sliders");
  for (const [key, label, min, max, step, fmt] of SLIDERS) {
    const out = h("b", { id: `v_${key}` });
    const input = h("input", { type: "range", min, max, step, id: `s_${key}` });
    input.addEventListener("input", () => { out.textContent = fmt(+input.value); sendControl(key, +input.value); });
    box.append(h("div", { class: "ctl" }, h("span", {}, label), input, out));
  }
  for (const [name, p] of Object.entries(PRESETS))
    $("#presets").append(h("button", { onclick: async () => { await post("/api/controls", p); syncControls(p); } }, name));
  $("#windFrom").addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) { post("/api/controls", { wind_from: b.dataset.v }); markSeg("#windFrom", b.dataset.v); } });
  $("#speed").addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) { post("/api/controls", { speed: +b.dataset.v }); markSeg("#speed", b.dataset.v); } });
  $("#pause").onclick = () => post("/api/pause", { paused: !(S && S.paused) });
  $("#reset").onclick = () => { post("/api/reset"); particles.length = 0; };
}
const pending = {};
let sendTimer = null;
function sendControl(k, v) { pending[k] = v; clearTimeout(sendTimer); sendTimer = setTimeout(() => { post("/api/controls", { ...pending }); for (const x in pending) delete pending[x]; }, 120); }
function markSeg(sel, v) { document.querySelectorAll(`${sel} button`).forEach((b) => b.classList.toggle("on", b.dataset.v == v)); }
function syncControls(c) {
  for (const [key, , , , , fmt] of SLIDERS) if (key in c) { $(`#s_${key}`).value = c[key]; $(`#v_${key}`).textContent = fmt(+c[key]); }
  if (c.wind_from) markSeg("#windFrom", c.wind_from);
  if (c.speed) markSeg("#speed", c.speed);
}

// ------------------------------------------------------------------ instruments
function dutyGauge(duty) {
  const a0 = Math.PI, a1 = Math.PI + Math.PI * Math.min(1, Math.max(0, duty));
  const p = (a) => `${60 + 48 * Math.cos(a)} ${66 + 48 * Math.sin(a)}`;
  const col = duty > 0.85 ? "#FF6B66" : duty > 0.6 ? "#F2B04B" : "#3DD68C";
  $("#dutyGauge").innerHTML = `<path d="M ${p(a0)} A 48 48 0 0 1 ${p(0)}" stroke="#26303B" stroke-width="9" fill="none" stroke-linecap="round"/>
    <path d="M ${p(a0)} A 48 48 0 0 1 ${p(a1)}" stroke="${col}" stroke-width="9" fill="none" stroke-linecap="round"/>
    <text x="60" y="58" text-anchor="middle" fill="#E6EAF0" font-family="Consolas, monospace" font-size="17">${(duty * 100).toFixed(1)}%</text>
    <text x="60" y="73" text-anchor="middle" fill="#8B96A5" font-size="9">duty</text>`;
}

function updateInstruments() {
  const st = S, r = st.rec, v = st.vehicle, c = st.controls;
  $("#vehicle").textContent = `${v.rotors} rotors · ${v.pack} · ${v.propeller}`;
  $("#packName").textContent = v.pack;
  $("#nRot").textContent = v.rotors;
  const pill = $("#statusPill");
  const label = st.paused ? "PAUSED" : st.status;
  pill.textContent = label; pill.className = `pill ${label.toLowerCase()}`;
  $("#clock").textContent = `t = ${mmss(st.t)}`;
  syncControlsOnce(c);
  const banner = $("#banner");
  banner.hidden = st.status === "FLYING";
  banner.textContent = st.reason ? `Landed: ${st.reason}` : "";
  if (!r) return;
  const soc = r.soc * 100;
  $("#socFill").style.width = `${soc}%`;
  $("#socPct").textContent = `${soc.toFixed(1)} %`;
  $("#battery").replaceChildren(...kv([
    ["Bus voltage (under load)", `${f1(r.u_dc, 2)} V`], ["Pack current", `${f1(r.i_pack, 1)} A`],
    ["Cell temperature", `${f1(r.cell_temp_c, 1)} degC`], ["Endurance at this load", mmss(r.endurance_left_s)],
  ]));
  dutyGauge(r.duty);
  $("#rotor").replaceChildren(...kv([
    ["Speed", `${Math.round(r.rpm)} rpm`], ["Thrust", `${f1(r.thrust_per_rotor_actual_n, 2)} N`],
    ["Phase current", `${f1(r.i_phase, 1)} A`], ["Figure of merit", f1(r.figure_of_merit, 2)],
  ]));
  const frac = r.thrust_per_rotor_actual_n / r.ceiling_per_rotor_n;
  $("#thrustBar").style.width = `${Math.min(100, frac * 100)}%`;
  $("#thrustBar").style.background = frac > 0.77 ? "#F2B04B" : "#3DD68C";
  $("#thrustMark").style.left = `${100 / 1.3}%`;
  $("#thrustMark").title = "1.3x headroom line";
  $("#thrustTxt").textContent = `${f1(r.headroom, 1)}x left`;
  const tipMax = v.tip_speed_max || 240;
  $("#tipBar").style.width = `${Math.min(100, (r.tip_speed / tipMax) * 100)}%`;
  $("#tipTxt").textContent = `${f1(r.tip_speed, 0)} / ${tipMax} m/s`;
  const parts = [["Shaft (useful)", r.p_shaft, "#3DD68C"], ["Motor loss", r.p_motor_loss, "#F2B04B"],
                 ["ESC loss", r.p_esc_loss, "#C792EA"], ["Pack loss", r.p_pack_loss, "#FF6B66"]];
  $("#flowBar").replaceChildren(...parts.map(([n, w, col]) => h("div", { title: `${n}: ${f1(w, 1)} W`, style: `width:${(w / r.p_pack_in) * 100}%;background:${col}` })));
  $("#flow").replaceChildren(...kv([["Drawn from the cells", `${f1(r.p_pack_in, 1)} W`], ...parts.map(([n, w]) => [n, `${f1(w, 1)} W`]),
    ["Pack to shaft efficiency", `${f1(r.eta_total * 100, 1)} %`]]));
  $("#attitude").replaceChildren(...kv([
    ["Tilt into the wind", `${f1(r.tilt_deg, 1)} deg`], ["Weight (m g)", `${f1(r.weight_n, 2)} N`],
    ["Drag", `${f1(r.drag_n, 2)} N`], ["Total thrust needed", `${f1(r.total_thrust_n, 2)} N`],
    ["All-up mass", `${f1(r.mass_kg, 3)} kg`], ["Air density", `${f1(r.rho, 3)} kg/m3`],
  ]));
  $("#warnCard").hidden = !r.warnings.length;
  $("#warnings").replaceChildren(...r.warnings.map((w) => h("li", {}, w)));
  $("#windCard").innerHTML = `${c.wind_from === "left" ? "&rarr;" : "&larr;"} wind <b>${f1(r.wind_ms, 1)}</b> m/s<br>` +
    `<span style="color:#8B96A5">mean ${f1(c.wind_ms, 1)} · gusts +-${Math.round(c.gust * 100)} %</span>`;
}
let controlsSynced = false;
function syncControlsOnce(c) { if (!controlsSynced) { syncControls(c); controlsSynced = true; } }

// ------------------------------------------------------------------ plots
function updatePlots() {
  const hst = S.history;
  if (!hst.length) return;
  const t = hst.map((x) => x.t);
  const d1 = [t, hst.map((x) => x.soc * 100), hst.map((x) => x.u_dc)];
  const d2 = [t, hst.map((x) => x.i_pack), hst.map((x) => x.tilt_deg), hst.map((x) => x.wind_ms)];
  if (!plots) {
    const w = $("#c1").clientWidth;
    const axis = { stroke: "#8B96A5", grid: { stroke: "#1F2832" } };
    const mk = (el, series, scales, axes) => new uPlot({ width: w, height: 170, scales: { x: { time: false }, ...scales },
      axes: [{ ...axis, label: "time [s]" }, ...axes], series: [{ label: "t" }, ...series], legend: { live: false } }, null, el);
    plots = [
      mk($("#c1"), [{ label: "SOC %", stroke: "#3DD68C", scale: "%" }, { label: "U V", stroke: "#6EC1FF", scale: "V" }],
         { "%": { auto: true }, V: { auto: true } }, [{ ...axis, scale: "%" }, { ...axis, scale: "V", side: 1, grid: { show: false } }]),
      mk($("#c2"), [{ label: "I A", stroke: "#FF6B66", scale: "A" }, { label: "tilt deg", stroke: "#F2B04B", scale: "x2" },
                    { label: "wind m/s", stroke: "#C792EA", scale: "x2" }],
         { A: { auto: true }, x2: { auto: true } }, [{ ...axis, scale: "A" }, { ...axis, scale: "x2", side: 1, grid: { show: false } }]),
    ];
  }
  plots[0].setData(d1);
  plots[1].setData(d2);
}

// ------------------------------------------------------------------ scene
function arrow(g, x0, y0, x1, y1, color, label, labelSide = 1, lx = null, ly = null) {
  const len = Math.hypot(x1 - x0, y1 - y0);
  if (len < 2) return;
  const a = Math.atan2(y1 - y0, x1 - x0), hd = Math.min(14, len * 0.4);
  g.strokeStyle = color; g.fillStyle = color; g.lineWidth = 3;
  g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1 - hd * Math.cos(a) * 0.8, y1 - hd * Math.sin(a) * 0.8); g.stroke();
  g.beginPath(); g.moveTo(x1, y1);
  g.lineTo(x1 - hd * Math.cos(a - 0.4), y1 - hd * Math.sin(a - 0.4));
  g.lineTo(x1 - hd * Math.cos(a + 0.4), y1 - hd * Math.sin(a + 0.4)); g.closePath(); g.fill();
  g.font = "600 14px Consolas, monospace";
  if (lx != null) { g.fillText(label, lx, ly); return; }
  g.fillText(label, x1 + 10 * labelSide * Math.abs(Math.cos(a + Math.PI / 2)) + 8, y1 + (y1 > y0 ? 16 : -6));
}

function drawScene(now) {
  const cv = $("#scene"), g = cv.getContext("2d");
  const dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== W * dpr) { cv.width = W * dpr; cv.height = H * dpr; }
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const dt = Math.min(0.05, (now - lastFrame) / 1000); lastFrame = now;
  const r = S && S.rec, c = S && S.controls;
  const flying = S && S.status === "FLYING" && r;
  const tilt = flying ? r.tilt_deg : 0, wind = r ? r.wind_ms : 0;
  shown.tilt = tilt;   // no smoothing: the drawn angle is exactly the model's, same as the label
  shown.wind += (wind - shown.wind) * Math.min(1, dt * 4);
  const dir = c && c.wind_from === "right" ? -1 : 1;
  const sc = W / 1300;

  // sky, a faint engineering grid, ground
  const alt = c ? c.altitude_m : 0;
  const sky = g.createLinearGradient(0, 0, 0, H);
  sky.addColorStop(0, alt > 2000 ? "#0A1424" : "#0D1A2B"); sky.addColorStop(1, "#18283A");
  g.fillStyle = sky; g.fillRect(0, 0, W, H);
  g.strokeStyle = "rgba(255,255,255,0.035)"; g.lineWidth = 1;
  for (let x = 0; x < W; x += 40 * sc * 1.5) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke(); }
  for (let y = 0; y < H; y += 40 * sc * 1.5) { g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
  const ground = H * 0.88;
  g.fillStyle = "#121A22"; g.fillRect(0, ground, W, H - ground);
  g.strokeStyle = "#3A4756"; g.lineWidth = 2; g.beginPath(); g.moveTo(0, ground); g.lineTo(W, ground); g.stroke();
  g.strokeStyle = "rgba(255,255,255,0.06)";
  for (let x = -H; x < W; x += 14) { g.beginPath(); g.moveTo(x, H); g.lineTo(x + (H - ground), ground); g.stroke(); }
  g.fillStyle = "#8B96A5"; g.font = "12px Consolas, monospace";
  g.fillText(`altitude ${Math.round(alt)} m  ·  air ${r ? r.rho.toFixed(3) : "-"} kg/m3`, 14, H - 12);

  // streamlines: speed and density follow the wind the model is using
  const want = Math.round(Math.min(90, shown.wind * 5));
  while (particles.length < want) particles.push({ x: Math.random() * W, y: Math.random() * ground * 0.95, l: 20 + Math.random() * 50 });
  particles.length = Math.min(particles.length, want);
  g.lineWidth = 1.4;
  for (const p of particles) {
    p.x += dir * shown.wind * 38 * sc * dt * (0.7 + p.l / 120);
    if (p.x > W + 60) p.x = -60; if (p.x < -60) p.x = W + 60;
    g.strokeStyle = "rgba(110,193,255,0.28)";
    g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(p.x - dir * p.l * sc * (0.4 + shown.wind / 20), p.y); g.stroke();
  }

  // the airframe, side view, rolled into the wind by the computed tilt
  const legH = 46 * sc;
  const cx = W * 0.5, cy = flying ? H * 0.44 : ground - legH - 18 * sc;
  const th = (shown.tilt * Math.PI) / 180;
  if (flying) phase += (r.rpm / 60) * dt * 0.9;   // shown slower than real so the blades stay readable
  g.save(); g.translate(cx, cy); g.rotate(-dir * th);
  const span = 210 * sc;
  g.strokeStyle = "#5C6B7C"; g.lineWidth = 7 * sc; g.lineCap = "round";
  g.beginPath(); g.moveTo(-span, 0); g.lineTo(span, 0); g.stroke();                      // arms
  g.lineWidth = 4 * sc;
  for (const s of [-1, 1]) { g.beginPath(); g.moveTo(s * 40 * sc, 14 * sc); g.lineTo(s * 70 * sc, 14 * sc + legH); g.stroke(); }
  g.fillStyle = "#2A3644"; g.strokeStyle = "#6EC1FF"; g.lineWidth = 1.5;
  g.beginPath(); g.roundRect(-70 * sc, -18 * sc, 140 * sc, 34 * sc, 9 * sc); g.fill(); g.stroke();           // body
  g.fillStyle = "#1E2833"; g.beginPath(); g.roundRect(-50 * sc, 16 * sc, 100 * sc, 20 * sc, 4 * sc); g.fill(); // pack
  g.fillStyle = "#8B96A5"; g.font = `${Math.round(11 * sc + 3)}px Consolas, monospace`; g.textAlign = "center";
  g.fillText(S ? S.vehicle.pack.split(" ")[0] : "", 0, 28 * sc + 2);
  g.fillStyle = flying ? "#3DD68C" : "#FF6B66"; g.beginPath(); g.arc(52 * sc, -4 * sc, 3.5 * sc, 0, 7); g.fill();
  for (const s of [-1, 1]) {
    const mx = s * span;
    g.fillStyle = "#3A4756"; g.fillRect(mx - 14 * sc, -24 * sc, 28 * sc, 24 * sc);                         // motor
    const rx = 118 * sc, ry = 7 * sc, my = -30 * sc;
    g.fillStyle = flying ? "rgba(110,193,255,0.13)" : "rgba(110,193,255,0.04)";
    g.beginPath(); g.ellipse(mx, my, rx, ry, 0, 0, 7); g.fill();                                          // rotor disc
    g.strokeStyle = "#C9D3DE"; g.lineWidth = 3 * sc;
    for (const k of [0, Math.PI / 2]) {
      const e = Math.cos(phase * 2 * Math.PI + k) * rx;
      g.beginPath(); g.moveTo(mx - e, my); g.lineTo(mx + e, my); g.stroke();
    }
    if (flying) { g.fillStyle = "#E6EAF0"; g.font = `600 ${Math.round(12 * sc + 4)}px Consolas, monospace`; g.fillText(`${Math.round(r.rpm)} rpm`, mx, my - 14 * sc); }
  }
  g.restore(); g.textAlign = "left";

  // free-body diagram, to scale, in the world frame
  if (flying && $("#showForces").checked) {
    const k = (H * 0.3) / Math.max(r.total_thrust_n, r.weight_n, 1e-6);
    const T = r.total_thrust_n * k, Wt = r.weight_n * k, D = r.drag_n * k;
    const tx = -dir * Math.sin(th) * T, ty = -Math.cos(th) * T;
    arrow(g, cx, cy, cx, cy + Wt, "#FF6B66", `W ${r.weight_n.toFixed(2)} N`);
    if (D > 2) arrow(g, cx, cy, cx + dir * D, cy, "#F2B04B", `D ${r.drag_n.toFixed(2)} N`, 1,
      cx + dir * Math.max(D, 60 * sc) + (dir > 0 ? 14 : -110), cy + 60 * sc);   // label clear of the body
    arrow(g, cx, cy, cx + tx, cy + ty, "#3DD68C", `T ${r.total_thrust_n.toFixed(2)} N`, -1);
    if (r.tilt_deg > 0.5) {
      g.strokeStyle = "rgba(230,234,240,0.6)"; g.lineWidth = 1.2; g.setLineDash([4, 4]);
      g.beginPath(); g.moveTo(cx, cy); g.lineTo(cx, cy - T * 0.75); g.stroke(); g.setLineDash([]);
      const a0 = -Math.PI / 2, a1 = a0 - dir * th;
      g.beginPath(); g.arc(cx, cy, T * 0.45, Math.min(a0, a1), Math.max(a0, a1)); g.stroke();
      g.fillStyle = "#E6EAF0"; g.font = "600 14px Consolas, monospace";
      g.fillText(`${r.tilt_deg.toFixed(1)} deg`, cx - dir * 40 - 30, cy - T * 0.5);
    }
  }
  requestAnimationFrame(drawScene);
}

// ------------------------------------------------------------------ loop
async function poll() {
  try {
    S = await (await fetch("/api/state")).json();
    updateInstruments();
    if (performance.now() - lastPlot > 800) { updatePlots(); lastPlot = performance.now(); }
  } catch (e) { $("#statusPill").textContent = "no server"; }
}
buildControls();
poll();
setInterval(poll, 250);
requestAnimationFrame(drawScene);
window.addEventListener("resize", () => { if (plots) plots.forEach((p) => p.setSize({ width: $("#c1").clientWidth, height: 170 })); });
