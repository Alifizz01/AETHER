// Fixed-wing view for AETHER Studio. Same rules as app.js: no physics here, every number comes
// from /api/state (sim/fixedwing.py) and /api/sweep. Loaded before app.js, which calls into it
// when the server reports kind "fixed_wing".
"use strict";

let PLANE = false, sweep = null, lastSweep = 0, cloudX = [], groundX = 0, propPhase = 0;
const SLOW = 0.05;   // scenery and blades shown at 5 % of real speed so they stay readable

const SLIDERS_PLANE = [
  ["airspeed_ms", "Airspeed", 6, 28, 0.5, (v) => `${v.toFixed(1)} m/s`],
  ["climb_ms", "Climb rate", -2, 4, 0.1, (v) => `${v.toFixed(1)} m/s`],
  ["payload_kg", "Payload", 0, 1, 0.05, (v) => `${v.toFixed(2)} kg`],
  ["headwind_ms", "Headwind", -8, 12, 0.5, (v) => `${v.toFixed(1)} m/s`],
  ["altitude_m", "Altitude", 0, 4000, 50, (v) => `${v.toFixed(0)} m`],
  ["temp_c", "Air temperature", -20, 45, 1, (v) => `${v.toFixed(0)} degC`],
  ["cd0", "Parasite drag cd0", 0.02, 0.08, 0.001, (v) => v.toFixed(3)],
  ["oswald_e", "Oswald efficiency e", 0.6, 0.95, 0.01, (v) => v.toFixed(2)],
];

function setupPlane() {
  PLANE = true;
  SLIDERS.splice(0, SLIDERS.length, ...SLIDERS_PLANE);
  for (const k in PRESETS) delete PRESETS[k];
  Object.assign(PRESETS, { "Cruise 13 m/s": { airspeed_ms: 13, climb_ms: 0, headwind_ms: 0 },
    "Dash 22 m/s": { airspeed_ms: 22, climb_ms: 0 }, "Climb out": { airspeed_ms: 12, climb_ms: 2 },
    "Into the wind": { headwind_ms: 8 } });
  $("#rotorTitle").textContent = "Motor and propeller";
  $("#m1t").textContent = "J vs measured range";
  $("#attTitle").textContent = "Wing";
  $("#condSub").textContent = "the pilot holds airspeed, the throttle is computed";
  $("#windFromRow").hidden = true;
  $("#c2t").textContent = "Pack power vs airspeed [W], the dot is now";
  const best = (label, pick) => h("button", { class: "best", onclick: async () => {
    const sw = await (await fetch("/api/sweep")).json();
    const pts = sw.points.filter((p) => p.p_pack_in != null && p.v >= 1.2 * sw.v_stall_ms);   // keep the stall margin
    if (!pts.length) return;
    const v = pick(pts).v;
    await post("/api/controls", { airspeed_ms: +v.toFixed(1) }); syncControls({ airspeed_ms: +v.toFixed(1) });
  } }, label);
  $("#presets").before(h("div", { class: "presets" },
    best("Best endurance", (p) => p.reduce((a, b) => (b.p_pack_in < a.p_pack_in ? b : a))),
    best("Best range", (p) => { const w = S.controls.headwind_ms;          // min energy per ground metre
      return p.filter((x) => x.v > w + 0.5).reduce((a, b) => (b.p_pack_in / (b.v - w) < a.p_pack_in / (a.v - w) ? b : a)); })));
}

function updatePlane() {
  const st = S, r = st.rec, v = st.vehicle, c = st.controls;
  markSeg("#rotors", "plane");
  $("#vehicle").textContent = `${v.title} · ${v.pack} · ${v.propeller}`;
  $("#packName").textContent = v.pack;
  const pill = $("#statusPill"), label = st.paused ? "PAUSED" : st.status;
  pill.textContent = label; pill.className = `pill ${{ CRUISING: "flying", PAUSED: "paused" }[label] || "landed"}`;
  $("#clock").textContent = `t = ${mmss(st.t)}`;
  syncControlsOnce(c);
  $("#banner").hidden = !st.reason; $("#banner").textContent = st.reason;
  if (!r || r.rpm == null) return;
  $("#socFill").style.width = `${r.soc * 100}%`;
  $("#socPct").textContent = `${(r.soc * 100).toFixed(1)} %`;
  $("#battery").replaceChildren(...kv([
    ["Bus voltage (under load)", `${f1(r.u_dc, 2)} V`], ["Pack current", `${f1(r.i_pack, 1)} A`],
    ["Endurance at this load", mmss(r.endurance_left_s)],
    ["Range at this load", r.range_left_km == null ? "-" : `${f1(r.range_left_km, 1)} km`],
  ]));
  dutyGauge(r.duty);
  $("#rotor").replaceChildren(...kv([
    ["Speed", `${Math.round(r.rpm)} rpm`], ["Thrust", `${f1(r.thrust_n, 2)} N`],
    ["Advance ratio J", f1(r.advance_ratio, 2)], ["Propeller efficiency", `${f1(r.eta_prop * 100, 0)} %`],
  ]));
  const fj = r.advance_ratio / v.j_max;
  $("#thrustBar").style.width = `${Math.min(100, fj * 100)}%`;
  $("#thrustBar").style.background = r.j_in_data ? "#3DD68C" : "#FF6B66";
  $("#thrustMark").style.left = "100%"; $("#thrustMark").title = "last measured J (UIUC data)";
  $("#thrustTxt").textContent = `${f1(r.advance_ratio, 2)} / ${f1(v.j_max, 2)}`;
  $("#tipBar").style.width = `${Math.min(100, (r.tip_speed / v.tip_speed_max) * 100)}%`;
  $("#tipTxt").textContent = `${f1(r.tip_speed, 0)} / ${v.tip_speed_max} m/s`;
  const parts = [["Thrust power (T V)", r.p_useful, "#3DD68C"], ["Propeller loss", r.p_shaft - r.p_useful, "#6EC1FF"],
                 ["Motor loss", r.p_motor_loss, "#F2B04B"], ["ESC loss", r.p_esc_loss, "#C792EA"], ["Pack loss", r.p_pack_loss, "#FF6B66"]];
  $("#flowBar").replaceChildren(...parts.map(([n, w, col]) => h("div", { title: `${n}: ${f1(w, 1)} W`, style: `width:${(w / r.p_pack_in) * 100}%;background:${col}` })));
  $("#flow").replaceChildren(...kv([["Drawn from the cells", `${f1(r.p_pack_in, 1)} W`], ...parts.map(([n, w]) => [n, `${f1(w, 1)} W`]),
    ["Pack to thrust power", `${f1(r.eta_overall * 100, 1)} %`]]));
  $("#attitude").replaceChildren(...kv([
    ["Angle of attack", `${f1(r.alpha_deg, 1)} deg`], ["Lift coefficient CL", f1(r.cl, 2)],
    ["Lift / drag", f1(r.l_over_d, 1)], ["Drag: parasite + induced", `${f1(r.drag_parasite_n, 2)} + ${f1(r.drag_induced_n, 2)} N`],
    ["Stall speed", `${f1(r.v_stall_ms, 1)} m/s`], ["Ground speed", `${f1(r.ground_speed_ms, 1)} m/s`],
    ["All-up mass", `${f1(r.mass_kg, 3)} kg`], ["Air density", `${f1(r.rho, 3)} kg/m3`],
  ]));
  $("#warnCard").hidden = !r.warnings.length;
  $("#warnings").replaceChildren(...r.warnings.map((w) => h("li", {}, w)));
  $("#windCard").innerHTML = `airspeed <b>${f1(r.airspeed_ms, 1)}</b> m/s<br><span style="color:#8B96A5">ground ${f1(r.ground_speed_ms, 1)} m/s · ` +
    `${c.headwind_ms >= 0 ? "headwind" : "tailwind"} ${f1(Math.abs(c.headwind_ms), 1)} m/s</span>`;
}

async function updatePlanePlots() {
  const hst = S.history;
  if (!hst.length) return;
  if (performance.now() - lastSweep > 2500) {
    lastSweep = performance.now();
    try { sweep = await (await fetch("/api/sweep")).json(); } catch (e) { /* keep the last one */ }
  }
  const t = hst.map((x) => x.t);
  const d1 = [t, hst.map((x) => x.soc * 100), hst.map((x) => x.u_dc)];
  if (!plots) {
    const w = $("#c1").clientWidth, axis = { stroke: "#8B96A5", grid: { stroke: "#1F2832" } };
    plots = [
      new uPlot({ width: w, height: 170, scales: { x: { time: false }, "%": { auto: true }, V: { auto: true } },
        axes: [{ ...axis, label: "time [s]" }, { ...axis, scale: "%" }, { ...axis, scale: "V", side: 1, grid: { show: false } }],
        series: [{ label: "t" }, { label: "SOC %", stroke: "#3DD68C", scale: "%" }, { label: "U V", stroke: "#6EC1FF", scale: "V" }],
        legend: { live: false } }, null, $("#c1")),
      new uPlot({ width: w, height: 170, scales: { x: { time: false }, W: { auto: true } },
        axes: [{ ...axis, label: "airspeed [m/s]" }, { ...axis, scale: "W" }],
        series: [{ label: "v" }, { label: "from pack", stroke: "#FF6B66", scale: "W", width: 2, spanGaps: true },
                 { label: "T V (useful)", stroke: "#3DD68C", scale: "W", dash: [5, 4], spanGaps: true },
                 { label: "now", stroke: "#E6EAF0", scale: "W", width: 0, points: { size: 10, fill: "#E6EAF0" } }],
        legend: { live: false } }, null, $("#c2")),
    ];
  }
  plots[0].setData(d1);
  if (sweep && S.rec && S.rec.rpm != null) {
    const pts = sweep.points, r = S.rec;
    const xs = pts.map((p) => p.v).concat([r.airspeed_ms]);
    const order = xs.map((_, i) => i).sort((a, b) => xs[a] - xs[b]);
    const col = (f) => order.map((i) => (i < pts.length ? f(pts[i]) : null));
    plots[1].setData([order.map((i) => xs[i]), col((p) => p.p_pack_in), col((p) => p.p_drag),
      order.map((i) => (i === pts.length ? r.p_pack_in : null))]);
  }
}

function drawPlaneScene(now) {
  const cv = $("#scene"), g = cv.getContext("2d");
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== W * dpr) { cv.width = W * dpr; cv.height = H * dpr; }
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const dt = Math.min(0.05, (now - lastFrame) / 1000); lastFrame = now;
  const r = S && S.rec, ok = r && r.rpm != null && S.status === "CRUISING";
  const sc = W / 1300, pxm = 470 * sc;                         // px per metre at the aircraft
  // sky and a ground far below that scrolls at GROUND speed; clouds ride the air, so AIRspeed
  const sky = g.createLinearGradient(0, 0, 0, H);
  sky.addColorStop(0, "#0D1A2B"); sky.addColorStop(0.75, "#1A2D44"); sky.addColorStop(1, "#22364c");
  g.fillStyle = sky; g.fillRect(0, 0, W, H);
  const gs = r ? (r.ground_speed_ms || 0) : 0, as = r ? r.airspeed_ms : 0;
  groundX = (groundX + gs * pxm * SLOW * dt * 0.25) % 80;
  const gy = H * 0.86;
  g.fillStyle = "#132019"; g.fillRect(0, gy, W, H - gy);
  g.strokeStyle = "rgba(255,255,255,.07)"; g.lineWidth = 1;
  for (let x = -groundX; x < W; x += 80) { g.beginPath(); g.moveTo(x, gy); g.lineTo(x - 40, H); g.stroke(); }
  if (cloudX.length === 0) for (let i = 0; i < 7; i++) cloudX.push({ x: Math.random() * W, y: 30 + Math.random() * H * 0.5, s: 0.6 + Math.random() });
  g.fillStyle = "rgba(200,215,230,.07)";
  for (const c of cloudX) {
    c.x -= as * pxm * SLOW * dt * 0.6 / c.s; if (c.x < -200) c.x = W + 200;
    for (const [dx, dy, rr] of [[0, 0, 34], [40, 6, 26], [-38, 8, 24], [18, -14, 24]]) {
      g.beginPath(); g.arc(c.x + dx * c.s, c.y + dy * c.s, rr * c.s, 0, 7); g.fill();
    }
  }
  const want = Math.round(Math.min(90, as * 4));                  // air streaks at airspeed
  while (particles.length < want) particles.push({ x: Math.random() * W, y: Math.random() * gy * 0.95, l: 20 + Math.random() * 50 });
  particles.length = Math.min(particles.length, want);
  g.lineWidth = 1.3; g.strokeStyle = "rgba(110,193,255,0.22)";
  for (const p of particles) {
    p.x -= as * pxm * SLOW * dt * (0.7 + p.l / 120); if (p.x < -60) p.x = W + 60;
    g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(p.x + p.l * sc * (0.4 + as / 25), p.y); g.stroke();
  }
  g.fillStyle = "#8B96A5"; g.font = "12px Consolas, monospace";
  g.fillText(`motion shown at ${SLOW * 100} % of real speed · air ${r && r.rho ? r.rho.toFixed(3) : "-"} kg/m3`, 14, H - 12);
  // the aircraft, pitched by the computed angle of attack (flight path horizontal) plus climb angle
  const cx = W * 0.5, cy = H * 0.45;
  const alpha = r && r.alpha_deg != null ? r.alpha_deg : 0, gam = r && r.gamma_deg ? r.gamma_deg : 0;
  if (ok) propPhase += (r.rpm / 60) * dt * SLOW;
  g.save(); g.translate(cx, cy); g.rotate((-(alpha + gam) * Math.PI) / 180);
  drawPlane(g, sc, !!ok, propPhase);
  g.restore();
  if (ok && $("#showForces").checked) {
    const big = Math.max(r.lift_n, r.weight_n, 1e-6), k = (H * 0.28) / big;
    const ga = (gam * Math.PI) / 180;
    const L = r.lift_n * k, Wt = r.weight_n * k, D = Math.max(r.drag_n * k * 4, 0), T = r.thrust_n * k * 4;
    arrow(g, cx, cy, cx - Math.sin(ga) * L, cy - Math.cos(ga) * L, "#3DD68C", `L ${r.lift_n.toFixed(2)} N`, 1, cx + 14, cy - L + 14);
    arrow(g, cx, cy, cx, cy + Wt, "#FF6B66", `W ${r.weight_n.toFixed(2)} N`, 1, cx + 14, cy + Wt - 4);
    arrow(g, cx + 250 * sc, cy, cx + 250 * sc + Math.cos(ga) * T, cy - Math.sin(ga) * T, "#6EC1FF", `T ${r.thrust_n.toFixed(2)} N`, 1, cx + 250 * sc + T - 30, cy - 22);
    arrow(g, cx - 120 * sc, cy + 40 * sc, cx - 120 * sc - Math.cos(ga) * D, cy + 40 * sc + Math.sin(ga) * D, "#F2B04B", `D ${r.drag_n.toFixed(2)} N`, 1, cx - 120 * sc - D - 20, cy + 40 * sc + 26);
    g.fillStyle = "#8B96A5"; g.font = "12px Consolas, monospace";
    g.fillText("T and D drawn 4x longer than L and W, same scale between them", cx - 210, H * 0.8);
  }
}
