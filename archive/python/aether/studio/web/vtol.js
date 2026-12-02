// Quadplane mission view for AETHER Studio. No physics here: every number comes from /api/state
// (sim/vtol.py). Loaded before app.js, which calls into it when the server reports kind "vtol".
"use strict";

let VTOL = false, liftPhase = 0, fwdPhase = 0, vtolX = 0;
const PHASE_COL = { CLIMB: "#6EC1FF", TRANSITION: "#C792EA", CRUISE: "#3DD68C", "BACK-TRANSITION": "#C792EA", DESCENT: "#F2B04B" };

const SLIDERS_VTOL = [
  ["altitude_m", "Cruise altitude", 10, 120, 5, (v) => `${v.toFixed(0)} m`],
  ["cruise_speed_ms", "Cruise airspeed", 11, 24, 0.5, (v) => `${v.toFixed(1)} m/s`],
  ["cruise_km", "Cruise distance", 0.2, 10, 0.1, (v) => `${v.toFixed(1)} km`],
  ["climb_ms", "Climb rate", 0.5, 4, 0.1, (v) => `${v.toFixed(1)} m/s`],
  ["descent_ms", "Descent rate", 0.5, 3, 0.1, (v) => `${v.toFixed(1)} m/s`],
  ["transition_cl", "Transition CL", 0.4, 1.0, 0.05, (v) => v.toFixed(2)],
  ["transition_accel_ms2", "Transition accel", 0.5, 4, 0.1, (v) => `${v.toFixed(1)} m/s2`],
  ["back_decel_ms2", "Back-transition decel", 0.5, 4, 0.1, (v) => `${v.toFixed(1)} m/s2`],
  ["payload_kg", "Payload", 0, 1.5, 0.05, (v) => `${v.toFixed(2)} kg`],
  ["headwind_ms", "Headwind", -8, 10, 0.5, (v) => `${v.toFixed(1)} m/s`],
  ["temp_c", "Air temperature", -20, 45, 1, (v) => `${v.toFixed(0)} degC`],
];

function setupVtol() {
  VTOL = true;
  SLIDERS.splice(0, SLIDERS.length, ...SLIDERS_VTOL);
  for (const k in PRESETS) delete PRESETS[k];
  Object.assign(PRESETS, { "Short hop 0.5 km": { cruise_km: 0.5, payload_kg: 0 }, "Survey 6 km": { cruise_km: 6, payload_kg: 0 },
    "Heavy delivery": { cruise_km: 3, payload_kg: 1.0 }, "Into the wind": { headwind_ms: 8 } });
  $("#rotorTitle").textContent = "Lift rotors (x4) and cruise motor";
  $("#m1t").textContent = "Weight on the wing";
  $("#m2t").textContent = "Cruise leg done";
  $("#attTitle").textContent = "Mission energy, by phase";
  $("#condSub").textContent = "set the mission, then fly it";
  $("#windFromRow").hidden = true;
  $("#showForces").parentElement.hidden = true;
  $("#c1t").textContent = "Pack power [W]: lift rotors and cruise motor";
  $("#c2t").textContent = "Altitude [m] and airspeed [m/s]";
  $("#reset").textContent = "Reset mission";
  $("#presets").before(h("div", { class: "presets" },
    h("button", { class: "primary", onclick: () => post("/api/launch") }, "Fly mission")));
}

function updateVtol() {
  const st = S, r = st.rec, v = st.vehicle, c = st.controls;
  markSeg("#rotors", "vtol");
  $("#vehicle").textContent = `${v.title} · ${v.pack}`;
  $("#packName").textContent = v.pack;
  const pill = $("#statusPill"), label = st.paused ? "PAUSED" : st.status;
  pill.textContent = label;
  pill.className = `pill ${label === "FAILED" ? "landed" : label === "PAUSED" ? "paused" : "flying"}`;
  $("#clock").textContent = `t = ${mmss(st.t)}`;
  syncControlsOnce(c);
  $("#banner").hidden = !st.reason; $("#banner").textContent = st.reason;
  $("#windCard").innerHTML = `<b>${st.phase}</b><br><span style="color:#8B96A5">alt ${f1(r ? r.altitude_m : 0, 1)} m · ` +
    `airspeed ${f1(r ? r.airspeed_ms : 0, 1)} m/s</span>`;
  if (!r) {
    $("#battery").replaceChildren(...kv([["Ready", "press Fly mission"]]));
    $("#thrustBar").style.width = "0%"; $("#tipBar").style.width = "0%";
    return;
  }
  $("#socFill").style.width = `${r.soc * 100}%`;
  $("#socPct").textContent = `${(r.soc * 100).toFixed(1)} %`;
  const used = Object.values(r.energy_wh).reduce((a, b) => a + b, 0);
  $("#battery").replaceChildren(...kv([
    ["Bus voltage (under load)", `${f1(r.u_dc, 2)} V`], ["Pack current", `${f1(r.i_pack, 1)} A`],
    ["Energy used", `${f1(used, 2)} Wh`], ["All-up mass", `${f1(r.mass_kg, 3)} kg`],
  ]));
  dutyGauge(r.duty_lift > 0 ? r.duty_lift : r.duty_fwd);
  $("#rotor").replaceChildren(...kv([
    ["Lift rotors", r.duty_lift > 0 ? `${Math.round(r.rpm_lift)} rpm, ${f1(r.duty_lift * 100, 0)} %` : "stopped"],
    ["Cruise motor", r.duty_fwd > 0 ? `${Math.round(r.rpm_fwd)} rpm, ${f1(r.duty_fwd * 100, 0)} %` : "off"],
    ["Rotor thrust (all 4)", `${f1(r.rotor_thrust_n, 1)} N`], ["Cruise thrust", `${f1(r.thrust_fwd_n, 2)} N`],
  ]));
  const share = r.weight_n > 0 ? r.wing_lift_n / r.weight_n : 0;
  $("#thrustBar").style.width = `${Math.min(100, share * 100)}%`;
  $("#thrustBar").style.background = "#3DD68C";
  $("#thrustMark").style.left = "100%"; $("#thrustMark").title = "wing carries all the weight";
  $("#thrustTxt").textContent = `${Math.round(share * 100)} % wing`;
  const done = Math.min(1, r.cruise_done_km / c.cruise_km);
  $("#tipBar").style.width = `${done * 100}%`;
  $("#tipTxt").textContent = `${f1(r.cruise_done_km, 2)} / ${f1(c.cruise_km, 1)} km`;
  const parts = [["Lift rotors", r.p_lift, "#6EC1FF"], ["Cruise motor", r.p_fwd, "#3DD68C"]];
  $("#flowBar").replaceChildren(...parts.map(([n, w, col]) => h("div", { title: `${n}: ${f1(w, 1)} W`, style: `width:${r.p_pack_in ? (w / r.p_pack_in) * 100 : 0}%;background:${col}` })));
  $("#flow").replaceChildren(...kv([["Drawn from the cells", `${f1(r.p_pack_in, 1)} W`], ...parts.map(([n, w]) => [n, `${f1(w, 1)} W`]),
    ["Climb power W*vz (not in chain)", r.p_climb_ideal ? `${f1(r.p_climb_ideal, 1)} W` : "-"]]));
  const tot = used || 1;
  $("#attitude").replaceChildren(...Object.entries(r.energy_wh).flatMap(([p, e]) => [
    h("span", { style: `color:${PHASE_COL[p]}` }, p.toLowerCase()),
    h("b", {}, `${f1(r.seconds[p], 0)} s · ${f1(e, 2)} Wh · ${f1((100 * e) / tot, 0)} %`)]));
  $("#warnCard").hidden = !r.warnings.length;
  $("#warnings").replaceChildren(...r.warnings.map((w) => h("li", {}, w)));
}

function updateVtolPlots() {
  const hst = S.history;
  if (!hst.length) return;
  const t = hst.map((x) => x.t);
  if (!plots) {
    const w = $("#c1").clientWidth, axis = { stroke: "#8B96A5", grid: { stroke: "#1F2832" } };
    const mk = (el, series, scales, axes) => new uPlot({ width: w, height: 170, scales: { x: { time: false }, ...scales },
      axes: [{ ...axis, label: "time [s]" }, ...axes], series: [{ label: "t" }, ...series], legend: { live: false } }, null, el);
    plots = [
      mk($("#c1"), [{ label: "lift rotors W", stroke: "#6EC1FF", fill: "rgba(110,193,255,.15)", scale: "W" },
                    { label: "cruise motor W", stroke: "#3DD68C", fill: "rgba(61,214,140,.15)", scale: "W" }],
         { W: { auto: true } }, [{ ...axis, scale: "W" }]),
      mk($("#c2"), [{ label: "altitude m", stroke: "#F2B04B", scale: "m" }, { label: "airspeed m/s", stroke: "#C792EA", scale: "v" }],
         { m: { auto: true }, v: { auto: true } }, [{ ...axis, scale: "m" }, { ...axis, scale: "v", side: 1, grid: { show: false } }]),
    ];
  }
  plots[0].setData([t, hst.map((x) => x.p_lift), hst.map((x) => x.p_fwd)]);
  plots[1].setData([t, hst.map((x) => x.altitude_m), hst.map((x) => x.airspeed_ms)]);
}

function drawVtolScene(now) {
  const cv = $("#scene"), g = cv.getContext("2d");
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== W * dpr) { cv.width = W * dpr; cv.height = H * dpr; }
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const dt = Math.min(0.05, (now - lastFrame) / 1000); lastFrame = now;
  const r = S && S.rec, c = S && S.controls;
  const sc = (W / 1300) * 0.8, pxm = 470 * sc;
  const sky = g.createLinearGradient(0, 0, 0, H);
  sky.addColorStop(0, "#0D1A2B"); sky.addColorStop(1, "#1d3148");
  g.fillStyle = sky; g.fillRect(0, 0, W, H);
  const gy = H * 0.86, as = r ? r.airspeed_ms : 0;
  vtolX = (vtolX + as * pxm * SLOW * dt * 0.25) % 80;
  g.fillStyle = "#132019"; g.fillRect(0, gy, W, H - gy);
  g.strokeStyle = "rgba(255,255,255,.07)"; g.lineWidth = 1;
  for (let x = -vtolX; x < W; x += 80) { g.beginPath(); g.moveTo(x, gy); g.lineTo(x - 40, H); g.stroke(); }
  g.fillStyle = "#2a3644"; g.fillRect(W * 0.5 - 90 * sc, gy - 4, 180 * sc, 6);                 // the pad
  const want = Math.round(Math.min(90, as * 4));
  while (particles.length < want) particles.push({ x: Math.random() * W, y: Math.random() * gy * 0.95, l: 20 + Math.random() * 50 });
  particles.length = Math.min(particles.length, want);
  g.lineWidth = 1.3; g.strokeStyle = "rgba(110,193,255,0.22)";
  for (const p of particles) {
    p.x -= as * pxm * SLOW * dt * (0.7 + p.l / 120); if (p.x < -60) p.x = W + 60;
    g.beginPath(); g.moveTo(p.x, p.y); g.lineTo(p.x + p.l * sc * (0.4 + as / 25), p.y); g.stroke();
  }
  // altitude: pad at the bottom, cruise altitude near the top (scale fits the chosen altitude)
  const top = c ? c.altitude_m : 40, alt = r ? r.altitude_m : 0;
  const cy = gy - 75 * sc - (alt / Math.max(top, 1)) * (gy - H * 0.3 - 75 * sc);
  g.strokeStyle = "rgba(255,255,255,.12)"; g.setLineDash([4, 6]);
  g.beginPath(); g.moveTo(40, H * 0.3); g.lineTo(W - 40, H * 0.3); g.stroke(); g.setLineDash([]);
  g.fillStyle = "#8B96A5"; g.font = "12px Consolas, monospace";
  g.fillText(`cruise altitude ${Math.round(top)} m`, 44, H * 0.3 - 6);
  g.fillText(`motion shown at ${SLOW * 100} % of real speed`, 14, H - 12);
  const liftOn = r && r.duty_lift > 0, fwdOn = r && r.duty_fwd > 0;
  if (liftOn) liftPhase += (r.rpm_lift / 60) * dt * SLOW * 0.4;
  if (fwdOn) fwdPhase += (r.rpm_fwd / 60) * dt * SLOW;
  const pitch = r && r.alpha_deg != null && r.phase !== "BACK-TRANSITION" ? r.alpha_deg : 0;
  g.save(); g.translate(W * 0.5, cy); g.rotate((-pitch * Math.PI) / 180);
  drawQuadplane(g, sc, !!liftOn, liftPhase, !!fwdOn, fwdPhase);
  g.restore();
  // weight split, as two arrows: wing lift and rotor lift
  if (r && r.weight_n) {
    const k = (H * 0.2) / r.weight_n;
    if (r.wing_lift_n > 0.05) arrow(g, W * 0.5 - 20, cy - 30 * sc, W * 0.5 - 20, cy - 30 * sc - r.wing_lift_n * k, "#3DD68C", `wing ${r.wing_lift_n.toFixed(1)} N`, 1, W * 0.5 - 130, cy - 40 * sc - r.wing_lift_n * k);
    if (r.rotor_thrust_n > 0.05) arrow(g, W * 0.5 + 20, cy - 30 * sc, W * 0.5 + 20, cy - 30 * sc - r.rotor_thrust_n * k, "#6EC1FF", `rotors ${r.rotor_thrust_n.toFixed(1)} N`, 1, W * 0.5 + 30, cy - 40 * sc - r.rotor_thrust_n * k);
  }
}
