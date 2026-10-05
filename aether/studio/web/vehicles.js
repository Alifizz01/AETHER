// Side view of a multirotor in X layout, drawn from real proportions so it reads as the thing it
// is. Pure drawing: tilt, prop phase and rpm come from model values in app.js.
"use strict";

function lin(g, x0, y0, x1, y1, stops) {
  const gr = g.createLinearGradient(x0, y0, x1, y1);
  stops.forEach(([o, c]) => gr.addColorStop(o, c));
  return gr;
}
function line(g, pts, w, col, cap = "round") {
  g.strokeStyle = col; g.lineWidth = w; g.lineCap = cap; g.lineJoin = "round";
  g.beginPath(); g.moveTo(pts[0][0], pts[0][1]);
  for (const p of pts.slice(1)) g.lineTo(p[0], p[1]);
  g.stroke();
}

// Local frame: origin at the centre of mass, x right, y down, 1 unit = sc px.
// Arm i points at phi = pi/n + 2*pi*i/n (X layout). Seen from the side and a little above:
//   screen x = span * cos(phi + yaw),  depth d = sin(phi + yaw) (+1 nearest the viewer, -1 farthest)
//   nearer arms sit lower and slightly larger; far ones are drawn first, darker.
function drawMultirotor(g, sc, n, spinning, phase, rpmText) {
  const S = (v) => v * sc;
  const PROP = 112;                                         // 10 inch prop radius in drawing units
  const span = Math.max(205, (PROP / Math.sin(Math.PI / n)) * 1.08);   // frame grows so props clear
  const arms = [...Array(n)].map((_, i) => {
    const phi = Math.PI / n + (2 * Math.PI * i) / n + 0.35;   // + 20 deg yaw: an off-axis view, like a photo
    return { x: span * Math.cos(phi), d: Math.sin(phi), i };
  }).sort((a, b) => a.d - b.d);

  function rotor(x, y, k, shade, lift) {
    const c = (a, b) => (shade < 0.5 ? a : b);
    g.fillStyle = c("#2B3440", "#39434F");
    g.fillRect(S(x - 15 * k), S(y - 6 * k), S(30 * k), S(6 * k));
    g.fillStyle = lin(g, S(x - 16 * k), 0, S(x + 16 * k), 0, [[0, c("#3a4552", "#5d6b7a")], [0.45, c("#6c7a88", "#cfd8e2")], [1, c("#2c3540", "#46525f")]]);
    g.beginPath(); g.roundRect(S(x - 16 * k), S(y - 25 * k), S(32 * k), S(19 * k), S(3 * k)); g.fill();
    g.strokeStyle = "rgba(0,0,0,.35)"; g.lineWidth = 1;
    for (let j = -2; j <= 2; j++) { g.beginPath(); g.moveTo(S(x + j * 5 * k), S(y - 22 * k)); g.lineTo(S(x + j * 5 * k), S(y - 9 * k)); g.stroke(); }
    g.fillStyle = c("#55606c", "#AEB8C3");
    g.beginPath(); g.moveTo(S(x - 6 * k), S(y - 25 * k)); g.lineTo(S(x + 6 * k), S(y - 25 * k)); g.lineTo(S(x), S(y - 33 * k)); g.closePath(); g.fill();
    // prop: edge-on, a translucent disc while spinning plus a slowed blade
    const py = y - 30 * k, rx = PROP * k, ry = 6.5 * k;
    if (spinning) {
      const gr = g.createRadialGradient(S(x), S(py), 0, S(x), S(py), S(rx));
      gr.addColorStop(0, "rgba(200,215,230,0.04)"); gr.addColorStop(0.8, `rgba(200,215,230,${0.08 + 0.1 * shade})`); gr.addColorStop(1, "rgba(200,215,230,0.02)");
      g.fillStyle = gr; g.beginPath(); g.ellipse(S(x), S(py), S(rx), S(ry), 0, 0, 7); g.fill();
      g.strokeStyle = `rgba(220,230,240,${0.12 + 0.18 * shade})`; g.lineWidth = 1; g.stroke();
    }
    const e = Math.cos(phase * 2 * Math.PI + lift) * rx;
    g.fillStyle = spinning ? `rgba(30,34,40,${0.3 + 0.25 * shade})` : c("#1d232b", "#14181d");
    for (const sgn of [-1, 1]) {
      const tip = sgn * e;
      g.beginPath(); g.moveTo(S(x), S(py - 2.5 * k));
      g.quadraticCurveTo(S(x + tip * 0.45), S(py - 4.5 * k), S(x + tip), S(py - 1 * k));
      g.lineTo(S(x + tip), S(py + 1 * k));
      g.quadraticCurveTo(S(x + tip * 0.45), S(py + 2.5 * k), S(x), S(py + 2.5 * k)); g.fill();
    }
  }
  function arm(a) {
    const k = 1 + 0.1 * a.d, y = 10 * a.d - 4, shade = (a.d + 1) / 2;
    const s = Math.sign(a.x) || 1, x0 = Math.abs(a.x) < 1 ? 0 : s * 30;
    g.fillStyle = lin(g, 0, S(y - 6), 0, S(y + 6), [[0, shade > 0.5 ? "#4b5663" : "#2a323b"], [0.5, shade > 0.5 ? "#2b333d" : "#20272f"], [1, "#1a2028"]]);
    g.beginPath(); g.moveTo(S(x0), S(-6 * k)); g.lineTo(S(a.x), S(y - 3 * k)); g.lineTo(S(a.x), S(y + 3 * k)); g.lineTo(S(x0), S(6 * k)); g.closePath(); g.fill();
    g.fillStyle = a.x > 0 ? "#FF5A52" : "#3DD68C";                    // nav LEDs: red front, green rear
    g.shadowColor = g.fillStyle; g.shadowBlur = spinning && shade > 0.4 ? 10 : 0;
    g.beginPath(); g.arc(S(a.x), S(y + 6), S(3 * k), 0, 7); g.fill(); g.shadowBlur = 0;
    rotor(a.x, y, k, shade, a.i * 0.9);
    if (rpmText && a.d > 0.2 && Math.abs(a.x) > span * 0.5) {
      g.fillStyle = "#E6EAF0"; g.font = `600 ${Math.round(S(12) + 4)}px Consolas, monospace`; g.textAlign = "center";
      g.fillText(rpmText, S(a.x), S(y - 52));
    }
  }

  for (const a of arms) if (a.d < 0) arm(a);                // far side, behind the body
  for (const s of [-1, 1]) {                                // landing gear
    line(g, [[S(s * 38), S(14)], [S(s * 62), S(62)]], S(5), "#2E3742");
    line(g, [[S(s * 62 - 26), S(64)], [S(s * 62 + 26), S(64)]], S(6), "#3A4552");
  }
  g.fillStyle = lin(g, 0, S(14), 0, S(40), [[0, "#2c3947"], [1, "#1c2530"]]);   // pack, strapped
  g.beginPath(); g.roundRect(S(-52), S(14), S(104), S(26), S(4)); g.fill();
  g.fillStyle = "#C9A227"; g.fillRect(S(-52), S(21), S(104), S(4));
  g.fillStyle = "#0e1217"; g.fillRect(S(-20), S(14), S(9), S(26)); g.fillRect(S(14), S(14), S(9), S(26));
  g.fillStyle = "#151a20"; g.fillRect(S(-72), S(4), S(144), S(6));             // frame plates
  g.fillStyle = lin(g, 0, S(-36), 0, S(6), [[0, "#dfe6ee"], [0.35, "#9aa8b6"], [1, "#4a5562"]]);   // canopy
  g.beginPath(); g.moveTo(S(-78), S(4));
  g.bezierCurveTo(S(-76), S(-22), S(-40), S(-36), S(5), S(-36));
  g.bezierCurveTo(S(52), S(-36), S(80), S(-20), S(84), S(4)); g.closePath(); g.fill();
  g.strokeStyle = "rgba(255,255,255,.45)"; g.lineWidth = 1.2;
  g.beginPath(); g.moveTo(S(-58), S(-18)); g.bezierCurveTo(S(-36), S(-31), S(20), S(-33), S(50), S(-22)); g.stroke();
  g.fillStyle = "#0f1a26";
  g.beginPath(); g.moveTo(S(52), S(-20)); g.quadraticCurveTo(S(76), S(-14), S(80), S(0)); g.lineTo(S(60), S(0)); g.closePath(); g.fill();
  g.fillStyle = "rgba(14,18,23,.55)"; g.font = `700 ${Math.round(S(9) + 2)}px "Segoe UI", sans-serif`; g.textAlign = "center";
  g.fillText("AETHER", S(-8), S(-12));
  line(g, [[S(-30), S(-34)], [S(-30), S(-62)]], S(2.5), "#6b7784");             // GPS mast and puck
  g.fillStyle = lin(g, 0, S(-70), 0, S(-60), [[0, "#f0f3f6"], [1, "#9aa6b2"]]);
  g.beginPath(); g.ellipse(S(-30), S(-64), S(15), S(5), 0, 0, 7); g.fill();
  for (const a of [-0.5, -0.2]) line(g, [[S(-70), S(-6)], [S(-70 + Math.sin(a) * 34), S(-6 - Math.cos(a) * 34)]], S(2), "#20262d");
  line(g, [[S(66), S(8)], [S(72), S(22)]], S(3), "#2b333d");                    // camera gimbal
  g.fillStyle = "#1b2128"; g.beginPath(); g.arc(S(74), S(30), S(10), 0, 7); g.fill();
  g.fillStyle = "#0a0d11"; g.beginPath(); g.arc(S(80), S(30), S(5.5), 0, 7); g.fill();
  g.fillStyle = "rgba(110,193,255,.7)"; g.beginPath(); g.arc(S(81.5), S(28.5), S(1.8), 0, 7); g.fill();
  for (const a of arms) if (a.d >= 0) arm(a);               // near side, in front
  g.textAlign = "left";
}
