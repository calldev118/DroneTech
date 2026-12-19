// RD-2's web ground station: the browser side (Section 28.6).
// It only draws what the server sends and asks the server to act; it never
// speaks MAVLink itself. Every command that moves the drone asks for confirmation.
"use strict";
const COLORS = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b"];
const token = new URLSearchParams(location.search).get("token") || "";
let state = { vehicles: {}, events: [] }, selected = null, origin = null;
let ws = null, reqId = 0, results = [], lat = [], age = [], lastLatSend = Date.now();
let kept = {}, events = [];                     // slow parts, kept between updates

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws?token=${token}`);
  ws.onopen = () => setConn(true);
  ws.onclose = () => { setConn(false); setTimeout(connect, 1000); };
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.type === "state") {
      lat.push(Date.now() / 1000 - msg.t);        // server -> screen delay, s
      for (const [k, v] of Object.entries(msg.vehicles)) {
        const c = kept[k] = kept[k] || { track: [], texts: [], mission: [] };
        for (const key of ["track", "texts", "mission"]) {   // sent only when changed
          if (v[key]) c[key] = v[key]; else v[key] = c[key];
        }
        // between full updates, extend the track with the latest position (1 m steps)
        const end = c.track[c.track.length - 1];
        if (v.lat !== null && (!end || Math.hypot(end[0] - v.lat, end[1] - v.lon) > 1e-5)) {
          c.track = c.track.concat([[v.lat, v.lon]]);
          v.track = c.track;
        }
        if (v.t_att) age.push(Date.now() / 1000 - v.t_att);   // how old the horizon is
      }
      if (msg.events) events = msg.events; else msg.events = events;
      state = msg;
      if (selected === null || !(selected in state.vehicles)) {
        const ids = Object.keys(state.vehicles);
        selected = ids.length ? ids[0] : null;
      }
      requestAnimationFrame(draw);
    } else if (msg.type === "result") {
      results.push([new Date().toTimeString().slice(0, 8), `result: ${msg.result}`]);
      results = results.slice(-6);
    }
    if (Date.now() - lastLatSend > 5000 && ws.readyState === 1) {
      ws.send(JSON.stringify({ cmd: "latency", values: lat, age }));
      lat = []; age = []; lastLatSend = Date.now();
    }
  };
}
function setConn(ok) {
  const c = document.getElementById("conn");
  c.className = "chip " + (ok ? "ok" : "bad");
  c.textContent = ok ? "server: connected" : "server: lost";
}
function send(obj) {
  obj.id = ++reqId; obj.sysid = Number(selected);
  ws.send(JSON.stringify(obj));
}

// ---------------------------------------------------------------- the map
function enu(la, lo) {                            // metres east, north of the origin
  const k = 111320;
  return [(lo - origin[1]) * k * Math.cos(origin[0] * Math.PI / 180), (la - origin[0]) * k];
}
function drawMap() {
  const cv = document.getElementById("map"), g = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  g.fillStyle = "#f7f9fb"; g.fillRect(0, 0, W, H);
  const vs = Object.values(state.vehicles);
  if (!origin) {
    const v = vs.find(v => v.home) || vs.find(v => v.lat !== null);
    if (!v) return;
    origin = v.home || [v.lat, v.lon];
  }
  // fit home, every drone, track and mission on the screen, 40 m to spare
  let pts = [[0, 0]];
  for (const v of vs) {
    pts = pts.concat(v.track.map(p => enu(p[0], p[1])), v.mission.map(p => enu(p[0], p[1])));
    if (v.lat !== null) pts.push(enu(v.lat, v.lon));
  }
  const es = pts.map(p => p[0]), ns = pts.map(p => p[1]);
  const e0 = (Math.min(...es) + Math.max(...es)) / 2, n0 = (Math.min(...ns) + Math.max(...ns)) / 2;
  const half = Math.max(100, (Math.max(...es) - Math.min(...es)) / 2 + 40,
                        ((Math.max(...ns) - Math.min(...ns)) / 2 + 40) * W / H);
  const s = W / (2 * half), cx = W / 2 - e0 * s, cy = H / 2 + n0 * s;
  const px = (e, n) => [cx + e * s, cy - n * s];
  const view = { half };
  // grid every 50 m, or 100 m when the view is wide
  g.strokeStyle = "#dde4ea"; g.lineWidth = 1; g.fillStyle = "#8696a7"; g.font = "11px sans-serif";
  const step = view.half > 400 ? 100 : 50;
  const span = Math.ceil((view.half + Math.abs(e0) + Math.abs(n0)) / step) * step;
  for (let m = -span; m <= span; m += step) {
    let [x] = px(m, 0); g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke();
    let [, y] = px(0, m); g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke();
    if (x > 30 && x < W - 30) g.fillText(`${m}`, x + 2, H - 4);
    if (y > 20 && y < H - 30) g.fillText(`${m}`, 3, y - 2);
  }
  // home
  const [hx, hy] = px(0, 0);
  g.fillStyle = "#17324d"; g.beginPath(); g.arc(hx, hy, 9, 0, 2 * Math.PI); g.fill();
  g.fillStyle = "#fff"; g.font = "bold 11px sans-serif"; g.fillText("H", hx - 4, hy + 4);
  vs.forEach((v) => {
    const col = COLORS[(v.sysid - 1) % COLORS.length];
    // this drone's own home, if it is not the map's origin
    if (v.home) {
      const [x, y] = px(...enu(v.home[0], v.home[1]));
      if (Math.hypot(x - hx, y - hy) > 4) {
        g.fillStyle = col; g.beginPath(); g.arc(x, y, 8, 0, 2 * Math.PI); g.fill();
        g.fillStyle = "#fff"; g.font = "bold 10px sans-serif"; g.fillText("H", x - 4, y + 4);
      }
    }
    // mission
    if (v.mission.length) {
      g.strokeStyle = col; g.setLineDash([6, 5]); g.lineWidth = 1.5; g.globalAlpha = 0.45;
      g.beginPath();
      v.mission.forEach((p, i) => { const [x, y] = px(...enu(p[0], p[1]));
                                     i ? g.lineTo(x, y) : g.moveTo(x, y); });
      g.stroke(); g.setLineDash([]); g.globalAlpha = 1;
      v.mission.forEach((p, i) => {
        if (i < 2) return;                          // home and take-off sit on H
        const [x, y] = px(...enu(p[0], p[1]));
        g.fillStyle = "#fff"; g.strokeStyle = col; g.beginPath();
        g.arc(x, y, 9, 0, 2 * Math.PI); g.fill(); g.stroke();
        g.fillStyle = col; g.font = "bold 10px sans-serif";
        g.fillText(String(i), x - (i > 9 ? 6 : 3), y + 4);
      });
    }
    // track
    if (v.track.length > 1) {
      g.strokeStyle = col; g.globalAlpha = 0.9; g.lineWidth = 3; g.beginPath();
      v.track.forEach((p, i) => { const [x, y] = px(...enu(p[0], p[1]));
                                  i ? g.lineTo(x, y) : g.moveTo(x, y); });
      g.stroke(); g.globalAlpha = 1;
    }
    // the drone: an arrow along its heading
    if (v.lat !== null) {
      const [x, y] = px(...enu(v.lat, v.lon)), a = v.yaw * Math.PI / 180;
      g.save(); g.translate(x, y); g.rotate(a);
      g.fillStyle = v.link_ok ? col : "#888"; g.strokeStyle = "#fff"; g.lineWidth = 2;
      g.beginPath(); g.moveTo(0, -15); g.lineTo(10, 11); g.lineTo(0, 5); g.lineTo(-10, 11);
      g.closePath(); g.fill(); g.stroke(); g.restore();
      g.fillStyle = "#1d2733"; g.font = "bold 12px sans-serif";
      g.fillText(`${v.sysid} · ${v.alt.toFixed(0)} m`, x + 14, y - 10);
    }
  });
  // north arrow and scale bar
  g.fillStyle = "#17324d"; g.font = "bold 13px sans-serif"; g.fillText("N", W - 26, 24);
  g.beginPath(); g.moveTo(W - 22, 30); g.lineTo(W - 28, 46); g.lineTo(W - 16, 46); g.fill();
  const bar = step * s;
  g.fillRect(16, H - 24, bar, 4);
  g.fillText(`${step} m`, 16, H - 30);
  document.getElementById("legend").textContent =
    `map: metres east and north of the first home · grid ${step} m · tracks of the last 5 min`;
}

// ---------------------------------------------------------------- the HUD
function drawHud(v) {
  const cv = document.getElementById("hud"), g = cv.getContext("2d");
  const W = cv.width, H = cv.height, cx = W / 2, cy = H / 2 + 10, ppd = 4.2;
  g.save();
  g.beginPath(); g.rect(0, 0, W, H); g.clip();
  g.translate(cx, cy); g.rotate(-v.roll * Math.PI / 180); g.translate(0, v.pitch * ppd);
  g.fillStyle = "#3d8fd1"; g.fillRect(-W, -2 * H, 2 * W, 2 * H);       // sky
  g.fillStyle = "#8a5a2b"; g.fillRect(-W, 0, 2 * W, 2 * H);            // ground
  g.strokeStyle = "#fff"; g.fillStyle = "#fff"; g.lineWidth = 2; g.font = "12px sans-serif";
  g.beginPath(); g.moveTo(-W, 0); g.lineTo(W, 0); g.stroke();
  for (let p = -90; p <= 90; p += 10) {                                  // pitch ladder
    if (!p || Math.abs((p - v.pitch) * ppd) > 100) continue;            // centre only
    const y = -p * ppd, w = 46;
    g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke();
    g.fillText(`${p}`, w + 6, y + 4); g.fillText(`${p}`, -w - 24, y + 4);
  }
  g.restore();
  // roll scale and pointer
  g.strokeStyle = "#fff"; g.lineWidth = 2;
  g.beginPath(); g.arc(cx, cy, 120, (-90 - 45) * Math.PI / 180, (-90 + 45) * Math.PI / 180);
  g.stroke();
  for (const r of [-45, -30, -20, -10, 0, 10, 20, 30, 45]) {
    const a = (r - 90) * Math.PI / 180, l = r % 30 === 0 ? 14 : 8;
    g.beginPath(); g.moveTo(cx + 120 * Math.cos(a), cy + 120 * Math.sin(a));
    g.lineTo(cx + (120 + l) * Math.cos(a), cy + (120 + l) * Math.sin(a)); g.stroke();
  }
  const ra = (-v.roll - 90) * Math.PI / 180;
  g.fillStyle = "#ffd200"; g.beginPath();
  g.moveTo(cx + 118 * Math.cos(ra), cy + 118 * Math.sin(ra));
  g.lineTo(cx + 104 * Math.cos(ra + 0.06), cy + 104 * Math.sin(ra + 0.06));
  g.lineTo(cx + 104 * Math.cos(ra - 0.06), cy + 104 * Math.sin(ra - 0.06)); g.fill();
  // the aircraft symbol (fixed)
  g.strokeStyle = "#ffd200"; g.lineWidth = 4;
  g.beginPath(); g.moveTo(cx - 70, cy); g.lineTo(cx - 22, cy); g.lineTo(cx - 10, cy + 10);
  g.moveTo(cx + 70, cy); g.lineTo(cx + 22, cy); g.lineTo(cx + 10, cy + 10); g.stroke();
  g.fillStyle = "#ffd200"; g.fillRect(cx - 3, cy - 3, 6, 6);
  // heading tape
  g.fillStyle = "#000a"; g.fillRect(cx - 150, 0, 300, 26);
  g.fillStyle = "#fff"; g.strokeStyle = "#fff"; g.lineWidth = 1; g.font = "12px sans-serif";
  for (let d = -40; d <= 40; d += 5) {
    const h = (Math.round(v.yaw / 5) * 5 + d + 360) % 360, x = cx + (h - v.yaw +
      (h - v.yaw > 180 ? -360 : h - v.yaw < -180 ? 360 : 0)) * 3.6;
    if (x < cx - 146 || x > cx + 146) continue;
    g.beginPath(); g.moveTo(x, 26); g.lineTo(x, h % 10 ? 21 : 16); g.stroke();
    if (h % 30 === 0) g.fillText({0: "N", 90: "E", 180: "S", 270: "W"}[h] || `${h}`, x - 8, 13);
  }
  g.font = "bold 14px sans-serif"; g.fillText(`${v.yaw.toFixed(0)}°`, cx - 14, 44);
  // speed and altitude boxes
  const box = (x, label, val) => {
    g.fillStyle = "#000b"; g.fillRect(x, cy - 30, 96, 60);
    g.fillStyle = "#9ad"; g.font = "11px sans-serif"; g.fillText(label, x + 8, cy - 13);
    g.fillStyle = "#fff"; g.font = "bold 22px sans-serif"; g.fillText(val, x + 8, cy + 18);
  };
  box(12, "GROUND SPEED m/s", v.gs.toFixed(1));
  box(W - 108, "ALTITUDE m", v.alt.toFixed(1));
  g.fillStyle = "#fff"; g.font = "bold 14px sans-serif";
  g.fillText(`${v.mode}  ${v.armed ? "ARMED" : "disarmed"}`, 12, H - 12);
  g.fillText(`climb ${v.climb.toFixed(1)} m/s  thr ${v.thr} %`, W - 210, H - 12);
}

// ---------------------------------------------------------------- panels
function cell(k, v, alarm) {
  return `<div class="cell${alarm ? " alarm" : ""}"><div class="k">${k}</div>` +
         `<div class="v">${v}</div></div>`;
}
function drawPanels(v) {
  const fleet = document.getElementById("fleet");
  fleet.innerHTML = Object.values(state.vehicles).map(u =>
    `<span class="veh${String(u.sysid) === String(selected) ? " sel" : ""}` +
    `${u.link_ok ? "" : " lost"}" data-id="${u.sysid}">` +
    `<span class="dot" style="background:${COLORS[(u.sysid - 1) % COLORS.length]}"></span>` +
    `RD-2 #${u.sysid} · ${u.mode} · ${u.alt.toFixed(0)} m</span>`).join("");
  fleet.querySelectorAll(".veh").forEach(e => e.onclick = () => { selected = e.dataset.id; });
  const batt = v.batt === null ? "–" : `${v.batt} %`;
  const low = v.batt !== null && v.batt < 30;
  document.getElementById("status").innerHTML =
    cell("system", v.sysid) + cell("mode", v.mode) +
    cell("armed", v.armed ? "yes" : "no") + cell("waypoint", v.wp) +
    cell("battery", `${v.volt ? v.volt.toFixed(1) : "–"} V`, low) +
    cell("charge left", batt, low) +
    cell("GPS fix", `${v.fix} (${v.sats} sats)`, v.fix < 3) +
    cell("heartbeat", `${v.hb_age} s ago`, !v.link_ok) +
    cell("frames lost", `${v.loss} %`, v.loss > 10) +
    cell("telemetry in", `${(v.bps / 1000).toFixed(1)} kB/s`) +
    cell("speed", `${v.gs.toFixed(1)} m/s`) + cell("climb", `${v.climb.toFixed(1)} m/s`);
  const lines = v.texts.map(t => [t[0], t[1], ""])
    .concat(state.events.map(e => [e[0], e[1], "ev"]))
    .concat(results.map(r => [r[0], r[1], "ev"]))
    .sort((a, b) => a[0] < b[0] ? 1 : -1).slice(0, 9);
  document.getElementById("msgs").innerHTML = lines.map(l =>
    `<div class="line ${l[2]}"><span class="t">${l[0]}</span>${l[1]}</div>`).join("");
}
function draw() {
  drawMap();
  const v = state.vehicles[selected];
  if (v) { drawHud(v); drawPanels(v); }
}

// ---------------------------------------------------------------- buttons
function survey(v) {
  // RD-2's lawnmower survey (as labs/ch28/sim28.py): home, take-off, 4 lanes, RTL
  const h = v.home || [v.lat, v.lon], k = 111320, c = Math.cos(h[0] * Math.PI / 180);
  const at = (n, e) => [h[0] + n / k, h[1] + e / (k * c)];
  const items = [[16, h[0], h[1], 0], [22, h[0], h[1], 30]];
  for (let lane = 0; lane < 4; lane++) {
    const e = 20 + lane * 30, ns = lane % 2 ? [140, 20] : [20, 140];
    for (const n of ns) items.push([16, ...at(n, e), 30]);
  }
  items.push([20, null, null, 0]);
  return items;
}
document.querySelectorAll("button").forEach(b => b.onclick = () => {
  const v = state.vehicles[selected];
  if (!v) return;
  const cmd = b.dataset.cmd;
  if (b.classList.contains("warn") &&
      !confirm(`${b.textContent} RD-2 #${v.sysid}? Check the area is clear.`)) return;
  if (cmd === "mode") send({ cmd, mode: b.dataset.mode });
  else if (cmd === "takeoff") send({ cmd, alt: 30 });
  else if (cmd === "upload") send({ cmd, items: survey(v) });
  else send({ cmd });
});
connect();
