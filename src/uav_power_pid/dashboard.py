"""Generates a self-contained interactive HTML5 engineering workbench for UAV + Buck co-sim."""

from __future__ import annotations

import json
from pathlib import Path

from .analysis import BodeMetrics, StepMetrics
from .buck_converter import BuckSimResult
from .quadrotor import SimResult


def generate_dashboard_html(
    sim: SimResult,
    buck: BuckSimResult,
    step_m: StepMetrics,
    bode_m: BodeMetrics,
    output_path: str | Path,
) -> Path:
    """Write a standalone, zero-CDN interactive HTML5 dashboard with live simulator."""
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)

    # Downsample time series to ~400 points for smooth instant rendering
    stride = max(1, len(sim.time) // 400)
    payload = {
        "time": sim.time[::stride],
        "roll_ref": sim.roll_ref_deg[::stride],
        "roll": sim.roll_deg[::stride],
        "alt_ref": sim.alt_ref_m[::stride],
        "alt": sim.alt_m[::stride],
        "wind": sim.wind_torque_nm[::stride],
        "power_w": sim.total_power_w[::stride],
        "v_bus": buck.v_bus_v[::stride],
        "v_out": buck.v_out_v[::stride],
        "delta_il": buck.delta_il_a[::stride],
        "delta_vout_mv": buck.delta_vout_mv[::stride],
        "eff": buck.efficiency_pct[::stride],
        "bode_f": bode_m.freqs_hz,
        "bode_mag": bode_m.mag_db,
        "bode_phase": bode_m.phase_deg,
        "metrics": {
            "rise_time_s": step_m.rise_time_s,
            "settling_time_s": step_m.settling_time_2pct_s,
            "overshoot_pct": step_m.overshoot_pct,
            "ess_deg": step_m.steady_state_error,
            "itae": step_m.itae,
            "pm_deg": bode_m.phase_margin_deg,
            "gm_db": bode_m.gain_margin_db if bode_m.gain_margin_db != float("inf") else 99.9,
            "fc_hz": bode_m.gain_crossover_hz,
            "avg_eff_pct": round(sum(buck.efficiency_pct) / len(buck.efficiency_pct), 2),
            "max_vout_ripple_mv": round(max(buck.delta_vout_mv), 2),
            "min_vbus_v": round(min(buck.v_bus_v), 2),
        },
    }

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>UAV Attitude PID &amp; Buck Power-Stage Co-Simulation Lab</title>
<style>
  :root {{
    --bg: #0b1120; --panel: #111827; --border: #1f2937;
    --text: #e5e7eb; --muted: #9ca3af;
    --accent: #38bdf8; --green: #34d399; --amber: #fbbf24; --rose: #fb7185; --violet: #a78bfa;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg); color: var(--text); padding: 20px;
  }}
  header {{
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
    border-bottom: 1px solid var(--border); padding-bottom: 14px; margin-bottom: 18px;
  }}
  h1 {{ margin: 0; font-size: 1.35rem; letter-spacing: 0.2px; }}
  .subtitle {{ color: var(--muted); font-size: 0.88rem; margin-top: 4px; }}
  .badge {{
    background: rgba(56, 189, 248, 0.14); color: var(--accent); border: 1px solid rgba(56, 189, 248, 0.35);
    padding: 4px 10px; border-radius: 999px; font-size: 0.78rem; font-weight: 600;
  }}
  .kpis {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
    gap: 12px; margin-bottom: 18px;
  }}
  .kpi {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 12px 14px;
  }}
  .kpi .label {{ color: var(--muted); font-size: 0.74rem; text-transform: uppercase; letter-spacing: 0.6px; }}
  .kpi .val {{ font-size: 1.32rem; font-weight: 700; margin-top: 4px; color: var(--accent); }}
  .kpi .val.ok {{ color: var(--green); }}
  .kpi .val.warn {{ color: var(--amber); }}
  .layout {{ display: grid; grid-template-columns: 310px 1fr; gap: 16px; }}
  @media (max-width: 980px) {{ .layout {{ grid-template-columns: 1fr; }} }}
  .card {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px; padding: 14px 16px;
  }}
  .card h2 {{ margin: 0 0 10px; font-size: 0.96rem; color: #f3f4f6; }}
  .ctrl-group {{ margin-bottom: 12px; }}
  .ctrl-row {{ display: flex; justify-content: space-between; font-size: 0.82rem; margin-bottom: 4px; }}
  .ctrl-row span:last-child {{ font-family: ui-monospace, Consolas, monospace; color: var(--accent); }}
  input[type=range] {{ width: 100%; accent-color: var(--accent); cursor: pointer; }}
  .btn-row {{ display: flex; gap: 8px; margin-top: 10px; }}
  button {{
    flex: 1; background: #1e293b; color: var(--text); border: 1px solid #334155;
    padding: 8px 10px; border-radius: 8px; cursor: pointer; font-size: 0.82rem; font-weight: 600;
  }}
  button:hover {{ border-color: var(--accent); color: var(--accent); }}
  .grid-charts {{ display: grid; grid-template-columns: repeat(2, 1fr); gap: 14px; }}
  @media (max-width: 1100px) {{ .grid-charts {{ grid-template-columns: 1fr; }} }}
  canvas {{ width: 100%; height: 220px; display: block; background: #090e1a; border-radius: 8px; }}
  #droneCanvas {{ height: 185px; margin-bottom: 12px; }}
  .legend {{ display: flex; gap: 14px; font-size: 0.76rem; color: var(--muted); margin-top: 6px; }}
  .dot {{ display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 5px; }}
</style>
</head>
<body>
<header>
  <div>
    <h1>UAV Quadrotor Attitude PID &amp; Synchronous Buck Power-Stage Co-Simulation Lab</h1>
    <div class="subtitle">RK4 Rigid-Body Flight Control + Coupled 4S LiPo Battery Sag &amp; 250 kHz Buck Converter Workbench</div>
  </div>
  <span class="badge">EEE Control &amp; Power Electronics Co-Sim</span>
</header>

<section class="kpis" id="kpiBar"></section>

<div class="layout">
  <aside class="card">
    <h2>Live Quadrotor Attitude &amp; Controls</h2>
    <canvas id="droneCanvas" width="320" height="185"></canvas>

    <div class="ctrl-group">
      <div class="ctrl-row"><span>Roll Kp</span><span id="valKp">1.55</span></div>
      <input id="slKp" type="range" min="0.2" max="2.5" step="0.05" value="1.55" />
    </div>
    <div class="ctrl-group">
      <div class="ctrl-row"><span>Roll Ki</span><span id="valKi">0.12</span></div>
      <input id="slKi" type="range" min="0.0" max="1.5" step="0.02" value="0.12" />
    </div>
    <div class="ctrl-group">
      <div class="ctrl-row"><span>Roll Kd</span><span id="valKd">0.22</span></div>
      <input id="slKd" type="range" min="0.02" max="0.6" step="0.01" value="0.22" />
    </div>
    <div class="ctrl-group">
      <div class="ctrl-row"><span>Wind Gust (N&middot;m)</span><span id="valWind">0.42</span></div>
      <input id="slWind" type="range" min="0.0" max="1.0" step="0.02" value="0.42" />
    </div>
    <div class="ctrl-group">
      <div class="ctrl-row"><span>Buck Inductance L (&mu;H)</span><span id="valL">22</span></div>
      <input id="slL" type="range" min="10" max="68" step="2" value="22" />
    </div>
    <div class="ctrl-group">
      <div class="ctrl-row"><span>Switching Freq f_sw (kHz)</span><span id="valFsw">250</span></div>
      <input id="slFsw" type="range" min="100" max="600" step="25" value="250" />
    </div>
    <div class="btn-row">
      <button id="btnReset">Reset Tuned</button>
      <button id="btnUnderdamped">Underdamped</button>
    </div>
  </aside>

  <main class="grid-charts">
    <div class="card">
      <h2>1. Roll Attitude Tracking &amp; Wind Gust Rejection</h2>
      <canvas id="cRoll" width="520" height="220"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#fbbf24"></i>Reference (deg)</span>
        <span><i class="dot" style="background:#38bdf8"></i>Actual Roll (deg)</span>
        <span><i class="dot" style="background:#fb7185"></i>Wind Gust (&times;20 N&middot;m)</span>
      </div>
    </div>
    <div class="card">
      <h2>2. 4S LiPo Bus Sag &amp; Regulated 5V Avionics Rail</h2>
      <canvas id="cPower" width="520" height="220"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#a78bfa"></i>4S Bus Voltage (V)</span>
        <span><i class="dot" style="background:#34d399"></i>5V Buck Rail (V)</span>
      </div>
    </div>
    <div class="card">
      <h2>3. Buck Converter Efficiency &amp; Output Voltage Ripple</h2>
      <canvas id="cEff" width="520" height="220"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#34d399"></i>Efficiency (%)</span>
        <span><i class="dot" style="background:#fb7185"></i>Vout Ripple (mV)</span>
      </div>
    </div>
    <div class="card">
      <h2>4. Open-Loop Bode Frequency Response (Roll Axis)</h2>
      <canvas id="cBode" width="520" height="220"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8"></i>Magnitude (dB)</span>
        <span><i class="dot" style="background:#fbbf24"></i>Phase (deg, right scale)</span>
      </div>
    </div>
  </main>
</div>

<script>
const INITIAL = {json.dumps(payload)};

function runBrowserSim(kp, ki, kd, windAmp, l_uH, fsw_kHz) {{
  const dt = 0.01, steps = 600;
  const ixx = 0.0142, drag = 0.08, tauM = 0.035, maxTau = 2.8;
  const vOcv = 15.6, rBat = 0.045, vRef = 5.0;
  const L = l_uH * 1e-6, C = 100e-6, esr = 0.015, dcr = 0.025, fsw = fsw_kHz * 1e3;

  let phi = 0, p = 0, tauAct = 0, integ = 0, prevPhi = 0, dFilt = 0;
  let vOut = 5.0, vInt = 0;

  const time = [], rollRef = [], roll = [], wind = [], vBusArr = [], vOutArr = [], effArr = [], ripArr = [];
  for (let k = 0; k <= steps; k++) {{
    const t = k * dt;
    const refDeg = t >= 0.5 ? 15.0 : 0.0;
    const refRad = refDeg * Math.PI / 180.0;
    const dW = (t >= 2.5 && t <= 3.1) ? windAmp * Math.sin(Math.PI * (t - 2.5) / 0.6) : 0.0;

    const err = refRad - phi;
    const rawD = k === 0 ? 0 : -(phi - prevPhi) / dt;
    prevPhi = phi;
    const alpha = dt / (0.015 + dt);
    dFilt += alpha * (rawD - dFilt);
    const candI = integ + err * dt;
    const uUnsat = kp * err + ki * candI + kd * dFilt;
    const u = Math.max(-maxTau, Math.min(maxTau, uUnsat));
    if (!((uUnsat > maxTau && err > 0) || (uUnsat < -maxTau && err < 0))) integ = candI;

    // RK2 midpoint for fast real-time browser update
    const f = (s) => [s[1], (s[2] + dW - drag * s[1]) / ixx, (u - s[2]) / tauM];
    const k1 = f([phi, p, tauAct]);
    const mid = [phi + 0.5*dt*k1[0], p + 0.5*dt*k1[1], tauAct + 0.5*dt*k1[2]];
    const k2 = f(mid);
    phi += dt * k2[0]; p += dt * k2[1]; tauAct += dt * k2[2];

    const pProp = 165.0 + 35.0 * Math.abs(Math.sin(phi)) + 18.0 * Math.abs(tauAct);
    const iLoad = 1.8 + 0.65 * Math.abs(u);
    const pTot = pProp + vRef * iLoad / 0.92;
    const disc = Math.max(1.0, vOcv*vOcv - 4*rBat*pTot);
    const vBus = 0.5 * (vOcv + Math.sqrt(disc));

    const vErr = vRef - vOut;
    vInt = Math.max(-0.25, Math.min(0.25, vInt + vErr * dt));
    const duty = Math.max(0.05, Math.min(0.95, vRef / vBus + 0.14 * vErr + 32.0 * vInt));
    const rPath = dcr + duty * 0.018 + (1 - duty) * 0.014;
    vOut += (duty * vBus - iLoad * rPath - vOut) * Math.min(1.0, dt / 0.0025);

    const dIl = Math.max(0, (vBus - vOut) * duty / (L * fsw));
    const dVoutMv = (dIl / (8 * C * fsw) + dIl * esr) * 1000.0;
    const iRmsSq = iLoad*iLoad + (dIl*dIl)/12.0;
    const pLoss = iRmsSq * rPath + 0.5 * vBus * iLoad * (36e-9) * fsw + 0.06;
    const eff = 100.0 * (vOut * iLoad) / (vOut * iLoad + pLoss);

    time.push(t); rollRef.push(refDeg); roll.push(phi * 180.0 / Math.PI);
    wind.push(dW * 20.0); vBusArr.push(vBus); vOutArr.push(vOut);
    effArr.push(eff); ripArr.push(dVoutMv);
  }}

  // Compute live step metrics on [0.5, 2.4]
  let t10 = null, t90 = null, peak = -999, ts = 1.9;
  const seg = [];
  for (let i = 0; i < time.length; i++) {{
    if (time[i] >= 0.5 && time[i] <= 2.4) {{
      const tr = time[i] - 0.5, y = roll[i];
      seg.push([tr, y]);
      if (t10 === null && y >= 1.5) t10 = tr;
      if (t90 === null && y >= 13.5) t90 = tr;
      if (y > peak) peak = y;
    }}
  }}
  for (let i = seg.length - 1; i >= 0; i--) {{
    if (Math.abs(seg[i][1] - 15.0) > 0.3) {{ ts = seg[Math.min(i+1, seg.length-1)][0]; break; }}
  }}
  const os = Math.max(0, ((peak - 15.0) / 15.0) * 100.0);
  const avgEff = effArr.reduce((a,b)=>a+b,0) / effArr.length;
  const maxRip = Math.max(...ripArr);
  const minBus = Math.min(...vBusArr);

  return {{
    time, roll_ref: rollRef, roll, wind, v_bus: vBusArr, v_out: vOutArr,
    eff: effArr, delta_vout_mv: ripArr,
    bode_f: INITIAL.bode_f, bode_mag: INITIAL.bode_mag, bode_phase: INITIAL.bode_phase,
    metrics: {{
      rise_time_s: (t10 !== null && t90 !== null) ? +(t90 - t10).toFixed(3) : 0,
      settling_time_s: +ts.toFixed(3),
      overshoot_pct: +os.toFixed(1),
      pm_deg: INITIAL.metrics.pm_deg,
      gm_db: INITIAL.metrics.gm_db,
      avg_eff_pct: +avgEff.toFixed(2),
      max_vout_ripple_mv: +maxRip.toFixed(2),
      min_vbus_v: +minBus.toFixed(2),
    }}
  }};
}}

function drawSeries(canvasId, xs, seriesList, yMin, yMax, xLog=false) {{
  const c = document.getElementById(canvasId);
  const ctx = c.getContext("2d");
  const W = c.width, H = c.height, pad = {{l: 44, r: 16, t: 14, b: 24}};
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = "#1f2937"; ctx.lineWidth = 1;
  for (let g = 0; g <= 4; g++) {{
    const y = pad.t + (H - pad.t - pad.b) * g / 4;
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(W - pad.r, y); ctx.stroke();
    const val = yMax - (yMax - yMin) * g / 4;
    ctx.fillStyle = "#6b7280"; ctx.font = "11px monospace";
    ctx.fillText(val.toFixed(1), 4, y + 4);
  }}
  const xMin = xLog ? Math.log10(xs[0]) : xs[0];
  const xMax = xLog ? Math.log10(xs[xs.length - 1]) : xs[xs.length - 1];
  const mapX = (x) => pad.l + (((xLog ? Math.log10(x) : x) - xMin) / (xMax - xMin || 1)) * (W - pad.l - pad.r);
  const mapY = (y, lo, hi) => H - pad.b - ((y - lo) / (hi - lo || 1)) * (H - pad.t - pad.b);

  for (const s of seriesList) {{
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 2;
    ctx.beginPath();
    const lo = s.yMin ?? yMin, hi = s.yMax ?? yMax;
    for (let i = 0; i < xs.length; i++) {{
      const px = mapX(xs[i]), py = mapY(s.data[i], lo, hi);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }}
    ctx.stroke();
  }}
}}

let currentData = INITIAL;
let animIdx = 0;

function renderAll(data) {{
  currentData = data;
  const m = data.metrics;
  document.getElementById("kpiBar").innerHTML = `
    <div class="kpi"><div class="label">Rise Time (10-90%)</div><div class="val">${{m.rise_time_s}} s</div></div>
    <div class="kpi"><div class="label">Settling Time (2%)</div><div class="val">${{m.settling_time_s}} s</div></div>
    <div class="kpi"><div class="label">Roll Overshoot</div><div class="val ${{m.overshoot_pct < 15 ? 'ok' : 'warn'}}">${{m.overshoot_pct}} %</div></div>
    <div class="kpi"><div class="label">Phase Margin</div><div class="val ok">${{m.pm_deg}} &deg;</div></div>
    <div class="kpi"><div class="label">Buck Efficiency</div><div class="val ok">${{m.avg_eff_pct}} %</div></div>
    <div class="kpi"><div class="label">5V Rail Ripple</div><div class="val">${{m.max_vout_ripple_mv}} mV</div></div>
    <div class="kpi"><div class="label">Min 4S Bus V</div><div class="val">${{m.min_vbus_v}} V</div></div>
  `;
  drawSeries("cRoll", data.time, [
    {{data: data.roll_ref, color: "#fbbf24", width: 1.6}},
    {{data: data.roll, color: "#38bdf8", width: 2.2}},
    {{data: data.wind, color: "#fb7185", width: 1.4}},
  ], -5, 25);
  drawSeries("cPower", data.time, [
    {{data: data.v_bus, color: "#a78bfa", width: 2.0}},
    {{data: data.v_out, color: "#34d399", width: 2.2}},
  ], 4.0, 16.5);
  drawSeries("cEff", data.time, [
    {{data: data.eff, color: "#34d399", width: 2.0, yMin: 85, yMax: 100}},
    {{data: data.delta_vout_mv, color: "#fb7185", width: 1.8, yMin: 0, yMax: 45}},
  ], 85, 100);
  drawSeries("cBode", data.bode_f, [
    {{data: data.bode_mag, color: "#38bdf8", width: 2.0, yMin: -60, yMax: 60}},
    {{data: data.bode_phase, color: "#fbbf24", width: 1.6, yMin: -270, yMax: 0}},
  ], -60, 60, true);
}}

function animateDrone() {{
  const c = document.getElementById("droneCanvas");
  const ctx = c.getContext("2d");
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  const idx = animIdx % currentData.roll.length;
  const angle = currentData.roll[idx] * Math.PI / 180.0;
  const t = currentData.time[idx];
  const wind = currentData.wind[idx];

  ctx.save();
  ctx.translate(W / 2, H / 2 + 8);
  ctx.rotate(angle);
  // Arms
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(-78, 0); ctx.lineTo(78, 0); ctx.stroke();
  // Hub
  ctx.fillStyle = "#1e293b"; ctx.strokeStyle = "#94a3b8"; ctx.lineWidth = 2;
  ctx.fillRect(-20, -10, 40, 20); ctx.strokeRect(-20, -10, 40, 20);
  // Rotors
  ctx.fillStyle = "#34d399";
  ctx.fillRect(-94, -13, 34, 4); ctx.fillRect(60, -13, 34, 4);
  ctx.restore();

  ctx.fillStyle = "#9ca3af"; ctx.font = "12px monospace";
  ctx.fillText(`t = ${{t.toFixed(2)}} s   Roll = ${{currentData.roll[idx].toFixed(1)}} deg`, 12, 20);
  if (Math.abs(wind) > 0.2) {{
    ctx.fillStyle = "#fb7185";
    ctx.fillText("WIND GUST DISTURBANCE!", 12, H - 12);
  }}
  animIdx += 2;
  requestAnimationFrame(animateDrone);
}}

function bindSliders() {{
  const ids = ["slKp", "slKi", "slKd", "slWind", "slL", "slFsw"];
  const update = () => {{
    const kp = +slKp.value, ki = +slKi.value, kd = +slKd.value;
    const w = +slWind.value, L = +slL.value, fsw = +slFsw.value;
    valKp.textContent = kp.toFixed(2); valKi.textContent = ki.toFixed(2);
    valKd.textContent = kd.toFixed(2); valWind.textContent = w.toFixed(2);
    valL.textContent = L; valFsw.textContent = fsw;
    renderAll(runBrowserSim(kp, ki, kd, w, L, fsw));
  }};
  ids.forEach(id => document.getElementById(id).addEventListener("input", update));
  btnReset.onclick = () => {{ slKp.value=1.55; slKi.value=0.12; slKd.value=0.22; slWind.value=0.42; slL.value=22; slFsw.value=250; update(); }};
  btnUnderdamped.onclick = () => {{ slKp.value=2.1; slKi.value=0.9; slKd.value=0.07; slWind.value=0.42; update(); }};
}}

renderAll(INITIAL);
bindSliders();
animateDrone();
</script>
</body>
</html>
"""
    out.write_text(html, encoding="utf-8")
    return out
