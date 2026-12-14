#!/usr/bin/env python3
"""Zero-dependency telemetry report generator for RMUC 2027 UAV simulations.

Reads logs/rmuc2027_single_mission.csv and logs/rmuc2027_swarm_mission.csv
and generates a self-contained interactive HTML report (logs/flight_report.html).
"""

import csv
import json
from pathlib import Path


def load_csv(path: Path):
    rows = []
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            parsed = {}
            for k, v in r.items():
                if k == "mode":
                    parsed[k] = v
                else:
                    parsed[k] = float(v)
            rows.append(parsed)
    return rows


def main():
    single_csv = Path("logs/rmuc2027_single_mission.csv")
    swarm_csv = Path("logs/rmuc2027_swarm_mission.csv")
    out_html = Path("logs/flight_report.html")

    if not single_csv.exists():
        raise FileNotFoundError(f"Missing {single_csv}. Run ./build/sim_rmuc2027_mission first.")

    single_rows = load_csv(single_csv)
    swarm_rows = load_csv(swarm_csv) if swarm_csv.exists() else []

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<title>RMUC 2027 无人机规控仿真报告</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 24px; }}
  h1 {{ margin: 0 0 8px 0; font-size: 22px; color: #38bdf8; }}
  p.sub {{ margin: 0 0 20px 0; color: #94a3b8; font-size: 14px; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(520px, 1fr)); gap: 18px; }}
  .card {{ background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 16px; }}
  .card h2 {{ margin: 0 0 10px 0; font-size: 16px; color: #f8fafc; }}
  canvas {{ width: 100%; height: 300px; background: #0b1220; border-radius: 8px; display: block; }}
  .legend {{ font-size: 12px; color: #cbd5e1; margin-top: 8px; display: flex; gap: 14px; flex-wrap: wrap; }}
  .dot {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }}
</style>
</head>
<body>
  <h1>RMUC 2027 空中系统（4Wh 微型自主无人机）规控仿真遥测报告</h1>
  <p class="sub">单机全流程（起飞 → 3D A*+MinSnap 绕障 → EKF+PNG 末制导拦截 → 精准回库）& 4机无射频协同</p>
  <div class="grid">
    <div class="card">
      <h2>1. 赛场俯视轨迹 (XY 平面, 28m × 15m)</h2>
      <canvas id="xyCanvas" width="700" height="360"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8"></i>无人机实际轨迹</span>
        <span><i class="dot" style="background:#94a3b8"></i>参考轨迹</span>
        <span><i class="dot" style="background:#f43f5e"></i>敌方动目标</span>
        <span><i class="dot" style="background:#475569"></i>障碍物</span>
      </div>
    </div>
    <div class="card">
      <h2>2. 高度剖面与跟踪误差 (Z / Error vs Time)</h2>
      <canvas id="altCanvas" width="700" height="360"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#34d399"></i>高度 Z (m)</span>
        <span><i class="dot" style="background:#fbbf24"></i>速度 (m/s)</span>
        <span><i class="dot" style="background:#f87171"></i>位置跟踪误差 (m)</span>
      </div>
    </div>
    <div class="card">
      <h2>3. RMUC 2027 4Wh 电量、电压与倾角曲线</h2>
      <canvas id="batCanvas" width="700" height="360"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#a78bfa"></i>剩余电量 (Wh)</span>
        <span><i class="dot" style="background:#38bdf8"></i>电池电压 (V)</span>
        <span><i class="dot" style="background:#fb923c"></i>机身倾角 (°)</span>
      </div>
    </div>
    <div class="card">
      <h2>4. 机库 4 机无射频协同俯视轨迹 (XY)</h2>
      <canvas id="swarmCanvas" width="700" height="360"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8"></i>Drone #1 (1.6m)</span>
        <span><i class="dot" style="background:#34d399"></i>Drone #2 (2.25m)</span>
        <span><i class="dot" style="background:#fbbf24"></i>Drone #3 (2.9m)</span>
        <span><i class="dot" style="background:#f472b6"></i>Drone #4 (3.55m)</span>
      </div>
    </div>
  </div>
<script>
const singleData = {json.dumps(single_rows)};
const swarmData = {json.dumps(swarm_rows)};
const obstacles = [
  [12.5, 9.2, 15.5, 11.2],
  [12.5, 3.8, 15.5, 5.8],
  [19.0, 11.5, 20.4, 13.0],
  [7.5, 6.2, 9.0, 8.8],
  [19.0, 6.2, 20.5, 8.8],
];

function drawArenaXY(canvasId, drawFn) {{
  const c = document.getElementById(canvasId);
  const ctx = c.getContext("2d");
  const W = c.width, H = c.height, pad = 34;
  const sx = x => pad + (x / 28.0) * (W - 2 * pad);
  const sy = y => H - pad - (y / 15.0) * (H - 2 * pad);
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1;
  for (let x = 0; x <= 28; x += 4) {{ ctx.beginPath(); ctx.moveTo(sx(x), sy(0)); ctx.lineTo(sx(x), sy(15)); ctx.stroke(); }}
  for (let y = 0; y <= 15; y += 3) {{ ctx.beginPath(); ctx.moveTo(sx(0), sy(y)); ctx.lineTo(sx(28), sy(y)); ctx.stroke(); }}
  ctx.fillStyle = "#475569";
  for (const [x0, y0, x1, y1] of obstacles) {{
    ctx.fillRect(sx(x0), sy(y1), sx(x1) - sx(x0), sy(y0) - sy(y1));
  }}
  ctx.strokeStyle = "#64748b";
  ctx.strokeRect(sx(0), sy(15), sx(28) - sx(0), sy(0) - sy(15));
  drawFn(ctx, sx, sy);
}}

function plotLine(ctx, pts, color, width = 2, dash = []) {{
  if (!pts.length) return;
  ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
  ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
  for (let i = 1; i < pts.length; ++i) ctx.lineTo(pts[i][0], pts[i][1]);
  ctx.stroke(); ctx.restore();
}}

drawArenaXY("xyCanvas", (ctx, sx, sy) => {{
  plotLine(ctx, singleData.map(d => [sx(d.ref_x), sy(d.ref_y)]), "#94a3b8", 1.5, [4, 4]);
  plotLine(ctx, singleData.map(d => [sx(d.tx), sy(d.ty)]), "#f43f5e", 2);
  plotLine(ctx, singleData.map(d => [sx(d.x), sy(d.y)]), "#38bdf8", 2.5);
}});

drawArenaXY("swarmCanvas", (ctx, sx, sy) => {{
  const colors = ["#38bdf8", "#34d399", "#fbbf24", "#f472b6"];
  for (let k = 1; k <= 4; ++k) {{
    plotLine(ctx, swarmData.map(d => [sx(d["d" + k + "_x"]), sy(d["d" + k + "_y"])]), colors[k - 1], 2.2);
  }}
}});

function drawTimeSeries(canvasId, seriesList) {{
  const c = document.getElementById(canvasId);
  const ctx = c.getContext("2d");
  const W = c.width, H = c.height, pad = 38;
  const maxT = singleData[singleData.length - 1].t || 1;
  const sx = t => pad + (t / maxT) * (W - 2 * pad);
  ctx.strokeStyle = "#334155";
  ctx.strokeRect(pad, pad, W - 2 * pad, H - 2 * pad);
  for (const s of seriesList) {{
    const sy = v => H - pad - ((v - s.min) / (s.max - s.min)) * (H - 2 * pad);
    plotLine(ctx, singleData.map(d => [sx(d.t), sy(d[s.key])]), s.color, 2);
  }}
}}

drawTimeSeries("altCanvas", [
  {{ key: "z", min: 0, max: 4.0, color: "#34d399" }},
  {{ key: "speed", min: 0, max: 10.0, color: "#fbbf24" }},
  {{ key: "pos_err", min: 0, max: 2.0, color: "#f87171" }},
]);

drawTimeSeries("batCanvas", [
  {{ key: "rem_wh", min: 0, max: 4.2, color: "#a78bfa" }},
  {{ key: "voltage_v", min: 6.5, max: 8.6, color: "#38bdf8" }},
  {{ key: "tilt_deg", min: 0, max: 50.0, color: "#fb923c" }},
]);
</script>
</body>
</html>
"""
    out_html.write_text(html, encoding="utf-8")
    print(f"Generated interactive telemetry report: {out_html}")


if __name__ == "__main__":
    main()
