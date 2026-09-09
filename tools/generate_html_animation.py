#!/usr/bin/env python3
"""生成基于真实机场布局的HTML概念动画（保障时间压缩，不对应完整真实调度）。"""
import sys
import json
from pathlib import Path
from string import Template

sys.path.insert(0, str(Path("src").resolve()))
from airport_sim import parse_scenario
from airport_sim.geo import distance_m, polygon_centroid, polygon_main_axes

OUT_PATH = Path("output/scheduling_animation.html")
OUT_PATH.parent.mkdir(parents=True, exist_ok=True)

# ---------- 读取场景 ----------
scenario = parse_scenario(Path("data/AirportSim2.xml"))
runway = scenario.runways[0]
aprons = scenario.aprons

# 原始坐标范围（包含跑道、停机坪、通道出口）
all_x = [runway.bounds["min_x"], runway.bounds["max_x"]]
all_y = [runway.bounds["min_y"], runway.bounds["max_y"]]
for a in aprons:
    all_x += [a.bounds["min_x"], a.bounds["max_x"]]
    all_y += [a.bounds["min_y"], a.bounds["max_y"]]

hangar_x = min(all_x) - 350
hangar_y = (min(all_y) + max(all_y)) / 2
all_x.append(hangar_x)

margin = 80
min_x, max_x = min(all_x) - margin, max(all_x) + margin
min_y, max_y = min(all_y) - margin, max(all_y) + margin

scale = 1000 / (max_x - min_x)
W = int((max_x - min_x) * scale)
H = int((max_y - min_y) * scale)


def norm(x, y):
    return ((x - min_x) * scale, (y - min_y) * scale)


runway_pts = " ".join(f"{norm(px, py)[0]},{norm(px, py)[1]}" for px, py in runway.polygon_xy)

apron_data = []
for a in aprons:
    pts = " ".join(f"{norm(px, py)[0]},{norm(px, py)[1]}" for px, py in a.polygon_xy)
    cx, cy = norm(*a.centroid_xy)
    apron_data.append({"name": a.name, "pts": pts, "cx": cx, "cy": cy})

channel_routes = []
for ch in scenario.channels:
    if not ch.route_xy or len(ch.route_xy) < 2:
        continue
    start = ch.route_xy[0]
    end = ch.route_xy[-1]
    near_apron = any(distance_m(start, a.centroid_xy) < 500 for a in aprons)
    near_runway = distance_m(end, polygon_centroid(runway.polygon_xy)) < 500
    if near_apron and near_runway:
        pts = " ".join(f"{norm(px, py)[0]},{norm(px, py)[1]}" for px, py in ch.route_xy)
        channel_routes.append({"name": ch.name, "pts": pts})

long_v, long_len, short_v, short_len = polygon_main_axes(runway.polygon_xy)
rw_center = polygon_centroid(runway.polygon_xy)
seg_len = 150 + 50
n_seg_geom = max(1, int(long_len // seg_len))
n_seg = min(n_seg_geom, 6)
n_seg = min(n_seg, len(channel_routes))
n_lane = min(max(1, int(short_len // 12)), 8)

lane_centers = []
for s in range(n_seg):
    for l in range(n_lane):
        seg_offset = (s + 0.5 - n_seg / 2) * seg_len
        lane_offset = (l + 0.5 - n_lane / 2) * (short_len / n_lane)
        cx = rw_center[0] + long_v[0] * seg_offset + short_v[0] * lane_offset
        cy = rw_center[1] + long_v[1] * seg_offset + short_v[1] * lane_offset
        nx, ny = norm(cx, cy)
        lane_centers.append({"id": f"R{s+1}-{l+1}", "x": nx, "y": ny})

hangar_nx, hangar_ny = norm(hangar_x, hangar_y)

# ---------- 生成飞机调度计划 ----------
N_PLANES = 24
SERVICE_DUR = 15.0
TOW_DUR = 4.0
TAXI_DUR = 3.0
TK_DUR = 2.5
INTER_ARRIVAL = 2.0

planes = []
apron_names = [a.name for a in aprons]
for i in range(N_PLANES):
    apron = apron_names[i % 2]
    tow_start = (i // 2) * INTER_ARRIVAL
    tow_end = tow_start + TOW_DUR
    svc_start = tow_end
    svc_end = svc_start + SERVICE_DUR
    taxi_start = svc_end
    taxi_end = taxi_start + TAXI_DUR
    tk_start = taxi_end
    tk_end = tk_start + TK_DUR
    lane = lane_centers[i % len(lane_centers)]
    planes.append({
        "id": i + 1,
        "apron": apron,
        "tow_start": tow_start, "tow_end": tow_end,
        "svc_start": svc_start, "svc_end": svc_end,
        "taxi_start": taxi_start, "taxi_end": taxi_end,
        "tk_start": tk_start, "tk_end": tk_end,
        "lane": lane,
    })

SIM_END = max(p["tk_end"] for p in planes) + 2.0

planes_js = []
for p in planes:
    ac = next(a for a in apron_data if a["name"] == p["apron"])
    planes_js.append({
        "id": p["id"],
        "apron_cx": ac["cx"],
        "apron_cy": ac["cy"],
        "lane": p["lane"],
        "schedule": {
            "tow": [p["tow_start"], p["tow_end"]],
            "service": [p["svc_start"], p["svc_end"]],
            "taxi": [p["taxi_start"], p["taxi_end"]],
            "takeoff": [p["tk_start"], p["tk_end"]],
        },
    })

# ---------- 构建 SVG 片段 ----------
apron_svg = "\n".join(
    f'    <polygon points="{a["pts"]}" fill="#d4edda" stroke="#333" stroke-width="2"/>\n'
    f'    <text x="{a["cx"]}" y="{a["cy"]}" text-anchor="middle" '
    f'dominant-baseline="middle" font-size="14" fill="#333">{a["name"]}</text>'
    for a in apron_data
)

channel_svg = "\n".join(
    f'    <polyline points="{r["pts"]}" fill="none" stroke="#888" stroke-width="10" stroke-linecap="round"/>'
    for r in channel_routes
)

hangar_svg = (
    f'    <rect x="{hangar_nx-60}" y="{hangar_ny-120}" width="120" height="240" '
    f'fill="#cfe2f3" stroke="#333" stroke-width="2"/>\n'
    f'    <text x="{hangar_nx}" y="{hangar_ny-135}" text-anchor="middle" '
    f'font-size="14" fill="#333">机库</text>'
)

lane_svg = "\n".join(
    f'    <circle cx="{l["x"]}" cy="{l["y"]}" r="3" fill="#555"/>\n'
    f'    <text x="{l["x"]}" y="{l["y"]+12}" text-anchor="middle" font-size="9" fill="#333">{l["id"]}</text>'
    for l in lane_centers
)

# ---------- HTML 模板 ----------
HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<title>机场调度流程动画（概念示意）</title>
<style>
  body { margin: 0; font-family: "Microsoft YaHei", sans-serif; background: #f5f7fa; }
  #wrap { max-width: 1100px; margin: 20px auto; background: #fff; padding: 20px; border-radius: 8px; box-shadow: 0 2px 8px rgba(0,0,0,0.1); }
  h1 { text-align: center; font-size: 20px; margin-bottom: 10px; }
  #info { text-align: center; color: #666; margin-bottom: 10px; font-size: 14px; }
  svg { display: block; margin: 0 auto; border: 1px solid #ddd; background: #fafbfc; }
  #controls { display: flex; align-items: center; justify-content: center; gap: 12px; margin-top: 15px; flex-wrap: wrap; }
  button { padding: 6px 16px; cursor: pointer; }
  input[type=range] { width: 300px; }
  .legend { display: flex; justify-content: center; gap: 20px; margin-top: 12px; font-size: 13px; }
  .legend span { display: inline-flex; align-items: center; gap: 5px; }
  .dot { width: 14px; height: 14px; border-radius: 50%; display: inline-block; border: 1px solid #333; }
</style>
</head>
<body>
<div id="wrap">
  <h1>机场三级流水线调度动画（牵引 → 保障 → 起飞）</h1>
  <div id="info">真实布局：1 条跑道、2 个停机坪；保障时间已压缩便于观看</div>
  <svg id="stage" width="$W" height="$H" viewBox="0 0 $W $H">
    <!-- 跑道 -->
    <polygon points="$runway_pts" fill="#d0d0d0" stroke="#555" stroke-width="2"/>
    <!-- 停机坪 -->
$apron_svg
    <!-- 通道 -->
$channel_svg
    <!-- 机库 -->
$hangar_svg
    <!-- lane 中心点 -->
$lane_svg
    <!-- 飞机组 -->
    <g id="planes"></g>
  </svg>
  <div id="controls">
    <button id="btnPlay">播放</button>
    <button id="btnReset">重置</button>
    <span>进度</span>
    <input id="slider" type="range" min="0" max="1000" value="0">
    <span id="timeLabel">0.0s</span>
    <span>速度</span>
    <select id="speed">
      <option value="0.5">0.5x</option>
      <option value="1" selected>1x</option>
      <option value="2">2x</option>
      <option value="4">4x</option>
    </select>
  </div>
  <div class="legend">
    <span><i class="dot" style="background:#777"></i>等待</span>
    <span><i class="dot" style="background:#4682e0"></i>牵引</span>
    <span><i class="dot" style="background:#f5b041"></i>保障</span>
    <span><i class="dot" style="background:#3caea3"></i>滑行</span>
    <span><i class="dot" style="background:#e04f4f"></i>起飞</span>
  </div>
</div>
<script>
const HANGAR_X = $hangar_nx;
const HANGAR_Y = $hangar_ny;
const SIM_END = $SIM_END;
const planes = $planes_json;
const lanes = $lanes_json;

const stateColors = {
  wait: '#777777',
  tow: '#4682e0',
  service: '#f5b041',
  taxi: '#3caea3',
  takeoff: '#e04f4f',
  done: null
};

const svgPlanes = document.getElementById('planes');
const planeEls = planes.map(p => {
  const g = document.createElementNS('http://www.w3.org/2000/svg', 'g');
  const circle = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
  circle.setAttribute('r', '10');
  circle.setAttribute('stroke', '#222');
  circle.setAttribute('stroke-width', '1.5');
  const text = document.createElementNS('http://www.w3.org/2000/svg', 'text');
  text.setAttribute('text-anchor', 'middle');
  text.setAttribute('dominant-baseline', 'central');
  text.setAttribute('fill', '#fff');
  text.setAttribute('font-size', '10');
  text.setAttribute('font-weight', 'bold');
  text.textContent = p.id;
  g.appendChild(circle);
  g.appendChild(text);
  svgPlanes.appendChild(g);
  return { g, circle, text, p };
});

function getState(p, t) {
  const s = p.schedule;
  if (t < s.tow[0]) return 'wait';
  if (t < s.tow[1]) return 'tow';
  if (t < s.service[1]) return 'service';
  if (t < s.taxi[1]) return 'taxi';
  if (t < s.takeoff[1]) return 'takeoff';
  return 'done';
}

function lerp(a, b, u) { return a + (b - a) * Math.max(0, Math.min(1, u)); }

function pos(p, t) {
  const s = p.schedule;
  if (t < s.tow[0]) {
    return { x: HANGAR_X - 25 + (p.id % 3) * 25, y: HANGAR_Y - 80 + (p.id % 8) * 22 };
  }
  if (t < s.tow[1]) {
    const u = (t - s.tow[0]) / (s.tow[1] - s.tow[0]);
    return { x: lerp(HANGAR_X, p.apron_cx, u), y: lerp(HANGAR_Y, p.apron_cy, u) };
  }
  if (t < s.service[1]) {
    const u = (t - s.service[0]) / (s.service[1] - s.service[0]);
    const ang = p.id * 1.3 + u * 6;
    return { x: p.apron_cx + Math.cos(ang) * 25, y: p.apron_cy + Math.sin(ang) * 18 };
  }
  if (t < s.taxi[1]) {
    const u = (t - s.taxi[0]) / (s.taxi[1] - s.taxi[0]);
    return { x: lerp(p.apron_cx, p.lane.x, u), y: lerp(p.apron_cy, p.lane.y, u) };
  }
  if (t < s.takeoff[1]) {
    const u = (t - s.takeoff[0]) / (s.takeoff[1] - s.takeoff[0]);
    return { x: lerp(p.lane.x, p.lane.x + 120, u), y: p.lane.y };
  }
  return { x: p.lane.x + 140, y: p.lane.y };
}

let currentT = 0;
let playing = false;
let lastFrame = 0;
let speed = 1;

function update(t) {
  currentT = Math.max(0, Math.min(SIM_END, t));
  document.getElementById('slider').value = currentT / SIM_END * 1000;
  document.getElementById('timeLabel').textContent = currentT.toFixed(1) + 's';
  for (const { g, circle, text, p } of planeEls) {
    const st = getState(p, currentT);
    if (st === 'done') {
      g.setAttribute('display', 'none');
      continue;
    }
    g.setAttribute('display', 'inline');
    const pt = pos(p, currentT);
    circle.setAttribute('cx', pt.x);
    circle.setAttribute('cy', pt.y);
    circle.setAttribute('fill', stateColors[st]);
    text.setAttribute('x', pt.x);
    text.setAttribute('y', pt.y);
  }
}

function loop(now) {
  if (!playing) return;
  if (lastFrame) {
    const dt = (now - lastFrame) / 1000 * speed;
    currentT += dt;
    if (currentT >= SIM_END) {
      currentT = SIM_END;
      playing = false;
      document.getElementById('btnPlay').textContent = '播放';
    }
    update(currentT);
  }
  lastFrame = now;
  requestAnimationFrame(loop);
}

document.getElementById('btnPlay').addEventListener('click', () => {
  playing = !playing;
  document.getElementById('btnPlay').textContent = playing ? '暂停' : '播放';
  if (playing) {
    if (currentT >= SIM_END) currentT = 0;
    lastFrame = 0;
    requestAnimationFrame(loop);
  }
});

document.getElementById('btnReset').addEventListener('click', () => {
  playing = false;
  document.getElementById('btnPlay').textContent = '播放';
  update(0);
});

document.getElementById('slider').addEventListener('input', (e) => {
  playing = false;
  document.getElementById('btnPlay').textContent = '播放';
  update(e.target.value / 1000 * SIM_END);
});

document.getElementById('speed').addEventListener('change', (e) => {
  speed = parseFloat(e.target.value);
});

update(0);
</script>
</body>
</html>
"""

html = Template(HTML_TEMPLATE).substitute(
    W=W,
    H=H,
    runway_pts=runway_pts,
    apron_svg=apron_svg,
    channel_svg=channel_svg,
    hangar_svg=hangar_svg,
    lane_svg=lane_svg,
    hangar_nx=hangar_nx,
    hangar_ny=hangar_ny,
    SIM_END=SIM_END,
    planes_json=json.dumps(planes_js, ensure_ascii=False),
    lanes_json=json.dumps(lane_centers, ensure_ascii=False),
)

OUT_PATH.write_text(html, encoding="utf-8")
print(f"HTML 动画已保存: {OUT_PATH}")
print(f"画布尺寸: {W} x {H}, 模拟时长: {SIM_END:.1f}s, 展示飞机数: {N_PLANES}")
