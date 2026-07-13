#!/usr/bin/env python3
"""根据调度结果生成飞机调度过程 HTML 交互动画。"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim.geo import distance_m, nearest_long_edge_projection


def time_to_sec(t: str, base="2026-06-27 15:00:00") -> float:
    """HH:MM:SS 字符串转成相对于 base 的秒数。"""
    from datetime import datetime
    fmt = "%Y-%m-%d %H:%M:%S"
    dt = datetime.strptime(f"2026-06-27 {t}", fmt)
    base_dt = datetime.strptime(base, fmt)
    return (dt - base_dt).total_seconds()


def load_data():
    scenario = parse_scenario(ROOT / "data" / "AirportSim2.xml")
    module_a = json.loads((ROOT / "output" / "schedules" / "module_a_result.json").read_text(encoding="utf-8"))
    schedule = json.loads((ROOT / "output" / "schedules" / "schedule.json").read_text(encoding="utf-8"))
    return scenario, module_a, schedule


def build_airport_geo(scenario, schedule):
    """构建机场几何对象,坐标已经以米为单位的绝对 xy。"""
    hangar_xy = scenario.hangars[0].position_latlon
    # 解析器里 hangar.position_latlon 是 [lat, lon],需要转成 xy
    from airport_sim.geo import latlon_to_xy, polygon_main_axes
    ref_lat = scenario.ref_lat
    hangar_xy = latlon_to_xy(hangar_xy, ref_lat)

    aprons = []
    for a in scenario.aprons:
        aprons.append({"name": a.name, "poly": a.polygon_xy})

    runways = []
    for r in scenario.runways:
        runways.append({"name": r.name, "poly": r.polygon_xy})

    channels = []
    for ch in scenario.channels:
        channels.append({"name": ch.name, "route": ch.route_xy})

    # 计算每条虚拟跑道的矩形多边形,用于在动画中画出 lane 分隔
    runway_lanes = []
    for r in scenario.runways:
        long_v, long_len, short_v, short_len = polygon_main_axes(r.polygon_xy)
        lanes = [rw for rw in schedule.get("runway_lanes", []) if "center_xy" in rw]
        n_lane = len(lanes)
        lane_width = short_len / max(1, n_lane)
        for rw in lanes:
            cx, cy = rw["center_xy"]
            dx_long = long_v[0] * long_len / 2
            dy_long = long_v[1] * long_len / 2
            dx_short = short_v[0] * lane_width / 2
            dy_short = short_v[1] * lane_width / 2
            poly = [
                [cx + dx_long + dx_short, cy + dy_long + dy_short],
                [cx + dx_long - dx_short, cy + dy_long - dy_short],
                [cx - dx_long - dx_short, cy - dy_long - dy_short],
                [cx - dx_long + dx_short, cy - dy_long + dy_short],
            ]
            runway_lanes.append({
                "id": rw["id"],
                "poly": poly,
                "center_xy": rw["center_xy"],
            })

    return {"hangar": hangar_xy, "aprons": aprons, "runways": runways, "channels": channels, "runway_lanes": runway_lanes}


def distribute_along_route(points, t0, t1):
    """沿折线 points 从 t0 到 t1 按路程比例生成轨迹点。"""
    if not points:
        return []
    if len(points) == 1:
        return [{"t": t0, "x": points[0][0], "y": points[0][1]}]

    total_len = 0.0
    for i in range(len(points) - 1):
        total_len += distance_m(points[i], points[i + 1])
    if total_len < 1e-6:
        return [{"t": t0, "x": points[0][0], "y": points[0][1]},
                {"t": t1, "x": points[-1][0], "y": points[-1][1]}]

    result = []
    cum_len = 0.0
    for i, pt in enumerate(points):
        if i == 0:
            t = t0
        elif i == len(points) - 1:
            t = t1
        else:
            cum_len += distance_m(points[i - 1], pt)
            t = t0 + (t1 - t0) * (cum_len / total_len)
        result.append({"t": t, "x": pt[0], "y": pt[1]})
    return result


def dedup_points(points, min_dist=1.0):
    """删除距离过近的点。"""
    if not points:
        return points
    out = [points[0]]
    for pt in points[1:]:
        if distance_m(pt, out[-1]) > min_dist:
            out.append(pt)
    return out


def build_plane_tracks(scenario, module_a, schedule):
    """为每架飞机构建沿实际路线行进的轨迹点 (t, x, y, state)。"""
    ref_lat = scenario.ref_lat
    hangar_xy = scenario.hangars[0].position_latlon
    from airport_sim.geo import latlon_to_xy, polygon_main_axes
    hangar_xy = latlon_to_xy(hangar_xy, ref_lat)

    # 从 schedule.json 建立 plane_id -> runway_center 的映射
    runway_centers = {}
    for rw in schedule.get("runway_lanes", []):
        if "center_xy" in rw:
            runway_centers[rw["id"]] = rw["center_xy"]

    # 从 schedule.csv 建立 plane_id -> (slot_x, slot_y, runway)
    schedule_csv = (ROOT / "output" / "schedules" / "schedule.csv").read_text(encoding="utf-8").splitlines()
    slot_info = {}
    for line in schedule_csv[1:]:
        parts = line.split(",")
        pid = int(parts[0])
        slot_x = float(parts[3])
        slot_y = float(parts[4])
        runway = parts[10]
        slot_info[pid] = {"slot": [slot_x, slot_y], "runway": runway}

    apron_polygons = {a.name: a.polygon_xy for a in scenario.aprons}

    # 匹配牵引路线:起点离机库近,终点离停机坪近
    tow_routes = {}
    for ch in scenario.channels:
        if not ch.route_xy or len(ch.route_xy) < 2:
            continue
        start = ch.route_xy[0]
        end = ch.route_xy[-1]
        if distance_m(start, hangar_xy) > 300:
            continue
        best_apron = None
        best_dist = float("inf")
        for a in scenario.aprons:
            d = distance_m(end, a.centroid_xy)
            if d < best_dist:
                best_dist = d
                best_apron = a.name
        if best_apron and best_dist < 500 and best_apron not in tow_routes:
            tow_routes[best_apron] = ch.route_xy

    # 匹配滑行通道:起点在停机坪附近,终点在跑道附近
    taxi_channels = {}
    for ch in scenario.channels:
        if not ch.route_xy or len(ch.route_xy) < 2:
            continue
        start = ch.route_xy[0]
        end = ch.route_xy[-1]
        best_apron = None
        best_dist = float("inf")
        for a in scenario.aprons:
            d = distance_m(start, a.centroid_xy)
            if d < best_dist:
                best_dist = d
                best_apron = a.name
        near_runway = False
        for r in scenario.runways:
            rw_center = [(r.bounds["min_x"] + r.bounds["max_x"]) / 2,
                         (r.bounds["min_y"] + r.bounds["max_y"]) / 2]
            if distance_m(end, rw_center) < 500:
                near_runway = True
                break
        if best_apron and best_dist < 500 and near_runway and best_apron not in taxi_channels:
            taxi_channels[best_apron] = ch.route_xy

    # 计算跑道长边方向和长度,用于起飞动画
    runway_takeoff_dir = [1, 0]
    runway_length = 0.0
    if scenario.runways:
        long_v, long_len, _, _ = polygon_main_axes(scenario.runways[0].polygon_xy)
        runway_takeoff_dir = list(long_v)
        runway_length = long_len

    tracks = []
    for p in module_a["planes"]:
        pid = p["id"]
        timeline = p.get("timeline", [])
        info = slot_info.get(pid, {})
        slot = info.get("slot", [hangar_xy[0], hangar_xy[1]])
        runway_id = info.get("runway", "")
        apron_name = p.get("apron", "")
        runway_center = runway_centers.get(runway_id, [0, 0])

        # 该停机坪的牵引终点/卸货点
        unload = hangar_xy
        if apron_name in tow_routes:
            unload = tow_routes[apron_name][-1]
        elif apron_name in apron_polygons:
            proj, _ = nearest_long_edge_projection(hangar_xy, apron_polygons[apron_name])
            unload = proj

        points = []
        for ev in timeline:
            state = ev["state"]
            t0 = time_to_sec(ev["start_time"])
            t1 = time_to_sec(ev["end_time"])

            if state == "hangar_wait":
                points.append({"t": t0, "x": hangar_xy[0], "y": hangar_xy[1], "state": "hangar"})
            elif state == "tow_outbound":
                route = tow_routes.get(apron_name, [hangar_xy, unload])
                pts = distribute_along_route(route, t0, t1)
                for pt in pts:
                    pt["state"] = "tow"
                points.extend(pts)
            elif state == "apron_taxi":
                pts = distribute_along_route([unload, slot], t0, t1)
                for pt in pts:
                    pt["state"] = "taxi"
                points.extend(pts)
            elif state in ("service_queue", "service"):
                points.append({"t": t0, "x": slot[0], "y": slot[1], "state": "service"})
                points.append({"t": t1, "x": slot[0], "y": slot[1], "state": "service"})
            elif state == "ready_wait_takeoff":
                ch_route = taxi_channels.get(apron_name, [])
                if ch_route:
                    entry = ch_route[0]
                    exit_pt = ch_route[-1]
                else:
                    entry = slot
                    exit_pt = runway_center if runway_center != [0, 0] else slot

                # ready 阶段:从停机位滑到通道出口(跑道入口)
                path = [slot, entry]
                if len(ch_route) > 2:
                    path.extend(ch_route[1:-1])
                path.append(exit_pt)
                path = dedup_points(path)

                pts = distribute_along_route(path, t0, t1)
                for pt in pts:
                    pt["state"] = "ready"
                points.extend(pts)
            elif state == "takeoff":
                # takeoff 阶段:从通道出口沿跑道长边方向滑跑到跑道末端
                ch_route = taxi_channels.get(apron_name, [])
                if ch_route:
                    start_xy = ch_route[-1]
                elif runway_center != [0, 0]:
                    start_xy = runway_center
                else:
                    start_xy = slot

                # 沿跑道长边方向,从入口滑到远端
                end_xy = [
                    start_xy[0] + runway_takeoff_dir[0] * (runway_length / 2),
                    start_xy[1] + runway_takeoff_dir[1] * (runway_length / 2),
                ]
                pts = distribute_along_route([start_xy, end_xy], t0, t1)
                for pt in pts:
                    pt["state"] = "takeoff"
                points.extend(pts)
            elif state == "ready":
                points.append({"t": t0, "x": slot[0], "y": slot[1], "state": "ready"})
                points.append({"t": t1, "x": slot[0], "y": slot[1], "state": "ready"})

        if points:
            tracks.append({
                "id": pid,
                "type": p["type"],
                "apron": apron_name,
                "points": points,
                "departed": any(ev["state"] == "takeoff" for ev in timeline),
            })

    return tracks


def generate_html(geo, tracks, duration_sec, output_path):
    """生成 HTML 交互动画。"""
    # 计算显示范围
    all_x = [geo["hangar"][0]]
    all_y = [geo["hangar"][1]]
    for a in geo["aprons"]:
        for x, y in a["poly"]:
            all_x.append(x)
            all_y.append(y)
    for r in geo["runways"]:
        for x, y in r["poly"]:
            all_x.append(x)
            all_y.append(y)
    for t in tracks:
        for p in t["points"]:
            all_x.append(p["x"])
            all_y.append(p["y"])

    margin = 100
    min_x, max_x = min(all_x) - margin, max(all_x) + margin
    min_y, max_y = min(all_y) - margin, max(all_y) + margin

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>机场飞机调度动画</title>
<style>
  body {{ font-family: Arial, sans-serif; margin: 0; background: #f5f5f5; }}
  #container {{ max-width: 1200px; margin: 0 auto; padding: 20px; }}
  h1 {{ text-align: center; }}
  #canvas-wrap {{ background: #fff; border: 1px solid #ccc; position: relative; }}
  canvas {{ display: block; width: 100%; height: auto; }}
  #controls {{ margin-top: 10px; display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }}
  button {{ padding: 8px 16px; font-size: 14px; cursor: pointer; }}
  input[type=range] {{ flex: 1; min-width: 200px; }}
  #info {{ margin-top: 10px; font-size: 14px; }}
  .legend {{ margin-top: 10px; font-size: 13px; }}
  .legend span {{ display: inline-block; margin-right: 15px; }}
  .dot {{ display: inline-block; width: 12px; height: 12px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }}
</style>
</head>
<body>
<div id="container">
  <h1>机场飞机调度动画</h1>
  <div id="canvas-wrap">
    <canvas id="simCanvas" width="1100" height="700"></canvas>
  </div>
  <div id="controls">
    <button id="playBtn">播放</button>
    <button id="resetBtn">重置</button>
    <label>速度: <select id="speedSel">
      <option value="1">1x</option>
      <option value="5">5x</option>
      <option value="10" selected>10x</option>
      <option value="30">30x</option>
      <option value="60">60x</option>
    </select></label>
    <input type="range" id="timeSlider" min="0" max="{duration_sec}" value="0" step="1">
    <span id="timeDisplay">15:00:00</span>
  </div>
  <div id="info">已起飞: 0 / {len([t for t in tracks if t['departed']])}</div>
  <div class="legend">
    <span><i class="dot" style="background:#999"></i>机库等待</span>
    <span><i class="dot" style="background:#3498db"></i>牵引车拖运</span>
    <span><i class="dot" style="background:#f1c40f"></i>停机坪滑行</span>
    <span><i class="dot" style="background:#e74c3c"></i>保障/等待</span>
    <span><i class="dot" style="background:#2ecc71"></i>ready/滑向跑道</span>
    <span><i class="dot" style="background:#9b59b6"></i>起飞</span>
  </div>
</div>
<script>
"use strict";
const geo = __GEO_JSON__;
const tracks = __TRACKS_JSON__;
const duration = {duration_sec};
const viewBox = {{minX:{min_x}, minY:{min_y}, maxX:{max_x}, maxY:{max_y}}};

const canvas = document.getElementById('simCanvas');
const ctx = canvas.getContext('2d');
const playBtn = document.getElementById('playBtn');
const resetBtn = document.getElementById('resetBtn');
const speedSel = document.getElementById('speedSel');
const slider = document.getElementById('timeSlider');
const timeDisplay = document.getElementById('timeDisplay');
const info = document.getElementById('info');

let currentTime = 0;
let isPlaying = false;
let lastFrame = null;

const stateColors = {{
  hangar: '#999999',
  tow: '#3498db',
  taxi: '#f1c40f',
  service: '#e74c3c',
  ready: '#2ecc71',
  takeoff: '#9b59b6'
}};

function fmtTime(sec) {{
  const h = Math.floor(sec / 3600);
  const m = Math.floor((sec % 3600) / 60);
  const s = Math.floor(sec % 60);
  return String(15 + h).padStart(2, '0') + ':' + String(m).padStart(2, '0') + ':' + String(s).padStart(2, '0');
}}

function worldToCanvas(x, y) {{
  const pad = 50;
  const w = canvas.width - 2 * pad;
  const h = canvas.height - 2 * pad;
  const sx = (x - viewBox.minX) / (viewBox.maxX - viewBox.minX);
  const sy = 1 - (y - viewBox.minY) / (viewBox.maxY - viewBox.minY);
  return [pad + sx * w, pad + sy * h];
}}

function drawPoly(poly, fill, stroke, lineWidth=1) {{
  if (!poly || poly.length < 3) return;
  ctx.beginPath();
  const [x0, y0] = worldToCanvas(poly[0][0], poly[0][1]);
  ctx.moveTo(x0, y0);
  for (let i = 1; i < poly.length; i++) {{
    const [x, y] = worldToCanvas(poly[i][0], poly[i][1]);
    ctx.lineTo(x, y);
  }}
  ctx.closePath();
  ctx.fillStyle = fill;
  ctx.fill();
  ctx.strokeStyle = stroke;
  ctx.lineWidth = lineWidth;
  ctx.stroke();
}}

function drawRoute(route, stroke, lineWidth=2) {{
  if (!route || route.length < 2) return;
  ctx.beginPath();
  const [x0, y0] = worldToCanvas(route[0][0], route[0][1]);
  ctx.moveTo(x0, y0);
  for (let i = 1; i < route.length; i++) {{
    const [x, y] = worldToCanvas(route[i][0], route[i][1]);
    ctx.lineTo(x, y);
  }}
  ctx.strokeStyle = stroke;
  ctx.lineWidth = lineWidth;
  ctx.stroke();
}}

function getPlanePos(track, t) {{
  const pts = track.points;
  if (t <= pts[0].t) return pts[0];
  if (t >= pts[pts.length - 1].t) return pts[pts.length - 1];
  for (let i = 0; i < pts.length - 1; i++) {{
    const p0 = pts[i];
    const p1 = pts[i+1];
    if (t >= p0.t && t <= p1.t) {{
      const ratio = (t - p0.t) / (p1.t - p0.t);
      return {{
        x: p0.x + (p1.x - p0.x) * ratio,
        y: p0.y + (p1.y - p0.y) * ratio,
        state: p1.state
      }};
    }}
  }}
  return pts[pts.length - 1];
}}

function drawScene() {{
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // 停机坪
  for (const a of geo.aprons) {{
    drawPoly(a.poly, 'rgba(200,230,200,0.5)', '#2ecc71', 2);
  }}
  // 跑道
  for (const r of geo.runways) {{
    drawPoly(r.poly, 'rgba(180,180,180,0.5)', '#7f8c8d', 2);
  }}
  // 虚拟跑道 lane
  for (const rw of geo.runway_lanes) {{
    drawPoly(rw.poly, 'rgba(220,220,220,0.3)', '#555', 1);
    const [cx, cy] = worldToCanvas(rw.center_xy[0], rw.center_xy[1]);
    ctx.fillStyle = '#333';
    ctx.font = '10px Arial';
    ctx.textAlign = 'center';
    ctx.fillText(rw.id, cx, cy);
    ctx.textAlign = 'left';
  }}
  // 通道
  for (const c of geo.channels) {{
    drawRoute(c.route, 'rgba(52,152,219,0.6)', 2);
  }}
  // 机库
  const [hx, hy] = worldToCanvas(geo.hangar[0], geo.hangar[1]);
  ctx.fillStyle = '#34495e';
  ctx.beginPath();
  ctx.arc(hx, hy, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#000';
  ctx.font = '12px Arial';
  ctx.fillText('机库', hx + 8, hy);

  // 飞机
  let departedCount = 0;
  for (const t of tracks) {{
    const pos = getPlanePos(t, currentTime);
    const [px, py] = worldToCanvas(pos.x, pos.y);
    ctx.fillStyle = stateColors[pos.state] || '#000';
    ctx.beginPath();
    ctx.arc(px, py, 4, 0, Math.PI * 2);
    ctx.fill();
    if (pos.state === 'takeoff') departedCount++;
  }}

  // 时间
  ctx.fillStyle = '#000';
  ctx.font = 'bold 14px Arial';
  ctx.fillText('仿真时间: ' + fmtTime(currentTime), 60, 30);

  info.textContent = '已起飞: ' + departedCount + ' / ' + tracks.filter(t => t.departed).length;
}}

function update(ts) {{
  if (!isPlaying) return;
  if (lastFrame === null) lastFrame = ts;
  const dt = (ts - lastFrame) / 1000;
  lastFrame = ts;
  const speed = parseInt(speedSel.value);
  currentTime += dt * speed;
  if (currentTime >= duration) {{
    currentTime = duration;
    isPlaying = false;
    playBtn.textContent = '播放';
  }}
  slider.value = currentTime;
  timeDisplay.textContent = fmtTime(currentTime);
  drawScene();
  if (isPlaying) requestAnimationFrame(update);
}}

playBtn.addEventListener('click', () => {{
  isPlaying = !isPlaying;
  playBtn.textContent = isPlaying ? '暂停' : '播放';
  if (isPlaying) {{
    lastFrame = null;
    requestAnimationFrame(update);
  }}
}});

resetBtn.addEventListener('click', () => {{
  isPlaying = false;
  playBtn.textContent = '播放';
  currentTime = 0;
  slider.value = 0;
  timeDisplay.textContent = fmtTime(0);
  drawScene();
}});

slider.addEventListener('input', () => {{
  currentTime = parseFloat(slider.value);
  timeDisplay.textContent = fmtTime(currentTime);
  drawScene();
}});

speedSel.addEventListener('change', () => {{}});

drawScene();
</script>
</body>
</html>
"""

    import json as _json
    html = html.replace("__GEO_JSON__", _json.dumps(geo, ensure_ascii=False))
    html = html.replace("__TRACKS_JSON__", _json.dumps(tracks, ensure_ascii=False))

    output_path.write_text(html, encoding="utf-8")
    print(f"动画已生成: {output_path}")


def main():
    scenario, module_a, schedule = load_data()
    geo = build_airport_geo(scenario, schedule)
    tracks = build_plane_tracks(scenario, module_a, schedule)
    duration = scenario.duration_sec
    output = ROOT / "output" / "flight_animation.html"
    generate_html(geo, tracks, duration, output)


if __name__ == "__main__":
    main()
