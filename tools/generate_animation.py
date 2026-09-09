#!/usr/bin/env python3
"""根据调度结果生成飞机调度过程 HTML 交互动画。"""
import json
import math
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim.geo import distance_m, nearest_long_edge_projection

def _takeoff_direction_sign(scenario, config_path=None):
    """根据配置中的风向和跑道长轴,计算统一起飞方向符号。

    direction_from_deg 表示风吹来的方向(0=北,90=东)。
    飞机逆风起飞,因此起飞方向与风向相同。
    若风向与跑道长轴正方向夹角小于90°,返回 +1,否则返回 -1。
    """
    if config_path is None:
        config_path = ROOT / "config" / "sim_config.toml"
    if not config_path.exists():
        return 1
    cfg = tomllib.loads(config_path.read_text(encoding="utf-8"))
    wind = cfg.get("wind", {})
    from_deg = wind.get("direction_from_deg")
    if from_deg is None:
        return 1

    from airport_sim.geo import polygon_main_axes
    long_v, _, _, _ = polygon_main_axes(scenario.runways[0].polygon_xy)
    rad = math.radians(float(from_deg))
    # 风向:风吹来的方向,转换为向量(东,北)
    wind_x = math.sin(rad)
    wind_y = math.cos(rad)
    dot = wind_x * long_v[0] + wind_y * long_v[1]
    return 1 if dot >= 0 else -1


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
        long_v, _, _, _ = polygon_main_axes(a.polygon_xy)
        heading = math.atan2(long_v[1], long_v[0])
        aprons.append({"name": a.name, "poly": a.polygon_xy, "heading": heading})

    runways = []
    for r in scenario.runways:
        runways.append({"name": r.name, "poly": r.polygon_xy})

    channels = []
    for ch in scenario.channels:
        channels.append({"name": ch.name, "route": ch.route_xy})

    # 计算每条虚拟跑道的矩形多边形,用于在动画中画出 lane 分隔
    runway_lanes = []
    for r in scenario.runways:
        lanes = [rw for rw in schedule.get("runway_lanes", []) if "center_xy" in rw]
        if not lanes:
            continue
        long_v, long_len, short_v, short_len, seg_len, lane_width, n_seg, n_lane = \
            _lane_grid_dims(lanes, r.polygon_xy)

        for idx, rw in enumerate(lanes):
            cx, cy = rw["center_xy"]
            dx_long = long_v[0] * seg_len / 2
            dy_long = long_v[1] * seg_len / 2
            dx_short = short_v[0] * lane_width / 2
            dy_short = short_v[1] * lane_width / 2
            poly = [
                [cx + dx_long + dx_short, cy + dy_long + dy_short],
                [cx + dx_long - dx_short, cy + dy_long - dy_short],
                [cx - dx_long - dx_short, cy - dy_long - dy_short],
                [cx - dx_long + dx_short, cy - dy_long + dy_short],
            ]
            # 标签放在 lane 中心略微向短轴正方向偏移,避免 lane 分隔线压字
            label_xy = [
                cx + short_v[0] * lane_width * 0.15,
                cy + short_v[1] * lane_width * 0.15,
            ]
            seg_idx, lane_idx = _parse_runway_id(rw["id"])
            runway_lanes.append({
                "id": rw["id"],
                "poly": poly,
                "center_xy": rw["center_xy"],
                "label_xy": label_xy,
                "idx": idx,
                "seg_idx": seg_idx,
                "lane_idx": lane_idx,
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


def _parse_runway_id(rw_id: str):
    """R3-2 -> (segment_index=3, lane_index=2)。"""
    seg_part, lane_part = rw_id.split("-")
    return int(seg_part[1:]), int(lane_part)


def _lane_grid_dims(runway_lanes, runway_poly):
    """从 schedule 的 lane 中心点反推每段长、每条宽以及跑道主轴。"""
    from airport_sim.geo import polygon_main_axes
    long_v, long_len, short_v, short_len = polygon_main_axes(runway_poly)

    # 按 segment 分组
    seg_centers = {}
    seg_lane_offsets = {}
    for rw in runway_lanes:
        seg, lane = _parse_runway_id(rw["id"])
        seg_centers.setdefault(seg, []).append(rw["center_xy"])
        seg_lane_offsets.setdefault(seg, []).append((lane, rw["center_xy"]))

    n_seg = len(seg_centers)
    n_lane = max(len(v) for v in seg_lane_offsets.values()) if seg_lane_offsets else 1

    if n_seg <= 1:
        seg_len = long_len
    else:
        centers = []
        for seg in sorted(seg_centers):
            pts = seg_centers[seg]
            c = [sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)]
            centers.append(c)
        spacings = []
        for i in range(1, len(centers)):
            d = (centers[i][0] - centers[i - 1][0]) * long_v[0] + \
                (centers[i][1] - centers[i - 1][1]) * long_v[1]
            spacings.append(d)
        seg_len = sum(spacings) / len(spacings)

    if n_lane <= 1:
        lane_width = short_len
    else:
        # 取 segment 1(或任意)的 lane 中心,计算相邻 lane 在短轴方向上的间距
        sample_seg = min(seg_lane_offsets)
        offsets = []
        for lane, c in seg_lane_offsets[sample_seg]:
            offsets.append((lane, (c[0] - seg_centers[sample_seg][0][0]) * short_v[0] +
                                (c[1] - seg_centers[sample_seg][0][1]) * short_v[1]))
        offsets.sort()
        diffs = [offsets[i][1] - offsets[i - 1][1] for i in range(1, len(offsets))]
        lane_width = sum(diffs) / len(diffs) if diffs else short_len

    return long_v, long_len, short_v, short_len, seg_len, lane_width, n_seg, n_lane


def _lane_takeoff_path(start_xy, runway_id, runway_centers, runway_poly,
                       runway_lanes, direction_sign=1, safety_margin=10.0):
    """生成统一起飞方向的 takeoff 路径。

    direction_sign=+1 表示所有飞机都向跑道东北端(长边正方向)起飞;
    direction_sign=-1 表示都向西南端起飞。
    飞机会先从通道出口滑到所在 segment 起飞端的反方向端(hold 端),再沿 lane 滑跑到起飞端。
    """
    lane_center = runway_centers.get(runway_id)
    if lane_center is None or len(runway_poly) < 2 or not runway_lanes:
        return [start_xy, start_xy]

    long_v, _, short_v, _, seg_len, _, _, _ = _lane_grid_dims(runway_lanes, runway_poly)
    half = seg_len / 2.0

    # lane 两端点: ep1=西南端, ep2=东北端
    ep1 = [lane_center[0] - long_v[0] * half, lane_center[1] - long_v[1] * half]
    ep2 = [lane_center[0] + long_v[0] * half, lane_center[1] + long_v[1] * half]

    if direction_sign >= 0:
        hold_pt, takeoff_pt = ep1, ep2  # 在西南端等待,向东北起飞
        takeoff_sign = 1.0
    else:
        hold_pt, takeoff_pt = ep2, ep1  # 在东北端等待,向西南起飞
        takeoff_sign = -1.0

    # 起飞端留安全余量
    end_pt = [
        takeoff_pt[0] - long_v[0] * safety_margin * takeoff_sign,
        takeoff_pt[1] - long_v[1] * safety_margin * takeoff_sign,
    ]

    path = dedup_points([start_xy, hold_pt, end_pt], min_dist=1.0)
    if len(path) < 2:
        path = [start_xy, end_pt]
    return path


def build_plane_tracks(scenario, module_a, schedule, direction_sign=1):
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
        # CSV 列索引：0=plane_id, 3=slot_x, 4=slot_y, 20=runway
        runway = parts[20]
        slot_info[pid] = {"slot": [slot_x, slot_y], "runway": runway}

    apron_polygons = {a.name: a.polygon_xy for a in scenario.aprons}

    # 加载机型尺寸,用于在停机位画出带长宽的飞机
    aircraft_specs = tomllib.loads(
        (ROOT / "config" / "aircraft_specs.toml").read_text(encoding="utf-8")
    )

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
                # takeoff 阶段:从通道出口进入分配的虚拟跑道,再滑跑到该 lane 远端
                ch_route = taxi_channels.get(apron_name, [])
                if ch_route:
                    start_xy = ch_route[-1]
                elif runway_center != [0, 0]:
                    start_xy = runway_center
                else:
                    start_xy = slot

                path = _lane_takeoff_path(
                    start_xy, runway_id, runway_centers,
                    scenario.runways[0].polygon_xy,
                    schedule.get("runway_lanes", []),
                    direction_sign=direction_sign
                )
                pts = distribute_along_route(path, t0, t1)
                for pt in pts:
                    pt["state"] = "takeoff"
                points.extend(pts)
            elif state == "ready":
                points.append({"t": t0, "x": slot[0], "y": slot[1], "state": "ready"})
                points.append({"t": t1, "x": slot[0], "y": slot[1], "state": "ready"})

        if points:
            takeoff_times = [pt["t"] for pt in points if pt["state"] == "takeoff"]
            service_times = [pt["t"] for pt in points if pt["state"] == "service"]
            spec = aircraft_specs.get(p["type"], {})
            tracks.append({
                "id": pid,
                "type": p["type"],
                "apron": apron_name,
                "points": points,
                "departed": bool(takeoff_times),
                "takeoff_start": takeoff_times[0] if takeoff_times else None,
                "takeoff_end": takeoff_times[-1] if takeoff_times else None,
                "service_start": service_times[0] if service_times else None,
                "service_end": service_times[-1] if service_times else None,
                "length": spec.get("length", 5.0),
                "width": spec.get("width", 3.0),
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
  #tooltip {{ position: fixed; display: none; background: rgba(0,0,0,0.85); color: #fff; padding: 8px 12px; border-radius: 5px; font-size: 12px; pointer-events: none; z-index: 1000; line-height: 1.6; box-shadow: 0 2px 8px rgba(0,0,0,0.3); }}
  #canvas-wrap {{ cursor: crosshair; }}
  #canvas-wrap:active {{ cursor: grabbing; }}
  .hint {{ text-align: center; font-size: 12px; color: #666; margin-top: 6px; }}
</style>
</head>
<body>
<div id="tooltip"></div>
<div id="container">
  <h1>机场飞机调度动画</h1>
  <div id="canvas-wrap">
    <canvas id="simCanvas" width="1100" height="700"></canvas>
  </div>
  <div class="hint">滚轮缩放 · 拖拽平移 · 悬停飞机查看详情</div>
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
    <span><i class="dot" style="background:#e74c3c"></i>保障/等待（带进度条）</span>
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
const tooltip = document.getElementById('tooltip');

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

const viewTransform = {{scale: 1, panX: 0, panY: 0}};
let hoveredTrack = null;

function worldToCanvas(x, y) {{
  const pad = 50;
  const w = canvas.width - 2 * pad;
  const h = canvas.height - 2 * pad;
  const sx = (x - viewBox.minX) / (viewBox.maxX - viewBox.minX);
  const sy = 1 - (y - viewBox.minY) / (viewBox.maxY - viewBox.minY);
  const px = pad + sx * w;
  const py = pad + sy * h;
  const cx = canvas.width / 2;
  const cy = canvas.height / 2;
  return [
    viewTransform.scale * (px - cx) + cx + viewTransform.panX,
    viewTransform.scale * (py - cy) + cy + viewTransform.panY
  ];
}}

function canvasToWorld(px, py) {{
  const pad = 50;
  const w = canvas.width - 2 * pad;
  const h = canvas.height - 2 * pad;
  const cx = canvas.width / 2;
  const cy = canvas.height / 2;
  const x = ((px - cx - viewTransform.panX) / viewTransform.scale + cx - pad) / w;
  const y = ((py - cy - viewTransform.panY) / viewTransform.scale + cy - pad) / h;
  return [
    viewBox.minX + x * (viewBox.maxX - viewBox.minX),
    viewBox.maxY - y * (viewBox.maxY - viewBox.minY)
  ];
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
  if (t <= pts[0].t) return {{...pts[0], idx: 0, ratio: 0}};
  if (t >= pts[pts.length - 1].t) return {{...pts[pts.length - 1], idx: pts.length - 1, ratio: 1}};
  for (let i = 0; i < pts.length - 1; i++) {{
    const p0 = pts[i];
    const p1 = pts[i+1];
    if (t >= p0.t && t <= p1.t) {{
      const ratio = (t - p0.t) / (p1.t - p0.t);
      return {{
        x: p0.x + (p1.x - p0.x) * ratio,
        y: p0.y + (p1.y - p0.y) * ratio,
        state: p1.state,
        idx: i + 1,
        ratio: ratio
      }};
    }}
  }}
  return {{...pts[pts.length - 1], idx: pts.length - 1, ratio: 1}};
}}

function getHeading(track, pos) {{
  const pts = track.points;
  let i = pos.idx;
  if (i <= 0) i = 1;
  if (i >= pts.length) i = pts.length - 1;
  const p0 = pts[i-1], p1 = pts[i];
  const dx = p1.x - p0.x, dy = p1.y - p0.y;
  const d = Math.hypot(dx, dy);
  return d < 1e-6 ? 0 : Math.atan2(dy, dx);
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
    const [cx, cy] = worldToCanvas(rw.label_xy[0], rw.label_xy[1]);
    ctx.fillStyle = '#333';
    ctx.font = '8px Arial';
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
  const apronHeading = {{}};
  for (const a of geo.aprons) apronHeading[a.name] = a.heading;
  const pxPerMeter = (canvas.width - 100) / (viewBox.maxX - viewBox.minX);

  let departedCount = 0;
  for (const t of tracks) {{
    // 起飞完成的飞机不再画在跑道上,模拟离场
    if (t.departed && currentTime > t.takeoff_end) {{
      if (currentTime >= t.takeoff_start) departedCount++;
      continue;
    }}
    const pos = getPlanePos(t, currentTime);
    const color = stateColors[pos.state] || '#000';
    const [cx, cy] = worldToCanvas(pos.x, pos.y);

    // 静止状态(机库/保障)按实际长宽画矩形,显示保障进度(编号放到悬停时显示,避免拥挤)
    if (['hangar', 'service'].includes(pos.state)) {{
      const heading = apronHeading[t.apron] || 0;
      const hl = Math.max((t.length || 5) * pxPerMeter * 0.5, 5);
      const hw = Math.max((t.width || 3) * pxPerMeter * 0.5, 3);
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(-heading);
      ctx.fillStyle = color;
      ctx.strokeStyle = '#222';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.rect(-hl, -hw, 2*hl, 2*hw);
      ctx.fill();
      ctx.stroke();

      // 保障进度条
      if (pos.state === 'service' && t.service_start != null && t.service_end != null && t.service_end > t.service_start) {{
        const progress = Math.min(1, Math.max(0, (currentTime - t.service_start) / (t.service_end - t.service_start)));
        const barW = 2*hl + 10, barH = 6;
        ctx.fillStyle = '#eee';
        ctx.fillRect(-barW/2, hw + 5, barW, barH);
        ctx.fillStyle = '#2ecc71';
        ctx.fillRect(-barW/2, hw + 5, barW * progress, barH);
        ctx.strokeStyle = '#555';
        ctx.strokeRect(-barW/2, hw + 5, barW, barH);
      }}
      ctx.restore();
    }} else {{
      // 移动状态:大圆点+白边+方向线
      const r = 5;
      ctx.fillStyle = color;
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      const heading = getHeading(t, pos);
      const sh = -heading;
      ctx.strokeStyle = '#000';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(sh)*10, cy + Math.sin(sh)*10);
      ctx.stroke();
    }}
    if (t.departed && currentTime >= t.takeoff_start) departedCount++;
  }}

  // 高亮悬停的飞机并显示编号
  if (hoveredTrack) {{
    const pos = getPlanePos(hoveredTrack, currentTime);
    if (!(hoveredTrack.departed && currentTime > hoveredTrack.takeoff_end)) {{
      const [cx, cy] = worldToCanvas(pos.x, pos.y);
      ctx.strokeStyle = '#ffeb3b';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.arc(cx, cy, 12, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = '#000';
      ctx.font = 'bold 11px Arial';
      ctx.textAlign = 'center';
      ctx.fillText('#' + hoveredTrack.id, cx, cy - 15);
    }}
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

const stateNames = {{
  hangar: '机库等待',
  tow: '牵引车拖运',
  taxi: '停机坪滑行',
  service: '保障/等待',
  ready: 'ready/滑向跑道',
  takeoff: '起飞'
}};

function updateTooltip(mx, my) {{
  if (isDragging) {{ tooltip.style.display = 'none'; return; }}
  let best = null, bestD = 12, bestPos = null;
  for (const t of tracks) {{
    if (t.departed && currentTime > t.takeoff_end) continue;
    const pos = getPlanePos(t, currentTime);
    const [px, py] = worldToCanvas(pos.x, pos.y);
    const d = Math.hypot(px - mx, py - my);
    if (d < bestD) {{ bestD = d; best = t; bestPos = pos; }}
  }}
  hoveredTrack = best;
  if (best) {{
    let html = `<b>飞机 #${{best.id}}</b><br>机型: ${{best.type}}<br>停机坪: ${{best.apron || '-'}}<br>状态: ${{stateNames[bestPos.state] || bestPos.state}}`;
    if (bestPos.state === 'service' && best.service_start != null && best.service_end != null && best.service_end > best.service_start) {{
      const progress = Math.min(1, Math.max(0, (currentTime - best.service_start) / (best.service_end - best.service_start)));
      html += `<br>保障进度: ${{Math.round(progress * 100)}}%`;
    }}
    if (best.departed && best.takeoff_start != null) {{
      html += `<br>起飞时刻: ${{fmtTime(best.takeoff_start)}}`;
    }}
    tooltip.innerHTML = html;
    tooltip.style.display = 'block';
    tooltip.style.left = (mx + 15) + 'px';
    tooltip.style.top = (my + 15) + 'px';
  }} else {{
    tooltip.style.display = 'none';
  }}
  drawScene();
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
  viewTransform.scale = 1;
  viewTransform.panX = 0;
  viewTransform.panY = 0;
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

// 鼠标交互:缩放/平移/悬停提示
let isDragging = false;
let lastMouse = null;

canvas.addEventListener('mousedown', e => {{
  isDragging = true;
  lastMouse = [e.offsetX, e.offsetY];
}});

canvas.addEventListener('mousemove', e => {{
  if (isDragging && lastMouse) {{
    viewTransform.panX += e.offsetX - lastMouse[0];
    viewTransform.panY += e.offsetY - lastMouse[1];
    lastMouse = [e.offsetX, e.offsetY];
    drawScene();
  }}
  updateTooltip(e.offsetX, e.offsetY);
}});

canvas.addEventListener('mouseup', () => {{ isDragging = false; lastMouse = null; }});

canvas.addEventListener('mouseleave', () => {{
  isDragging = false;
  hoveredTrack = null;
  tooltip.style.display = 'none';
  drawScene();
}});

canvas.addEventListener('wheel', e => {{
  e.preventDefault();
  const factor = e.deltaY < 0 ? 1.15 : 0.87;
  viewTransform.scale *= factor;
  viewTransform.scale = Math.max(0.3, Math.min(15, viewTransform.scale));
  drawScene();
  updateTooltip(e.offsetX, e.offsetY);
}}, {{passive: false}});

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
    direction_sign = _takeoff_direction_sign(scenario)
    geo = build_airport_geo(scenario, schedule)
    tracks = build_plane_tracks(scenario, module_a, schedule, direction_sign=direction_sign)
    duration = scenario.duration_sec
    output = ROOT / "output" / "flight_animation.html"
    generate_html(geo, tracks, duration, output)


if __name__ == "__main__":
    main()
