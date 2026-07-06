#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""根据真实算法结果(schedule.json)生成调度过程可视化动画HTML。

读取:
  - data/AirportSim2.xml  → 停机坪/跑道/通道多边形坐标
  - output/schedules/schedule.json → 每架飞机的摆放/保障/起飞时间线

输出:
  - output/schedule_animation.html → 带时间轴的动画页面
"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from datetime import datetime, timedelta

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

XML_PATH = ROOT / "data" / "AirportSim2.xml"
SCHEDULE_PATH = ROOT / "output" / "schedules" / "schedule.json"
OUT_PATH = ROOT / "output" / "schedule_animation.html"


def get_param(item, name, default=None):
    for p in item.findall("Parameter"):
        if p.get("Name") == name:
            return p.get("Value", default)
    return default


def parse_waypoints(item):
    pts = []
    for p in item.findall("Parameter"):
        if p.get("Name") == "WayPoint":
            vals = p.get("Value", "").split(",")
            if len(vals) >= 2:
                pts.append([float(vals[0]), float(vals[1])])
    return pts


def parse_scene():
    tree = ET.parse(XML_PATH)
    scenario = tree.getroot().find("Scenario")
    time_node = scenario.find("Time")

    polygons = {}
    routes = {}
    hangar_pos = None

    for item in time_node.findall("Item"):
        cls = item.get("ItemClass", "")
        if cls == "CAAGuardField":
            pos = get_param(item, "Position", "0,0,0").split(",")
            hangar_pos = [float(pos[0]), float(pos[1])]
        elif cls == "JSPolygon":
            name = get_param(item, "CtrlObjName", "")
            coords = parse_waypoints(item)
            if coords:
                polygons[name] = coords
        elif cls == "JSRoute":
            name = get_param(item, "CtrlObjName", "")
            coords = parse_waypoints(item)
            if coords:
                routes[name] = coords

    all_coords = []
    if hangar_pos:
        all_coords.append(hangar_pos)
    for pg in polygons.values():
        all_coords.extend(pg)
    for r in routes.values():
        all_coords.extend(r)
    ref_lat = sum(c[0] for c in all_coords) / len(all_coords)

    import math
    def to_xy(latlon):
        x = latlon[1] * 111000 * math.cos(math.radians(ref_lat))
        y = latlon[0] * 111000
        return [x, y]

    polygons_xy = {k: [to_xy(p) for p in v] for k, v in polygons.items()}
    routes_xy = {k: [to_xy(p) for p in v] for k, v in routes.items()}
    hangar_xy = to_xy(hangar_pos) if hangar_pos else [0, 0]

    return polygons_xy, routes_xy, hangar_xy


def time_to_sec(t, base="2026-06-27 15:00:00"):
    if not t:
        return None
    dt = datetime.strptime("2026-06-27 " + t, "%Y-%m-%d %H:%M:%S")
    base_dt = datetime.strptime(base, "%Y-%m-%d %H:%M:%S")
    return (dt - base_dt).total_seconds()


def main():
    polygons_xy, routes_xy, hangar_xy = parse_scene()
    schedule = json.loads(SCHEDULE_PATH.read_text(encoding="utf-8"))

    # 计算每个停机坪的卸货点(路线终点投影到停机坪边缘)
    from airport_sim.geo import nearest_edge_point
    apron_by_name = {}
    for name, pg in polygons_xy.items():
        if "停机坪" in name:
            apron_by_name[name] = pg
    unload_points = {}
    for b in schedule["batches"]:
        if b["apron"] not in unload_points and b["route"] in routes_xy:
            route_end = routes_xy[b["route"]][-1]
            pt, _ = nearest_edge_point(route_end, apron_by_name[b["apron"]])
            unload_points[b["apron"]] = pt

    all_x, all_y = [], []
    for pg in polygons_xy.values():
        for p in pg:
            all_x.append(p[0]); all_y.append(p[1])
    for r in routes_xy.values():
        for p in r:
            all_x.append(p[0]); all_y.append(p[1])
    all_x.append(hangar_xy[0]); all_y.append(hangar_xy[1])

    min_x, max_x = min(all_x), max(all_x)
    min_y, max_y = min(all_y), max(all_y)

    planes_data = []
    for p in schedule["planes"]:
        planes_data.append({
            "id": p["id"],
            "apron": p["apron"],
            "slot": p["slot"],
            "unload_point": unload_points.get(p["apron"]),
            "row": p["row"], "col": p["col"],
            "depart_sec": time_to_sec(p["depart_time"]) if p.get("depart_time") else None,
            "arrive_sec": time_to_sec(p.get("arrive_slot_time")) if p.get("arrive_slot_time") else None,
            "arrive_slot_sec": time_to_sec(p["arrive_slot_time"]) if p.get("arrive_slot_time") else None,
            "service_start_sec": time_to_sec(p["service_start_time"]) if p.get("service_start_time") else None,
            "service_end_sec": time_to_sec(p["service_end_time"]) if p.get("service_end_time") else None,
            "ready_sec": time_to_sec(p["ready_time"]) if p.get("ready_time") else None,
            "takeoff_sec": time_to_sec(p["takeoff_time"]) if p.get("takeoff_time") else None,
            "runway": p.get("runway"),
            "channel": p.get("channel"),
            "departed": p.get("departed", False),
        })

    channel_routes = {}
    for name, route in routes_xy.items():
        if "通道" in name:
            channel_routes[name] = route

    runway_ids = [rw["id"] for rw in schedule["runway_lanes"]]
    max_seg = 1
    max_lane = 1
    for rid in runway_ids:
        parts = rid.split("-")
        max_seg = max(max_seg, int(parts[0][1:]))
        max_lane = max(max_lane, int(parts[1]))

    batches = []
    for b in schedule["batches"]:
        batches.append({
            "id": b["batch_id"],
            "apron": b["apron"],
            "route": b["route"],
            "vehicle": b["vehicle_id"],
            "count": b["plane_count"],
            "depart_sec": time_to_sec(b["depart_time"]),
            "arrive_sec": time_to_sec(b["arrive_time"]),
            "return_sec": time_to_sec(b["return_time"]),
        })

    sim_duration = schedule["sim_duration_sec"]

    scene_json = json.dumps({
        "polygons": polygons_xy,
        "routes": routes_xy,
        "channels": channel_routes,
        "hangar": hangar_xy,
        "runway_split": {"segments": max_seg, "lanes": max_lane},
        "bounds": {"min_x": min_x, "max_x": max_x, "min_y": min_y, "max_y": max_y},
    }, ensure_ascii=False)

    planes_json = json.dumps(planes_data, ensure_ascii=False)
    batches_json = json.dumps(batches, ensure_ascii=False)

    html = f'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>机场调度过程可视化</title>
<style>
* {{ margin:0; padding:0; box-sizing:border-box; }}
body {{ font-family:"Microsoft YaHei",sans-serif; background:#1a1a2e; color:#eee; overflow:hidden; }}
#app {{ display:flex; height:100vh; }}
#canvas-wrap {{ flex:1; display:flex; flex-direction:column; background:#0f0f1e; }}
#canvas-header {{ padding:8px 16px; background:#16213e; border-bottom:1px solid #0d1b3e; font-size:13px; }}
#canvas-header span {{ margin-right:16px; }}
#canvas-header .val {{ color:#e94560; font-weight:700; }}
canvas {{ flex:1; display:block; }}
#panel {{ width:380px; background:#16213e; border-left:1px solid #0d1b3e; display:flex; flex-direction:column; }}
#panel h2 {{ padding:12px 16px 8px; font-size:15px; color:#e94560; border-bottom:1px solid #0d1b3e; }}
#clock-display {{ padding:10px 16px; text-align:center; }}
#clock-display .clock {{ font-size:28px; font-weight:700; color:#ffca28; font-family:Consolas,monospace; }}
#clock-display .label {{ font-size:11px; color:#666; margin-top:2px; }}
#controls {{ padding:10px 16px; display:flex; gap:6px; flex-wrap:wrap; border-bottom:1px solid #0d1b3e; }}
button {{ padding:6px 12px; border:none; border-radius:5px; font-size:12px; cursor:pointer; background:#1a1a4e; color:#ccc; border:1px solid #2a2a5e; }}
button:hover {{ background:#2a2a6e; }}
button.primary {{ background:#e94560; color:#fff; border-color:#e94560; }}
button.primary:hover {{ background:#ff5a78; }}
#timeline-wrap {{ padding:10px 16px; border-bottom:1px solid #0d1b3e; }}
#timeline {{ width:100%; height:8px; -webkit-appearance:none; background:#0d1b3e; border-radius:4px; outline:none; }}
#timeline::-webkit-slider-thumb {{ -webkit-appearance:none; width:16px; height:16px; border-radius:50%; background:#e94560; cursor:pointer; }}
#timeline::-moz-range-thumb {{ width:16px; height:16px; border-radius:50%; background:#e94560; cursor:pointer; border:none; }}
#speed-row {{ padding:4px 16px 10px; font-size:12px; color:#888; }}
#speed-row select {{ background:#1a1a4e; color:#ccc; border:1px solid #2a2a5e; border-radius:4px; padding:3px; }}
#stats {{ padding:10px 16px; border-bottom:1px solid #0d1b3e; }}
#stats .row {{ display:flex; justify-content:space-between; margin:3px 0; font-size:13px; }}
#stats .row .v {{ font-weight:700; }}
#legend {{ padding:8px 16px; border-bottom:1px solid #0d1b3e; font-size:11px; display:grid; grid-template-columns:1fr 1fr; gap:3px 10px; }}
.leg {{ display:flex; align-items:center; gap:5px; color:#999; }}
.leg .dot {{ width:10px; height:10px; border-radius:2px; }}
#event-log {{ flex:1; overflow-y:auto; padding:8px 16px; font-size:11px; }}
#event-log .ev {{ padding:2px 0; color:#888; }}
#event-log .ev .t {{ color:#ffca28; font-family:Consolas; margin-right:6px; }}
#event-log .ev .tag {{ display:inline-block; padding:0 5px; border-radius:3px; font-size:10px; margin-right:4px; }}
</style>
</head>
<body>
<div id="app">
<div id="canvas-wrap">
  <div id="canvas-header">
    <span>机场调度过程可视化</span>
    <span>仿真窗口: <span class="val">60min</span></span>
    <span>飞机总数: <span class="val">90</span></span>
    <span>保障人员: <span class="val">50人/3人每架</span></span>
    <span>保障时长: <span class="val">40min</span></span>
  </div>
  <canvas id="canvas"></canvas>
</div>
<div id="panel">
  <h2>调度过程可视化</h2>
  <div id="clock-display"><div class="clock" id="clock">15:00:00</div><div class="label">仿真时钟(拖动时间轴可回看)</div></div>
  <div id="controls">
    <button class="primary" id="btn-play" onclick="togglePlay()">▶ 播放</button>
    <button onclick="stepBack()">⏪ 退5s</button>
    <button onclick="stepFwd()">⏩ 进5s</button>
    <button onclick="jumpTo(0)">⏮ 开头</button>
    <button onclick="jumpTo(simDuration)">⏭ 结尾</button>
  </div>
  <div id="timeline-wrap"><input type="range" id="timeline" min="0" max="3600" value="0" step="1" oninput="onTimeline()"></div>
  <div id="speed-row">播放速度: <select id="speed" onchange="changeSpeed()">
    <option value="1">1x(实时)</option>
    <option value="5" selected>5x</option>
    <option value="10">10x</option>
    <option value="30">30x</option>
    <option value="60">60x</option>
    <option value="120">120x</option>
  </select> <span style="margin-left:10px">进度: <span id="progress">0%</span></span></div>
  <div id="stats">
    <div class="row"><span>机库中</span><span class="v" id="s-hangar" style="color:#888">90</span></div>
    <div class="row"><span>牵引中</span><span class="v" id="s-towing" style="color:#fd7e14">0</span></div>
    <div class="row"><span>停机坪滑行</span><span class="v" id="s-taxiing" style="color:#ab47bc">0</span></div>
    <div class="row"><span>保障中</span><span class="v" id="s-service" style="color:#ffca28">0</span></div>
    <div class="row"><span>等待保障</span><span class="v" id="s-waiting" style="color:#4fc3f7">0</span></div>
    <div class="row"><span>已就绪</span><span class="v" id="s-ready" style="color:#66bb6a">0</span></div>
    <div class="row"><span>已起飞</span><span class="v" id="s-departed" style="color:#e94560">0</span></div>
  </div>
  <div id="legend">
    <div class="leg"><div class="dot" style="background:#888"></div>机库</div>
    <div class="leg"><div class="dot" style="background:#fd7e14"></div>牵引中</div>
    <div class="leg"><div class="dot" style="background:#ab47bc"></div>停机坪滑行</div>
    <div class="leg"><div class="dot" style="background:#ffca28"></div>保障中</div>
    <div class="leg"><div class="dot" style="background:#4fc3f7"></div>等待保障</div>
    <div class="leg"><div class="dot" style="background:#66bb6a"></div>已就绪</div>
    <div class="leg"><div class="dot" style="background:#e94560"></div>起飞中</div>
    <div class="leg"><div class="dot" style="background:transparent;border:1px solid #555"></div>已飞走</div>
  </div>
  <div id="event-log" id="event-log"></div>
</div>
</div>
<script>
const scene = {scene_json};
const planes = {planes_json};
const batches = {batches_json};
const simDuration = {sim_duration};

const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');
let cw, ch, scale, offsetX, offsetY;
const DPR = window.devicePixelRatio || 1;

function resize() {{
  const wrap = document.getElementById('canvas-wrap');
  cw = wrap.clientWidth;
  ch = wrap.clientHeight - 40;
  canvas.style.width = cw + 'px';
  canvas.style.height = ch + 'px';
  canvas.width = cw * DPR;
  canvas.height = ch * DPR;
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  const b = scene.bounds;
  const rangeX = b.max_x - b.min_x;
  const rangeY = b.max_y - b.min_y;
  const pad = 40;
  scale = Math.min((cw - 2*pad) / rangeX, (ch - 2*pad) / rangeY);
  offsetX = (cw - rangeX * scale) / 2 - b.min_x * scale;
  offsetY = (ch - rangeY * scale) / 2 - b.min_y * scale;
}}
window.addEventListener('resize', resize);
resize();

function toX(x) {{ return x * scale + offsetX; }}
function toY(y) {{ return y * scale + offsetY; }}

function drawPoly(pts, fill, stroke, dash) {{
  if (pts.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(toX(pts[0][0]), toY(pts[0][1]));
  for (let i=1; i<pts.length; i++) ctx.lineTo(toX(pts[i][0]), toY(pts[i][1]));
  ctx.closePath();
  if (fill) {{ ctx.fillStyle = fill; ctx.fill(); }}
  if (stroke) {{ ctx.strokeStyle = stroke; ctx.lineWidth = 2; if (dash) ctx.setLineDash(dash); else ctx.setLineDash([]); ctx.stroke(); ctx.setLineDash([]); }}
}}

function drawRunwaySplit() {{
  const rw = scene.polygons["跑道"];
  if (!rw || rw.length < 4) return;
  const sp = scene.runway_split;
  if (!sp) return;
  const nSeg = sp.segments, nLane = sp.lanes;
  if (nSeg < 2 && nLane < 2) return;
  const p0 = rw[0], p1 = rw[1], p2 = rw[2], p3 = rw[3];
  ctx.save();
  ctx.setLineDash([4,3]);
  ctx.lineWidth = 1;
  for (let i = 1; i < nSeg; i++) {{
    const t = i / nSeg;
    ctx.strokeStyle = "rgba(255,200,50,0.5)";
    ctx.beginPath();
    ctx.moveTo(toX(p0[0]+(p1[0]-p0[0])*t), toY(p0[1]+(p1[1]-p0[1])*t));
    ctx.lineTo(toX(p3[0]+(p2[0]-p3[0])*t), toY(p3[1]+(p2[1]-p3[1])*t));
    ctx.stroke();
  }}
  for (let i = 1; i < nLane; i++) {{
    const t = i / nLane;
    ctx.strokeStyle = "rgba(255,255,255,0.4)";
    ctx.beginPath();
    ctx.moveTo(toX(p0[0]+(p3[0]-p0[0])*t), toY(p0[1]+(p3[1]-p0[1])*t));
    ctx.lineTo(toX(p1[0]+(p2[0]-p1[0])*t), toY(p1[1]+(p2[1]-p1[1])*t));
    ctx.stroke();
  }}
  ctx.setLineDash([]);
  for (let s = 0; s < nSeg; s++) {{
    for (let l = 0; l < nLane; l++) {{
      const sx = p0[0]+(p1[0]-p0[0])*((s+0.5)/nSeg)+(p3[0]-p0[0])*((l+0.5)/nLane);
      const sy = p0[1]+(p1[1]-p0[1])*((s+0.5)/nSeg)+(p3[1]-p0[1])*((l+0.5)/nLane);
      ctx.fillStyle = "rgba(255,255,255,0.5)";
      ctx.font = "9px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("R"+(s+1)+"-"+(l+1), toX(sx), toY(sy));
      ctx.textAlign = "left";
    }}
  }}
  ctx.restore();
}}

function drawRoute(pts, color, label) {{
  if (pts.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(toX(pts[0][0]), toY(pts[0][1]));
  for (let i=1; i<pts.length; i++) ctx.lineTo(toX(pts[i][0]), toY(pts[i][1]));
  ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.setLineDash([8,5]); ctx.stroke(); ctx.setLineDash([]);
}}

function drawLabel(text, x, y, color) {{
  ctx.fillStyle = color; ctx.font = "bold 12px sans-serif"; ctx.textAlign = "center";
  ctx.fillText(text, toX(x), toY(y));
  ctx.textAlign = "left";
}}

const COLORS = {{
  hangar: "#888", towing: "#fd7e14", apronTaxi: "#ab47bc",
  servicing: "#ffca28", waitingService: "#4fc3f7", ready: "#66bb6a",
  taxiToRunway: "#26c6da", takeoff: "#e94560", departed: "transparent"
}};

function planeState(p, t) {{
  if (!p.depart_sec && p.depart_sec !== 0) return "hangar";
  if (t < p.depart_sec) return "hangar";
  if (p.arrive_sec && t < p.arrive_sec) return "towing";
  if (p.arrive_slot_sec && t < p.arrive_slot_sec) return "apronTaxi";
  if (p.service_start_sec && t < p.service_start_sec) return "apronTaxi";
  if (p.service_end_sec && t < p.service_end_sec) return "servicing";
  if (p.ready_sec && t < p.ready_sec) return "servicing";
  if (p.takeoff_sec && t < p.takeoff_sec) return "taxiToRunway";
  if (p.takeoff_sec && t < p.takeoff_sec + 60) return "takeoff";
  if (p.departed) return "departed";
  return "ready";
}}

function planePos(p, t) {{
  if (!p.depart_sec && p.depart_sec !== 0) return scene.hangar;
  if (t < p.depart_sec) return scene.hangar;
  if (p.arrive_sec && t < p.arrive_sec) {{
    const route = findRoute(p);
    if (route) {{
      const tt = (t - p.depart_sec) / (p.arrive_sec - p.depart_sec);
      return interpRoute(route, Math.min(1, tt));
    }}
    return scene.hangar;
  }}
  if (p.arrive_slot_sec && t < p.arrive_slot_sec) {{
    const unload = p.unload_point || scene.hangar;
    const route = findRoute(p);
    const endP = route ? route[route.length-1] : unload;
    const slot = p.slot;
    const tt = (t - p.arrive_sec) / (p.arrive_slot_sec - p.arrive_sec);
    return [unload[0] + (slot[0]-unload[0])*tt, unload[1] + (slot[1]-unload[1])*tt];
  }}
  if (p.takeoff_sec && t < p.takeoff_sec) {{
    const slot = p.slot;
    const channel = p.channel ? scene.channels[p.channel] : null;
    const runway = scene.polygons["跑道"];
    if (channel && runway) {{
      const chEntry = channel[0];
      const chEnd = channel[channel.length-1];
      const rCenter = [(runway[0][0]+runway[2][0])/2, (runway[0][1]+runway[2][1])/2];
      const totalDur = p.takeoff_sec - p.ready_sec;
      const elapsed = t - p.ready_sec;
      const tt = Math.min(1, elapsed / totalDur);
      const distSlotToEntry = Math.hypot(chEntry[0]-slot[0], chEntry[1]-slot[1]);
      const distEntryToEnd = pathLen(channel);
      const distEndToRunway = Math.hypot(rCenter[0]-chEnd[0], rCenter[1]-chEnd[1]);
      const totalDist = distSlotToEntry + distEntryToEnd + distEndToRunway;
      const target = tt * totalDist;
      if (target < distSlotToEntry) {{
        const st = target / distSlotToEntry;
        return [slot[0]+(chEntry[0]-slot[0])*st, slot[1]+(chEntry[1]-slot[1])*st];
      }} else if (target < distSlotToEntry + distEntryToEnd) {{
        return interpRoute(channel, (target - distSlotToEntry) / distEntryToEnd);
      }} else {{
        const st = (target - distSlotToEntry - distEntryToEnd) / distEndToRunway;
        return [chEnd[0]+(rCenter[0]-chEnd[0])*st, chEnd[1]+(rCenter[1]-chEnd[1])*st];
      }}
    }}
    return slot;
  }}
  if (p.takeoff_sec && t >= p.takeoff_sec && t < p.takeoff_sec + 60) {{
    const runway = scene.polygons["跑道"];
    if (runway && runway.length >= 4) {{
      const p0 = runway[0], p1 = runway[1], p3 = runway[3];
      const longLen = Math.hypot(p1[0]-p0[0], p1[1]-p0[1]);
      const longDir = [(p1[0]-p0[0])/longLen, (p1[1]-p0[1])/longLen];
      const tt = (t - p.takeoff_sec) / 60;
      let laneIdx = 0, segIdx = 0;
      if (p.runway) {{
        const parts = p.runway.split("-");
        segIdx = parseInt(parts[0].substring(1)) - 1;
        laneIdx = parseInt(parts[1]) - 1;
      }}
      const sp = scene.runway_split;
      const nSeg = sp ? sp.segments : 1;
      const nLane = sp ? sp.lanes : 1;
      const laneT = (laneIdx + 0.5) / nLane;
      const segStartT = segIdx / nSeg;
      const startX = p0[0] + (p1[0]-p0[0]) * (segStartT + 0.1/nSeg) + (p3[0]-p0[0]) * laneT;
      const startY = p0[1] + (p1[1]-p0[1]) * (segStartT + 0.1/nSeg) + (p3[1]-p0[1]) * laneT;
      const travelDist = longLen * 1.3 * tt;
      const x = startX + longDir[0] * travelDist;
      const y = startY + longDir[1] * travelDist;
      return [x, y];
    }}
  }}
  return p.slot;
}}

function findRoute(p) {{
  for (const b of batches) {{
    if (b.apron === p.apron && Math.abs(b.depart_sec - p.depart_sec) < 1) {{
      return scene.routes[b.route];
    }}
  }}
  return null;
}}

function pathLen(pts) {{
  let total = 0;
  for (let i=1; i<pts.length; i++) total += Math.hypot(pts[i][0]-pts[i-1][0], pts[i][1]-pts[i-1][1]);
  return total;
}}

function interpRoute(route, t) {{
  if (!route || route.length < 2) return scene.hangar;
  let total = 0;
  const segs = [];
  for (let i=1; i<route.length; i++) {{
    const d = Math.hypot(route[i][0]-route[i-1][0], route[i][1]-route[i-1][1]);
    segs.push(d); total += d;
  }}
  const target = t * total;
  let acc = 0;
  for (let i=0; i<segs.length; i++) {{
    if (acc + segs[i] >= target) {{
      const st = (target - acc) / segs[i];
      return [route[i][0]+(route[i+1][0]-route[i][0])*st, route[i][1]+(route[i+1][1]-route[i][1])*st];
    }}
    acc += segs[i];
  }}
  return route[route.length-1];
}}

function drawPlane(x, y, state, id) {{
  if (state === "departed") return;
  const c = COLORS[state] || "#888";
  const pw = 5 * scale;
  const ph = 3 * scale;
  const minSize = 4;
  const w = Math.max(minSize, pw);
  const h = Math.max(minSize, ph);
  ctx.save();
  ctx.translate(toX(x), toY(y));
  ctx.fillStyle = c;
  ctx.beginPath();
  ctx.roundRect(-w/2, -h/2, w, h, Math.min(2, w/4));
  ctx.fill();
  ctx.strokeStyle = "rgba(0,0,0,0.4)";
  ctx.lineWidth = 0.5; ctx.stroke();
  if (w > 8 && state !== "hangar") {{
    ctx.fillStyle = "#fff"; ctx.font = "bold " + Math.floor(w/2) + "px sans-serif"; ctx.textAlign = "center";
    ctx.fillText(id, 0, Math.floor(h/4)); ctx.textAlign = "left";
  }}
  ctx.restore();
}}

function drawTowVehicle(x, y, vehicleId, count) {{
  const s = Math.max(8, 10);
  ctx.save();
  ctx.translate(toX(x), toY(y));
  ctx.fillStyle = "#fd7e14";
  ctx.beginPath();
  ctx.roundRect(-s/2, -s/2, s, s, 2);
  ctx.fill();
  ctx.strokeStyle = "#fff";
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.fillStyle = "#fff";
  ctx.font = "bold 7px sans-serif";
  ctx.textAlign = "center";
  ctx.fillText("V" + vehicleId, 0, 2);
  ctx.textAlign = "left";
  ctx.restore();
}}

function towVehicleState(batch, t) {{
  if (t < batch.depart_sec) return null;
  if (t < batch.arrive_sec) return "outbound";
  if (t < batch.return_sec) return "returning";
  return null;
}}

function towVehiclePos(batch, t) {{
  const route = scene.routes[batch.route];
  if (!route) return scene.hangar;
  if (t < batch.arrive_sec) {{
    const tt = (t - batch.depart_sec) / (batch.arrive_sec - batch.depart_sec);
    return interpRoute(route, Math.min(1, tt));
  }}
  if (t < batch.return_sec) {{
    const tt = (t - batch.arrive_sec) / (batch.return_sec - batch.arrive_sec);
    return interpRoute(route, 1 - Math.min(1, tt));
  }}
  return scene.hangar;
}}

function drawServiceRing(x, y, progress) {{
  const planeSize = Math.max(4, 5 * scale);
  const r = planeSize * 1.5;
  ctx.save();
  ctx.translate(toX(x), toY(y));
  ctx.strokeStyle = "#555"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(0,0,r,0,Math.PI*2); ctx.stroke();
  ctx.strokeStyle = "#ffca28"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(0,0,r,-Math.PI/2,-Math.PI/2+Math.PI*2*progress); ctx.stroke();
  ctx.restore();
}}

let currentTime = 0;
let playing = false;
let speed = 5;
let lastTs = 0;
let loggedEvents = new Set();

function fmtClock(sec) {{
  const total = 15*3600 + Math.floor(sec);
  const h = Math.floor(total/3600)%24;
  const m = Math.floor(total/60)%60;
  const s = total%60;
  return String(h).padStart(2,"0")+":"+String(m).padStart(2,"0")+":"+String(s).padStart(2,"0");
}}

function draw() {{
  ctx.clearRect(0,0,cw,ch);
  ctx.fillStyle = "#0f0f1e"; ctx.fillRect(0,0,cw,ch);

  const pg = scene.polygons;
  if (pg["机场"]) drawPoly(pg["机场"], "rgba(73,80,87,0.05)", "rgba(73,80,87,0.2)");
  drawPoly(pg["跑道"], "rgba(83,144,77,0.2)", "#2f9e44", [6,6]);
  drawRunwaySplit();
  drawPoly(pg["停机坪1"], "rgba(73,169,194,0.1)", "#1971c2");
  drawPoly(pg["停机坪2"], "rgba(12,133,153,0.1)", "#0c8599");

  for (const [name, route] of Object.entries(scene.routes)) {{
    let color = "rgba(201,42,42,0.3)";
    if (name.includes("通道")) color = "#c92a2a";
    drawRoute(route, color);
  }}

  if (pg["机库"]) drawPoly(pg["机库"], "rgba(253,126,20,0.15)", "#fd7e14");

  const h = scene.hangar;
  drawLabel("机库", h[0], h[1]+30, "#fd7e14");
  if (pg["停机坪1"]) {{
    const c = [(pg["停机坪1"][0][0]+pg["停机坪1"][2][0])/2, (pg["停机坪1"][0][1]+pg["停机坪1"][2][1])/2];
    drawLabel("停机坪1", c[0], c[1]-60, "#1971c2");
  }}
  if (pg["停机坪2"]) {{
    const c = [(pg["停机坪2"][0][0]+pg["停机坪2"][2][0])/2, (pg["停机坪2"][0][1]+pg["停机坪2"][2][1])/2];
    drawLabel("停机坪2", c[0], c[1]-60, "#0c8599");
  }}
  if (pg["跑道"]) {{
    const c = [(pg["跑道"][0][0]+pg["跑道"][2][0])/2, (pg["跑道"][0][1]+pg["跑道"][2][1])/2];
    drawLabel("跑道", c[0], c[1]+40, "#2f9e44");
  }}

  const t = currentTime;
  for (const p of planes) {{
    const state = planeState(p, t);
    if (state === "departed") continue;
    const pos = planePos(p, t);
    drawPlane(pos[0], pos[1], state, p.id);
    if (state === "servicing" && p.service_start_sec && p.service_end_sec) {{
      const prog = Math.min(1, Math.max(0, (t - p.service_start_sec) / (p.service_end_sec - p.service_start_sec)));
      drawServiceRing(pos[0], pos[1], prog);
    }}
  }}

  for (const b of batches) {{
    const vs = towVehicleState(b, t);
    if (vs) {{
      const pos = towVehiclePos(b, t);
      drawTowVehicle(pos[0], pos[1], b.vehicle, b.count);
    }}
  }}

  updateStats(t);
  document.getElementById("clock").textContent = fmtClock(t);
  document.getElementById("timeline").value = t;
  document.getElementById("progress").textContent = Math.round(t/simDuration*100) + "%";
  logEvents(t);
}}

function updateStats(t) {{
  let hangar=0, towing=0, apronTaxi=0, servicing=0, waiting=0, ready=0, departed=0;
  for (const p of planes) {{
    const s = planeState(p, t);
    if (s==="hangar") hangar++;
    else if (s==="towing") towing++;
    else if (s==="apronTaxi") {{
      if (p.service_start_sec && t < p.service_start_sec) apronTaxi++;
    }}
    else if (s==="servicing") servicing++;
    else if (s==="ready") ready++;
    else if (s==="taxiToRunway") ready++;
    else if (s==="takeoff") ready++;
    else if (s==="departed") departed++;
  }}
  document.getElementById("s-hangar").textContent = hangar;
  document.getElementById("s-towing").textContent = towing;
  document.getElementById("s-taxiing").textContent = apronTaxi;
  document.getElementById("s-service").textContent = servicing;
  document.getElementById("s-ready").textContent = ready;
  document.getElementById("s-departed").textContent = departed;
}}

function logEvents(t) {{
  for (const b of batches) {{
    const key = "dep"+b.id;
    if (!loggedEvents.has(key) && t >= b.depart_sec) {{
      loggedEvents.add(key);
      addLog(b.depart_sec, "出库", `车#${{b.vehicle}} 拖${{b.count}}架→${{b.apron}}`, "#fd7e14");
    }}
  }}
  for (const p of planes) {{
    if (!p.service_start_sec) continue;
    const key = "svc"+p.id;
    if (!loggedEvents.has(key) && t >= p.service_start_sec) {{
      loggedEvents.add(key);
      addLog(p.service_start_sec, "保障", `飞机${{p.id}} 开始保障`, "#ffca28");
    }}
    const key2 = "ready"+p.id;
    if (!loggedEvents.has(key2) && p.ready_sec && t >= p.ready_sec) {{
      loggedEvents.add(key2);
      addLog(p.ready_sec, "就绪", `飞机${{p.id}} 保障完成`, "#66bb6a");
    }}
    const key3 = "takeoff"+p.id;
    if (!loggedEvents.has(key3) && p.takeoff_sec && t >= p.takeoff_sec) {{
      loggedEvents.add(key3);
      addLog(p.takeoff_sec, "起飞", `飞机${{p.id}} 从${{p.runway}}起飞`, "#e94560");
    }}
  }}
}}

function addLog(sec, tag, msg, color) {{
  const log = document.getElementById("event-log");
  const div = document.createElement("div");
  div.className = "ev";
  div.innerHTML = `<span class="t">${{fmtClock(sec)}}</span><span class="tag" style="background:${{color}};color:#fff">${{tag}}</span>${{msg}}`;
  log.insertBefore(div, log.firstChild);
  while (log.children.length > 50) log.removeChild(log.lastChild);
}}

function togglePlay() {{
  playing = !playing;
  document.getElementById("btn-play").textContent = playing ? "⏸ 暂停" : "▶ 播放";
  if (playing) {{ lastTs = 0; requestAnimationFrame(loop); }}
}}

function loop(ts) {{
  if (!playing) return;
  if (!lastTs) lastTs = ts;
  const dt = (ts - lastTs) / 1000;
  lastTs = ts;
  currentTime += dt * speed;
  if (currentTime >= simDuration + 300) {{
    currentTime = simDuration + 300;
    playing = false;
    document.getElementById("btn-play").textContent = "▶ 播放";
  }}
  draw();
  if (playing) requestAnimationFrame(loop);
}}

function onTimeline() {{
  currentTime = parseFloat(document.getElementById("timeline").value);
  draw();
}}
function stepFwd() {{ currentTime = Math.min(simDuration+300, currentTime+5); draw(); }}
function stepBack() {{ currentTime = Math.max(0, currentTime-5); draw(); }}
function jumpTo(s) {{ currentTime = s; draw(); }}
function changeSpeed() {{ speed = parseInt(document.getElementById("speed").value); }}

if (!CanvasRenderingContext2D.prototype.roundRect) {{
  CanvasRenderingContext2D.prototype.roundRect = function(x,y,w,h,r) {{
    this.beginPath(); this.moveTo(x+r,y);
    this.arcTo(x+w,y,x+w,y+h,r); this.arcTo(x+w,y+h,x,y+h,r);
    this.arcTo(x,y+h,x,y,r); this.arcTo(x,y,x+w,y,r);
    this.closePath(); return this;
  }};
}}

draw();
</script>
</body>
</html>'''

    OUT_PATH.write_text(html, encoding="utf-8")
    print(f"生成: {OUT_PATH.resolve()}")
    print(f"  飞机数: {len(planes_data)}")
    print(f"  批次数: {len(batches)}")
    print(f"  仿真时长: {sim_duration}s")


if __name__ == "__main__":
    main()
