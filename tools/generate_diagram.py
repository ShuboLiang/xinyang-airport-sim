#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Parse AirportSim2.xml and generate a self-contained SVG/HTML schematic."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

XML_PATH = Path(__file__).resolve().parent.parent / "data" / "AirportSim2.xml"
OUT_PATH = Path(__file__).resolve().parent.parent / "output" / "AirportSim2_diagram.html"

# ---------------------------------------------------------------------------
# Parse XML
# ---------------------------------------------------------------------------
tree = ET.parse(XML_PATH)
scenario = tree.getroot().find("Scenario")
time_node = scenario.find("Time")

items = []
for item in time_node.findall("Item"):
    cls = item.get("ItemClass", "")
    items.append((cls, item))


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
                pts.append((float(vals[0]), float(vals[1])))
    return pts


polygons = []
routes = []
points = []
meta = {}

for cls, item in items:
    if cls == "JSPolygon":
        name = get_param(item, "CtrlObjName", "未知区域")
        polygons.append({
            "name": name,
            "side": get_param(item, "Side", ""),
            "points": parse_waypoints(item),
        })
    elif cls == "JSRoute":
        name = get_param(item, "CtrlObjName", "未知路线")
        routes.append({
            "name": name,
            "side": get_param(item, "Side", ""),
            "points": parse_waypoints(item),
        })
    elif cls == "CAAGuardField":
        pos = get_param(item, "Position", "0,0,0").split(",")
        points.append({
            "name": get_param(item, "EntityName", "机库"),
            "side": get_param(item, "Side", ""),
            "lat": float(pos[0]),
            "lon": float(pos[1]),
            "count": get_param(item, "AircraftRecCount", "-"),
            "ac_type": get_param(item, "AircraftRecs", "-"),
            "capacity": get_param(item, "Capacity", "-"),
        })
    elif cls == "JSScnProfile":
        meta["scn_name"] = get_param(item, "ScnName", "Untitled")
        meta["start"] = get_param(item, "ScnStartTime", "")
        meta["end"] = get_param(item, "ScnEndTime", "")
    elif cls == "JSUrbanEnvironment":
        meta["wind_dir"] = get_param(item, "WindCou", "0")
        meta["wind_vel"] = get_param(item, "WindVel", "0")
        meta["visibility"] = get_param(item, "Visibility", "0")

# ---------------------------------------------------------------------------
# Projection (equirectangular, metric)
# ---------------------------------------------------------------------------
R = 6371000.0
all_lats = []
all_lons = []
for p in polygons:
    all_lats += [pt[0] for pt in p["points"]]
    all_lons += [pt[1] for pt in p["points"]]
for r in routes:
    all_lats += [pt[0] for pt in r["points"]]
    all_lons += [pt[1] for pt in r["points"]]
for p in points:
    all_lats.append(p["lat"])
    all_lons.append(p["lon"])

lat0 = sum(all_lats) / len(all_lats)
lon0 = sum(all_lons) / len(all_lons)

cos_lat0 = math.cos(math.radians(lat0))


def _fmt_time(value: str) -> str:
    if not value:
        return "—"
    parts = [p.strip() for p in value.split(",")]
    if len(parts) >= 6:
        return f"{parts[0]}-{int(parts[1]):02d}-{int(parts[2]):02d} {int(parts[3]):02d}:{int(parts[4]):02d}:{int(parts[5]):02d}"
    return value


meta["start"] = _fmt_time(meta.get("start", ""))
meta["end"] = _fmt_time(meta.get("end", ""))


def project(lat, lon):
    x = math.radians(lon - lon0) * R * cos_lat0
    y = math.radians(lat - lat0) * R
    return (x, y)


projected_polygons = []
for p in polygons:
    prj = [project(*pt) for pt in p["points"]]
    cx = sum(x for x, _ in prj) / len(prj)
    cy = sum(y for _, y in prj) / len(prj)
    projected_polygons.append({**p, "proj": prj, "centroid": (cx, cy)})

projected_routes = []
for r in routes:
    prj = [project(*pt) for pt in r["points"]]
    cx = sum(x for x, _ in prj) / len(prj)
    cy = sum(y for _, y in prj) / len(prj)
    projected_routes.append({**r, "proj": prj, "centroid": (cx, cy)})

projected_points = []
for p in points:
    x, y = project(p["lat"], p["lon"])
    projected_points.append({**p, "proj": (x, y)})

all_x = []
all_y = []
for p in projected_polygons:
    all_x += [x for x, _ in p["proj"]]
    all_y += [y for _, y in p["proj"]]
for r in projected_routes:
    all_x += [x for x, _ in r["proj"]]
    all_y += [y for _, y in r["proj"]]
for p in projected_points:
    all_x.append(p["proj"][0])
    all_y.append(p["proj"][1])

min_x, max_x = min(all_x), max(all_x)
min_y, max_y = min(all_y), max(all_y)

pad = 120.0  # meters
width = 1000.0
scale = width / (max_x - min_x + 2 * pad)
height = (max_y - min_y + 2 * pad) * scale


def to_svg(pt):
    x, y = pt
    sx = (x - min_x + pad) * scale
    sy = height - (y - min_y + pad) * scale  # flip Y so north is up
    return (sx, sy)


# ---------------------------------------------------------------------------
# SVG/HTML generation
# ---------------------------------------------------------------------------
def make_path(pts):
    if not pts:
        return ""
    parts = [f"M {to_svg(pts[0])[0]:.2f},{to_svg(pts[0])[1]:.2f}"]
    for pt in pts[1:]:
        parts.append(f"L {to_svg(pt)[0]:.2f},{to_svg(pt)[1]:.2f}")
    return " ".join(parts)


style_colors = {
    "机场": {"fill": "#e9ecef", "stroke": "#495057"},
    "机库": {"fill": "#ffe8cc", "stroke": "#fd7e14"},
    "停机坪1": {"fill": "#d0ebff", "stroke": "#1971c2"},
    "停机坪2": {"fill": "#c5f6fa", "stroke": "#0c8599"},
    "跑道": {"fill": "#d3f9d8", "stroke": "#2f9e44"},
}

svg_parts = []

# Background / title
svg_parts.append(f'<rect width="{width:.2f}" height="{height:.2f}" fill="#f8f9fa"/>')

# Routes first so they sit behind polygon borders
for r in projected_routes:
    d = make_path(r["proj"])
    svg_parts.append(
        f'<path d="{d}" fill="none" stroke="#c92a2a" stroke-width="{2.5/scale:.4f}" '
        f'stroke-dasharray="{8/scale:.4f},{6/scale:.4f}" marker-mid="url(#arrow)"/>'
    )
    # Draw waypoints
    for pt in r["proj"]:
        sx, sy = to_svg(pt)
        svg_parts.append(
            f'<circle cx="{sx:.2f}" cy="{sy:.2f}" r="{3.5/scale:.4f}" fill="#c92a2a"/>'
        )
    # Label at centroid
    cx, cy = to_svg(r["centroid"])
    svg_parts.append(
        f'<text x="{cx:.2f}" y="{cy:.2f}" font-size="{12/scale:.4f}" '
        f'fill="#c92a2a" text-anchor="middle" font-weight="bold">{r["name"]}</text>'
    )

# Polygons
for p in projected_polygons:
    colors = style_colors.get(p["name"], {"fill": "#f1f3f5", "stroke": "#343a40"})
    d = make_path(p["proj"]) + " Z"
    sw = 2.0 / scale
    svg_parts.append(
        f'<path d="{d}" fill="{colors["fill"]}" stroke="{colors["stroke"]}" '
        f'stroke-width="{sw:.4f}" opacity="0.85"/>'
    )
    # Label at centroid
    cx, cy = to_svg(p["centroid"])
    font_size = 13 / scale
    svg_parts.append(
        f'<text x="{cx:.2f}" y="{cy:.2f}" font-size="{font_size:.4f}" '
        f'fill="#212529" text-anchor="middle" font-weight="bold">{p["name"]}</text>'
    )

# Entity points (hangar)
for p in projected_points:
    sx, sy = to_svg(p["proj"])
    r = 7 / scale
    svg_parts.append(
        f'<circle cx="{sx:.2f}" cy="{sy:.2f}" r="{r:.4f}" fill="#e03131" stroke="#fff" '
        f'stroke-width="{1.5/scale:.4f}"/>'
    )
    label = f'{p["name"]} ({p["ac_type"]} × {p["count"]}, 容量 {p["capacity"]})'
    svg_parts.append(
        f'<text x="{sx + r + 5/scale:.2f}" y="{sy:.2f}" font-size="{11/scale:.4f}" '
        f'fill="#212529" font-weight="bold">{label}</text>'
    )

# North arrow
arrow_len = 60 / scale
ax, ay = width - 70, 30 / scale
svg_parts.append(
    f'<g transform="translate({ax:.2f},{ay:.2f})">'
    f'<line x1="0" y1="{arrow_len:.2f}" x2="0" y2="0" stroke="#212529" stroke-width="{2/scale:.4f}" marker-end="url(#arrowhead)"/>'
    f'<text x="0" y="{-5/scale:.2f}" font-size="{12/scale:.4f}" text-anchor="middle" fill="#212529" font-weight="bold">N</text>'
    f'</g>'
)

svg_content = "\n".join(svg_parts)

html = f'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<title>AirportSim2 场景示意图</title>
<style>
  body {{ font-family: "Segoe UI", "Microsoft YaHei", sans-serif; margin: 20px; background: #f8f9fa; color: #212529; }}
  h1 {{ margin-bottom: 6px; }}
  .subtitle {{ color: #495057; margin-bottom: 18px; }}
  .wrap {{ display: flex; flex-wrap: wrap; gap: 20px; align-items: flex-start; }}
  svg {{ border: 1px solid #ced4da; background: #fff; box-shadow: 0 2px 6px rgba(0,0,0,0.08); max-width: 100%; height: auto; }}
  .panel {{ min-width: 260px; max-width: 340px; background: #fff; border: 1px solid #dee2e6; padding: 16px; border-radius: 6px; box-shadow: 0 2px 6px rgba(0,0,0,0.05); }}
  .panel h2 {{ font-size: 1.1rem; margin-top: 0; margin-bottom: 10px; border-bottom: 1px solid #dee2e6; padding-bottom: 6px; }}
  .panel ul {{ padding-left: 18px; margin: 0; line-height: 1.7; }}
  .legend {{ margin-top: 14px; }}
  .legend-item {{ display: flex; align-items: center; margin: 6px 0; }}
  .legend-box {{ width: 22px; height: 14px; margin-right: 10px; border: 1px solid #495057; opacity: 0.85; }}
  .legend-line {{ width: 24px; height: 0; margin-right: 10px; border-top: 2px dashed #c92a2a; }}
  .legend-dot {{ width: 10px; height: 10px; border-radius: 50%; background: #e03131; margin-right: 12px; }}
</style>
</head>
<body>
<h1>AirportSim2 场景示意图</h1>
<p class="subtitle">基于 {XML_PATH.name} 生成的机场/机库/停机坪/滑行路线概览（保持经纬度相对比例）</p>

<div class="wrap">
<svg width="{int(width)}" height="{int(height)}" viewBox="0 0 {width:.2f} {height:.2f}" xmlns="http://www.w3.org/2000/svg">
  <defs>
    <marker id="arrowhead" markerWidth="10" markerHeight="7" refX="9" refY="3.5" orient="auto">
      <polygon points="0 0, 10 3.5, 0 7" fill="#212529"/>
    </marker>
    <marker id="arrow" markerWidth="8" markerHeight="8" refX="4" refY="4" orient="auto">
      <polygon points="0 0, 8 4, 0 8" fill="#c92a2a"/>
    </marker>
  </defs>
  {svg_content}
</svg>

<div class="panel">
  <h2>场景信息</h2>
  <ul>
    <li><b>场景名称：</b>{meta.get("scn_name", "—")}</li>
    <li><b>仿真时段：</b>{meta.get("start", "—")} 至 {meta.get("end", "—")}</li>
    <li><b>阵营：</b>红方（Side=1）</li>
    <li><b>风向/风速：</b>{meta.get("wind_dir", "—")}° / {meta.get("wind_vel", "—")} m/s</li>
    <li><b>能见度：</b>{meta.get("visibility", "—")} m</li>
  </ul>

  <h2>实体</h2>
  <ul>
    <li><b>机库 1</b>：{points[0]["ac_type"]} × {points[0]["count"]}（容量 {points[0]["capacity"]}，红方）</li>
  </ul>

  <h2>图例</h2>
  <div class="legend">
    <div class="legend-item"><div class="legend-box" style="background:#e9ecef;border-color:#495057"></div>机场边界</div>
    <div class="legend-item"><div class="legend-box" style="background:#ffe8cc;border-color:#fd7e14"></div>机库</div>
    <div class="legend-item"><div class="legend-box" style="background:#d0ebff;border-color:#1971c2"></div>停机坪1</div>
    <div class="legend-item"><div class="legend-box" style="background:#c5f6fa;border-color:#0c8599"></div>停机坪2</div>
    <div class="legend-item"><div class="legend-box" style="background:#d3f9d8;border-color:#2f9e44"></div>跑道</div>
    <div class="legend-item"><div class="legend-line"></div>滑行/通道路线</div>
    <div class="legend-item"><div class="legend-dot"></div>红方机库实体</div>
  </div>
</div>
</div>

</body>
</html>
'''

OUT_PATH.write_text(html, encoding="utf-8")
print(f"Generated: {OUT_PATH.resolve()}")
