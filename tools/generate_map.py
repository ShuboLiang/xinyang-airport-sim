#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""根据 AirportSim2.xml 生成一个基于 Leaflet + OSM 的交互式机场场景地图。"""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

XML_PATH = Path(__file__).resolve().parent.parent / "data" / "AirportSim2.xml"
OUT_PATH = Path(__file__).resolve().parent.parent / "output" / "AirportSim2_map.html"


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


ALGO_PARAM_KEYS = {
    "JSPolygon": ["CtrlObjName", "Side", "PointCount", "WayPoint"],
    "JSRoute": ["CtrlObjName", "Side", "PointCount", "WayPoint"],
    "CAAGuardField": ["EntityName", "Side", "Position", "Capacity", "AircraftRecs", "AircraftRecCount"],
}

PARAM_LABELS = {
    "CtrlObjName": "名称",
    "EntityName": "名称",
    "Side": "阵营",
    "PointCount": "顶点/路径点数",
    "WayPoint": "坐标",
    "Position": "位置坐标",
    "Capacity": "容量",
    "AircraftRecs": "机型",
    "AircraftRecCount": "飞机数量",
}


def parse_params(item, cls):
    """提取与算法相关的 Parameter，WayPoint 收集为列表并截取经纬度。"""
    raw = {}
    for p in item.findall("Parameter"):
        name = p.get("Name")
        value = p.get("Value", "")
        if name == "WayPoint":
            raw.setdefault(name, [])
            parts = value.split(",")
            if len(parts) >= 2:
                raw[name].append(f"{parts[0].strip()}, {parts[1].strip()}")
            else:
                raw[name].append(value)
        else:
            raw[name] = value

    keep = ALGO_PARAM_KEYS.get(cls, raw.keys())
    filtered = {}
    for k in keep:
        if k in raw:
            label = PARAM_LABELS.get(k, k)
            filtered[label] = raw[k]
    return filtered


def centroid(coords):
    lat = sum(c[0] for c in coords) / len(coords)
    lon = sum(c[1] for c in coords) / len(coords)
    return [lat, lon]


tree = ET.parse(XML_PATH)
scenario = tree.getroot().find("Scenario")
time_node = scenario.find("Time")

polygons = []
routes = []
points = []
meta = {}

for item in time_node.findall("Item"):
    cls = item.get("ItemClass", "")
    if cls == "JSPolygon":
        coords = parse_waypoints(item)
        polygons.append({
            "name": get_param(item, "CtrlObjName", "未知区域"),
            "side": get_param(item, "Side", ""),
            "coords": coords,
            "centroid": centroid(coords),
            "params": parse_params(item, cls),
        })
    elif cls == "JSRoute":
        coords = parse_waypoints(item)
        routes.append({
            "name": get_param(item, "CtrlObjName", "未知路线"),
            "side": get_param(item, "Side", ""),
            "coords": coords,
            "centroid": centroid(coords),
            "params": parse_params(item, cls),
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
            "params": parse_params(item, cls),
        })
    elif cls == "JSScnProfile":
        meta["scn_name"] = get_param(item, "ScnName", "Untitled")
        start = get_param(item, "ScnStartTime", "")
        end = get_param(item, "ScnEndTime", "")
        meta["start"] = start
        meta["end"] = end
    elif cls == "JSUrbanEnvironment":
        meta["wind_dir"] = get_param(item, "WindCou", "0")
        meta["wind_vel"] = get_param(item, "WindVel", "0")
        meta["visibility"] = get_param(item, "Visibility", "0")


def fmt_time(value: str) -> str:
    if not value:
        return "—"
    parts = [p.strip() for p in value.split(",")]
    if len(parts) >= 6:
        return f"{parts[0]}-{int(parts[1]):02d}-{int(parts[2]):02d} {int(parts[3]):02d}:{int(parts[4]):02d}:{int(parts[5]):02d}"
    return value


meta["start"] = fmt_time(meta.get("start", ""))
meta["end"] = fmt_time(meta.get("end", ""))

# 样式配置
polygon_styles = {
    "机场": {"color": "#495057", "fillColor": "#e9ecef", "fillOpacity": 0.25, "weight": 2},
    "机库": {"color": "#fd7e14", "fillColor": "#ffe8cc", "fillOpacity": 0.55, "weight": 2},
    "停机坪1": {"color": "#1971c2", "fillColor": "#d0ebff", "fillOpacity": 0.55, "weight": 2},
    "停机坪2": {"color": "#0c8599", "fillColor": "#c5f6fa", "fillOpacity": 0.55, "weight": 2},
    "跑道": {"color": "#2f9e44", "fillColor": "#d3f9d8", "fillOpacity": 0.35, "weight": 2, "dashArray": "6,6"},
}

route_style = {"color": "#c92a2a", "weight": 3, "opacity": 0.85, "dashArray": "8,6"}

html = f'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>AirportSim2 场景地图</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY=" crossorigin=""/>
<style>
  body {{ margin: 0; font-family: "Segoe UI", "Microsoft YaHei", sans-serif; color: #212529; }}
  #header {{ padding: 12px 18px; background: #f8f9fa; border-bottom: 1px solid #dee2e6; }}
  #header h1 {{ margin: 0 0 4px 0; font-size: 1.25rem; }}
  #header .meta {{ color: #495057; font-size: 0.9rem; }}
  #map {{ height: calc(100vh - 95px); width: 100%; }}
  .area-label {{
    background: rgba(255,255,255,0.85);
    border: 1px solid rgba(0,0,0,0.25);
    border-radius: 4px;
    padding: 2px 6px;
    font-size: 12px;
    font-weight: bold;
    color: #212529;
    white-space: nowrap;
    box-shadow: 0 1px 3px rgba(0,0,0,0.15);
  }}
  .route-label {{
    background: rgba(255,255,255,0.9);
    border: 1px solid #c92a2a;
    border-radius: 4px;
    padding: 1px 5px;
    font-size: 11px;
    font-weight: bold;
    color: #c92a2a;
    white-space: nowrap;
  }}
  .leaflet-popup-content {{ margin: 10px 12px; }}
  .popup-title {{
    font-weight: bold;
    font-size: 14px;
    margin-bottom: 6px;
    border-bottom: 1px solid #dee2e6;
    padding-bottom: 4px;
  }}
  .popup-table {{
    border-collapse: collapse;
    font-size: 12px;
    max-width: 320px;
  }}
  .popup-table td {{
    padding: 3px 6px;
    vertical-align: top;
    border-bottom: 1px solid #e9ecef;
  }}
  .popup-table td:first-child {{ color: #495057; white-space: nowrap; font-weight: 500; }}
  .popup-table td:last-child {{ word-break: break-all; }}
</style>
</head>
<body>
<div id="header">
  <h1>AirportSim2 场景地图</h1>
  <div class="meta">
    {meta.get("scn_name", "Untitled")} · {meta.get("start", "—")} 至 {meta.get("end", "—")} ·
    红方（Side=1） · 风向 {meta.get("wind_dir", "—")}°/{meta.get("wind_vel", "—")} m/s · 能见度 {meta.get("visibility", "—")} m
  </div>
</div>
<div id="map"></div>

<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js" integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo=" crossorigin=""></script>
<script>
const polygons = {json.dumps(polygons, ensure_ascii=False)};
const routes = {json.dumps(routes, ensure_ascii=False)};
const points = {json.dumps(points, ensure_ascii=False)};

const styleMap = {json.dumps(polygon_styles, ensure_ascii=False)};
const routeStyle = {json.dumps(route_style, ensure_ascii=False)};

const map = L.map('map');

L.tileLayer('https://{{s}}.tile.openstreetmap.org/{{z}}/{{x}}/{{y}}.png', {{
  maxZoom: 19,
  attribution: '&copy; OpenStreetMap contributors'
}}).addTo(map);

const allLayers = [];

function escapeHtml(text) {{
  const div = document.createElement('div');
  div.textContent = text;
  return div.innerHTML;
}}

function buildPopup(title, params) {{
  let html = `<div class="popup-title">${{escapeHtml(title)}}</div>`;
  html += '<table class="popup-table">';
  for (const [key, val] of Object.entries(params)) {{
    if (Array.isArray(val) && val.length) {{
      const pts = val.map((pt, i) => `点${{i + 1}}: ${{escapeHtml(String(pt))}}`).join('<br>');
      html += `<tr><td>${{key}}</td><td>${{pts}}</td></tr>`;
    }} else {{
      html += `<tr><td>${{key}}</td><td>${{escapeHtml(String(val))}}</td></tr>`;
    }}
  }}
  html += '</table>';
  return html;
}}

polygons.forEach(p => {{
  const style = styleMap[p.name] || {{ color: '#495057', fillColor: '#e9ecef', fillOpacity: 0.3, weight: 2 }};
  const popup = buildPopup(`多边形：${{p.name}}`, p.params);
  const poly = L.polygon(p.coords, style).addTo(map).bindPopup(popup, {{ maxWidth: 360 }});
  allLayers.push(poly);

  L.marker(p.centroid, {{
    icon: L.divIcon({{
      className: 'area-label',
      html: p.name,
      iconSize: null,
      iconAnchor: null
    }}),
    interactive: false
  }}).addTo(map);
}});

routes.forEach(r => {{
  const popup = buildPopup(`路线：${{r.name}}`, r.params);
  const line = L.polyline(r.coords, routeStyle).addTo(map).bindPopup(popup, {{ maxWidth: 360 }});
  allLayers.push(line);

  L.marker(r.centroid, {{
    icon: L.divIcon({{
      className: 'route-label',
      html: r.name,
      iconSize: null,
      iconAnchor: null
    }}),
    interactive: false
  }}).addTo(map);
}});

points.forEach(p => {{
  const popup = buildPopup(`实体：${{p.name}}`, p.params);
  const marker = L.marker([p.lat, p.lon]).addTo(map).bindPopup(popup, {{ maxWidth: 360 }});
  allLayers.push(marker);
}});

L.control.scale({{ metric: true, imperial: false }}).addTo(map);

const group = L.featureGroup(allLayers);
map.fitBounds(group.getBounds().pad(0.08));
</script>
</body>
</html>
'''

OUT_PATH.write_text(html, encoding="utf-8")
print(f"Generated: {OUT_PATH.resolve()}")
