"""解析 AirportSim2.xml,返回标准 Scenario 对象。"""
import xml.etree.ElementTree as ET
from pathlib import Path
from .models import Scenario, Hangar, Apron, Runway, Channel
from .geo import polygon_to_xy, path_length_m


def _get_param(item, name, default=None):
    for p in item.findall("Parameter"):
        if p.get("Name") == name:
            return p.get("Value", default)
    return default


def _parse_waypoints(item, dims=2):
    pts = []
    heights = []
    for p in item.findall("Parameter"):
        if p.get("Name") == "WayPoint":
            vals = [x.strip() for x in (p.get("Value") or "").split(",")]
            if len(vals) >= dims:
                pts.append([float(vals[0]), float(vals[1])])
                heights.append(float(vals[2]) if len(vals) >= 3 else 0.0)
    return pts, heights


def _parse_time(value):
    if not value:
        return ""
    parts = [x.strip() for x in value.split(",")]
    if len(parts) >= 6:
        return f"{parts[0]}-{int(parts[1]):02d}-{int(parts[2]):02d} {int(parts[3]):02d}:{int(parts[4]):02d}:{int(parts[5]):02d}"
    return value


def _parse_datetime(value):
    """把 'Y,M,D,H,M,S' 解析成 datetime 对象,支持跨日期计算。"""
    from datetime import datetime
    parts = [int(x.strip()) for x in value.split(",")]
    if len(parts) < 6:
        raise ValueError(f"时间格式错误: {value}")
    y, mo, d, h, mi, s = parts
    return datetime(y, mo, d, h, mi, s)


def _time_to_seconds(value):
    parts = [int(x.strip()) for x in value.split(",")]
    h, m, s = parts[3], parts[4], parts[5]
    return h * 3600 + m * 60 + s


def parse_scenario(xml_path) -> Scenario:
    xml_path = Path(xml_path)
    tree = ET.parse(xml_path)
    root = tree.getroot()
    scenario_node = root.find("Scenario")
    time_node = scenario_node.find("Time")

    meta = {}
    hangars = []
    polygons = []
    routes = []

    for item in time_node.findall("Item"):
        cls = item.get("ItemClass", "")
        if cls == "JSScnProfile":
            meta["name"] = _get_param(item, "ScnName", "Untitled")
            start_raw = _get_param(item, "ScnStartTime", "")
            end_raw = _get_param(item, "ScnEndTime", "")
            meta["start"] = _parse_time(start_raw)
            meta["end"] = _parse_time(end_raw)
            meta["start_sec"] = _time_to_seconds(start_raw)
            meta["end_sec"] = _time_to_seconds(end_raw)
        elif cls == "CAAGuardField":
            pos = _get_param(item, "Position", "0,0,0").split(",")
            hangars.append(Hangar(
                name=_get_param(item, "EntityName", "机库"),
                position_latlon=[float(pos[0]), float(pos[1])],
                polygon_latlon=[],
                capacity=int(_get_param(item, "Capacity", 0)),
                aircraft_type=_get_param(item, "AircraftRecs", ""),
                aircraft_count=int(_get_param(item, "AircraftRecCount", 0)),
            ))
        elif cls == "JSPolygon":
            name = _get_param(item, "CtrlObjName", "")
            coords, heights = _parse_waypoints(item)
            if coords:
                polygons.append({"name": name, "coords": coords, "heights": heights})
        elif cls == "JSRoute":
            name = _get_param(item, "CtrlObjName", "")
            coords, _heights = _parse_waypoints(item)
            if coords:
                routes.append({"name": name, "coords": coords})

    all_coords = []
    for pg in polygons:
        all_coords.extend(pg["coords"])
    for h in hangars:
        all_coords.append(h.position_latlon)
    ref_lat = sum(c[0] for c in all_coords) / len(all_coords) if all_coords else 25.615

    aprons = []
    runways = []
    for pg in polygons:
        xy = polygon_to_xy(pg["coords"], ref_lat)
        if "停机坪" in pg["name"]:
            heights = pg.get("heights") or []
            avg_h = sum(heights) / len(heights) if heights else 0.0
            aprons.append(Apron(
                name=pg["name"],
                polygon_latlon=pg["coords"],
                polygon_xy=xy,
                avg_height=avg_h,
            ))
        elif "跑道" in pg["name"]:
            runways.append(Runway(name=pg["name"], polygon_latlon=pg["coords"], polygon_xy=xy))
        elif "机库" in pg["name"] and hangars:
            hangars[0].polygon_latlon = pg["coords"]

    channels = []
    for r in routes:
        xy = polygon_to_xy(r["coords"], ref_lat)
        channels.append(Channel(name=r["name"], route_latlon=r["coords"], route_xy=xy))

    # 使用完整日期时间计算仿真时长,支持跨日期
    start_dt = _parse_datetime(start_raw)
    end_dt = _parse_datetime(end_raw)
    duration = (end_dt - start_dt).total_seconds()

    return Scenario(
        name=meta.get("name", "Untitled"),
        start_time=meta.get("start", ""),
        end_time=meta.get("end", ""),
        duration_sec=duration,
        hangars=hangars,
        aprons=aprons,
        runways=runways,
        channels=channels,
        ref_lat=ref_lat,
    )
