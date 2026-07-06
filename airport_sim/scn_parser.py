"""解析 AirportSim2.xml（原 GB2312 XML）场景文件."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class Point:
    lat: float
    lon: float
    alt: float = 0.0

    def as_tuple(self) -> tuple[float, float]:
        return (self.lon, self.lat)


@dataclass
class Polygon:
    name: str
    points: list[Point]


@dataclass
class Route:
    name: str
    points: list[Point]


@dataclass
class Hangar:
    name: str
    position: Point
    capacity: int
    aircraft_type: str
    aircraft_count: int


@dataclass
class Scenario:
    name: str
    start_time: str
    end_time: str
    airport: Polygon | None = None
    hangars: list[Hangar] = field(default_factory=list)
    aprons: list[Polygon] = field(default_factory=list)
    runways: list[Polygon] = field(default_factory=list)
    routes: list[Route] = field(default_factory=list)
    # 其它未分类多边形
    areas: list[Polygon] = field(default_factory=list)


def _parse_waypoint(value: str) -> Point:
    """Waypoint 值格式：lat,lon,alt,..."""
    parts = value.split(",")
    return Point(lat=float(parts[0]), lon=float(parts[1]), alt=float(parts[2]))


def _parse_profile(item: ET.Element) -> dict[str, Any]:
    data: dict[str, Any] = {}
    for p in item.findall("Parameter"):
        name = p.get("Name")
        if name is None:
            continue
        data[name] = p.get("Value")
    return data


def _decode_scn(raw: bytes) -> str:
    """尝试多种编码解码 scn 文件内容."""
    for enc in ("utf-8", "gb2312", "gbk", "gb18030"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("gb2312", errors="ignore")


def parse_scn(
    path: str | Path,
    runway_names: tuple[str, ...] = ("跑道", "Runway", "runway", "RWY"),
    apron_hint: tuple[str, ...] = ("停机坪", "Apron", "apron"),
) -> Scenario:
    """解析场景文件.

    Args:
        path: scn 文件路径.
        runway_names: 在 CtrlObjName 中应被识别为跑道的名称列表.
        apron_hint: 在 CtrlObjName 中应被识别为停机坪的名称子串.
    """
    raw = Path(path).read_bytes()
    text = _decode_scn(raw)
    root = ET.fromstring(text)

    scenario_el = root.find("Scenario")
    if scenario_el is None:
        raise ValueError("找不到 Scenario 节点")

    time_el = scenario_el.find("Time")
    if time_el is None:
        raise ValueError("找不到 Time 节点")

    profile_item = time_el.find(".//Item[@ItemClass='JSScnProfile']")
    profile = _parse_profile(profile_item) if profile_item is not None else {}

    scn = Scenario(
        name=profile.get("ScnName", "Untitled"),
        start_time=profile.get("ScnStartTime", ""),
        end_time=profile.get("ScnEndTime", ""),
    )

    for item in time_el.findall("Item"):
        item_class = item.get("ItemClass", "")
        params = {p.get("Name"): p.get("Value") for p in item.findall("Parameter")}

        if item_class == "CAAGuardField":
            pos_val = params.get("Position", "")
            pos_parts = pos_val.split(",")
            position = Point(
                lat=float(pos_parts[0]),
                lon=float(pos_parts[1]),
                alt=float(pos_parts[2]) if len(pos_parts) > 2 else 0.0,
            )
            # Position 字段本身已是 lat,lon,alt，构造函数可直接使用
            scn.hangars.append(
                Hangar(
                    name=params.get("EntityName", ""),
                    position=position,
                    capacity=int(params.get("Capacity", 0) or 0),
                    aircraft_type=params.get("AircraftRecs", ""),
                    aircraft_count=int(params.get("AircraftRecCount", 0) or 0),
                )
            )

        elif item_class == "JSPolygon":
            name = params.get("CtrlObjName", "")
            points = [
                _parse_waypoint(p.get("Value", ""))
                for p in item.findall("Parameter")
                if p.get("Name") == "WayPoint"
            ]
            poly = Polygon(name=name, points=points)

            lowered = name.lower()
            is_runway = name in runway_names or any(hint.lower() in lowered for hint in runway_names)
            is_apron = any(hint.lower() in lowered for hint in apron_hint)

            if name == "机场":
                scn.airport = poly
            elif is_runway:
                scn.runways.append(poly)
            elif is_apron:
                scn.aprons.append(poly)
            elif "机库" in name:
                # 机库在 scn 里以多边形给出，但 GuardField 已含中心点/容量，这里作为补充区域
                scn.areas.append(poly)
            else:
                scn.areas.append(poly)

        elif item_class == "JSRoute":
            name = params.get("CtrlObjName", "")
            points = [
                _parse_waypoint(p.get("Value", ""))
                for p in item.findall("Parameter")
                if p.get("Name") == "WayPoint"
            ]
            scn.routes.append(Route(name=name, points=points))

    # 若 scn 中未显式定义跑道，则根据机场边界推断一个中部矩形跑道
    if not scn.runways and scn.airport is not None:
        scn.runways.append(infer_runway_from_airport(scn.airport))

    return scn


def infer_runway_from_airport(airport: Polygon, name: str = "跑道") -> Polygon:
    """当 scn 未显式定义跑道时，根据机场边界推断一个中南部矩形跑道."""
    lats = [p.lat for p in airport.points]
    lons = [p.lon for p in airport.points]
    min_lat, max_lat = min(lats), max(lats)
    min_lon, max_lon = min(lons), max(lons)
    # 跑道中心放在机场中南部（偏南 1/3 处）
    center_lat = min_lat + (max_lat - min_lat) * 0.35
    center_lon = (min_lon + max_lon) / 2
    half_dlat = (max_lat - min_lat) * 0.10
    half_dlon = (max_lon - min_lon) * 0.45
    return Polygon(
        name=name,
        points=[
            Point(lat=center_lat - half_dlat, lon=center_lon - half_dlon),
            Point(lat=center_lat - half_dlat, lon=center_lon + half_dlon),
            Point(lat=center_lat + half_dlat, lon=center_lon + half_dlon),
            Point(lat=center_lat + half_dlat, lon=center_lon - half_dlon),
        ],
    )


def parse_datetime(value: str) -> tuple[int, int, int, int, int, int]:
    """解析 'YYYY,M,D,H,M,S' 格式."""
    parts = [int(x) for x in value.split(",")]
    if len(parts) != 6:
        raise ValueError(f"无法解析日期时间: {value}")
    return tuple(parts)  # type: ignore[return-value]


def scenario_duration_s(scn: Scenario) -> float:
    """根据场景起止时间返回仿真时长（秒）."""
    if not scn.start_time or not scn.end_time:
        return 3600.0
    from datetime import datetime

    y1, m1, d1, h1, min1, s1 = parse_datetime(scn.start_time)
    y2, m2, d2, h2, min2, s2 = parse_datetime(scn.end_time)
    dt1 = datetime(y1, m1, d1, h1, min1, s1)
    dt2 = datetime(y2, m2, d2, h2, min2, s2)
    return max(0.0, (dt2 - dt1).total_seconds())


def scenario_summary(scn: Scenario) -> str:
    lines = [
        f"场景名称: {scn.name}",
        f"仿真时段: {scn.start_time} ~ {scn.end_time}",
        f"机场边界: {scn.airport.name if scn.airport else '无'}",
    ]
    for h in scn.hangars:
        lines.append(
            f"机库 {h.name}: 位置=({h.position.lat:.6f},{h.position.lon:.6f}), "
            f"容量={h.capacity}, 机型={h.aircraft_type}, 数量={h.aircraft_count}"
        )
    for a in scn.aprons:
        lines.append(f"停机坪 {a.name}: {len(a.points)} 个顶点")
    for r in scn.runways:
        lines.append(f"跑道 {r.name}: {len(r.points)} 个顶点")
    for r in scn.routes:
        lines.append(f"路线 {r.name}: {len(r.points)} 个路径点")
    return "\n".join(lines)
