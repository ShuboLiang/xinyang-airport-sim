"""地理/几何工具：小范围 WGS84 近似平面计算."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .scn_parser import Point, Polygon


EARTH_RADIUS_M = 6371000.0


def haversine(p1: Point, p2: Point) -> float:
    """计算两点间球面距离（米）."""
    lat1, lon1 = math.radians(p1.lat), math.radians(p1.lon)
    lat2, lon2 = math.radians(p2.lat), math.radians(p2.lon)
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(a))


def centroid(points: list[Point]) -> Point:
    """多边形几何中心（顶点平均）."""
    n = len(points)
    return Point(
        lat=sum(p.lat for p in points) / n,
        lon=sum(p.lon for p in points) / n,
        alt=sum(p.alt for p in points) / n,
    )


def _meter_per_degree(lat: float) -> tuple[float, float]:
    """返回 (每度纬度米数, 每度经度米数)."""
    rad = math.radians(lat)
    m_lat = math.pi / 180 * EARTH_RADIUS_M
    m_lon = math.pi / 180 * EARTH_RADIUS_M * math.cos(rad)
    return m_lat, m_lon


def to_local(origin: Point, p: Point) -> tuple[float, float]:
    """将经纬度点转为以 origin 为原点的局部东北坐标（米）."""
    m_lat, m_lon = _meter_per_degree(origin.lat)
    return ((p.lon - origin.lon) * m_lon, (p.lat - origin.lat) * m_lat)


def to_wgs84(origin: Point, x: float, y: float) -> Point:
    """局部东北坐标（米）转回经纬度."""
    m_lat, m_lon = _meter_per_degree(origin.lat)
    return Point(lat=origin.lat + y / m_lat, lon=origin.lon + x / m_lon)


def polygon_centroid_local(poly: Polygon) -> tuple[Point, tuple[float, float]]:
    """返回多边形的中心点及局部坐标系中的顶点列表."""
    c = centroid(poly.points)
    local_points = [to_local(c, p) for p in poly.points]
    return c, local_points


def polygon_edges(poly: Polygon) -> list[tuple[Point, Point, float]]:
    """返回多边形的边 (p_i, p_j, length_m)."""
    edges = []
    n = len(poly.points)
    for i in range(n):
        p1 = poly.points[i]
        p2 = poly.points[(i + 1) % n]
        edges.append((p1, p2, haversine(p1, p2)))
    return edges


def longest_edge(poly: Polygon) -> tuple[Point, Point, float]:
    """返回最长边及其长度."""
    edges = polygon_edges(poly)
    return max(edges, key=lambda e: e[2])


@dataclass
class OrientedBox:
    """以局部坐标表示的定向包围盒，原点为多边形中心，x 轴沿最长边方向."""

    center_wgs84: Point
    axis_x: tuple[float, float]  # 单位方向向量 (dx, dy)
    axis_y: tuple[float, float]
    width: float  # 沿 axis_x 的可用长度（米）
    height: float  # 沿 axis_y 的可用长度（米）


def oriented_bounding_box(poly: Polygon, margin_m: float = 0.0) -> OrientedBox:
    """以多边形最长边为 x 轴建立定向包围盒."""
    center, local_points = polygon_centroid_local(poly)

    # 取最长边作为 x 轴
    edges = polygon_edges(poly)
    p1, p2, length = max(edges, key=lambda e: e[2])
    dx = p2.lon - p1.lon
    dy = p2.lat - p1.lat
    m_lat, m_lon = _meter_per_degree(center.lat)
    vx, vy = dx * m_lon, dy * m_lat
    norm = math.hypot(vx, vy)
    axis_x = (vx / norm, vy / norm)
    axis_y = (-axis_x[1], axis_x[0])

    # 将所有顶点投影到局部轴上，求包围范围
    xs = [vx * axis_x[0] + vy * axis_x[1] for (vx, vy) in local_points]
    ys = [vx * axis_y[0] + vy * axis_y[1] for (vx, vy) in local_points]

    return OrientedBox(
        center_wgs84=center,
        axis_x=axis_x,
        axis_y=axis_y,
        width=max(xs) - min(xs) - 2 * margin_m,
        height=max(ys) - min(ys) - 2 * margin_m,
    )


def project_to_axis(box: OrientedBox, x: float, y: float) -> tuple[float, float]:
    """将局部东北坐标 (x,y) 投影到 box 的轴上."""
    along_x = x * box.axis_x[0] + y * box.axis_x[1]
    along_y = x * box.axis_y[0] + y * box.axis_y[1]
    return along_x, along_y
