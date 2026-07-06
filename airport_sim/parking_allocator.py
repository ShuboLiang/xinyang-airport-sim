"""停机坪摆放算法：机库 -> 停机坪."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

from .geo_utils import haversine, oriented_bounding_box, to_wgs84
from .scn_parser import Hangar, Point, Polygon, Scenario


@dataclass
class AircraftSpec:
    """飞机规格."""

    aircraft_id: str
    length_m: float  # 机身长度
    width_m: float  # 翼展/机身宽度
    service_time_s: float = 300.0  # 保障时长（秒）
    taxi_speed_ms: float = 5.0  # 滑行速度（米/秒）


@dataclass
class ParkingSlot:
    """一个具体停机位."""

    apron_name: str
    aircraft_id: str
    position: Point
    heading_deg: float  # 机头朝向（度，正北为 0，顺时针）
    row: int
    col: int


@dataclass
class TowBatch:
    """牵引车批次：从机库到停机坪的一次拖运."""

    batch_id: int
    hangar_name: str
    apron_name: str
    aircraft_ids: list[str] = field(default_factory=list)


@dataclass
class ParkingAllocation:
    """停机坪摆放结果."""

    slots: list[ParkingSlot] = field(default_factory=list)
    batches: list[TowBatch] = field(default_factory=list)
    unallocated: list[str] = field(default_factory=list)


def _heading_of(axis_x: tuple[float, float]) -> float:
    """将局部 x 轴（东北坐标）转为航向角（度）."""
    # axis_x 是 (dx_east, dy_north)；航向角从正北顺时针
    dx, dy = axis_x
    angle = math.degrees(math.atan2(dx, dy))
    return angle % 360


def apron_capacity(
    apron: Polygon,
    aircraft: AircraftSpec,
    spacing_ratio: float = 0.5,
    margin_m: float = 2.0,
) -> tuple[int, int, int]:
    """估算停机坪容量.

    Returns:
        (每行可停放数量, 行数, 总容量)
    """
    box = oriented_bounding_box(apron, margin_m=margin_m)
    spacing_m = aircraft.width_m * spacing_ratio
    cell_len = aircraft.length_m  # 纵向（沿长边）仅按机身长，不加额外间隔
    cell_width = aircraft.width_m + spacing_m

    per_row = max(0, int(box.width // cell_len))
    rows = max(0, int(box.height // cell_width))
    return per_row, rows, per_row * rows


def allocate_aircraft_to_aprons(
    scenario: Scenario,
    aircraft_specs: list[AircraftSpec],
    tow_capacity: int = 8,
    spacing_ratio: float = 0.5,
    margin_m: float = 2.0,
    strategy: str = "balanced",
) -> ParkingAllocation:
    """将飞机分配到停机坪并生成牵引批次.

    Args:
        scenario: 解析后的场景.
        aircraft_specs: 待调度飞机列表.
        tow_capacity: 牵引车单次最多拖运数量.
        spacing_ratio: 飞机间隔为宽度的多少倍（默认 0.5）.
        margin_m: 停机坪边缘保留余量（米）.
        strategy: 分配策略，"fill_closest" 先填满最近停机坪，
                  "balanced" 轮流均衡分配到各停机坪.

    Returns:
        ParkingAllocation 包含停机位、牵引批次和未分配飞机.
    """
    if not scenario.aprons:
        return ParkingAllocation(unallocated=[a.aircraft_id for a in aircraft_specs])

    hangars = scenario.hangars

    def nearest_hangar(pos: Point) -> Hangar | None:
        if not hangars:
            return None
        return min(hangars, key=lambda h: haversine(h.position, pos))

    # 计算各停机坪容量
    apron_info: list[tuple[Polygon, int, int, int]] = []
    for apron in scenario.aprons:
        # 以列表中第一架飞机作为默认尺寸估算容量；不同尺寸飞机混排不在本实现中处理
        ref = aircraft_specs[0]
        per_row, rows, cap = apron_capacity(apron, ref, spacing_ratio, margin_m)
        apron_info.append((apron, per_row, rows, cap))

    # 按距离最近机库远近排序，近的优先开始分配
    apron_info.sort(key=lambda info: haversine(nearest_hangar(centroid(info[0])).position, centroid(info[0])) if hangars else 0.0)

    # 根据策略将飞机预分配到各停机坪
    remaining_ids = [a.aircraft_id for a in aircraft_specs]
    apron_plan: dict[str, list[str]] = {info[0].name: [] for info in apron_info}

    if strategy == "fill_closest":
        for apron, _per_row, _rows, capacity in apron_info:
            take = min(capacity, len(remaining_ids))
            apron_plan[apron.name].extend(remaining_ids[:take])
            remaining_ids = remaining_ids[take:]
    else:  # balanced / round-robin
        has_capacity = True
        while remaining_ids and has_capacity:
            has_capacity = False
            for apron, _per_row, _rows, capacity in apron_info:
                if not remaining_ids:
                    break
                if len(apron_plan[apron.name]) < capacity:
                    apron_plan[apron.name].append(remaining_ids.pop(0))
                    has_capacity = True

    allocation = ParkingAllocation(unallocated=remaining_ids)
    batch_counter = 1

    for apron, per_row, rows, capacity in apron_info:
        ids_on_apron = apron_plan[apron.name]
        if not ids_on_apron:
            continue

        box = oriented_bounding_box(apron, margin_m=margin_m)
        heading = _heading_of(box.axis_x)
        spacing_m = aircraft_specs[0].width_m * spacing_ratio
        cell_len = aircraft_specs[0].length_m
        cell_width = aircraft_specs[0].width_m + spacing_m

        # 从 box 左下角（局部坐标）开始摆放
        start_x = -box.width / 2 + cell_len / 2
        start_y = -box.height / 2 + cell_width / 2

        for idx, aircraft_id in enumerate(ids_on_apron):
            if idx >= capacity:
                # 容量不足，放回未分配
                allocation.unallocated.append(aircraft_id)
                continue
            row = idx // per_row
            col = idx % per_row
            local_x = start_x + col * cell_len
            local_y = start_y + row * cell_width
            pos = to_wgs84(box.center_wgs84, local_x, local_y)
            allocation.slots.append(
                ParkingSlot(
                    apron_name=apron.name,
                    aircraft_id=aircraft_id,
                    position=pos,
                    heading_deg=heading,
                    row=row,
                    col=col,
                )
            )

        # 为该停机坪生成牵引批次，从距离该停机坪最近的机库出发
        apron_hangar = nearest_hangar(centroid(apron))
        hangar_name = apron_hangar.name if apron_hangar else ""
        placed_ids = [s.aircraft_id for s in allocation.slots if s.apron_name == apron.name]
        for i in range(0, len(placed_ids), tow_capacity):
            batch_ids = placed_ids[i : i + tow_capacity]
            allocation.batches.append(
                TowBatch(
                    batch_id=batch_counter,
                    hangar_name=hangar_name,
                    apron_name=apron.name,
                    aircraft_ids=batch_ids,
                )
            )
            batch_counter += 1

    return allocation


def centroid(poly: Polygon) -> Point:
    """多边形几何中心."""
    n = len(poly.points)
    return Point(
        lat=sum(p.lat for p in poly.points) / n,
        lon=sum(p.lon for p in poly.points) / n,
        alt=sum(p.alt for p in poly.points) / n,
    )


def parking_summary(alloc: ParkingAllocation) -> str:
    lines = ["停机坪摆放结果:"]
    by_apron: dict[str, list[ParkingSlot]] = {}
    for slot in alloc.slots:
        by_apron.setdefault(slot.apron_name, []).append(slot)
    for apron, slots in by_apron.items():
        lines.append(f"  {apron}: 停放 {len(slots)} 架")
    lines.append(f"牵引批次: {len(alloc.batches)} 次")
    if alloc.unallocated:
        lines.append(f"未分配: {len(alloc.unallocated)} 架 -> {alloc.unallocated}")
    return "\n".join(lines)
