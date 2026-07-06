"""最大起飞数量调度算法：停机坪 -> 跑道."""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

from .geo_utils import centroid, haversine
from .parking_allocator import AircraftSpec, ParkingAllocation, ParkingSlot
from .scn_parser import Hangar, Point, Polygon, Route, Scenario


@dataclass
class TakeoffPlan:
    aircraft_id: str
    apron_name: str
    arrival_time_s: float  # 牵引到达停机坪时刻
    service_start_s: float  # 开始保障时刻
    ready_time_s: float  # 保障完成时刻
    service_wait_s: float  # 因无保障人员而等待的时长
    taxi_dist_m: float
    taxi_time_s: float
    route_name: str  # 使用的滑行路线
    channel_wait_s: float  # 因通道占用而等待的时长
    runway_name: str
    takeoff_time_s: float
    runway_release_s: float  # 跑道释放时刻


@dataclass
class TakeoffSchedule:
    plans: list[TakeoffPlan] = field(default_factory=list)
    total: int = 0
    runway_usage: dict[str, list[tuple[float, float, str]]] = field(
        default_factory=dict
    )  # (start, end, aircraft_id)


def nearest_runway_entry(slot: ParkingSlot, runways: list[Polygon]) -> tuple[Polygon, Point, float]:
    """找到最近的跑道及入口点."""
    best: tuple[Polygon, Point, float] | None = None
    for rw in runways:
        entry = centroid(rw.points)
        dist = haversine(slot.position, entry)
        if best is None or dist < best[2]:
            best = (rw, entry, dist)
    if best is None:
        raise ValueError("场景中没有跑道")
    return best


def _point_in_polygon(p: Point, poly: Polygon) -> bool:
    """射线法判断点是否在多边形内（经纬度平面近似）."""
    n = len(poly.points)
    inside = False
    lat, lon = p.lat, p.lon
    for i in range(n):
        a = poly.points[i]
        b = poly.points[(i + 1) % n]
        # 检查边是否跨越点的水平射线
        if ((a.lat > lat) != (b.lat > lat)):
            x_intersect = a.lon + (lat - a.lat) * (b.lon - a.lon) / (b.lat - a.lat)
            if x_intersect > lon:
                inside = not inside
    return inside


def _distance_point_to_segment(p: Point, a: Point, b: Point) -> float:
    """计算点到线段的最小距离（haversine）."""
    # 将经纬度近似为局部平面
    lat0 = (a.lat + b.lat) / 2
    m_lat = 111320.0
    m_lon = 111320.0 * math.cos(math.radians(lat0))

    px = (p.lon - a.lon) * m_lon
    py = (p.lat - a.lat) * m_lat
    bx = (b.lon - a.lon) * m_lon
    by = (b.lat - a.lat) * m_lat

    len2 = bx * bx + by * by
    if len2 == 0:
        return haversine(p, a)
    t = max(0.0, min(1.0, (px * bx + py * by) / len2))
    proj_x = a.lon + t * (b.lon - a.lon)
    proj_y = a.lat + t * (b.lat - a.lat)
    return haversine(p, Point(lat=proj_y, lon=proj_x))


def _point_to_polygon_min_distance(p: Point, poly: Polygon) -> float:
    """计算点到多边形边界的最小距离；若在内部则返回 0."""
    if _point_in_polygon(p, poly):
        return 0.0
    return min(
        _distance_point_to_segment(p, poly.points[i], poly.points[(i + 1) % len(poly.points)])
        for i in range(len(poly.points))
    )


def candidate_routes_for_slot(
    slot: ParkingSlot,
    runway_entry: Point,
    routes: list[Route],
    runway: Polygon,
    hangars: list[Hangar],
) -> list[tuple[str, float]]:
    """为停机位找出所有可行的起飞路线，返回 [(路线名称, 滑行距离), ...].

    优先使用场景中的 JSRoute；无匹配路线时退回直线距离.
    排除起点靠近机库的拖机路线.
    """
    direct_dist = haversine(slot.position, runway_entry)
    if not routes:
        return [("direct", direct_dist)]

    runway_center = centroid(runway.points)
    # 动态阈值：取场景对角线约 75%，至少 250m，确保能覆盖跑道两端入口
    scene_diag = max(haversine(slot.position, runway_center), 100.0)
    threshold = max(scene_diag * 0.75, 250.0)

    def near_any_hangar(p: Point, limit_m: float = 200.0) -> bool:
        return any(haversine(p, h.position) <= limit_m for h in hangars)

    candidates: list[tuple[str, float]] = []
    for r in routes:
        if len(r.points) < 2:
            continue
        route_len = sum(
            haversine(r.points[i], r.points[i + 1]) for i in range(len(r.points) - 1)
        )
        # 起飞路线：长度应较短（< 300m），start 靠近停机位、不靠近机库；end 靠近跑道区域
        if route_len > 300:
            continue
        for start, end in [(r.points[0], r.points[-1]), (r.points[-1], r.points[0])]:
            access = haversine(slot.position, start)
            egress = _point_to_polygon_min_distance(end, runway)
            if (
                egress <= threshold
                and access <= threshold * 2
                and not near_any_hangar(start)
            ):
                total = access + route_len + egress
                candidates.append((r.name, total))
                break  # 该路线只需加入一次

    if not candidates:
        candidates.append(("direct", direct_dist))
    return candidates


def schedule_takeoffs(
    scenario: Scenario,
    allocation: ParkingAllocation,
    aircraft_specs: dict[str, AircraftSpec],
    simulation_duration_s: float,
    runway_occupancy_s: float = 60.0,
    separation_s: float = 30.0,
    tow_speed_ms: float = 3.0,
    tow_ready_offset_s: float = 0.0,
    personnel_per_apron: int = 4,
    channel_capacity_per_route: int = 1,
) -> TakeoffSchedule:
    """贪心调度，在限定时间内最大化起飞数量.

    Args:
        scenario: 解析后的场景.
        allocation: 停机坪摆放结果.
        aircraft_specs: 飞机规格字典（aircraft_id -> AircraftSpec）.
        simulation_duration_s: 仿真总时长（秒）.
        runway_occupancy_s: 每次起飞占用跑道时长（秒）.
        separation_s: 同一条跑道上相邻起飞最小间隔（秒），即起飞间隔.
        tow_speed_ms: 牵引车平均速度（米/秒），用于估算到达停机坪时间.
        tow_ready_offset_s: 牵引出发时刻偏移（秒）.
        personnel_per_apron: 每个停机坪可同时保障的飞机数量（保障人员/班组数）.
        channel_capacity_per_route: 每条停机坪-跑道通道同时可通行的飞机数量.

    Returns:
        TakeoffSchedule 包含每个被调度飞机的起飞计划.
    """
    if not scenario.runways:
        return TakeoffSchedule()

    schedule = TakeoffSchedule()

    # 跑道可用时间优先队列: (available_time, runway_index)
    runway_heap = [(0.0, i, rw.name) for i, rw in enumerate(scenario.runways)]
    heapq.heapify(runway_heap)

    # 计算每架飞机到达停机坪的时刻（基于牵引批次）
    arrival_time: dict[str, float] = {}
    for batch in allocation.batches:
        # 以批次中第一架飞机作为代表，估算从机库到停机坪距离
        first_id = batch.aircraft_ids[0]
        slot = next((s for s in allocation.slots if s.aircraft_id == first_id), None)
        if slot is None:
            continue
        hangar = next((h for h in scenario.hangars if h.name == batch.hangar_name), None)
        if hangar is None:
            travel = 0.0
        else:
            travel = haversine(hangar.position, slot.position) / tow_speed_ms
        batch_arrival = tow_ready_offset_s + travel
        for aid in batch.aircraft_ids:
            arrival_time[aid] = batch_arrival

    # 每个停机坪的保障人员/位：最小堆记录每个位的可用时间
    apron_personnel: dict[str, list[float]] = {}
    for slot in allocation.slots:
        apron_personnel.setdefault(slot.apron_name, [0.0] * personnel_per_apron)

    # 计算考虑人员约束后的保障完成时间
    service_info: dict[str, tuple[float, float, float, float]] = {}
    for slot in allocation.slots:
        spec = aircraft_specs.get(slot.aircraft_id)
        if spec is None:
            continue
        arrive = arrival_time.get(slot.aircraft_id, 0.0)
        personnel_heap = apron_personnel[slot.apron_name]
        # 取出最早可用的保障位
        avail = heapq.heappop(personnel_heap)
        service_start = max(arrive, avail)
        ready = service_start + spec.service_time_s
        service_wait = service_start - arrive
        heapq.heappush(personnel_heap, ready)
        service_info[slot.aircraft_id] = (arrive, service_start, ready, service_wait)

    # 构建任务列表
    jobs: list[tuple[float, ParkingSlot]] = []
    for slot in allocation.slots:
        if slot.aircraft_id not in service_info:
            continue
        ready = service_info[slot.aircraft_id][2]
        jobs.append((ready, slot))

    # 预计算每架飞机的可选滑行路线（按距离排序）
    taxi_candidates: dict[str, list[tuple[str, float]]] = {}
    for slot in allocation.slots:
        if slot.aircraft_id not in service_info:
            continue
        runway, entry, _ = nearest_runway_entry(slot, scenario.runways)
        candidates = candidate_routes_for_slot(
            slot, entry, scenario.routes, runway, scenario.hangars
        )
        # 按距离升序
        candidates.sort(key=lambda x: x[1])
        taxi_candidates[slot.aircraft_id] = candidates

    # 每条通道的可用时间堆
    route_names = {name for candidates in taxi_candidates.values() for name, _ in candidates}
    route_heaps: dict[str, list[float]] = {
        name: [0.0] * channel_capacity_per_route for name in route_names
    }

    # 按 ready 时间排序处理
    jobs.sort(key=lambda x: x[0])

    for ready_time, slot in jobs:
        spec = aircraft_specs.get(slot.aircraft_id)
        if spec is None:
            continue

        candidates = taxi_candidates[slot.aircraft_id]
        rw_avail, _idx, rw_name = runway_heap[0]  # 查看最早可用跑道，暂不取出

        # 动态选择路线：选能让飞机最早起飞的路线
        best_choice: tuple[str, float, float, float, float] | None = None
        best_takeoff = float("inf")
        for route_name, taxi_dist in candidates:
            taxi_time = taxi_dist / spec.taxi_speed_ms
            route_heap = route_heaps[route_name]
            route_avail = route_heap[0]  # 查看最早可用通道
            taxi_start = max(ready_time, route_avail)
            arrival_at_runway = taxi_start + taxi_time
            takeoff_time = max(arrival_at_runway, rw_avail + separation_s)
            if takeoff_time < best_takeoff:
                best_takeoff = takeoff_time
                best_choice = (route_name, taxi_dist, taxi_time, route_avail, taxi_start)

        if best_choice is None:
            continue
        route_name, taxi_dist, taxi_time, route_avail, taxi_start = best_choice
        channel_wait = taxi_start - ready_time
        channel_release = taxi_start + taxi_time

        # 取出并更新资源
        heapq.heappop(route_heaps[route_name])
        heapq.heappop(runway_heap)

        takeoff_time = best_takeoff
        if takeoff_time > simulation_duration_s:
            # 无法起飞，资源退回
            heapq.heappush(route_heaps[route_name], route_avail)
            heapq.heappush(runway_heap, (rw_avail, _idx, rw_name))
            continue

        runway_release = takeoff_time + runway_occupancy_s
        heapq.heappush(route_heaps[route_name], channel_release)
        heapq.heappush(runway_heap, (runway_release, _idx, rw_name))

        arrive, service_start, _ready, service_wait = service_info[slot.aircraft_id]
        plan = TakeoffPlan(
            aircraft_id=slot.aircraft_id,
            apron_name=slot.apron_name,
            arrival_time_s=arrive,
            service_start_s=service_start,
            ready_time_s=ready_time,
            service_wait_s=service_wait,
            taxi_dist_m=taxi_dist,
            taxi_time_s=taxi_time,
            route_name=route_name,
            channel_wait_s=channel_wait,
            runway_name=rw_name,
            takeoff_time_s=takeoff_time,
            runway_release_s=runway_release,
        )
        schedule.plans.append(plan)
        schedule.runway_usage.setdefault(rw_name, []).append(
            (takeoff_time, runway_release, slot.aircraft_id)
        )

    schedule.total = len(schedule.plans)
    schedule.plans.sort(key=lambda p: p.takeoff_time_s)
    return schedule


def schedule_summary(schedule: TakeoffSchedule, duration_s: float) -> str:
    total_service_wait = sum(p.service_wait_s for p in schedule.plans)
    total_channel_wait = sum(p.channel_wait_s for p in schedule.plans)
    lines = [
        "起飞调度结果:",
        f"  总起飞数量: {schedule.total}",
        f"  仿真时长: {duration_s / 60:.1f} 分钟",
        f"  总保障等待时间: {total_service_wait:.0f} 秒",
        f"  总通道等待时间: {total_channel_wait:.0f} 秒",
    ]
    for rw, usage in schedule.runway_usage.items():
        lines.append(f"  跑道 {rw}: 起飞 {len(usage)} 架")
    if schedule.plans:
        lines.append("  前 10 架起飞机计划:")
        for p in schedule.plans[:10]:
            lines.append(
                f"    {p.aircraft_id}: 停机坪={p.apron_name}, "
                f"到达={p.arrival_time_s:.0f}s, 开始保障={p.service_start_s:.0f}s, "
                f"ready={p.ready_time_s:.0f}s, 等待人员={p.service_wait_s:.0f}s, "
                f"路线={p.route_name}, 等待通道={p.channel_wait_s:.0f}s, "
                f"起飞={p.takeoff_time_s:.0f}s, 跑道={p.runway_name}"
            )
    return "\n".join(lines)
