"""算法A:停机坪分配与摆放。

职责:
1. 把机库中的飞机按牵引车容量分批。
2. 每批选一个停机坪(分配策略)。
3. 在停机坪内摆放飞机(2D装箱,摆放策略)。
4. 计算每架飞机的时间线:出发时刻、到达时刻、保障开始/结束时刻。

支持两种运行模式:
- 一次性模式:调用 run(),把所有飞机全部摆完(向后兼容)。
- 增量模式:调用 run_batch(max_time) 分窗口逐步摆放,
  飞机起飞后通过 release_slot() 释放槽位,供下一批回填。

输出:
  - planes: 每架飞机带 slot 坐标 + 时间线
  - batches: 牵引车批次信息
  - apron_usage: 各停机坪使用情况
"""
from .strategies import ALLOCATION_STRATEGIES, PLACEMENT_STRATEGIES
from ..models import Plane
from ..geo import distance_m, polygon_to_xy, path_length_m, nearest_edge_point


class ModuleA:
    def __init__(self, scenario, aircraft_specs, config):
        self.scenario = scenario
        self.specs = aircraft_specs
        self.config = config

        alloc_name = config["module_a"]["allocation_strategy"]
        place_name = config["module_a"]["placement_strategy"]
        self.alloc_strategy = ALLOCATION_STRATEGIES[alloc_name]()
        self.place_strategy = PLACEMENT_STRATEGIES[place_name]()

        self.tow_cfg = config["tow_vehicle"]
        self.apron_cfg = config["apron"]
        self.service_cfg = config.get("service", {
            "total_crew": 50, "crew_per_plane": 3,
            "transfer_time": 300, "always_on": True,
        })

        self.batches = []
        self.apron_usage = {a.name: 0 for a in scenario.aprons}
        self.apron_slots = {a.name: None for a in scenario.aprons}
        self._hangar_xy = polygon_to_xy(
            [scenario.hangars[0].position_latlon], scenario.ref_lat
        )[0]
        self.apron_routes = self._match_routes_to_aprons()

        # 牵引车与路线状态,在增量模式下跨窗口保留
        batch_size = self.tow_cfg["capacity"]
        vehicle_count = self.tow_cfg.get("count", 1)
        self.vehicles = [{"id": v, "next_available": 0.0} for v in range(vehicle_count)]
        self.route_outbound_free = {}
        self.route_return_free = {}
        for apron_name, route in self.apron_routes.items():
            self.route_outbound_free[route["name"]] = 0.0
            self.route_return_free[route["name"]] = 0.0

        # 增量状态
        self.planes = []
        self._plane_iter = None
        self._batch_idx = 0
        self._crew_slots = None

    def _match_routes_to_aprons(self):
        """把机库→停机坪的路线匹配到对应停机坪。
        匹配规则:路线起点离机库近(< 300m)且终点离某停机坪近(< 500m)。
        一条路线只归一个停机坪;一个停机坪取最匹配的那条。
        这样过滤掉通道(通道起点在停机坪附近,离机库远)。
        """
        candidates = []
        for ch in self.scenario.channels:
            if not ch.route_xy or len(ch.route_xy) < 2:
                continue
            ch_start = ch.route_xy[0]
            ch_end = ch.route_xy[-1]

            dist_to_hangar = distance_m(ch_start, self._hangar_xy)
            if dist_to_hangar > 300:
                continue

            for apron in self.scenario.aprons:
                dist_to_apron = distance_m(ch_end, apron.centroid_xy)
                if dist_to_apron < 500:
                    candidates.append({
                        "apron": apron.name,
                        "name": ch.name,
                        "length": path_length_m(ch.route_xy),
                        "route_xy": ch.route_xy,
                        "score": dist_to_hangar + dist_to_apron,
                    })

        routes = {}
        candidates.sort(key=lambda c: c["score"])
        used_channels = set()
        for c in candidates:
            if c["apron"] in routes:
                continue
            if c["name"] in used_channels:
                continue
            routes[c["apron"]] = {
                "name": c["name"],
                "length": c["length"],
                "route_xy": c["route_xy"],
            }
            used_channels.add(c["name"])
        return routes

    def _create_planes(self):
        """根据机库信息创建所有飞机对象。"""
        if self.planes:
            return
        pid = 1
        for hangar in self.scenario.hangars:
            spec = self.specs.get(hangar.aircraft_type)
            if not spec:
                continue
            for _ in range(hangar.aircraft_count):
                self.planes.append(Plane(id=pid, aircraft_type=hangar.aircraft_type, spec=spec))
                pid += 1
        self._plane_iter = iter(self.planes)

    def _has_pending_planes(self):
        """是否还有未出库的飞机。"""
        return any(p.state == "hangar" for p in self.planes)

    def _pending_planes(self):
        """返回所有未出库飞机。"""
        return [p for p in self.planes if p.state == "hangar"]

    def run(self):
        """向后兼容:一次性把所有飞机摆完并返回结果。"""
        self._create_planes()
        while self._has_pending_planes():
            placed = self.run_batch(float("inf"))
            if placed == 0:
                break
        return self.get_result()

    def run_batch(self, max_time):
        """增量摆放一批飞机,所有出发时间不超过 max_time 的批次会被执行。

        返回本批次实际摆放的飞机数量。
        """
        self._create_planes()

        batch_size = self.tow_cfg["capacity"]
        safety_distance = self.tow_cfg.get("safety_distance_m", 200)
        tow_speed = self.tow_cfg["speed_mps"]
        safety_gap = safety_distance / tow_speed

        # 取下一批未出库飞机
        pending = self._pending_planes()[:batch_size]
        if not pending:
            return 0

        # 选择停机坪:按策略排序后跳过没有空位的
        max_w = max(p.spec.width for p in pending)
        sorted_aprons = self._sorted_aprons_for_alloc()
        apron = None
        for cand in sorted_aprons:
            if self._count_available_slots(cand, max_w) > 0:
                apron = cand
                break
        if apron is None:
            return 0

        route = self.apron_routes.get(apron.name)
        if route:
            route_name = route["name"]
            route_xy = route["route_xy"]
            route_end = route_xy[-1]
            unload_point, edge_dist = nearest_edge_point(route_end, apron.polygon_xy)
            tow_dist = path_length_m(route_xy[:-1]) + distance_m(route_xy[-2], unload_point)
        else:
            unload_point, _ = nearest_edge_point(self._hangar_xy, apron.polygon_xy)
            tow_dist = distance_m(self._hangar_xy, unload_point)
            route_name = "直线(无路线)"
        travel_time = tow_dist / tow_speed

        vehicle = min(self.vehicles, key=lambda v: v["next_available"])
        r_out = self.route_outbound_free.get(route_name, 0.0)
        r_ret = self.route_return_free.get(route_name, 0.0)

        depart_time = max(vehicle["next_available"], r_out)

        # 如果最早出发时间已超过窗口上限,本窗口不再出库
        if depart_time > max_time + 1e-6:
            return 0

        safety_wait = max(0.0, r_out - vehicle["next_available"])
        vehicle_wait = max(0.0, vehicle["next_available"] - r_out)

        arrive_time = depart_time + travel_time
        return_depart_time = max(arrive_time, r_ret)
        return_time = return_depart_time + travel_time

        vehicle["next_available"] = return_time
        self.route_outbound_free[route_name] = depart_time + safety_gap
        self.route_return_free[route_name] = return_depart_time + safety_gap

        # 估算可用槽位,截取实际可摆放的飞机
        available_slots = self._count_available_slots(apron, max_w)
        actual_batch = pending[:available_slots]

        placed, state = self.place_strategy.place(
            apron, actual_batch,
            self.apron_cfg["spacing_ratio"],
            self.apron_cfg["edge_margin"],
            start_u=self._get_start_u(apron.name),
            slots=self.apron_slots[apron.name],
            unload_point=unload_point,
        )
        self._set_apron_state(apron.name, state)

        placed_planes = []
        for p in actual_batch[:placed]:
            p.tow_batch = self._batch_idx
            p.apron_name = apron.name
            p.state = "placed"
            p.depart_time = depart_time
            p.arrive_apron_time = arrive_time
            p.unload_point = unload_point

            taxi_dist = distance_m(unload_point, [p.slot_x, p.slot_y])
            taxi_time = taxi_dist / p.spec.taxi_speed
            p.apron_taxi_time = taxi_time
            p.apron_taxi_dist = taxi_dist

            p.arrive_slot_time = arrive_time + taxi_time
            self.apron_usage[apron.name] += 1
            placed_planes.append(p)

        self.batches.append({
            "batch_id": self._batch_idx,
            "apron": apron.name,
            "route": route_name,
            "vehicle_id": vehicle["id"],
            "plane_count": placed,
            "depart_time": depart_time,
            "arrive_time": arrive_time,
            "return_time": return_time,
            "tow_distance_m": tow_dist,
            "travel_time": travel_time,
            "safety_wait": safety_wait,
            "vehicle_wait": vehicle_wait,
        })

        self._batch_idx += 1

        # 增量调度保障人员
        self._schedule_service_crew_incremental(placed_planes)

        return placed

    def dispatch_batch_event_driven(self, current_time):
        """事件驱动专用:尝试出库下一批飞机,不立即调度保障人员。

        与 run_batch 的区别:
          - 不检查窗口上限,而是检查当前时间 current_time;
          - 不调用 _schedule_service_crew_incremental;
          - 返回 (摆放数量, 批次信息字典, 摆放的飞机列表)。

        返回值中的批次信息包含:
          - depart_time, arrive_time, return_time, tow_distance_m, travel_time 等
          - planes: 本次实际摆放的飞机列表
        """
        self._create_planes()

        batch_size = self.tow_cfg["capacity"]
        safety_distance = self.tow_cfg.get("safety_distance_m", 200)
        tow_speed = self.tow_cfg["speed_mps"]
        safety_gap = safety_distance / tow_speed

        pending = self._pending_planes()[:batch_size]
        if not pending:
            return 0, None, []

        max_w = max(p.spec.width for p in pending)
        sorted_aprons = self._sorted_aprons_for_alloc()
        apron = None
        for cand in sorted_aprons:
            if self._count_available_slots(cand, max_w) > 0:
                apron = cand
                break
        if apron is None:
            return 0, None, []

        route = self.apron_routes.get(apron.name)
        if route:
            route_name = route["name"]
            route_xy = route["route_xy"]
            route_end = route_xy[-1]
            unload_point, edge_dist = nearest_edge_point(route_end, apron.polygon_xy)
            tow_dist = path_length_m(route_xy[:-1]) + distance_m(route_xy[-2], unload_point)
        else:
            unload_point, _ = nearest_edge_point(self._hangar_xy, apron.polygon_xy)
            tow_dist = distance_m(self._hangar_xy, unload_point)
            route_name = "直线(无路线)"
        travel_time = tow_dist / tow_speed

        vehicle = min(self.vehicles, key=lambda v: v["next_available"])
        r_out = self.route_outbound_free.get(route_name, 0.0)
        r_ret = self.route_return_free.get(route_name, 0.0)

        depart_time = max(vehicle["next_available"], r_out, current_time)

        # 事件驱动模式下,触发本事件意味着资源应已可用。
        # 若仍然不可用(时间精度/并发导致),直接跳过,由后续事件再触发。
        if depart_time > current_time + 1e-6:
            return 0, None, []

        safety_wait = max(0.0, r_out - vehicle["next_available"])
        vehicle_wait = max(0.0, vehicle["next_available"] - r_out)

        arrive_time = depart_time + travel_time
        return_depart_time = max(arrive_time, r_ret)
        return_time = return_depart_time + travel_time

        vehicle["next_available"] = return_time
        self.route_outbound_free[route_name] = depart_time + safety_gap
        self.route_return_free[route_name] = return_depart_time + safety_gap

        available_slots = self._count_available_slots(apron, max_w)
        actual_batch = pending[:available_slots]

        placed, state = self.place_strategy.place(
            apron, actual_batch,
            self.apron_cfg["spacing_ratio"],
            self.apron_cfg["edge_margin"],
            start_u=self._get_start_u(apron.name),
            slots=self.apron_slots[apron.name],
            unload_point=unload_point,
        )
        self._set_apron_state(apron.name, state)

        placed_planes = []
        for p in actual_batch[:placed]:
            p.tow_batch = self._batch_idx
            p.apron_name = apron.name
            p.state = "placed"
            p.depart_time = depart_time
            p.arrive_apron_time = arrive_time
            p.unload_point = unload_point

            taxi_dist = distance_m(unload_point, [p.slot_x, p.slot_y])
            taxi_time = taxi_dist / p.spec.taxi_speed
            p.apron_taxi_time = taxi_time
            p.apron_taxi_dist = taxi_dist

            p.arrive_slot_time = arrive_time + taxi_time
            self.apron_usage[apron.name] += 1
            placed_planes.append(p)

        batch = {
            "batch_id": self._batch_idx,
            "apron": apron.name,
            "route": route_name,
            "vehicle_id": vehicle["id"],
            "plane_count": placed,
            "depart_time": depart_time,
            "arrive_time": arrive_time,
            "return_time": return_time,
            "tow_distance_m": tow_dist,
            "travel_time": travel_time,
            "safety_wait": safety_wait,
            "vehicle_wait": vehicle_wait,
            "planes": placed_planes,
        }
        self.batches.append(batch)
        self._batch_idx += 1

        return placed, batch, placed_planes

    def init_crew_slots(self):
        """初始化保障班组槽位,供事件驱动模式使用。"""
        if self._crew_slots is not None:
            return self._crew_slots
        total_crew = self.service_cfg.get("total_crew", 50)
        crew_per_plane = self.service_cfg.get("crew_per_plane", 3)
        max_concurrent = total_crew // crew_per_plane
        self._crew_slots = [{"available_at": 0.0} for _ in range(max_concurrent)]
        return self._crew_slots

    def schedule_service_for_plane(self, plane, crew_slot, start_time):
        """为单架飞机安排保障,并更新保障班组可用时间。

        事件驱动模式下使用:飞机到达停机位或班组释放时调用。
        """
        transfer_time = self.service_cfg.get("transfer_time", 300)
        plane.service_queue_wait = start_time - plane.arrive_slot_time
        plane.service_start_time = start_time
        plane.service_end_time = start_time + plane.spec.service_time
        plane.ready_time = plane.service_end_time
        crew_slot["available_at"] = plane.service_end_time + transfer_time
        return plane.service_end_time

    def release_slot(self, apron_name, plane_id):
        """飞机起飞后释放其占用的停机坪槽位。"""
        state = self.apron_slots.get(apron_name)
        if state is None:
            return
        # 兼容 single_row(状态为 float)和 gap_filling(状态为 dict)
        if isinstance(state, dict) and "slots" in state:
            for slot in state["slots"]:
                if slot.get("plane_id") == plane_id:
                    slot["plane_id"] = None
                    slot["occupied"] = False
                    break

    def get_result(self):
        """返回当前摆放结果,与旧接口保持一致。"""
        return {
            "planes": self.planes,
            "batches": self.batches,
            "apron_usage": self.apron_usage,
        }

    def _schedule_service_crew_incremental(self, planes):
        """对刚到达停机位的飞机增量调度保障人员。

        约束:
          - 总保障人员数 total_crew(默认50人)
          - 每架飞机同时需要 crew_per_plane 人(默认3人)
          - 同时最多保障架数 = total_crew // crew_per_plane
          - 保障完成后,保障班组需要 transfer_time(默认5min)才能去保障下一架
          - 保障人员24小时无休(always_on=true)
        """
        if not planes:
            return

        total_crew = self.service_cfg.get("total_crew", 50)
        crew_per_plane = self.service_cfg.get("crew_per_plane", 3)
        transfer_time = self.service_cfg.get("transfer_time", 300)
        max_concurrent = total_crew // crew_per_plane

        if self._crew_slots is None:
            self._crew_slots = [{"available_at": 0.0} for _ in range(max_concurrent)]

        arrived = sorted(
            [p for p in planes if p.apron_name and p.arrive_slot_time > 0],
            key=lambda p: p.arrive_slot_time,
        )

        for plane in arrived:
            slot = min(self._crew_slots, key=lambda s: s["available_at"])
            start = max(plane.arrive_slot_time, slot["available_at"])
            plane.service_queue_wait = start - plane.arrive_slot_time
            plane.service_start_time = start
            plane.service_end_time = start + plane.spec.service_time
            plane.ready_time = plane.service_end_time
            slot["available_at"] = plane.service_end_time + transfer_time

    def _sorted_aprons_for_alloc(self):
        """按当前分配策略对停机坪排序,用于溢出选择。"""
        aprons = list(self.scenario.aprons)
        if hasattr(self.alloc_strategy, '_dist_cache'):
            return sorted(aprons, key=lambda a: self.alloc_strategy._dist(a, self.scenario))
        return sorted(aprons, key=lambda a: self.apron_usage.get(a.name, 0))

    def _count_available_slots(self, apron, width):
        """估算该停机坪在单排布局下还能放多少架(保守估算,按u向宽度)。"""
        from ..geo import polygon_main_axes
        _, long_len, _, _ = polygon_main_axes(apron.polygon_xy)
        spacing = width * self.apron_cfg["spacing_ratio"]
        margin = self.apron_cfg["edge_margin"]

        state = self.apron_slots.get(apron.name)
        if isinstance(state, dict) and "slots" in state:
            # gap_filling: 统计 free 槽位 + 尾部剩余空间
            free_count = sum(1 for s in state["slots"] if not s["occupied"])
            tail_room = long_len - margin - state["end_u"]
            tail_count = max(0, int(tail_room // (width + spacing)))
            return free_count + tail_count
        else:
            # single_row: 状态为 end_u(float)
            used_u = state if isinstance(state, (int, float)) else 0.0
            usable_u = long_len - 2 * margin - used_u
            per_plane = width + spacing
            return max(0, int(usable_u // per_plane))

    def _get_start_u(self, apron_name):
        """获取 single_row 策略的 start_u。"""
        state = self.apron_slots.get(apron_name)
        if isinstance(state, (int, float)):
            return state
        return 0.0

    def _set_apron_state(self, apron_name, state):
        """保存摆放策略返回的状态。"""
        self.apron_slots[apron_name] = state

    def get_ready_planes(self):
        """返回已保障完成、准备起飞的飞机,按就绪时间排序。"""
        ready = [p for p in self.planes if p.state == "placed" and p.ready_time > 0]
        ready.sort(key=lambda p: p.ready_time)
        return ready
