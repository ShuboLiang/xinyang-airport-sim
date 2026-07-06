"""算法A:停机坪分配与摆放。

职责:
1. 把机库中的飞机按牵引车容量分批。
2. 每批选一个停机坪(分配策略)。
3. 在停机坪内摆放飞机(2D装箱,摆放策略)。
4. 计算每架飞机的时间线:出发时刻、到达时刻、保障开始/结束时刻。

输出:
  - planes: 每架飞机带 slot 坐标 + 时间线
  - batches: 牵引车批次信息
  - apron_usage: 各停机坪使用情况
"""
from .base import AllocationStrategy, PlacementStrategy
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
        self.apron_offset = {a.name: 0 for a in scenario.aprons}
        self._hangar_xy = polygon_to_xy(
            [scenario.hangars[0].position_latlon], scenario.ref_lat
        )[0]
        self.apron_routes = self._match_routes_to_aprons()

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

    def run(self):
        hangar = self.scenario.hangars[0]
        spec = self.specs[hangar.aircraft_type]
        total = hangar.aircraft_count
        batch_size = self.tow_cfg["capacity"]
        vehicle_count = self.tow_cfg.get("count", 1)
        safety_distance = self.tow_cfg.get("safety_distance_m", 200)
        tow_speed = self.tow_cfg["speed_mps"]
        safety_gap = safety_distance / tow_speed

        planes = [Plane(id=i + 1, aircraft_type=hangar.aircraft_type, spec=spec)
                  for i in range(total)]

        vehicles = [{"id": v, "next_available": 0.0} for v in range(vehicle_count)]
        route_outbound_free = {}
        route_return_free = {}
        for apron_name, route in self.apron_routes.items():
            route_outbound_free[route["name"]] = 0.0
            route_return_free[route["name"]] = 0.0

        batch_idx = 0
        idx = 0

        while idx < total:
            batch_planes = planes[idx: idx + batch_size]
            apron = self.alloc_strategy.select(
                self.scenario.aprons, self.apron_usage, self.scenario
            )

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

            vehicle = min(vehicles, key=lambda v: v["next_available"])
            r_out = route_outbound_free.get(route_name, 0.0)
            r_ret = route_return_free.get(route_name, 0.0)

            depart_time = max(vehicle["next_available"], r_out)
            safety_wait = max(0.0, r_out - vehicle["next_available"])
            vehicle_wait = max(0.0, vehicle["next_available"] - r_out)

            arrive_time = depart_time + travel_time
            return_depart_time = max(arrive_time, r_ret)
            return_time = return_depart_time + travel_time

            vehicle["next_available"] = return_time
            route_outbound_free[route_name] = depart_time + safety_gap
            route_return_free[route_name] = return_depart_time + safety_gap

            available_slots = self._count_available_slots(apron, spec)
            actual_batch = batch_planes[:available_slots]

            placed = self.place_strategy.place(
                apron, actual_batch,
                self.apron_cfg["spacing_ratio"],
                self.apron_cfg["edge_margin"],
                offset=self.apron_offset[apron.name],
            )

            plane_taxi_speed = spec.taxi_speed

            for p in actual_batch[:placed]:
                p.tow_batch = batch_idx
                p.apron_name = apron.name
                p.depart_time = depart_time
                p.arrive_apron_time = arrive_time
                p.unload_point = unload_point

                taxi_dist = distance_m(unload_point, [p.slot_x, p.slot_y])
                taxi_time = taxi_dist / plane_taxi_speed
                p.apron_taxi_time = taxi_time

                p.arrive_slot_time = arrive_time + taxi_time
                self.apron_usage[apron.name] += 1
                self.apron_offset[apron.name] += 1

            self.batches.append({
                "batch_id": batch_idx,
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

            idx += placed
            batch_idx += 1

            if placed == 0:
                break

        self._schedule_service_crew(planes)

        self.planes = planes
        return {
            "planes": planes,
            "batches": self.batches,
            "apron_usage": self.apron_usage,
        }

    def _schedule_service_crew(self, planes):
        """保障人员调度:每架飞机到达停车位后,要等有空闲保障班组才能开始保障。

        约束:
          - 总保障人员数 total_crew(默认50人)
          - 每架飞机同时需要 crew_per_plane 人(默认3人)
          - 同时最多保障架数 = total_crew // crew_per_plane
          - 保障完成后,保障班组需要 transfer_time(转移时间,默认5min)才能去保障下一架
          - 保障人员24小时无休(always_on=true)
        """
        total_crew = self.service_cfg.get("total_crew", 50)
        crew_per_plane = self.service_cfg.get("crew_per_plane", 3)
        transfer_time = self.service_cfg.get("transfer_time", 300)

        max_concurrent = total_crew // crew_per_plane
        crew_slots = [{"available_at": 0.0} for _ in range(max_concurrent)]

        arrived = sorted(
            [p for p in planes if p.apron_name and p.arrive_slot_time > 0],
            key=lambda p: p.arrive_slot_time,
        )

        for plane in arrived:
            slot = min(crew_slots, key=lambda s: s["available_at"])
            start = max(plane.arrive_slot_time, slot["available_at"])
            plane.service_queue_wait = start - plane.arrive_slot_time
            plane.service_start_time = start
            plane.service_end_time = start + plane.spec.service_time
            plane.ready_time = plane.service_end_time
            slot["available_at"] = plane.service_end_time + transfer_time

    def _count_available_slots(self, apron, spec):
        """估算该停机坪还能放多少架(保守估算)。"""
        b = apron.bounds
        spacing = spec.width * self.apron_cfg["spacing_ratio"]
        margin = self.apron_cfg["edge_margin"]
        usable_w = b["width"] - 2 * margin
        usable_h = b["height"] - 2 * margin
        per_row = max(1, int(usable_w // (spec.length + spacing)))
        rows = max(1, int(usable_h // (spec.width + spacing)))
        total_cap = per_row * rows
        return max(0, total_cap - self.apron_usage.get(apron.name, 0))

    def get_ready_planes(self):
        """返回已保障完成、准备起飞的飞机,按就绪时间排序。"""
        ready = [p for p in self.planes if p.state == "placed" and p.ready_time > 0]
        ready.sort(key=lambda p: p.ready_time)
        return ready
