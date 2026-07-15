"""算法2:基于 OR-Tools CP-SAT 的精确调度(ModuleOpt)。

与算法1(ModuleA + ModuleB 的贪心流水线)对应,算法2 把整个三级流水线
(牵引→保障→起飞)建模为约束规划问题,用 CP-SAT 求解器求得(在给定时间限制下)
最大化起飞架数的调度方案。对应论文 §sec:milp 的精确模型。

接口与算法1保持一致:
  - run() 返回 (result_a, result_b),字段与 ModuleA.get_result() / ModuleB 一致,
    可直接被 main.py 的输出逻辑复用。

实现思路:
  1. 复用 ModuleA 的几何匹配(机库→停机坪路线)与 ModuleB 的跑道拆分 + 通道匹配,
     抽取出所有时间/距离参数;
  2. 把参数送入 cp_builder.build_and_solve 求解;
  3. 把解写回各 Plane 对象(takeoff_time/runway_id/channel_name/各阶段时刻等),
     并构造 batches 与 runway 统计,使输出格式与算法1一致。
"""
import math

from ..module_a import ModuleA
from ..module_b import ModuleB
from ..event_scheduler import EventDrivenScheduler
from ..geo import (
    distance_m, path_length_m, nearest_edge_point, polygon_main_axes,
)
from .cp_builder import build_and_solve, _round


class ModuleOpt:
    """精确调度器(算法2)。"""

    def __init__(self, scenario, aircraft_specs, config):
        self.scenario = scenario
        self.specs = aircraft_specs
        self.config = config

        self.module_a = ModuleA(scenario, aircraft_specs, config)
        self.module_b = ModuleB(scenario, aircraft_specs, config, {"planes": []})

        self.planes = []
        self.result = None
        self.solve_info = {}

    # ------------------------------------------------------------------
    # 主入口
    # ------------------------------------------------------------------
    def run(self):
        """构建并求解 CP-SAT 模型,返回 (result_a, result_b)。"""
        # 1) 创建飞机,复用 ModuleA/ModuleB 的几何匹配
        self.module_a._create_planes()
        self.planes = self.module_a.planes
        self.module_b.planes = self.planes
        self.module_b._split_runways()
        self.module_b._match_channels()

        lanes = self.module_b.runway_lanes
        channels_map = self.module_b.channels_map
        apron_routes = self.module_a.apron_routes

        # 2) 抽取参数
        params = self._build_params(lanes, channels_map, apron_routes)

        # 2.5) 暖启动:先用算法1(事件驱动贪心)求一个可行解,作为 CP-SAT 提示
        opt_cfg = self.config.get("module_opt", {})
        use_warmstart = opt_cfg.get("warmstart", True)
        hint = None
        greedy_snapshot = None
        greedy_departed = 0
        if use_warmstart:
            hint, greedy_snapshot, greedy_departed = self._run_greedy_warmstart(
                params, lanes, channels_map, apron_routes)

        # 3) 求解
        sol = build_and_solve(
            params,
            time_limit_sec=opt_cfg.get("time_limit_sec", 60.0),
            num_workers=opt_cfg.get("num_workers", 8),
            log=opt_cfg.get("log_search", False),
            hint=hint,
        )
        milp_departed = sum(sol["b"]) if sol["status"] != "infeasible" else 0
        self.solve_info = {
            "status": sol["status"],
            "objective": sol["objective"],
            "best_bound": sol.get("best_bound"),
            "greedy_departed": greedy_departed,
            "fallback": False,
        }

        # 3.5) 安全网:若 CP-SAT 未跑出比贪心更好的解,回退到贪心解
        if sol["status"] == "infeasible" or milp_departed < greedy_departed:
            self.solve_info["fallback"] = True
            if greedy_snapshot is not None:
                self._apply_greedy_snapshot(greedy_snapshot, greedy_departed, lanes)
                return self.module_a.get_result(), self._build_result_b(lanes)
            return self.module_a.get_result(), self._empty_result_b(lanes)

        # 4) 写回飞机对象 + 构造批次
        self._apply_solution(sol, params, lanes, channels_map, apron_routes)
        return self.module_a.get_result(), self._build_result_b(lanes)

    # ------------------------------------------------------------------
    # 暖启动:用算法1(事件驱动贪心)构造 CP-SAT 提示
    # ------------------------------------------------------------------
    def _run_greedy_warmstart(self, params, lanes, channels_map, apron_routes):
        """运行事件驱动贪心,返回 (hint, snapshot, departed_count)。

        hint     —— 喂给 CP-SAT 的变量提示字典;
        snapshot —— 贪心解的飞机字段快照,供安全网回退使用;
        departed —— 贪心起飞数。
        """
        try:
            scheduler = EventDrivenScheduler(self.scenario, self.specs, self.config)
            ra, rb = scheduler.run()
        except Exception:
            return None, None, 0

        g_planes = ra["planes"]
        g_batches = ra["batches"]
        departed = rb["departed_count"]

        aprons = params["aprons"]
        apron_idx = {name: j for j, name in enumerate(aprons)}
        lane_id_to_l = {lane["id"]: l for l, lane in enumerate(lanes)}
        N = params["N"]
        m = params["m"]
        K = params["K_max"]
        nJ = len(aprons)
        nL = len(lanes)

        # 飞机字段快照(按 plane.id 索引)+ 批次快照
        plane_snapshot = {}
        for p in g_planes:
            if p.departed:
                plane_snapshot[p.id] = self._snapshot_plane(p)
        batch_snapshot = [self._snapshot_batch(b) for b in g_batches]

        # 构造提示
        b = [0] * N
        y = [[0] * nJ for _ in range(N)]
        w = [[0] * nL for _ in range(N)]
        A = [0] * N
        s = [0] * N
        ready = [0] * N
        c = [0] * N
        a = [0] * N
        f = [0] * N
        x = [[[0] * K for _ in range(m)] for _ in range(N)]
        z = [[[0] * nJ for _ in range(K)] for _ in range(m)]
        trip_used = [[0] * K for _ in range(m)]
        D = [[0] * K for _ in range(m)]
        Atrip = [[0] * K for _ in range(m)]

        # 按 vehicle_id 分组批次,同车按出发时间升序分配 k
        by_vehicle = {}
        for batch in g_batches:
            by_vehicle.setdefault(batch["vehicle_id"], []).append(batch)
        trip_k = {}
        for vid, blist in by_vehicle.items():
            blist.sort(key=lambda b: b["depart_time"])
            for k, batch in enumerate(blist):
                if k >= K:
                    break
                trip_k[(vid, id(batch))] = k
                j = apron_idx.get(batch["apron"])
                if j is None:
                    continue
                trip_used[vid][k] = 1
                D[vid][k] = _round(batch["depart_time"])
                Atrip[vid][k] = _round(batch["arrive_time"])
                z[vid][k][j] = 1
                for p in batch.get("planes", []):
                    i = p.id - 1
                    if 0 <= i < N:
                        x[i][vid][k] = 1

        for p in g_planes:
            i = p.id - 1
            if not (0 <= i < N):
                continue
            if not p.departed:
                continue
            b[i] = 1
            j = apron_idx.get(p.apron_name)
            if j is not None:
                y[i][j] = 1
            l = lane_id_to_l.get(p.runway_id)
            if l is not None:
                w[i][l] = 1
            A[i] = _round(p.arrive_slot_time)
            s[i] = _round(p.service_start_time)
            ready[i] = _round(p.ready_time)
            c[i] = _round(p.channel_entry_time)
            a[i] = _round(p.arrive_runway_time)
            f[i] = _round(p.takeoff_time)

        hint = {
            "b": b, "y": y, "w": w, "x": x, "z": z, "trip_used": trip_used,
            "D": D, "Atrip": Atrip, "A": A, "s": s, "ready": ready,
            "c": c, "a": a, "f": f,
        }
        snapshot = {"planes": plane_snapshot, "batches": batch_snapshot}
        return hint, snapshot, departed

    @staticmethod
    def _snapshot_plane(p):
        return {
            "id": p.id, "aircraft_type": p.aircraft_type,
            "apron_name": p.apron_name, "tow_batch": p.tow_batch,
            "depart_time": p.depart_time, "arrive_apron_time": p.arrive_apron_time,
            "apron_taxi_time": p.apron_taxi_time,
            "apron_taxi_dist": p.apron_taxi_dist,
            "arrive_slot_time": p.arrive_slot_time,
            "service_queue_wait": p.service_queue_wait,
            "service_start_time": p.service_start_time,
            "service_end_time": p.service_end_time,
            "ready_time": p.ready_time,
            "channel_entry_time": p.channel_entry_time,
            "channel_exit_time": p.channel_exit_time,
            "channel_taxi_time": p.channel_taxi_time,
            "channel_taxi_dist": p.channel_taxi_dist,
            "arrive_runway_time": p.arrive_runway_time,
            "runway_wait_time": p.runway_wait_time,
            "takeoff_time": p.takeoff_time, "runway_id": p.runway_id,
            "channel_name": p.channel_name, "wait_time": p.wait_time,
        }

    @staticmethod
    def _snapshot_batch(b):
        return {k: v for k, v in b.items() if k != "planes"}

    def _apply_greedy_snapshot(self, snapshot, departed_count, lanes):
        """安全网:把贪心解快照写回 ModuleOpt 的飞机对象。"""
        plane_snapshot = snapshot.get("planes", {})
        # 重置
        for p in self.planes:
            p.state = "hangar"
            p.apron_name = None
            p.departed = False
            p.orient = None
        self.module_a.apron_usage = {a.name: 0 for a in self.scenario.aprons}
        for lane in lanes:
            lane["takeoff_count"] = 0
            lane["next_available_time"] = 0.0

        for p in self.planes:
            snap = plane_snapshot.get(p.id)
            if snap is None:
                continue
            p.apron_name = snap["apron_name"]
            p.state = "departed"
            p.departed = True
            p.orient = "wide"
            p.tow_batch = snap["tow_batch"]
            p.depart_time = snap["depart_time"]
            p.arrive_apron_time = snap["arrive_apron_time"]
            p.apron_taxi_time = snap["apron_taxi_time"]
            p.apron_taxi_dist = snap["apron_taxi_dist"]
            p.arrive_slot_time = snap["arrive_slot_time"]
            p.service_queue_wait = snap["service_queue_wait"]
            p.service_start_time = snap["service_start_time"]
            p.service_end_time = snap["service_end_time"]
            p.ready_time = snap["ready_time"]
            p.channel_entry_time = snap["channel_entry_time"]
            p.channel_exit_time = snap["channel_exit_time"]
            p.channel_taxi_time = snap["channel_taxi_time"]
            p.channel_taxi_dist = snap["channel_taxi_dist"]
            p.arrive_runway_time = snap["arrive_runway_time"]
            p.runway_wait_time = snap["runway_wait_time"]
            p.takeoff_time = snap["takeoff_time"]
            p.runway_id = snap["runway_id"]
            p.channel_name = snap["channel_name"]
            p.wait_time = snap["wait_time"]
            if p.apron_name:
                self.module_a.apron_usage[p.apron_name] += 1
            for lane in lanes:
                if lane["id"] == p.runway_id:
                    lane["takeoff_count"] += 1
                    lane["next_available_time"] = max(
                        lane["next_available_time"],
                        p.takeoff_time + p.spec.takeoff_interval)
                    break

        self.module_a.batches = snapshot.get("batches", [])

    # ------------------------------------------------------------------
    # 参数构建
    # ------------------------------------------------------------------
    def _build_params(self, lanes, channels_map, apron_routes):
        """从场景几何与配置抽取 CP-SAT 模型所需的全部参数。"""
        cfg = self.config
        T = _round(self.scenario.duration_sec)

        tow_cfg = cfg["tow_vehicle"]
        apron_cfg = cfg["apron"]
        svc_cfg = cfg.get("service", {})
        ch_cfg = cfg["channel"]

        tow_speed = tow_cfg["speed_mps"]
        safety_gap = tow_cfg.get("safety_distance_m", 0) / tow_speed
        g = _round(safety_gap)
        c_cap = tow_cfg["capacity"]
        m = tow_cfg.get("count", 1)

        tau = _round(svc_cfg.get("transfer_time", 300))
        total_crew = svc_cfg.get("total_crew", 50)
        crew_per = svc_cfg.get("crew_per_plane", 3)
        M_svc = max(1, total_crew // crew_per)

        ch_extra = _round(ch_cfg.get("traversal_extra_time", 0))
        K_ch_default = ch_cfg.get("capacity", 2)

        # 只保留有通道(能起飞)的停机坪
        aprons = [a for a in self.scenario.aprons if channels_map.get(a.name)]
        apron_idx = {a.name: j for j, a in enumerate(aprons)}
        nJ = len(aprons)

        planes = self.planes
        N = len(planes)

        # 停机坪单排容量(按全局最宽机型 + 间距保守估算,同型场景下为精确)
        max_width = max(p.spec.width for p in planes) if planes else 1.0
        spacing_ratio = apron_cfg["spacing_ratio"]
        edge_margin = apron_cfg["edge_margin"]
        slot_w = max_width * (1.0 + spacing_ratio)
        Cap = []
        for a in aprons:
            _, long_len, _, _ = polygon_main_axes(a.polygon_xy)
            Cap.append(max(0, int((long_len - 2 * edge_margin) // slot_w)))

        # 各停机坪的牵引路线参数
        hangar_xy = self.module_a._hangar_xy
        t_one = []
        t_round = []
        K_ch = []
        ch_info = []  # 每个停机坪的通道几何
        for j, a in enumerate(aprons):
            route = apron_routes.get(a.name)
            if route:
                route_xy = route["route_xy"]
                unload_point, _ = nearest_edge_point(route_xy[-1], a.polygon_xy)
                tow_dist = path_length_m(route_xy[:-1]) + distance_m(route_xy[-2], unload_point)
            else:
                unload_point, _ = nearest_edge_point(hangar_xy, a.polygon_xy)
                tow_dist = distance_m(hangar_xy, unload_point)
            one = tow_dist / tow_speed
            t_one.append(_round(one))
            t_round.append(_round(2 * one + safety_gap))

            ch_list = channels_map.get(a.name, [])
            if ch_list:
                ch = ch_list[0]
                K_ch.append(ch.get("capacity", K_ch_default))
                ch_info.append({
                    "name": ch["name"],
                    "length": ch["length"],
                    "entry_xy": ch.get("entry_xy"),
                    "exit_xy": ch.get("exit_xy"),
                })
            else:
                K_ch.append(0)
                ch_info.append(None)

        # 跑道 lane 邻接关系(同 segment、lane 编号差 1)
        nL = len(lanes)
        lane_neighbors = [[] for _ in range(nL)]
        for li, l in enumerate(lanes):
            for lj, ll in enumerate(lanes):
                if li == lj:
                    continue
                if l.get("segment") == ll.get("segment") and \
                        abs(l.get("lane", 0) - ll.get("lane", 0)) == 1:
                    lane_neighbors[li].append(lj)

        # 每架飞机的机型参数
        S = [_round(p.spec.service_time) for p in planes]
        rho = [_round(p.spec.runway_occupancy) for p in planes]
        delta = [_round(p.spec.takeoff_interval) for p in planes]
        taxi_speed = [p.spec.taxi_speed for p in planes]

        # 停机坪内滑行、通道占用、通道出口→lane 中心
        ataxi = [[0] * nJ for _ in range(N)]
        h = [[0] * nJ for _ in range(N)]
        q = [[[0] * nL for _ in range(nJ)] for _ in range(N)]
        for i, p in enumerate(planes):
            v = taxi_speed[i]
            for j, a in enumerate(aprons):
                ci = ch_info[j]
                if ci is None:
                    continue
                # 停机坪内滑行:质心→通道入口的近似距离 / 滑行速度
                if ci.get("entry_xy") and a.centroid_xy:
                    ataxi[i][j] = _round(distance_m(a.centroid_xy, ci["entry_xy"]) / v)
                # 通道占用时长
                h[i][j] = _round(ci["length"] / v + ch_extra)
                # 通道出口→各 lane 中心
                if ci.get("exit_xy"):
                    for l in range(nL):
                        center = lanes[l].get("center_xy")
                        if center:
                            q[i][j][l] = _round(distance_m(ci["exit_xy"], center) / v)

        K_max = max(1, math.ceil(N / c_cap)) if N > 0 else 1

        return {
            "N": N, "T": T,
            "aprons": [a.name for a in aprons],
            "apron_idx": apron_idx,
            "lanes": lanes,
            "lane_neighbors": lane_neighbors,
            "m": m, "c_cap": c_cap, "K_max": K_max,
            "t_one": t_one, "t_round": t_round, "g": g,
            "C": Cap, "K_ch": K_ch,
            "S": S, "rho": rho, "delta": delta,
            "tau": tau, "M_svc": M_svc,
            "apron_taxi": ataxi, "h": h, "q": q,
            "planes": planes,
        }

    # ------------------------------------------------------------------
    # 解的回写
    # ------------------------------------------------------------------
    def _apply_solution(self, sol, params, lanes, channels_map, apron_routes):
        """把 CP-SAT 解写回各 Plane 对象,并构造牵引批次。"""
        planes = self.planes
        N = len(planes)
        aprons = params["aprons"]
        nJ = len(aprons)
        nL = len(lanes)
        m = params["m"]
        K = params["K_max"]
        t_one = params["t_one"]
        apron_objects = [a for a in self.scenario.aprons if channels_map.get(a.name)]

        # 重置飞机状态
        for p in planes:
            p.state = "hangar"
            p.apron_name = None
            p.departed = False

        # 飞机 → 车次映射
        plane_trip = {}
        for i in range(N):
            if not sol["b"][i]:
                continue
            for v in range(m):
                for k in range(K):
                    if sol["x"][i][v][k]:
                        plane_trip[i] = (v, k)
                        break
                if i in plane_trip:
                    break

        # 写回每架起飞飞机
        for i in range(N):
            p = planes[i]
            if not sol["b"][i]:
                continue
            j = next(jj for jj in range(nJ) if sol["y"][i][jj])
            l = next(ll for ll in range(nL) if sol["w"][i][ll])
            apron = apron_objects[j]
            lane = lanes[l]
            ch_name = channels_map[apron.name][0]["name"]

            v, k = plane_trip[i]
            depart_time = float(sol["D"][v][k])
            arrive_apron = float(sol["Atrip"][v][k])

            p.apron_name = apron.name
            p.state = "departed"
            p.departed = True
            p.orient = "wide"
            p.tow_batch = k
            p.depart_time = depart_time
            p.arrive_apron_time = arrive_apron
            p.apron_taxi_time = float(params["apron_taxi"][i][j])
            p.apron_taxi_dist = 0.0
            p.arrive_slot_time = float(sol["A"][i])
            p.service_start_time = float(sol["s"][i])
            p.service_end_time = float(sol["ready"][i])
            p.ready_time = float(sol["ready"][i])
            p.service_queue_wait = p.service_start_time - p.arrive_slot_time

            p.channel_entry_time = float(sol["c"][i])
            p.channel_taxi_time = float(params["h"][i][j])
            p.channel_exit_time = p.channel_entry_time + p.channel_taxi_time
            p.channel_taxi_dist = 0.0
            p.arrive_runway_time = float(sol["a"][i])
            p.takeoff_time = float(sol["f"][i])
            p.runway_id = lane["id"]
            p.channel_name = ch_name
            p.runway_wait_time = p.takeoff_time - p.arrive_runway_time
            total_taxi = p.apron_taxi_time + p.channel_taxi_time + \
                float(params["q"][i][j][l])
            p.wait_time = p.takeoff_time - p.ready_time - total_taxi

            self.module_a.apron_usage[apron.name] += 1

        # 构造牵引批次(与算法1字段一致)
        batches = []
        for v in range(m):
            for k in range(K):
                if not sol["trip_used"][v][k]:
                    continue
                j = next(jj for jj in range(nJ) if sol["z"][v][k][jj])
                apron_name = aprons[j]
                trip_planes = [planes[i] for i in range(N)
                               if plane_trip.get(i) == (v, k)]
                if not trip_planes:
                    continue
                depart_time = float(sol["D"][v][k])
                arrive_time = float(sol["Atrip"][v][k])
                return_time = arrive_time + t_one[j]
                batches.append({
                    "batch_id": len(batches),
                    "apron": apron_name,
                    "route": apron_routes.get(apron_name, {}).get("name", "直线(无路线)"),
                    "vehicle_id": v,
                    "plane_count": len(trip_planes),
                    "depart_time": depart_time,
                    "arrive_time": arrive_time,
                    "return_time": return_time,
                    "tow_distance_m": t_one[j] * self.config["tow_vehicle"]["speed_mps"],
                    "travel_time": t_one[j],
                    "safety_wait": 0.0,
                    "vehicle_wait": 0.0,
                })
        self.module_a.batches = batches

        # 更新跑道 lane 统计
        for lane in lanes:
            lane["takeoff_count"] = 0
            lane["next_available_time"] = 0.0
        for i in range(N):
            if sol["b"][i]:
                l = next(ll for ll in range(nL) if sol["w"][i][ll])
                lanes[l]["takeoff_count"] += 1
                lanes[l]["next_available_time"] = max(
                    lanes[l]["next_available_time"],
                    float(sol["f"][i]) + float(params["delta"][i]),
                )

    # ------------------------------------------------------------------
    # 结果汇总
    # ------------------------------------------------------------------
    def _build_result_b(self, lanes):
        departed = [p for p in self.planes if p.departed]
        total_wait = sum(p.wait_time for p in departed)
        final = {
            "departed_count": len(departed),
            "departed_planes": departed,
            "total_wait_time": total_wait,
            "avg_wait_time": total_wait / len(departed) if departed else 0.0,
            "runways": lanes,
        }
        return self.module_b._build_result(final)

    def _empty_result_b(self, lanes):
        final = {
            "departed_count": 0,
            "departed_planes": [],
            "total_wait_time": 0.0,
            "avg_wait_time": 0.0,
            "runways": lanes,
        }
        return self.module_b._build_result(final)
