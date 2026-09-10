"""多机场往返调度算法(基于单机场调度)。

问题设定:
  - 输入:N 个机场的想定文件(AirportSim2.xml),各机场规模可以完全一致,
    只是经纬度不同;
  - 每个机场独立完成"出库→保障→起飞"流程(由现有单机场算法处理),
    得到每架飞机的起飞时刻 takeoff_time 与所用跑道;
  - 所有飞机起飞后飞向同一目标点(如台湾),在目标点滞空指定时长
    (默认 1 小时,可通过 loiter_sec 配置),随后返航;
  - 算法核心:为每架飞机选择 **返航机场**,并在所选机场的跑道上安排
    着陆时刻,满足跑道着陆间隔约束。

调度分两阶段:
  阶段1(起飞):对每个机场独立运行单机场调度算法(默认 EventDriven,
              也可选 ModuleOpt),复用现有结果;
  阶段2(返航):对所有成功起飞的飞机,按"到达目标点时刻"升序处理,
              每架飞机贪心选择能给它"最早着陆时刻"的 (机场, 跑道) 组合,
              满足跑道着陆间隔。目标是整体完成时刻最早、负载均衡。

可调参数集中在 MultiAirportScheduler 构造函数与 multi_airport_config.toml:
  - target_latlon       :目标点(纬度, 经度),如台湾某点;
  - loiter_sec          :在目标点滞空时长(秒),默认 3600(1 小时);
  - cruise_speed_mps    :巡航速度(m/s),默认 250(≈900 km/h);
  - landing_interval_sec:着陆间隔(秒),None 时使用机型 takeoff_interval;
  - park_after_landing_sec:落地后占停机位时长(秒),默认 None=长期占用
                          (返航后不再起飞);设为 0 则落完即释放;
  - respect_apron_capacity:返航时是否受停机坪容量约束,默认 True;
  - single_airport_mode:单机场调度模式,可选 "event_driven"(默认)/ "opt";
  - opt_time_limit_sec  :当 single_airport_mode="opt" 时的 CP-SAT 求解时限。
"""
from __future__ import annotations

import heapq
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from .models import Scenario
from .scn_parser import parse_scenario
from .event_scheduler import EventDrivenScheduler
from .geo import polygon_main_axes

EARTH_RADIUS_M = 6371000.0


def haversine_m(p1, p2):
    """大圆距离(米)。p1, p2 = (lat, lon) 度。"""
    lat1, lon1 = math.radians(p1[0]), math.radians(p1[1])
    lat2, lon2 = math.radians(p2[0]), math.radians(p2[1])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def airport_centroid_latlon(scenario: Scenario):
    """取所有跑道多边形顶点的平均经纬度作为机场基准点;无跑道则取机库位置。"""
    pts = []
    for r in scenario.runways:
        pts.extend(r.polygon_latlon)
    if not pts:
        for h in scenario.hangars:
            pts.append(h.position_latlon)
    if not pts:
        return (scenario.ref_lat, 0.0)
    lat = sum(p[0] for p in pts) / len(pts)
    lon = sum(p[1] for p in pts) / len(pts)
    return (lat, lon)


@dataclass
class Airport:
    index: int
    name: str
    xml_path: Path
    scenario: Scenario
    centroid_latlon: tuple
    scheduler: object = None
    module_a: object = None
    module_b: object = None
    result_a: dict = field(default_factory=dict)
    result_b: dict = field(default_factory=dict)
    runway_lanes: list = field(default_factory=list)
    # 返航阶段使用:每条 lane 的"下次可用时刻"
    landing_lane_next_available: list = field(default_factory=list)
    landed_count: int = 0
    # --- 停机坪容量约束(返航阶段) ---
    apron_capacity: int = 0                  # 机场可用停机位总数(按机型估算)
    apron_release_heap: list = field(default_factory=list)  # min-heap of release_times
    park_after_landing_sec: float = float("inf")  # 落地后占用停机位时长
    parked_peak: int = 0                      # 历史同时停机数峰值(统计)
    park_wait_sec_total: float = 0.0          # 因停机位不足导致的总等待(统计)
    # --- 距离/飞行时间缓存(返航阶段填充) ---
    distance_to_target_m: float = 0.0         # 本机场 centroid 到目标点的大圆距离
    flight_to_target_sec: float = 0.0          # 单程飞行时间(=距离/速度,对称)


@dataclass
class RoundTripPlan:
    global_id: str                  # 全局唯一 ID,如 "A0-12"
    home_airport: int               # 起飞机场 index
    aircraft_type: str
    takeoff_time: float             # 起飞时刻(秒,自该机场仿真起点)
    takeoff_runway: Optional[str]
    flight_to_target_sec: float
    arrive_target_time: float
    loiter_sec: float
    depart_target_time: float       # 离开目标点时刻
    return_airport: int             # 返航机场 index
    return_airport_name: str
    flight_from_target_sec: float
    arrive_return_time: float       # 落地时刻(全局时间轴,秒)
    landing_runway: Optional[str]
    total_round_trip_sec: float     # 起飞→落地总时长
    landing_wait_sec: float          # 由于跑道间隔导致的额外等待


class MultiAirportScheduler:
    """多机场往返调度器。

    Parameters
    ----------
    airport_xml_paths : list[str | Path]
        各机场想定文件路径列表。
    target_latlon : tuple[float, float]
        目标点 (纬度, 经度),例如台湾某点 (24.0, 121.0)。
    specs : dict
        机型规格字典(name -> AircraftSpec),所有机场共用。
    config : dict
        仿真配置字典(含 module_a / module_b / tractor / crew 等),
        所有机场共用同一份配置(各机场规模相同)。
    loiter_sec : float
        在目标点滞空时长(秒),默认 3600(1 小时)。**可通过此参数或配置文件修改。**
    cruise_speed_mps : float
        飞机巡航速度(m/s),默认 250(≈900 km/h)。
    landing_interval_sec : float | None
        着陆间隔(秒);None 表示使用每种机型的 takeoff_interval。
    single_airport_mode : str
        单机场调度模式:"event_driven"(默认) / "opt"。
    opt_time_limit_sec : float | None
        当 mode="opt" 时 CP-SAT 求解时限(秒)。
    """

    def __init__(self,
                 airport_xml_paths,
                 target_latlon,
                 specs,
                 config,
                 loiter_sec=3600.0,
                 cruise_speed_mps=250.0,
                 landing_interval_sec=None,
                 park_after_landing_sec=None,
                 respect_apron_capacity=True,
                 single_airport_mode="event_driven",
                 opt_time_limit_sec=None):
        if not airport_xml_paths:
            raise ValueError("airport_xml_paths 不能为空")
        self.target_latlon = tuple(target_latlon)
        self.specs = specs
        self.config = config
        self.loiter_sec = float(loiter_sec)
        self.cruise_speed_mps = float(cruise_speed_mps)
        self.landing_interval_sec = (
            None if landing_interval_sec is None else float(landing_interval_sec))
        # None / 负数 / inf 都视为"长期占用"(落地后释放时间无穷大)
        if park_after_landing_sec is None or park_after_landing_sec < 0:
            self.park_after_landing_sec = float("inf")
        else:
            self.park_after_landing_sec = float(park_after_landing_sec)
        self.respect_apron_capacity = bool(respect_apron_capacity)
        self.single_airport_mode = single_airport_mode
        self.opt_time_limit_sec = opt_time_limit_sec

        self.airports: list[Airport] = []
        for i, p in enumerate(airport_xml_paths):
            path = Path(p)
            scenario = parse_scenario(path)
            ap = Airport(
                index=i,
                name=scenario.name or f"Airport{i}",
                xml_path=path,
                scenario=scenario,
                centroid_latlon=airport_centroid_latlon(scenario),
                park_after_landing_sec=self.park_after_landing_sec,
            )
            self.airports.append(ap)

        # 计算每个机场的停机位总容量(沿用单机场算法估算口径)
        self._compute_apron_capacity()

        self.plans: list[RoundTripPlan] = []
        self.summary: dict = {}

    def _compute_apron_capacity(self):
        """根据场景中每个停机坪的长边 + 机型宽 + apron 配置估算停机位总数。

        沿用 module_opt / module_a 的口径:
          slot_w = max_width * (1 + spacing_ratio)
          per_apron_cap = (long_edge - 2 * edge_margin) // slot_w
        若所有机场想定文件规模相同,则每个机场的总停机位数一致。
        """
        apron_cfg = self.config.get("apron", {})
        spacing_ratio = apron_cfg.get("spacing_ratio", 0.5)
        edge_margin = apron_cfg.get("edge_margin", 5.0)
        max_width = max((s.width for s in self.specs.values()), default=1.0)
        slot_w = max_width * (1.0 + spacing_ratio)
        for ap in self.airports:
            total_cap = 0
            for a in ap.scenario.aprons:
                if not a.polygon_xy:
                    continue
                try:
                    _, long_len, _, _ = polygon_main_axes(a.polygon_xy)
                except Exception:
                    continue
                total_cap += max(0, int((long_len - 2 * edge_margin) // slot_w))
            ap.apron_capacity = total_cap

    # ------------------------------------------------------------------
    # 主入口
    # ------------------------------------------------------------------
    def run(self):
        """运行多机场调度,返回 (airports, plans, summary)。"""
        # 阶段1:各机场独立完成起飞调度
        for ap in self.airports:
            self._run_single_airport_takeoff(ap)

        # 阶段2:统一返航调度
        self._schedule_returns()

        self._build_summary()
        return self.airports, self.plans, self.summary

    # ------------------------------------------------------------------
    # 阶段1:单机场起飞调度
    # ------------------------------------------------------------------
    def _run_single_airport_takeoff(self, ap: Airport):
        cfg = self.config
        if self.single_airport_mode == "opt":
            from .module_opt import ModuleOpt
            if self.opt_time_limit_sec is not None:
                cfg = {**cfg, "module_opt": {**cfg.get("module_opt", {}),
                                             "time_limit_sec": self.opt_time_limit_sec}}
            sched = ModuleOpt(ap.scenario, self.specs, cfg)
            result_a, result_b = sched.run()
            ap.module_a = sched.module_a
            ap.module_b = sched.module_b
        else:  # event_driven
            sched = EventDrivenScheduler(ap.scenario, self.specs, cfg)
            result_a, result_b = sched.run()
            ap.module_a = sched.module_a
            ap.module_b = sched.module_b

        ap.scheduler = sched
        ap.result_a = result_a
        ap.result_b = result_b
        ap.runway_lanes = ap.module_b.runway_lanes if ap.module_b else []
        # 返航阶段为每条 lane 准备独立的"下次可用时刻"状态,初值 0
        ap.landing_lane_next_available = [0.0 for _ in ap.runway_lanes]

    # ------------------------------------------------------------------
    # 阶段2:返航调度
    # ------------------------------------------------------------------
    def _find_apron_slot_time(self, ap: Airport, t: float) -> float:
        """返回机场 ap 最早可用停机位时刻 >= t。

        - 弹出已释放(release_time <= t)的占用;
        - 若当前占用数 < 容量,返回 t;
        - 否则等到最近一个释放时刻,递归再检查(可能有连续多个同时释放);
        - 若所有占用均为永不释放(占满且 park_after_landing_sec=inf),
          返回 inf,表示该机场在 t 之后永远无法再停机。
        """
        if not self.respect_apron_capacity or ap.apron_capacity <= 0:
            return t
        heap = ap.apron_release_heap
        while heap and heap[0] <= t:
            heapq.heappop(heap)
        if len(heap) < ap.apron_capacity:
            return t
        next_release = heap[0]
        if math.isinf(next_release):
            return float("inf")
        return self._find_apron_slot_time(ap, next_release)

    def _schedule_returns(self):
        """贪心分配返航机场:按"到达目标点时刻"升序,每架飞机在选
        返航机场时,**用目标点到该机场的距离 / 巡航速度**算单程飞行时间,
        再叠加跑道间隔与停机位约束,选能给它"最早落地时刻"的(机场, 跑道)。"""
        # 收集所有成功起飞的飞机
        candidates = []
        for ap in self.airports:
            for p in ap.result_a["planes"]:
                if not p.departed:
                    continue
                candidates.append({"home": ap.index, "plane": p})

        # 预计算:每个机场 centroid → 目标点的距离 / 巡航飞行时长
        # dist_to_target[i] / flight_to_target[i] 用于"起飞→目标点"去程计算
        # 同一个值也用于"目标点 → 该机场"返程计算(对称)
        dist_to_target = [haversine_m(ap.centroid_latlon, self.target_latlon)
                          for ap in self.airports]
        flight_to_target = [d / self.cruise_speed_mps for d in dist_to_target]

        # 每架飞机去程:用起飞机场 centroid 到目标点距离 / 速度
        # 飞机起飞时刻 = p.takeoff_time(以该机场仿真 0 时刻为基准)
        # 由于所有机场仿真 0 时刻一般相同(配置统一),这里把 takeoff_time
        # 视为同一全局时间轴上的秒数。若各机场仿真开始时刻不同,应在此处对齐。
        for c in candidates:
            home_idx = c["home"]
            c["flight_to_target_sec"] = flight_to_target[home_idx]
            c["arrive_target_time"] = c["plane"].takeoff_time + c["flight_to_target_sec"]
            c["depart_target_time"] = c["arrive_target_time"] + self.loiter_sec

        # 按到达目标点时刻升序处理(先到先选机场)
        candidates.sort(key=lambda c: c["arrive_target_time"])

        plans: list[RoundTripPlan] = []
        unreturned = 0
        for c in candidates:
            p = c["plane"]
            home = self.airports[c["home"]]
            # 该机型着陆间隔
            if self.landing_interval_sec is not None:
                sep = self.landing_interval_sec
            else:
                sep = p.spec.takeoff_interval

            # 选择 (机场, 跑道) 组合:
            #   一阶:最早着陆时刻 t_landing
            #   二阶:该机场已着陆数 landed_count(负载均衡)
            #   三阶:lane 索引(确定输出)
            # 注意:对每个候选返航机场,**用目标点→该机场 centroid 的距离**
            # 计算单程飞行时间 flight_back_i,这样不同机场的 t_arrive_airport
            # 各不相同,自然倾向于选"距离目标近 + 跑道/停机位早可用"的机场。
            best = None  # (t_landing, landed_count, lane_idx, airport_idx)
            for ap in self.airports:
                if not ap.runway_lanes:
                    continue
                if self.respect_apron_capacity and ap.apron_capacity <= 0:
                    continue
                # 关键:返航飞行时间按"目标点→该机场 centroid"的距离算
                flight_back = flight_to_target[ap.index]
                t_arrive_airport = c["depart_target_time"] + flight_back
                for li in range(len(ap.runway_lanes)):
                    # 1) 跑道间隔约束
                    t_runway = max(ap.landing_lane_next_available[li],
                                   t_arrive_airport)
                    # 2) 停机位容量约束(可能在跑道空闲后还要再等)
                    t_park = self._find_apron_slot_time(ap, t_runway)
                    if math.isinf(t_park):
                        continue  # 此机场停机位占满且不再释放,不可选
                    t_landing = t_park
                    key = (t_landing, ap.landed_count, li, ap.index)
                    if best is None or key < best:
                        best = key

            if best is None:
                unreturned += 1
                continue

            t_landing, _, li, ap_idx = best
            ap_ret = self.airports[ap_idx]

            # 占用跑道
            ap_ret.landing_lane_next_available[li] = t_landing + sep
            # 占用停机位(若启用容量约束)
            if self.respect_apron_capacity and ap_ret.apron_capacity > 0:
                self._find_apron_slot_time(ap_ret, t_landing)
                if math.isinf(ap_ret.park_after_landing_sec):
                    release = float("inf")
                else:
                    release = t_landing + ap_ret.park_after_landing_sec
                heapq.heappush(ap_ret.apron_release_heap, release)
                ap_ret.parked_peak = max(
                    ap_ret.parked_peak, len(ap_ret.apron_release_heap))

            ap_ret.landed_count += 1

            # 本机最终回到机场 ap_idx,因此返航飞行时间 = 目标点→该机场
            flight_from_target = flight_to_target[ap_idx]
            ideal_arrival = c["depart_target_time"] + flight_from_target
            plan = RoundTripPlan(
                global_id=f"A{home.index}-{p.id}",
                home_airport=home.index,
                aircraft_type=p.aircraft_type,
                takeoff_time=p.takeoff_time,
                takeoff_runway=p.runway_id,
                flight_to_target_sec=c["flight_to_target_sec"],
                arrive_target_time=c["arrive_target_time"],
                loiter_sec=self.loiter_sec,
                depart_target_time=c["depart_target_time"],
                return_airport=ap_idx,
                return_airport_name=ap_ret.name,
                flight_from_target_sec=flight_from_target,
                arrive_return_time=t_landing,
                landing_runway=ap_ret.runway_lanes[li]["id"],
                total_round_trip_sec=t_landing - p.takeoff_time,
                landing_wait_sec=max(0.0, t_landing - ideal_arrival),
            )
            plans.append(plan)

        # 把每个机场距目标距离 / 单程飞行时间缓存到 Airport,便于打印
        for i, ap in enumerate(self.airports):
            ap.distance_to_target_m = dist_to_target[i]
            ap.flight_to_target_sec = flight_to_target[i]

        self.plans = plans
        self._unreturned = unreturned

    # ------------------------------------------------------------------
    # 汇总
    # ------------------------------------------------------------------
    def _build_summary(self):
        plans = self.plans
        unreturned = getattr(self, "_unreturned", 0)

        if not plans:
            self.summary = {
                "total_round_trips": 0,
                "unreturned_count": unreturned,
                "per_airport": [{
                    "index": ap.index, "name": ap.name,
                    "takeoff_count": ap.result_b.get("departed_count", 0),
                    "returned_to_here": 0,
                    "launched_from_here": 0,
                    "runway_lanes": len(ap.runway_lanes),
                    "apron_capacity": ap.apron_capacity,
                    "park_peak": ap.parked_peak,
                    "distance_to_target_m": haversine_m(
                        ap.centroid_latlon, self.target_latlon),
                } for ap in self.airports],
            }
            return

        last_landing = max(p.arrive_return_time for p in plans)
        first_takeoff = min(p.takeoff_time for p in plans)
        total_round_trip = sum(p.total_round_trip_sec for p in plans)
        total_landing_wait = sum(p.landing_wait_sec for p in plans)

        # 各机场起飞/返航数量
        per_airport = []
        for ap in self.airports:
            takeoff_count = ap.result_b.get("departed_count", 0)
            return_count = sum(1 for pl in plans if pl.return_airport == ap.index)
            home_count = sum(1 for pl in plans if pl.home_airport == ap.index)
            per_airport.append({
                "index": ap.index,
                "name": ap.name,
                "centroid_latlon": list(ap.centroid_latlon),
                "takeoff_count": takeoff_count,
                "returned_to_here": return_count,
                "launched_from_here": home_count,
                "runway_lanes": len(ap.runway_lanes),
                "apron_capacity": ap.apron_capacity,
                "park_peak": ap.parked_peak,
                "park_after_landing_sec": (
                    None if math.isinf(self.park_after_landing_sec)
                    else self.park_after_landing_sec),
                "distance_to_target_m": haversine_m(
                    ap.centroid_latlon, self.target_latlon),
            })

        self.summary = {
            "target_latlon": list(self.target_latlon),
            "loiter_sec": self.loiter_sec,
            "cruise_speed_mps": self.cruise_speed_mps,
            "park_after_landing_sec": (
                None if math.isinf(self.park_after_landing_sec)
                else self.park_after_landing_sec),
            "respect_apron_capacity": self.respect_apron_capacity,
            "total_round_trips": len(plans),
            "unreturned_count": unreturned,
            "total_takeoff_count": sum(
                ap.result_b.get("departed_count", 0) for ap in self.airports),
            "first_takeoff_time_sec": first_takeoff,
            "last_landing_time_sec": last_landing,
            "makespan_sec": last_landing - first_takeoff,
            "avg_round_trip_sec": total_round_trip / len(plans),
            "total_landing_wait_sec": total_landing_wait,
            "avg_landing_wait_sec": total_landing_wait / len(plans),
            "per_airport": per_airport,
        }


# ----------------------------------------------------------------------
# 配置加载辅助
# ----------------------------------------------------------------------
def load_multi_airport_config(path):
    """读取 multi_airport_config.toml,返回字典。"""
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))


def build_scheduler_from_config(cfg, specs, airport_xml_paths):
    """根据 multi_airport_config.toml 的 [scheduling] 段构造调度器。"""
    s = cfg["scheduling"]
    return MultiAirportScheduler(
        airport_xml_paths=airport_xml_paths,
        target_latlon=s["target_latlon"],
        specs=specs,
        config=cfg,
        loiter_sec=s.get("loiter_sec", 3600.0),
        cruise_speed_mps=s.get("cruise_speed_mps", 250.0),
        landing_interval_sec=s.get("landing_interval_sec", None),
        park_after_landing_sec=s.get("park_after_landing_sec", None),
        respect_apron_capacity=s.get("respect_apron_capacity", True),
        single_airport_mode=s.get("single_airport_mode", "event_driven"),
        opt_time_limit_sec=s.get("opt_time_limit_sec", None),
    )