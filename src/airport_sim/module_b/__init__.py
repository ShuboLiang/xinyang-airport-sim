"""算法B:起飞调度。

职责:
1. 把大跑道拆成若干段×条(物尽其用)。
2. 为每架保障完成的飞机分配通道和跑道,安排起飞时刻。
3. 满足约束:跑道最小间隔、通道容量、仿真时间窗口。

输出:
  - departed_count: 总起飞数量
  - 每架飞机的起飞时刻、跑道、通道、等待时间
  - 资源利用率、总/平均等待时间
"""
from .base import RunwaySplitStrategy, SchedulingStrategy
from .strategies import RUNWAY_SPLIT_STRATEGIES, SCHEDULING_STRATEGIES
from ..geo import distance_m


class ModuleB:
    def __init__(self, scenario, aircraft_specs, config, module_a_result):
        self.scenario = scenario
        self.specs = aircraft_specs
        self.config = config
        self.planes = module_a_result["planes"]

        split_name = config["module_b"]["runway_split_strategy"]
        sched_name = config["module_b"]["scheduling_strategy"]
        self.split_strategy = RUNWAY_SPLIT_STRATEGIES[split_name]()
        self.sched_strategy = SCHEDULING_STRATEGIES[sched_name]()

        self.runway_lanes = []
        self.channels_map = {}
        self.result = None

    def _split_runways(self):
        """拆分所有跑道。假设所有飞机同机型(取第一个就绪飞机的spec)。"""
        ready = [p for p in self.planes if p.ready_time > 0]
        if not ready:
            spec = list(self.specs.values())[0]
        else:
            spec = ready[0].spec

        all_lanes = []
        for rw in self.scenario.runways:
            lanes = self.split_strategy.split(rw, spec, self.config)
            all_lanes.extend(lanes)
        self.runway_lanes = all_lanes
        return all_lanes

    def _match_channels(self):
        """把通道匹配到停机坪。
        只保留起点在停机坪附近、终点在跑道附近的路线(过滤掉机库→停机坪的牵引路线)。
        保留通道入口坐标,用于计算停机坪内滑行距离。
        """
        apron_channels = {a.name: [] for a in self.scenario.aprons}

        for ch in self.scenario.channels:
            if not ch.route_xy or len(ch.route_xy) < 2:
                continue
            ch_start = ch.route_xy[0]
            ch_end = ch.route_xy[-1]

            best_apron = None
            best_apron_dist = float("inf")
            for apron in self.scenario.aprons:
                d = distance_m(ch_start, apron.centroid_xy)
                if d < best_apron_dist:
                    best_apron_dist = d
                    best_apron = apron

            best_runway_dist = float("inf")
            for rw in self.scenario.runways:
                rw_center = [(rw.bounds["min_x"] + rw.bounds["max_x"]) / 2,
                             (rw.bounds["min_y"] + rw.bounds["max_y"]) / 2]
                d = distance_m(ch_end, rw_center)
                if d < best_runway_dist:
                    best_runway_dist = d

            if best_apron and best_apron_dist < 500 and best_runway_dist < 500:
                apron_channels[best_apron.name].append({
                    "name": ch.name,
                    "length": ch.length_m,
                    "entry_xy": ch_start,
                    "capacity": self.config["channel"]["capacity"],
                })

        self.channels_map = apron_channels
        return apron_channels

    def run(self):
        self._split_runways()
        self._match_channels()

        result = self.sched_strategy.schedule(
            self.planes,
            self.runway_lanes,
            self.channels_map,
            self.scenario.duration_sec,
            self.config,
            aprons=self.scenario.aprons,
        )

        total_possible = len([p for p in self.planes if p.ready_time > 0])
        utilization = {}
        for rw in self.runway_lanes:
            utilization[rw["id"]] = {
                "takeoff_count": rw["takeoff_count"],
                "utilization": rw["takeoff_count"] / max(1, total_possible),
            }

        result["runway_utilization"] = utilization
        result["total_runway_lanes"] = len(self.runway_lanes)
        result["total_possible"] = total_possible
        self.result = result
        return result
