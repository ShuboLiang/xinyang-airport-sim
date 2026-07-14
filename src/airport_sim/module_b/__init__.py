"""算法B:起飞调度。

职责:
1. 把大跑道拆成若干段×条(物尽其用,按最保守机型规格拆分)。
2. 为每架保障完成的飞机分配通道和跑道,安排起飞时刻。
3. 满足约束:跑道最小间隔、通道容量、仿真时间窗口。

输出:
  - departed_count: 总起飞数量
  - 每架飞机的起飞时刻、跑道、通道、等待时间
  - 资源利用率、总/平均等待时间
"""
import copy
from .base import RunwaySplitStrategy, SchedulingStrategy
from .strategies import RUNWAY_SPLIT_STRATEGIES, SCHEDULING_STRATEGIES
from ..geo import distance_m


class ModuleB:
    def __init__(self, scenario, aircraft_specs, config, module_a_result=None):
        self.scenario = scenario
        self.specs = aircraft_specs
        self.config = config
        self.planes = module_a_result.get("planes", []) if module_a_result else []

        split_name = config["module_b"]["runway_split_strategy"]
        sched_name = config["module_b"]["scheduling_strategy"]
        self.split_strategy = RUNWAY_SPLIT_STRATEGIES[split_name]()
        self.sched_strategy = SCHEDULING_STRATEGIES[sched_name]()

        self.runway_lanes = []
        self.channels_map = {}
        self.result = None

    def _split_runways(self):
        """拆分所有跑道。按最保守（需求最大）的机型规格确定分段长度和跑道宽度。

        若配置中未显式指定段数,则默认按通道数量分段:每个通道对应一段,
        段中心位于该通道出口在跑道中心线上的投影。
        """
        # 在所有机型规格中找出最保守参数：最大滑跑距离、最大宽度
        max_roll_distance = max(spec.takeoff_roll_distance for spec in self.specs.values())
        max_width = max(spec.width for spec in self.specs.values())

        # 构造一个保守的虚拟规格对象，仅用于跑道拆分
        conservative_spec = type(
            "ConservativeSpec",
            (),
            {
                "takeoff_roll_distance": max_roll_distance,
                "width": max_width,
            },
        )()

        # 调整最小跑道宽度：按最宽机型宽度 × 宽度系数预留
        # 具体 split 策略内部还会取 max(配置值, spec.width × multiplier)
        split_config = copy.deepcopy(self.config)
        multiplier = split_config["runway_split"].get("lane_width_multiplier", 1.5)
        split_config["runway_split"]["min_lane_width"] = max(
            split_config["runway_split"]["min_lane_width"],
            max_width * multiplier,
        )

        # 收集所有“停机坪→跑道”的通道出口,作为分段中心候选
        # 过滤条件与 _match_channels 一致:起点在停机坪附近,终点在跑道附近
        from ..geo import polygon_centroid
        segment_centers = []
        for ch in self.scenario.channels:
            if not ch.route_xy or len(ch.route_xy) < 2:
                continue
            ch_start = ch.route_xy[0]
            ch_end = ch.route_xy[-1]

            near_apron = any(
                distance_m(ch_start, apron.centroid_xy) < 500
                for apron in self.scenario.aprons
            )
            near_runway = any(
                distance_m(ch_end, polygon_centroid(rw.polygon_xy)) < 500
                for rw in self.scenario.runways
            )
            if near_apron and near_runway:
                segment_centers.append(ch_end)
        split_config["runway_split"]["segment_centers_xy"] = segment_centers

        all_lanes = []
        for rw in self.scenario.runways:
            lanes = self.split_strategy.split(rw, conservative_spec, split_config)
            all_lanes.extend(lanes)
        self.runway_lanes = all_lanes
        return all_lanes

    def _match_channels(self):
        """把通道匹配到停机坪。
        只保留起点在停机坪附近、终点在跑道附近的路线(过滤掉机库→停机坪的牵引路线)。
        保留通道入口/出口坐标,用于计算停机坪内滑行距离和到跑道中心的距离。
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
                    "exit_xy": ch_end,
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

        return self._build_result(result)

    def run_incremental(self, planes, runway_lanes=None, channel_state=None):
        """增量调度:使用外部传入的跑道/通道状态,只对传入飞机子集做调度。

        首次调用时可不传 runway_lanes 和 channel_state,本方法会自动初始化。
        返回 (result, runway_lanes, channel_state)。
        """
        self._split_runways()
        self._match_channels()

        if runway_lanes is None:
            runway_lanes = self.runway_lanes
        if channel_state is None:
            # 从已匹配的 channels_map 初始化状态
            from .strategies import EarliestReadyFirst
            scheduler = EarliestReadyFirst()
            channel_state = scheduler._init_channel_state(self.channels_map, self.config)

        result, runway_lanes, channel_state = self.sched_strategy.schedule_incremental(
            planes,
            runway_lanes,
            channel_state,
            self.channels_map,
            self.scenario.duration_sec,
            self.config,
            aprons=self.scenario.aprons,
        )

        return self._build_result(result), runway_lanes, channel_state

    def _build_result(self, result):
        """补充统计字段并保存结果。"""
        total_possible = len([p for p in self.planes if p.ready_time > 0])
        utilization = {}
        for rw in result.get("runways", []):
            utilization[rw["id"]] = {
                "takeoff_count": rw["takeoff_count"],
                "utilization": rw["takeoff_count"] / max(1, total_possible),
            }

        result["runway_utilization"] = utilization
        result["total_runway_lanes"] = len(self.runway_lanes)
        result["total_possible"] = total_possible
        self.result = result
        return result
