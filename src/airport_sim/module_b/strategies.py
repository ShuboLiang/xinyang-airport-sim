"""跑道拆分策略 + 起飞调度策略的具体实现。"""
import math
from .base import RunwaySplitStrategy, SchedulingStrategy
from ..geo import nearest_long_edge_projection, distance_m


class GreedyMaximizeSplit(RunwaySplitStrategy):
    """贪心最大化拆分:在安全前提下,尽量多分段、多分条。
    段数 = floor(跑道长度 / (起飞滑行距离 + 安全余量))
    条数 = floor(跑道宽度 / 最小跑道宽度)
    """

    def split(self, runway, spec, config):
        cfg = config["runway_split"]
        min_lane_w = cfg["min_lane_width"]
        safety = cfg["segment_safety_margin"]
        max_seg = cfg.get("max_segments", 0)
        max_lane = cfg.get("max_lanes", 0)

        seg_len = spec.takeoff_roll_distance + safety
        n_seg = max(1, int(runway.length_m // seg_len))
        n_lane = max(1, int(runway.width_m // min_lane_w))

        if max_seg > 0:
            n_seg = min(n_seg, max_seg)
        if max_lane > 0:
            n_lane = min(n_lane, max_lane)

        lanes = []
        b = runway.bounds
        for s in range(n_seg):
            for l in range(n_lane):
                cx = b["min_x"] + (s + 0.5) * (b["width"] / n_seg)
                cy = b["min_y"] + (l + 0.5) * (b["height"] / n_lane)
                lanes.append({
                    "id": f"R{s+1}-{l+1}",
                    "segment": s,
                    "lane": l,
                    "center_xy": [cx, cy],
                    "next_available_time": 0.0,
                    "takeoff_count": 0,
                })
        return lanes


class ConservativeSplit(RunwaySplitStrategy):
    """保守拆分:只分条不分段(适合大飞机场景)。"""

    def split(self, runway, spec, config):
        cfg = config["runway_split"]
        min_lane_w = cfg["min_lane_width"]
        max_lane = cfg.get("max_lanes", 0)

        n_lane = max(1, int(runway.width_m // min_lane_w))
        if max_lane > 0:
            n_lane = min(n_lane, max_lane)

        lanes = []
        b = runway.bounds
        for l in range(n_lane):
            cx = (b["min_x"] + b["max_x"]) / 2
            cy = b["min_y"] + (l + 0.5) * (b["height"] / n_lane)
            lanes.append({
                "id": f"R1-{l+1}",
                "segment": 0,
                "lane": l,
                "center_xy": [cx, cy],
                "next_available_time": 0.0,
                "takeoff_count": 0,
            })
        return lanes


RUNWAY_SPLIT_STRATEGIES = {
    "greedy_maximize": GreedyMaximizeSplit,
    "conservative": ConservativeSplit,
}


class EarliestReadyFirst(SchedulingStrategy):
    """最早就绪优先:按 ready_time 排序,每架飞机找最早可用的通道+跑道。

    滑行时间分两段:
      1. 停机坪内滑行:从停车位(slot_x,slot_y) → 停机坪长边连接点(直线)
         + 垂直连接路:连接点 → 通道入口(垂直于停机坪长边)
      2. 通道内滑行:沿通道从入口 → 跑道

    支持两种调用方式:
      - schedule(): 一次性调度,内部新建跑道/通道状态。
      - schedule_incremental(): 增量调度,使用外部传入的状态并返回更新后的状态。
    """

    def _init_channel_state(self, channels_map, config):
        interval_cfg = config["channel"]
        channel_cap = interval_cfg["capacity"]
        channel_state = {}
        for apron_name, ch_list in channels_map.items():
            for ch in ch_list:
                channel_state[ch["name"]] = {
                    "name": ch["name"],
                    "capacity": channel_cap,
                    "occupancy": [],
                    "length": ch["length"],
                    "entry_xy": ch.get("entry_xy"),
                    "apron_name": apron_name,
                }
        return channel_state

    def _do_schedule(self, planes, runways, channel_state, channels_map, sim_duration,
                     config, aprons=None):
        """核心调度逻辑,会修改 runways 和 channel_state。"""
        interval_cfg = config["channel"]
        channel_extra = interval_cfg["traversal_extra_time"]
        apron_polygons = {a.name: a.polygon_xy for a in aprons} if aprons else {}

        ready = sorted([p for p in planes if p.ready_time > 0], key=lambda p: p.ready_time)

        for plane in ready:
            if plane.departed:
                continue

            available_channels = channels_map.get(plane.apron_name, [])
            if not available_channels:
                for ch_list in channels_map.values():
                    available_channels.extend(ch_list)

            best = None
            best_takeoff = float("inf")

            for ch_info in available_channels:
                ch_name = ch_info["name"]
                ch_st = channel_state[ch_name]

                apron_taxi_dist = 0
                if ch_st["entry_xy"] and plane.slot_x:
                    apron_poly = apron_polygons.get(plane.apron_name)
                    if apron_poly:
                        connection_point, perp_dist = nearest_long_edge_projection(
                            ch_st["entry_xy"], apron_poly
                        )
                        inside_dist = distance_m(
                            [plane.slot_x, plane.slot_y], connection_point
                        )
                        apron_taxi_dist = inside_dist + perp_dist
                    else:
                        apron_taxi_dist = math.hypot(
                            ch_st["entry_xy"][0] - plane.slot_x,
                            ch_st["entry_xy"][1] - plane.slot_y,
                        )

                apron_taxi_time = apron_taxi_dist / plane.spec.taxi_speed
                channel_taxi_time = ch_st["length"] / plane.spec.taxi_speed
                total_taxi_time = apron_taxi_time + channel_taxi_time + channel_extra

                enter_channel_time = plane.ready_time + apron_taxi_time

                channel_enter = enter_channel_time
                while True:
                    active = [t for t in ch_st["occupancy"] if t[0] <= channel_enter < t[1]]
                    if len(active) < ch_st["capacity"]:
                        break
                    next_free = min(t[1] for t in active)
                    channel_enter = next_free

                arrive_runway = channel_enter + channel_taxi_time + channel_extra

                for rw in runways:
                    takeoff_time = max(arrive_runway, rw["next_available_time"])
                    if takeoff_time < best_takeoff:
                        best_takeoff = takeoff_time
                        best = (ch_name, channel_enter, total_taxi_time,
                                apron_taxi_time, channel_taxi_time, rw)

            if best is None:
                continue

            ch_name, channel_enter, total_taxi_time, apron_taxi_time, channel_taxi_time, rw = best
            takeoff_time = best_takeoff

            if takeoff_time + plane.spec.runway_occupancy > sim_duration:
                continue

            plane.takeoff_time = takeoff_time
            plane.runway_id = rw["id"]
            plane.channel_name = ch_name
            plane.wait_time = takeoff_time - plane.ready_time - total_taxi_time + channel_extra
            plane.departed = True
            plane.state = "departed"

            rw["next_available_time"] = takeoff_time + plane.spec.takeoff_interval
            rw["takeoff_count"] += 1

            ch_st = channel_state[ch_name]
            ch_st["occupancy"].append((channel_enter, channel_enter + channel_taxi_time))
            ch_st["occupancy"].sort()
            cutoff = takeoff_time
            ch_st["occupancy"] = [t for t in ch_st["occupancy"] if t[1] > cutoff]

        departed = [p for p in planes if p.departed]
        total_wait = sum(p.wait_time for p in departed)
        runway_stats = {}
        for rw in runways:
            runway_stats[rw["id"]] = rw["takeoff_count"]

        return {
            "departed_count": len(departed),
            "departed_planes": departed,
            "total_wait_time": total_wait,
            "avg_wait_time": total_wait / len(departed) if departed else 0,
            "runway_stats": runway_stats,
            "runways": runways,
        }

    def schedule(self, planes, runways, channels_map, sim_duration, config, aprons=None):
        """一次性调度:内部新建通道状态,返回结果。"""
        channel_state = self._init_channel_state(channels_map, config)
        return self._do_schedule(
            planes, runways, channel_state, channels_map,
            sim_duration, config, aprons
        )

    def schedule_incremental(self, planes, runways, channel_state, channels_map,
                             sim_duration, config, aprons=None):
        """增量调度:使用外部传入的 runways 和 channel_state,调度后返回更新后的状态。"""
        result = self._do_schedule(
            planes, runways, channel_state, channels_map,
            sim_duration, config, aprons
        )
        return result, runways, channel_state


class PriorityBased(SchedulingStrategy):
    """按优先级排序(小飞机优先,就绪时间次之)。"""

    def schedule(self, planes, runways, channels_map, sim_duration, config, aprons=None):
        ready = sorted(
            [p for p in planes if p.ready_time > 0],
            key=lambda p: (p.spec.length, p.ready_time)
        )
        scheduler = EarliestReadyFirst()
        return scheduler.schedule(ready, runways, channels_map, sim_duration, config, aprons)

    def schedule_incremental(self, planes, runways, channel_state, channels_map,
                             sim_duration, config, aprons=None):
        ready = sorted(
            [p for p in planes if p.ready_time > 0 and not p.departed],
            key=lambda p: (p.spec.length, p.ready_time)
        )
        scheduler = EarliestReadyFirst()
        return scheduler.schedule_incremental(
            ready, runways, channel_state, channels_map, sim_duration, config, aprons
        )


SCHEDULING_STRATEGIES = {
    "earliest_ready_first": EarliestReadyFirst,
    "priority_based": PriorityBased,
}
