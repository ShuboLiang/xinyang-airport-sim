"""跑道拆分策略 + 起飞调度策略的具体实现。"""
import math
from .base import RunwaySplitStrategy, SchedulingStrategy
from ..geo import nearest_long_edge_projection, distance_m, polygon_main_axes, polygon_centroid


class GreedyMaximizeSplit(RunwaySplitStrategy):
    """贪心最大化拆分:在安全前提下,尽量多分段、多分条。
    段数 = floor(跑道长度 / (起飞滑行距离 + 安全余量))
    条数 = floor(跑道宽度 / max(固定最小宽度, 飞机宽度 × 宽度系数))
    """

    def split(self, runway, spec, config):
        cfg = config["runway_split"]
        min_lane_w = cfg["min_lane_width"]
        multiplier = cfg.get("lane_width_multiplier", 1.5)
        safety = cfg["segment_safety_margin"]
        max_seg = cfg.get("max_segments", 0)
        max_lane = cfg.get("max_lanes", 0)
        segment_centers_xy = cfg.get("segment_centers_xy", [])

        # 按跑道实际长边/短边方向拆分
        long_v, long_len, short_v, short_len = polygon_main_axes(runway.polygon_xy)
        rw_center = polygon_centroid(runway.polygon_xy)

        # 跑道宽度必须至少容纳飞机宽度 × 系数
        required_lane_w = max(min_lane_w, spec.width * multiplier)

        seg_len = spec.takeoff_roll_distance + safety
        n_lane = max(1, int(short_len // required_lane_w))
        if max_lane > 0:
            n_lane = min(n_lane, max_lane)

        lane_width = short_len / n_lane

        # 段数:优先按提供的通道出口数量,否则按跑道长度自动计算
        if segment_centers_xy:
            n_seg = len(segment_centers_xy)
        else:
            n_seg = max(1, int(long_len // seg_len))
        if max_seg > 0:
            n_seg = min(n_seg, max_seg)

        # 计算每段中心在跑道中心线上的投影,并限制在跑道范围内
        half = long_len / 2.0
        seg_half = seg_len / 2.0
        if segment_centers_xy:
            projections = []
            for pt in segment_centers_xy:
                proj = (pt[0] - rw_center[0]) * long_v[0] + (pt[1] - rw_center[1]) * long_v[1]
                # 保证整段落在跑道内
                proj = max(-half + seg_half, min(half - seg_half, proj))
                projections.append(proj)
            projections.sort()
            # 如果通道出口过于集中导致段重叠,则均匀拉开到至少 seg_len
            for i in range(1, len(projections)):
                if projections[i] - projections[i - 1] < seg_len:
                    mid = (projections[i] + projections[i - 1]) / 2.0
                    projections[i - 1] = mid - seg_len / 2.0
                    projections[i] = mid + seg_len / 2.0
            seg_offsets = projections[:n_seg]
        else:
            seg_offsets = [(s + 0.5 - n_seg / 2) * seg_len for s in range(n_seg)]

        lanes = []
        for s, seg_offset in enumerate(seg_offsets):
            for l in range(n_lane):
                lane_offset = (l + 0.5 - n_lane / 2) * lane_width
                cx = rw_center[0] + long_v[0] * seg_offset + short_v[0] * lane_offset
                cy = rw_center[1] + long_v[1] * seg_offset + short_v[1] * lane_offset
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
        multiplier = cfg.get("lane_width_multiplier", 1.5)
        max_lane = cfg.get("max_lanes", 0)

        long_v, long_len, short_v, short_len = polygon_main_axes(runway.polygon_xy)
        rw_center = polygon_centroid(runway.polygon_xy)

        required_lane_w = max(min_lane_w, spec.width * multiplier)

        n_lane = max(1, int(short_len // required_lane_w))
        if max_lane > 0:
            n_lane = min(n_lane, max_lane)

        lane_width = short_len / n_lane

        lanes = []
        for l in range(n_lane):
            lane_offset = (l + 0.5 - n_lane / 2) * lane_width
            cx = rw_center[0] + short_v[0] * lane_offset
            cy = rw_center[1] + short_v[1] * lane_offset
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
                    "exit_xy": ch.get("exit_xy"),
                    "apron_name": apron_name,
                }
        return channel_state

    def _init_runway_state(self, runways):
        """确保每条虚拟跑道都有 occupancy 列表,用于记录起飞占用时间段。"""
        for rw in runways:
            if "occupancy" not in rw:
                rw["occupancy"] = []

    def _neighbor_lanes(self, runways, rw):
        """返回与 rw 同一段(segment)且左右相邻的虚拟跑道。"""
        return [
            r for r in runways
            if r is not rw
            and r.get("segment") == rw.get("segment")
            and abs(r.get("lane", 0) - rw.get("lane", 0)) == 1
        ]

    def _earliest_takeoff_time(self, rw, arrive_runway, occupancy_duration, runways):
        """考虑自身占用、自身 next_available_time 和左右相邻 lane 的占用,
        返回该跑道上最早可起飞时刻。
        """
        takeoff_time = max(arrive_runway, rw["next_available_time"])
        # 冲突来源:自己这条 lane + 左右相邻 lane
        conflicting_lanes = [rw] + self._neighbor_lanes(runways, rw)

        # 迭代处理冲突,直到没有冲突为止
        while True:
            end_time = takeoff_time + occupancy_duration
            new_takeoff = takeoff_time
            for lane in conflicting_lanes:
                for occ in lane.get("occupancy", []):
                    # 占用区间 [occ[0], occ[1]) 与 [takeoff_time, end_time) 是否重叠
                    if not (end_time <= occ[0] or takeoff_time >= occ[1]):
                        new_takeoff = max(new_takeoff, occ[1])
                        break
                if new_takeoff != takeoff_time:
                    break
            if new_takeoff == takeoff_time:
                break
            takeoff_time = new_takeoff

        return takeoff_time

    def _do_schedule(self, planes, runways, channel_state, channels_map, sim_duration,
                     config, aprons=None):
        """核心调度逻辑,会修改 runways 和 channel_state。"""
        interval_cfg = config["channel"]
        channel_extra = interval_cfg["traversal_extra_time"]
        apron_polygons = {a.name: a.polygon_xy for a in aprons} if aprons else {}

        self._init_runway_state(runways)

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
                base_channel_taxi_time = ch_st["length"] / plane.spec.taxi_speed
                base_channel_taxi_dist = ch_st["length"]

                enter_channel_time = plane.ready_time + apron_taxi_time

                channel_enter = enter_channel_time
                while True:
                    active = [t for t in ch_st["occupancy"] if t[0] <= channel_enter < t[1]]
                    if len(active) < ch_st["capacity"]:
                        break
                    next_free = min(t[1] for t in active)
                    channel_enter = next_free

                for rw in runways:
                    # 复制一份基础通道滑行时间/距离,再加上到该虚拟跑道中心的距离
                    channel_taxi_time = base_channel_taxi_time
                    channel_taxi_dist = base_channel_taxi_dist
                    if ch_st.get("exit_xy") and "center_xy" in rw:
                        runway_center_dist = distance_m(ch_st["exit_xy"], rw["center_xy"])
                        channel_taxi_time += runway_center_dist / plane.spec.taxi_speed
                        channel_taxi_dist += runway_center_dist

                    total_taxi_time = apron_taxi_time + channel_taxi_time + channel_extra
                    arrive_runway = channel_enter + channel_taxi_time + channel_extra

                    takeoff_time = self._earliest_takeoff_time(
                        rw, arrive_runway, plane.spec.runway_occupancy, runways
                    )
                    if takeoff_time < best_takeoff:
                        best_takeoff = takeoff_time
                        best = (ch_name, channel_enter, total_taxi_time,
                                apron_taxi_time, channel_taxi_time, rw,
                                channel_taxi_dist, arrive_runway)

            if best is None:
                continue

            ch_name, channel_enter, total_taxi_time, apron_taxi_time, channel_taxi_time, rw, \
                channel_taxi_dist, arrive_runway = best
            takeoff_time = best_takeoff

            if takeoff_time + plane.spec.runway_occupancy > sim_duration:
                continue

            plane.takeoff_time = takeoff_time
            plane.runway_id = rw["id"]
            plane.channel_name = ch_name
            plane.wait_time = takeoff_time - plane.ready_time - total_taxi_time + channel_extra
            plane.departed = True
            plane.state = "departed"

            plane.apron_taxi_dist = apron_taxi_dist
            plane.channel_entry_time = channel_enter
            plane.channel_exit_time = channel_enter + channel_taxi_time
            plane.channel_taxi_time = channel_taxi_time
            plane.channel_taxi_dist = channel_taxi_dist
            plane.arrive_runway_time = arrive_runway
            plane.runway_wait_time = takeoff_time - arrive_runway

            rw["next_available_time"] = takeoff_time + plane.spec.takeoff_interval
            rw["takeoff_count"] += 1
            rw["occupancy"].append((takeoff_time, takeoff_time + plane.spec.runway_occupancy))
            rw["occupancy"].sort()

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
