"""事件驱动调度器。

把原来的滚动窗口批量处理改成事件队列驱动:
  - 飞机到达停机位 → 安排保障
  - 保障完成 → 立即尝试起飞
  - 起飞完成 → 释放停机坪槽位 / 触发下一批出库
  - 牵引车返回 → 尝试出库下一批
  - 跑道/班组释放 → 调度等待队列

相比 RollingScheduler,消除了窗口内延迟,严格实现论文中的
"保障完成即起飞"流水线假设。
"""
import heapq
from dataclasses import dataclass, field

from .module_a import ModuleA
from .module_b import ModuleB


@dataclass
class Event:
    time: float
    type: str
    data: dict = field(default_factory=dict)

    def __lt__(self, other):
        return self.time < other.time


class EventDrivenScheduler:
    """事件驱动调度器。

    复用 ModuleA 完成牵引、摆放、保障人员分配,
    复用 ModuleB 完成起飞调度,
    通过事件队列把两者串成真正的流水线。
    """

    def __init__(self, scenario, specs, config):
        self.scenario = scenario
        self.specs = specs
        self.config = config

        self.module_a = ModuleA(scenario, specs, config)
        self.module_b = ModuleB(scenario, specs, config, {"planes": []})

        self.sim_duration = scenario.duration_sec
        self.current_time = 0.0

        self.event_queue = []
        self.service_waiting = []          # 已到达停机位、等待保障的飞机
        self.takeoff_waiting = []          # 已 ready、等待起飞资源的飞机
        self._service_waiting_ids = set()
        self._takeoff_waiting_ids = set()
        self._takeoff_scheduled_ids = set()

        self.crew_slots = None
        self.runway_lanes = None
        self.channel_state = None

    def run(self):
        """运行事件驱动仿真,返回 (module_a_result, module_b_result)。"""
        self.module_a._create_planes()
        self.module_b = ModuleB(
            self.scenario, self.specs, self.config,
            {"planes": self.module_a.planes}
        )
        self.module_b._split_runways()
        self.module_b._match_channels()
        self.runway_lanes = self.module_b.runway_lanes
        self.channel_state = self.module_b.sched_strategy._init_channel_state(
            self.module_b.channels_map, self.config
        )
        self.crew_slots = self.module_a.init_crew_slots()

        # 仿真开始事件
        self._push_event(0.0, "SIM_START", {})

        while self.event_queue:
            event = heapq.heappop(self.event_queue)
            if event.time > self.sim_duration:
                break
            self.current_time = event.time
            self._handle_event(event)

            # 没有待处理事件且没有等待队列时,提前结束
            if not self.event_queue and not self.service_waiting and not self.takeoff_waiting:
                if not self._has_more_work():
                    break

        # 把最终跑道/通道状态同步回 module_b,方便外部打印和检查
        self.module_b.runway_lanes = self.runway_lanes
        return self.module_a.get_result(), self._build_final_result_b()

    def _push_event(self, time, event_type, data):
        """把事件加入优先队列。超出仿真结束时间的事件仍保留,由主循环丢弃。"""
        heapq.heappush(self.event_queue, Event(time, event_type, data))

    def _handle_event(self, event):
        if event.type == "SIM_START":
            self._try_dispatch()
        elif event.type == "BATCH_ARRIVED":
            self._on_batch_arrived(event.data["planes"])
        elif event.type == "CREW_FREE":
            self._try_assign_service()
        elif event.type == "SERVICE_DONE":
            self._on_service_done(event.data["plane"])
        elif event.type == "TAKEOFF_COMPLETED":
            self._on_takeoff_completed(event.data["plane"])
        elif event.type == "RUNWAY_AVAILABLE":
            self._try_takeoff(self.takeoff_waiting)
        elif event.type == "TOW_VEHICLE_FREE":
            self._try_dispatch()
        else:
            raise ValueError(f"未知事件类型: {event.type}")

    # ------------------------------------------------------------------
    # 出库与摆放
    # ------------------------------------------------------------------
    def _try_dispatch(self):
        """只要牵引车和停机坪允许,就连续出库。"""
        while True:
            placed, batch, planes = self.module_a.dispatch_batch_event_driven(self.current_time)
            if placed == 0:
                break
            self._push_event(batch["arrive_time"], "BATCH_ARRIVED", {
                "planes": planes,
                "batch": batch,
            })
            self._push_event(batch["return_time"], "TOW_VEHICLE_FREE", {})

    def _on_batch_arrived(self, planes):
        """飞机到达停机坪,滑行到停机位后加入保障等待队列。"""
        for plane in planes:
            if plane.id not in self._service_waiting_ids:
                self._service_waiting_ids.add(plane.id)
                self.service_waiting.append(plane)
        self._try_assign_service()

    # ------------------------------------------------------------------
    # 保障
    # ------------------------------------------------------------------
    def _try_assign_service(self):
        """为等待保障的飞机分配班组(FCFS / 在线列表调度)。"""
        if not self.service_waiting:
            return

        self.service_waiting.sort(key=lambda p: p.arrive_slot_time)

        for plane in list(self.service_waiting):
            slot = min(self.crew_slots, key=lambda s: s["available_at"])
            start_time = max(plane.arrive_slot_time, slot["available_at"])
            service_end_time = start_time + plane.spec.service_time

            # 仿真结束前做不完保障,直接放弃
            if service_end_time > self.sim_duration:
                self.service_waiting.remove(plane)
                continue

            self.module_a.schedule_service_for_plane(plane, slot, start_time)
            self.service_waiting.remove(plane)

            self._push_event(plane.service_end_time, "SERVICE_DONE", {"plane": plane})
            self._push_event(slot["available_at"], "CREW_FREE", {})

    def _on_service_done(self, plane):
        """保障完成,立即尝试起飞。"""
        self._try_takeoff([plane])

    # ------------------------------------------------------------------
    # 起飞
    # ------------------------------------------------------------------
    def _try_takeoff(self, planes_to_try):
        """对给定飞机和等待队列一起做全局起飞调度。"""
        candidates = [p for p in planes_to_try if not p.departed]
        if not candidates and not self.takeoff_waiting:
            return

        # 去重合并,优先尝试新 ready 的飞机,再处理等待队列
        seen_ids = set()
        all_candidates = []
        for p in candidates + self.takeoff_waiting:
            if p.id not in seen_ids:
                seen_ids.add(p.id)
                all_candidates.append(p)

        result, self.runway_lanes, self.channel_state = self.module_b.run_incremental(
            all_candidates,
            self.runway_lanes,
            self.channel_state,
        )

        newly_departed = []
        for p in all_candidates:
            if p.departed:
                if p.id not in self._takeoff_scheduled_ids:
                    self._takeoff_scheduled_ids.add(p.id)
                    newly_departed.append(p)
                if p.id in self._takeoff_waiting_ids:
                    self._takeoff_waiting_ids.discard(p.id)
            else:
                if p.id not in self._takeoff_waiting_ids:
                    self._takeoff_waiting_ids.add(p.id)

        # 重建等待队列(保留未起飞的飞机)
        self.takeoff_waiting = [p for p in all_candidates if not p.departed]
        self.takeoff_waiting.sort(key=lambda p: p.ready_time)

        for p in newly_departed:
            self._push_event(p.takeoff_time + p.spec.runway_occupancy, "TAKEOFF_COMPLETED", {"plane": p})
            self._push_event(p.takeoff_time + p.spec.takeoff_interval, "RUNWAY_AVAILABLE", {"plane": p})

    def _on_takeoff_completed(self, plane):
        """飞机起飞完成:释放停机坪槽位,触发新出库和起飞调度。"""
        self.module_a.release_slot(plane.apron_name, plane.id)
        self._try_dispatch()
        self._try_takeoff(self.takeoff_waiting)

    # ------------------------------------------------------------------
    # 结束与结果汇总
    # ------------------------------------------------------------------
    def _has_more_work(self):
        has_pending = any(p.state == "hangar" for p in self.module_a.planes)
        has_ready = any(p.ready_time > 0 and not p.departed for p in self.module_a.planes)
        return has_pending or has_ready

    def _build_final_result_b(self):
        """汇总 ModuleB 结果,与 RollingScheduler 接口保持一致。"""
        departed = [p for p in self.module_a.planes if p.departed]
        total_wait = sum(p.wait_time for p in departed)
        final = {
            "departed_count": len(departed),
            "departed_planes": departed,
            "total_wait_time": total_wait,
            "avg_wait_time": total_wait / len(departed) if departed else 0.0,
            "runways": self.runway_lanes or self.module_b.runway_lanes,
        }
        return self.module_b._build_result(final)
