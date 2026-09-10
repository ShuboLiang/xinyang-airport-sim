#!/usr/bin/env python3
"""机场飞机调度系统入口脚本。

串联模块A(停机坪分配与摆放)和模块B(起飞调度),
输出完整调度方案和统计报告。

用法:
  python src/main.py
  python src/main.py --allocation balanced --placement single_row
  python src/main.py --scheduling earliest_ready_first
"""
import argparse
import json
import sys
import tomllib
from pathlib import Path
from datetime import datetime, timedelta

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim import ModuleOpt
from airport_sim.csim_export import export_from_planes
from airport_sim.module_a import ModuleA
from airport_sim.module_b import ModuleB
from airport_sim.event_scheduler import EventDrivenScheduler


class RollingScheduler:
    """滚动调度器:分时间窗口交替执行摆放和起飞调度,支持停机坪槽位回填。

    每个窗口内:
      1. 释放已起飞飞机占用的停机坪槽位;
      2. 把本窗口能出库的飞机摆到停机坪(优先回填空槽位);
      3. 对已 ready 且未起飞的飞机做增量起飞调度;
      4. 推进仿真时钟到下一窗口。
    """

    def __init__(self, scenario, specs, config, window_size=300):
        self.scenario = scenario
        self.specs = specs
        self.config = config
        self.window_size = window_size
        self.sim_duration = scenario.duration_sec

        self.module_a = ModuleA(scenario, specs, config)
        self.module_b = None
        self.runway_lanes = None
        self.channel_state = None
        self.result_b = None

    def run(self):
        self.module_a._create_planes()
        self.module_b = ModuleB(
            self.scenario, self.specs, self.config,
            {"planes": self.module_a.planes}
        )

        current_time = 0.0
        while current_time < self.sim_duration:
            window_end = min(current_time + self.window_size, self.sim_duration)

            # 1. 释放已起飞飞机的槽位
            for p in self.module_a.planes:
                if p.departed and p.takeoff_time <= current_time:
                    self.module_a.release_slot(p.apron_name, p.id)

            # 2. 在当前窗口内尽可能多地摆放飞机
            while True:
                placed = self.module_a.run_batch(window_end)
                if placed == 0:
                    break

            # 3. 调度本窗口内已经 ready 且尚未起飞的飞机
            ready_planes = [
                p for p in self.module_a.planes
                if p.ready_time > 0
                and not p.departed
                and p.ready_time <= window_end
            ]
            if ready_planes:
                result_b, self.runway_lanes, self.channel_state = self.module_b.run_incremental(
                    ready_planes,
                    self.runway_lanes,
                    self.channel_state,
                )
                self.result_b = result_b

            current_time = window_end

            if not self._has_more_work():
                break

        return self.module_a.get_result(), self._build_final_result_b()

    def _build_final_result_b(self):
        """汇总所有窗口的调度结果。"""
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

    def _has_more_work(self):
        """是否还有未出库飞机,或还有已 ready 但未起飞的飞机。"""
        has_pending = any(p.state == "hangar" for p in self.module_a.planes)
        has_ready = any(
            p.ready_time > 0 and not p.departed
            for p in self.module_a.planes
        )
        return has_pending or has_ready

    def _empty_result_b(self):
        return {
            "departed_count": 0,
            "departed_planes": [],
            "total_wait_time": 0.0,
            "avg_wait_time": 0.0,
            "runway_stats": {},
            "runway_utilization": {},
            "total_runway_lanes": 0,
            "total_possible": 0,
            "runways": [],
        }


def load_toml(path):
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))


def load_aircraft_specs(path):
    raw = load_toml(path)
    from airport_sim.models import AircraftSpec
    specs = {}
    for name, d in raw.items():
        specs[name] = AircraftSpec(
            name=d["name"],
            length=d["length"],
            width=d["width"],
            service_time=d["service_time"],
            takeoff_interval=d["takeoff_interval"],
            runway_occupancy=d["runway_occupancy"],
            taxi_speed=d["taxi_speed"],
            takeoff_roll_distance=d["takeoff_roll_distance"],
            description=d.get("description", ""),
        )
    return specs


def fmt_time(seconds, base="2026-06-27 15:00:00"):
    base_dt = datetime.strptime(base, "%Y-%m-%d %H:%M:%S")
    dt = base_dt + timedelta(seconds=seconds)
    return dt.strftime("%H:%M:%S")


def disp_w(s):
    return sum(2 if ord(c) > 0x2E80 else 1 for c in s)


def lpad(s, width):
    return " " * max(0, width - disp_w(s)) + s


def main():
    parser = argparse.ArgumentParser(description="机场飞机调度系统")
    parser.add_argument("--xml", default="data/AirportSim2.xml")
    parser.add_argument("--specs", default="config/aircraft_specs.toml")
    parser.add_argument("--config", default="config/sim_config.toml")
    parser.add_argument("--allocation", default=None, choices=["balanced"])
    parser.add_argument("--placement", default=None, choices=["single_row", "gap_filling"])
    parser.add_argument("--scheduling", default=None, choices=["earliest_ready_first", "priority_based"])
    parser.add_argument("--split", default=None, choices=["greedy_maximize", "conservative"])
    parser.add_argument("--mode", default="rolling", choices=["rolling", "legacy", "event_driven", "opt"],
                        help="调度模式:rolling=滚动窗口,legacy=一次性全局调度,event_driven=事件驱动,opt=算法2(OR-Tools CP-SAT 精确求解)")
    parser.add_argument("--window_size", type=int, default=300,
                        help="滚动窗口大小(秒),仅 rolling 模式有效")
    parser.add_argument("--opt_time_limit", type=float, default=None,
                        help="算法2(opt)CP-SAT 求解时间上限(秒),覆盖配置文件")
    parser.add_argument("--output", default="output/schedules")
    parser.add_argument(
        "--hangar", default=None,
        help="Dispatch 执行体名称,默认「飞机机库 1」",
    )
    parser.add_argument(
        "--task-delay", type=int, default=3,
        help="除 Dispatch 外的任务统一延后秒数 (默认 3)",
    )
    args = parser.parse_args()

    xml_path = ROOT / args.xml
    specs = load_aircraft_specs(ROOT / args.specs)
    config = load_toml(ROOT / args.config)

    if args.allocation:
        config["module_a"]["allocation_strategy"] = args.allocation
    if args.placement:
        config["module_a"]["placement_strategy"] = args.placement
    elif args.mode == "rolling":
        # 滚动模式默认使用支持槽位回填的摆放策略
        config["module_a"]["placement_strategy"] = "gap_filling"
    if args.scheduling:
        config["module_b"]["scheduling_strategy"] = args.scheduling
    if args.split:
        config["module_b"]["runway_split_strategy"] = args.split

    print("=" * 70)
    print("  机场飞机调度系统")
    print("=" * 70)

    scenario = parse_scenario(xml_path)
    print(f"\n[场景] {scenario.name}")
    print(f"  仿真时段: {scenario.start_time} ~ {scenario.end_time} ({scenario.duration_sec}s)")
    print(f"  机库: {len(scenario.hangars)} 个")
    for h in scenario.hangars:
        print(f"    - {h.name}: {h.aircraft_count} 架 {h.aircraft_type} (容量 {h.capacity})")
    print(f"  停机坪: {len(scenario.aprons)} 个")
    for a in scenario.aprons:
        print(f"    - {a.name}: 面积 {a.area_m2:.0f} m², 尺寸 {a.bounds['width']:.0f}×{a.bounds['height']:.0f} m")
    print(f"  跑道: {len(scenario.runways)} 个")
    for r in scenario.runways:
        print(f"    - {r.name}: 长 {r.length_m:.0f} m, 宽 {r.width_m:.0f} m")
    print(f"  通道: {len(scenario.channels)} 条")
    for c in scenario.channels:
        print(f"    - {c.name}: 长 {c.length_m:.0f} m")

    print(f"\n[配置] 分配策略={config['module_a']['allocation_strategy']}, "
          f"摆放策略={config['module_a']['placement_strategy']}, "
          f"拆分策略={config['module_b']['runway_split_strategy']}, "
          f"调度策略={config['module_b']['scheduling_strategy']}")

    print("\n" + "-" * 70)
    print("  模块A:停机坪分配与摆放")
    print("-" * 70)

    if args.mode == "legacy":
        module_a = ModuleA(scenario, specs, config)
        result_a = module_a.run()
        module_b = ModuleB(scenario, specs, config, result_a)
        result_b = module_b.run()
    elif args.mode == "event_driven":
        scheduler = EventDrivenScheduler(scenario, specs, config)
        result_a, result_b = scheduler.run()
        module_a = scheduler.module_a
        module_b = scheduler.module_b
    elif args.mode == "opt":
        if args.opt_time_limit is not None:
            config.setdefault("module_opt", {})["time_limit_sec"] = args.opt_time_limit
        opt = ModuleOpt(scenario, specs, config)
        result_a, result_b = opt.run()
        module_a = opt.module_a
        module_b = opt.module_b
        # 令 module_b.runway_lanes 与算法2结果一致,供打印逻辑使用
        module_b.runway_lanes = opt.module_b.runway_lanes
        info = opt.solve_info
        print(f"\n  [算法2 / OR-Tools CP-SAT] 求解状态: {info.get('status')}, "
              f"目标(起飞数)={info.get('objective')}"
              + (f", 上界={info.get('best_bound'):.0f}" if info.get('best_bound') is not None else ""))
    else:
        scheduler = RollingScheduler(scenario, specs, config, window_size=args.window_size)
        result_a, result_b = scheduler.run()
        module_a = scheduler.module_a
        module_b = scheduler.module_b

    print(f"  路线匹配:")
    for apron_name, route in module_a.apron_routes.items():
        print(f"    {apron_name} ← {route['name']} (路径长度 {route['length']:.0f}m)")

    tow_cfg = config["tractor"]
    safety_gap = tow_cfg.get("safety_distance_m", 0) / tow_cfg["speed_mps"]
    print(f"  牵引车: {tow_cfg.get('count',1)} 辆, 每辆载 {tow_cfg['capacity']} 架, "
          f"速度 {tow_cfg['speed_mps']} m/s, 同路线安全间隔 {safety_gap:.0f}s "
          f"(距离 {tow_cfg.get('safety_distance_m',0)}m)")

    print(f"  牵引车批次: {len(result_a['batches'])} 批")
    for b in result_a["batches"]:
        wait_tag = ""
        if b["safety_wait"] > 0.1:
            wait_tag = f" [等路线安全 {b['safety_wait']:.0f}s]"
        elif b["vehicle_wait"] > 0.1:
            wait_tag = f" [等牵引车 {b['vehicle_wait']:.0f}s]"
        print(f"    批次{b['batch_id']}: 车#{b['vehicle_id']} 拖{b['plane_count']}架 "
              f"→ {b['apron']} via {b['route']}, "
              f"出发{fmt_time(b['depart_time'])}, 到达{fmt_time(b['arrive_time'])}, "
              f"返回{fmt_time(b['return_time'])} ({b['tow_distance_m']:.0f}m, "
              f"单程{b['travel_time']:.0f}s){wait_tag}")

    svc_cfg = config.get("crew", {})
    total_crew = svc_cfg.get("total_crew", 50)
    crew_per = svc_cfg.get("crew_per_plane", 3)
    transfer = svc_cfg.get("transfer_time", 300)
    max_concurrent = total_crew // crew_per
    print(f"\n  保障人员: {total_crew}人, 每架需{crew_per}人, "
          f"同时最多保障{max_concurrent}架, 转移时间{transfer}s, "
          f"{'24小时无休' if svc_cfg.get('always_on', True) else '有休息'}")

    print(f"\n  飞机保障时间线示例(前12架):")
    print(f"    {lpad('ID',3)} {lpad('到停车位',10)} {lpad('排队等',7)} {lpad('保障开始',10)} {lpad('保障结束',10)} {lpad('就绪',10)}")
    for p in result_a["planes"][:12]:
        if p.apron_name:
            print(f"    {p.id:>3} {fmt_time(p.arrive_slot_time):>10} "
                  f"{p.service_queue_wait:>6.0f}s {fmt_time(p.service_start_time):>10} "
                  f"{fmt_time(p.service_end_time):>10} {fmt_time(p.ready_time):>10}")

    print(f"\n  停机坪使用:")
    for name, count in result_a["apron_usage"].items():
        print(f"    {name}: {count} 架")

    placed = [p for p in result_a["planes"] if p.apron_name]
    print(f"\n  成功摆放: {len(placed)} / {len(result_a['planes'])} 架")
    if placed:
        print(f"  首批就绪时刻: {fmt_time(min(p.ready_time for p in placed))}")
        print(f"  末批就绪时刻: {fmt_time(max(p.ready_time for p in placed))}")

    print("\n" + "-" * 70)
    print("  模块B:起飞调度")
    print("-" * 70)

    print(f"  跑道拆分: {result_b['total_runway_lanes']} 条跑道")
    used_lanes = [rw for rw in module_b.runway_lanes if rw["takeoff_count"] > 0]
    print(f"  实际使用: {len(used_lanes)} 条")
    print(f"    使用明细:")
    for rw in used_lanes:
        print(f"      {rw['id']}: 起飞 {rw['takeoff_count']} 架")

    print(f"\n  === 结果 ===")
    print(f"  可调度飞机: {result_b['total_possible']} 架")
    print(f"  成功起飞:   {result_b['departed_count']} 架")
    print(f"  总等待时间: {result_b['total_wait_time']:.0f} 秒")
    print(f"  平均等待:   {result_b['avg_wait_time']:.1f} 秒/架")

    out_dir = ROOT / args.output
    out_dir.mkdir(parents=True, exist_ok=True)

    # 构建每架飞机的时间线事件表
    def build_timeline(p):
        sim_end = scenario.duration_sec

        def add_event(events, state, start, end, description):
            """添加事件，自动截断到仿真结束时刻并跳过无效区间。"""
            start = max(0.0, min(start, sim_end))
            end = max(0.0, min(end, sim_end))
            if end <= start:
                return
            events.append({
                "state": state,
                "start": start,
                "end": end,
                "description": description,
            })

        events = []
        if not p.apron_name:
            add_event(events, "hangar_wait", 0.0, sim_end, "在机库等待，未出库")
            return events

        # 机库等待 -> 出库
        add_event(events, "hangar_wait", 0.0, p.depart_time, "在机库等待出库")
        # 牵引车拖运
        add_event(events, "tow_outbound", p.depart_time, p.arrive_apron_time, f"牵引车拖往 {p.apron_name}")
        # 自行滑入停机位
        add_event(events, "apron_taxi", p.arrive_apron_time, p.arrive_slot_time, f"在 {p.apron_name} 内滑入停机位")
        # 等待保障人员
        add_event(events, "service_queue", p.arrive_slot_time, p.service_start_time, "等待保障人员")
        # 保障作业
        add_event(events, "service", p.service_start_time, p.service_end_time, "停机坪保障作业")
        # 保障完成后
        if p.departed:
            add_event(events, "ready_wait_takeoff", p.service_end_time, p.takeoff_time, "保障完成，等待/滑向跑道起飞")
            add_event(events, "takeoff", p.takeoff_time, p.takeoff_time + p.spec.runway_occupancy, f"在跑道 {p.runway_id} 起飞")
        else:
            add_event(events, "ready", p.service_end_time, sim_end, "保障完成，等待起飞调度（未在窗口内起飞）")
        return events

    # 单独输出模块A结果
    module_a_data = {
        "scenario": scenario.name,
        "config": {
            "allocation": config["module_a"]["allocation_strategy"],
            "placement": config["module_a"]["placement_strategy"],
        },
        "summary": {
            "total_planes": len(result_a["planes"]),
            "placed": len(placed),
            "first_ready_time": fmt_time(min(p.ready_time for p in placed)) if placed else None,
            "last_ready_time": fmt_time(max(p.ready_time for p in placed)) if placed else None,
            "total_batches": len(result_a["batches"]),
        },
        "apron_usage": result_a["apron_usage"],
        "batches": [{
            "batch_id": b["batch_id"],
            "apron": b["apron"],
            "route": b["route"],
            "vehicle_id": b["vehicle_id"],
            "plane_count": b["plane_count"],
            "depart_time": fmt_time(b["depart_time"]),
            "arrive_time": fmt_time(b["arrive_time"]),
            "return_time": fmt_time(b["return_time"]),
            "tow_distance_m": round(b["tow_distance_m"], 1),
            "travel_time_sec": round(b["travel_time"], 1),
            "safety_wait_sec": round(b["safety_wait"], 1),
            "vehicle_wait_sec": round(b["vehicle_wait"], 1),
        } for b in result_a["batches"]],
        "planes": [{
            "id": p.id,
            "type": p.aircraft_type,
            "apron": p.apron_name,
            "slot": [round(p.slot_x, 1), round(p.slot_y, 1)] if p.apron_name else None,
            "row": p.slot_row,
            "col": p.slot_col,
            "orient": p.orient if p.apron_name else None,
            "depart_time": fmt_time(p.depart_time) if p.apron_name else None,
            "arrive_apron_time": fmt_time(p.arrive_apron_time) if p.apron_name else None,
            "arrive_slot_time": fmt_time(p.arrive_slot_time) if p.arrive_slot_time > 0 else None,
            "service_queue_wait_sec": round(p.service_queue_wait, 1) if p.apron_name else None,
            "service_start_time": fmt_time(p.service_start_time) if p.service_start_time > 0 else None,
            "service_end_time": fmt_time(p.service_end_time) if p.service_end_time > 0 else None,
            "ready_time": fmt_time(p.ready_time) if p.ready_time > 0 else None,
            "timeline": [
                {
                    "state": e["state"],
                    "start_time": fmt_time(e["start"]),
                    "end_time": fmt_time(e["end"]),
                    "duration_sec": round(e["end"] - e["start"], 1),
                    "description": e["description"],
                }
                for e in build_timeline(p)
            ],
        } for p in result_a["planes"]],
    }
    module_a_path = out_dir / "module_a_result.json"
    module_a_path.write_text(json.dumps(module_a_data, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n  模块A结果已保存: {module_a_path}")

    # 输出时间线 CSV 表格
    timeline_title = f"# {fmt_time(0.0)} - {fmt_time(scenario.duration_sec)} 机场飞机调度模块A时间线（每架飞机各时刻状态）"
    timeline_csv_lines = [timeline_title, "plane_id,type,apron,state,start_time,end_time,duration_sec,description"]
    for p in result_a["planes"]:
        for e in build_timeline(p):
            timeline_csv_lines.append(",".join([
                str(p.id),
                p.aircraft_type,
                p.apron_name or "",
                e["state"],
                fmt_time(e["start"]),
                fmt_time(e["end"]),
                f"{e['end'] - e['start']:.1f}",
                f'"{e["description"]}"',
            ]))
    timeline_csv_path = out_dir / "module_a_timeline.csv"
    timeline_csv_path.write_text("\n".join(timeline_csv_lines), encoding="utf-8")
    print(f"  模块A时间线表格已保存: {timeline_csv_path}")

    schedule_data = {
        "scenario": scenario.name,
        "sim_duration_sec": scenario.duration_sec,
        "config": {
            "allocation": config["module_a"]["allocation_strategy"],
            "placement": config["module_a"]["placement_strategy"],
            "split": config["module_b"]["runway_split_strategy"],
            "scheduling": config["module_b"]["scheduling_strategy"],
        },
        "summary": {
            "total_planes": len(result_a["planes"]),
            "placed": len(placed),
            "departed": result_b["departed_count"],
            "total_wait_sec": round(result_b["total_wait_time"], 1),
            "avg_wait_sec": round(result_b["avg_wait_time"], 1),
            "runway_lanes": result_b["total_runway_lanes"],
        },
        "batches": [{
            "batch_id": b["batch_id"],
            "apron": b["apron"],
            "route": b["route"],
            "vehicle_id": b["vehicle_id"],
            "plane_count": b["plane_count"],
            "depart_time": fmt_time(b["depart_time"]),
            "arrive_time": fmt_time(b["arrive_time"]),
            "return_time": fmt_time(b["return_time"]),
            "tow_distance_m": round(b["tow_distance_m"], 1),
            "travel_time_sec": round(b["travel_time"], 1),
            "safety_wait_sec": round(b["safety_wait"], 1),
            "vehicle_wait_sec": round(b["vehicle_wait"], 1),
        } for b in result_a["batches"]],
        "apron_usage": result_a["apron_usage"],
        "runway_lanes": [{
            "id": rw["id"],
            "takeoff_count": rw["takeoff_count"],
            "center_xy": rw.get("center_xy"),
        } for rw in module_b.runway_lanes],
        "planes": [{
            "id": p.id,
            "type": p.aircraft_type,
            "apron": p.apron_name,
            "slot": [round(p.slot_x, 1), round(p.slot_y, 1)] if p.apron_name else None,
            "row": p.slot_row, "col": p.slot_col,
            "depart_time": fmt_time(p.depart_time) if p.apron_name else None,
            "arrive_slot_time": fmt_time(p.arrive_slot_time) if p.arrive_slot_time > 0 else None,
            "service_queue_wait_sec": round(p.service_queue_wait, 1) if p.apron_name else None,
            "service_start_time": fmt_time(p.service_start_time) if p.service_start_time > 0 else None,
            "service_end_time": fmt_time(p.service_end_time) if p.service_end_time > 0 else None,
            "ready_time": fmt_time(p.ready_time) if p.ready_time > 0 else None,
            "takeoff_time": fmt_time(p.takeoff_time) if p.departed else None,
            "runway": p.runway_id if p.departed else None,
            "channel": p.channel_name if p.departed else None,
            "wait_sec": round(p.wait_time, 1) if p.departed else None,
            "departed": p.departed,
        } for p in result_a["planes"]],
    }

    json_path = out_dir / "schedule.json"
    json_path.write_text(json.dumps(schedule_data, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n  调度方案已保存: {json_path}")

    csv_lines = [
        "plane_id,type,apron,slot_x,slot_y,row,col,"
        "depart_time,arrive_slot_time,service_start_time,service_end_time,ready_time,"
        "channel_entry_time,channel_exit_time,channel_taxi_time,channel_taxi_dist,"
        "arrive_runway_time,runway_wait_time,takeoff_time,takeoff_duration,"
        "runway,channel,apron_taxi_time,apron_taxi_dist,wait_sec,departed"
    ]
    for p in result_a["planes"]:
        csv_lines.append(",".join([
            str(p.id), p.aircraft_type, p.apron_name or "",
            f"{p.slot_x:.1f}", f"{p.slot_y:.1f}",
            str(p.slot_row), str(p.slot_col),
            fmt_time(p.depart_time) if p.apron_name else "",
            fmt_time(p.arrive_slot_time) if p.arrive_slot_time > 0 else "",
            fmt_time(p.service_start_time) if p.service_start_time > 0 else "",
            fmt_time(p.service_end_time) if p.service_end_time > 0 else "",
            fmt_time(p.ready_time) if p.ready_time > 0 else "",
            fmt_time(p.channel_entry_time) if p.departed else "",
            fmt_time(p.channel_exit_time) if p.departed else "",
            f"{p.channel_taxi_time:.1f}" if p.departed else "",
            f"{p.channel_taxi_dist:.1f}" if p.departed else "",
            fmt_time(p.arrive_runway_time) if p.departed else "",
            f"{p.runway_wait_time:.1f}" if p.departed else "",
            fmt_time(p.takeoff_time) if p.departed else "",
            f"{p.spec.runway_occupancy:.1f}" if p.departed else "",
            p.runway_id or "", p.channel_name or "",
            f"{p.apron_taxi_time:.1f}" if p.apron_name else "",
            f"{p.apron_taxi_dist:.1f}" if p.apron_name else "",
            f"{p.wait_time:.1f}" if p.departed else "",
            str(p.departed),
        ]))
    csv_path = out_dir / "schedule.csv"
    csv_path.write_text("\n".join(csv_lines), encoding="utf-8")
    print(f"  CSV明细已保存:   {csv_path}")

    xml_path = out_dir / "schedule_tasks.xml"
    xml_info = export_from_planes(
        result_a["planes"],
        scenario,
        xml_path,
        hangar=args.hangar,
        task_delay=args.task_delay,
    )
    print(f"  想定任务 XML:    {xml_path}")
    print(
        f"    路径点 {xml_info['waypoints']} | 实体 {xml_info['entities']} | "
        f"Dispatch 批次 {xml_info['dispatch_groups']} | 任务 {xml_info['total_tasks']}"
    )

    print("\n" + "=" * 70)
    print(f"  调度完成! 在 {scenario.duration_sec/60:.0f} 分钟内起飞 "
          f"{result_b['departed_count']} / {len(result_a['planes'])} 架飞机")
    print("=" * 70)


if __name__ == "__main__":
    main()
