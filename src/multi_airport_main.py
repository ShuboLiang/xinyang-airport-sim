#!/usr/bin/env python3
"""多机场往返调度算法 CLI。

用法示例:
  # 默认:EventDriven 单机场调度 + 台湾作为目标点 + 1 小时滞空
  python src/multi_airport_main.py \\
      --airports data/AirportSim2.xml data/AirportSim2.xml data/AirportSim2.xml

  # 自定义目标点(经纬度)、滞空时长、巡航速度
  python src/multi_airport_main.py \\
      --airports data/AirportSim2.xml data/AirportSim2.xml \\
      --target 24.0,121.0 \\
      --loiter_sec 1800 \\
      --cruise_speed_mps 250

  # 用算法2(OR-Tools)做各机场的起飞调度
  python src/multi_airport_main.py \\
      --airports data/AirportSim2.xml data/AirportSim2.xml \\
      --single_mode opt --opt_time_limit 30

  # 通过配置文件
  python src/multi_airport_main.py \\
      --airports data/AirportSim2.xml data/AirportSim2.xml \\
      --multi_config config/multi_airport_config.toml
"""
import argparse
import json
import math
import sys
from pathlib import Path
from datetime import datetime, timedelta

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.csim_export import export_from_planes
from airport_sim.multi_airport import (
    MultiAirportScheduler,
    load_multi_airport_config,
    build_scheduler_from_config,
    haversine_m,
)


def load_aircraft_specs(path):
    import tomllib
    from airport_sim.models import AircraftSpec
    raw = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    specs = {}
    for name, d in raw.items():
        specs[name] = AircraftSpec(
            name=d["name"], length=d["length"], width=d["width"],
            service_time=d["service_time"], takeoff_interval=d["takeoff_interval"],
            runway_occupancy=d["runway_occupancy"], taxi_speed=d["taxi_speed"],
            takeoff_roll_distance=d["takeoff_roll_distance"],
            description=d.get("description", ""),
        )
    return specs


BASE_DT = datetime(2026, 6, 27, 15, 0, 0)


def fmt_time(seconds):
    if seconds is None:
        return "-"
    return (BASE_DT + timedelta(seconds=seconds)).strftime("%H:%M:%S")


def main():
    parser = argparse.ArgumentParser(description="多机场往返调度算法")
    parser.add_argument("--airports", nargs="+", required=True,
                        help="各机场想定文件路径(可重复同一份文件)")
    parser.add_argument("--specs", default="config/aircraft_specs.toml")
    parser.add_argument("--sim_config", default="config/sim_config.toml")
    parser.add_argument("--multi_config", default=None,
                        help="multi_airport_config.toml 路径(可覆盖目标点、滞空时长等)")
    parser.add_argument("--target", default=None,
                        help="目标点 '纬度,经度',例如 24.0,121.0(台湾附近)")
    parser.add_argument("--loiter_sec", type=float, default=None,
                        help="在目标点滞空时长(秒),例如 1800(30 分钟)、3600(1 小时)")
    parser.add_argument("--cruise_speed_mps", type=float, default=None,
                        help="巡航速度(m/s),默认 250(≈900 km/h)")
    parser.add_argument("--landing_interval_sec", type=float, default=None,
                        help="着陆间隔(秒),None=按机型 takeoff_interval")
    parser.add_argument("--park_after_landing_sec", type=float, default=None,
                        help="落地后占停机位时长(秒);None=长期占用(返航后不再起飞);"
                             "0=立即释放")
    parser.add_argument("--no_apron_capacity", action="store_true",
                        help="忽略各机场停机坪容量约束(只受跑道着陆间隔约束)")
    parser.add_argument("--single_mode", default=None,
                        choices=["event_driven", "opt"],
                        help="单机场调度模式")
    parser.add_argument("--opt_time_limit", type=float, default=None,
                        help="算法2 求解时限(秒)")
    parser.add_argument("--output", default="output/multi_airport")
    parser.add_argument(
        "--hangar", default=None,
        help="Dispatch 执行体名称,默认「飞机机库 1」",
    )
    parser.add_argument(
        "--task-delay", type=int, default=3,
        help="除 Dispatch 外的任务统一延后秒数 (默认 3)",
    )
    args = parser.parse_args()

    specs = load_aircraft_specs(ROOT / args.specs)
    sim_config = tomllib_load(ROOT / args.sim_config)

    if args.multi_config:
        multi_cfg = load_multi_airport_config(ROOT / args.multi_config)
        # 共用 sim_config 的 module_a / module_b / tractor / crew
        merged = {**sim_config, **multi_cfg}
        sched = build_scheduler_from_config(merged, specs, [
            ROOT / p for p in args.airports])
    else:
        sched = MultiAirportScheduler(
            airport_xml_paths=[ROOT / p for p in args.airports],
            target_latlon=(24.0, 121.0) if args.target is None
            else tuple(float(x) for x in args.target.split(",")),
            specs=specs,
            config=sim_config,
            loiter_sec=3600.0 if args.loiter_sec is None else args.loiter_sec,
            cruise_speed_mps=250.0 if args.cruise_speed_mps is None
            else args.cruise_speed_mps,
            landing_interval_sec=args.landing_interval_sec,
            park_after_landing_sec=args.park_after_landing_sec,
            respect_apron_capacity=not args.no_apron_capacity,
            single_airport_mode="event_driven" if args.single_mode is None
            else args.single_mode,
            opt_time_limit_sec=args.opt_time_limit,
        )

    print("=" * 70)
    print("  多机场往返调度算法")
    print("=" * 70)
    print(f"  机场数: {len(sched.airports)}")
    print(f"  目标点: {sched.target_latlon[0]:.4f}°N, {sched.target_latlon[1]:.4f}°E")
    print(f"  滞空时长: {sched.loiter_sec:.0f} 秒 ({sched.loiter_sec/60:.1f} 分钟)")
    print(f"  巡航速度: {sched.cruise_speed_mps:.0f} m/s "
          f"(≈{sched.cruise_speed_mps*3.6:.0f} km/h)")
    print(f"  单机场调度模式: {sched.single_airport_mode}")
    print(f"  停机坪容量约束: {'启用' if sched.respect_apron_capacity else '关闭'}")
    if math.isinf(sched.park_after_landing_sec):
        print(f"  落地后占位时长: 长期占用(返航后不再起飞)")
    else:
        print(f"  落地后占位时长: {sched.park_after_landing_sec:.0f} 秒")
    print("-" * 70)
    for ap in sched.airports:
        dist = haversine_m(ap.centroid_latlon, sched.target_latlon)
        print(f"  机场 {ap.index} [{ap.name}] "
              f"centroid=({ap.centroid_latlon[0]:.4f},{ap.centroid_latlon[1]:.4f}) "
              f"→ 目标 {dist/1000:.0f} km "
              f"(单程 {dist/sched.cruise_speed_mps/60:.0f} 分钟) "
              f"停机位 {ap.apron_capacity} 个, 跑道 {len(ap.runway_lanes)} 条")

    airports, plans, summary = sched.run()

    print("\n" + "-" * 70)
    print("  阶段1:各机场起飞调度结果")
    print("-" * 70)
    for ap in airports:
        rb = ap.result_b
        print(f"  机场 {ap.index} [{ap.name}]: "
              f"起飞 {rb.get('departed_count', 0)} 架 "
              f"(跑道 {len(ap.runway_lanes)} 条), "
              f"平均等待 {rb.get('avg_wait_time', 0):.1f} 秒/架")

    print("\n" + "-" * 70)
    print("  阶段2:返航调度结果")
    print("-" * 70)
    print(f"  完成往返的飞机数: {summary.get('total_round_trips', 0)}")
    print(f"  未返航(无可停机位/无跑道接收)飞机数: {summary.get('unreturned_count', 0)}")
    if summary.get("total_round_trips", 0) > 0:
        print(f"  首架起飞时刻: {fmt_time(summary['first_takeoff_time_sec'])}")
        print(f"  末架落地时刻: {fmt_time(summary['last_landing_time_sec'])}")
        print(f"  Makespan: {summary['makespan_sec']/3600:.2f} 小时")
        print(f"  平均单架往返: {summary['avg_round_trip_sec']/3600:.2f} 小时")
        print(f"  着陆等待合计: {summary['total_landing_wait_sec']:.0f} 秒, "
              f"平均 {summary['avg_landing_wait_sec']:.1f} 秒/架")

    print("\n  各机场使用情况:")
    for ap_info in summary.get("per_airport", []):
        print(f"    机场 {ap_info['index']} [{ap_info['name']}]: "
              f"起飞 {ap_info['launched_from_here']} 架 → "
              f"返航到本机场 {ap_info['returned_to_here']} 架 "
              f"(跑道 {ap_info['runway_lanes']} 条, "
              f"停机位 {ap_info.get('apron_capacity','?')} 个, "
              f"同时停机峰值 {ap_info.get('park_peak','?')} 架, "
              f"距目标 {ap_info['distance_to_target_m']/1000:.0f} km)")

    print("\n  各飞机往返调度示例(前15架):")
    print(f"    {'ID':<8} {'机型':<14} {'起飞':<8} {'飞抵目标':<8} "
          f"{'离目标':<8} {'返航机场':<6} {'落地':<8} {'往返时长'}")
    for pl in plans[:15]:
        print(f"    {pl.global_id:<8} {pl.aircraft_type:<14} "
              f"{fmt_time(pl.takeoff_time):<8} "
              f"{fmt_time(pl.arrive_target_time):<8} "
              f"{fmt_time(pl.depart_target_time):<8} "
              f"{pl.return_airport:<6} "
              f"{fmt_time(pl.arrive_return_time):<8} "
              f"{pl.total_round_trip_sec/3600:.2f}h")

    out_dir = ROOT / args.output
    out_dir.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------
    # 每个机场的完整起飞调度方案(同 main.py 单机场输出格式)
    # ------------------------------------------------------------------
    print("\n" + "-" * 70)
    print("  保存各机场起飞调度方案")
    print("-" * 70)

    # 飞机本机场起飞时刻 → 该机返航方案(便于把返航信息也写回本场方案)
    plans_by_home = {}
    for pl in plans:
        plans_by_home.setdefault(pl.home_airport, {})[pl.global_id] = pl

    airport_dirs = []
    for ap in airports:
        ap_dir = out_dir / f"airport_{ap.index}"
        ap_dir.mkdir(parents=True, exist_ok=True)
        airport_dirs.append(ap_dir)

        sim_end = ap.scenario.duration_sec
        rt_b = ap.result_b
        rt_a = ap.result_a

        # —— 时间线构建(复用 main.py 的事件分段逻辑) ——
        def build_timeline(p):
            def add_event(events, state, start, end, desc):
                start = max(0.0, min(start, sim_end))
                end = max(0.0, min(end, sim_end))
                if end <= start:
                    return
                events.append({
                    "state": state, "start": start, "end": end,
                    "description": desc,
                })
            events = []
            if not p.apron_name:
                add_event(events, "hangar_wait", 0.0, sim_end, "在机库等待,未出库")
                return events
            add_event(events, "hangar_wait", 0.0, p.depart_time, "在机库等待出库")
            add_event(events, "tow_outbound", p.depart_time, p.arrive_apron_time,
                      f"牵引车拖往 {p.apron_name}")
            add_event(events, "apron_taxi", p.arrive_apron_time, p.arrive_slot_time,
                      f"在 {p.apron_name} 内滑入停机位")
            add_event(events, "service_queue", p.arrive_slot_time,
                      p.service_start_time, "等待保障人员")
            add_event(events, "service", p.service_start_time, p.service_end_time,
                      "停机坪保障作业")
            if p.departed:
                add_event(events, "ready_wait_takeoff", p.service_end_time,
                          p.takeoff_time, "保障完成,等待/滑向跑道起飞")
                add_event(events, "takeoff", p.takeoff_time,
                          p.takeoff_time + p.spec.runway_occupancy,
                          f"在跑道 {p.runway_id} 起飞")
            else:
                add_event(events, "ready", p.service_end_time, sim_end,
                          "保障完成,等待起飞调度(未在窗口内起飞)")
            return events

        placed = [p for p in rt_a["planes"] if p.apron_name]
        departed = [p for p in rt_a["planes"] if p.departed]

        airport_data = {
            "airport_index": ap.index,
            "airport_name": ap.name,
            "xml_path": str(ap.xml_path),
            "centroid_latlon": list(ap.centroid_latlon),
            "scenario": ap.scenario.name,
            "scenario_start_time": ap.scenario.start_time,
            "scenario_end_time": ap.scenario.end_time,
            "sim_duration_sec": ap.scenario.duration_sec,
            "config": {
                "allocation": sim_config.get("module_a", {}).get(
                    "allocation_strategy"),
                "placement": sim_config.get("module_a", {}).get(
                    "placement_strategy"),
                "split": sim_config.get("module_b", {}).get(
                    "runway_split_strategy"),
                "scheduling": sim_config.get("module_b", {}).get(
                    "scheduling_strategy"),
            },
            "summary": {
                "total_planes": len(rt_a["planes"]),
                "placed": len(placed),
                "departed": rt_b.get("departed_count", 0),
                "first_ready_time": fmt_time(min(p.ready_time for p in placed))
                    if placed else None,
                "last_ready_time": fmt_time(max(p.ready_time for p in placed))
                    if placed else None,
                "total_batches": len(rt_a.get("batches", [])),
                "total_wait_sec": round(rt_b.get("total_wait_time", 0.0), 1),
                "avg_wait_sec": round(rt_b.get("avg_wait_time", 0.0), 1),
                "runway_lanes": rt_b.get("total_runway_lanes",
                                          len(ap.runway_lanes)),
                "apron_capacity": ap.apron_capacity,
            },
            "apron_usage": rt_a.get("apron_usage", {}),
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
            } for b in rt_a.get("batches", [])],
            "runway_lanes": [{
                "id": rw["id"],
                "takeoff_count": rw["takeoff_count"],
                "center_xy": rw.get("center_xy"),
            } for rw in ap.runway_lanes],
            "planes": [],
        }

        # 关联到返航方案(如有)
        rt_map = plans_by_home.get(ap.index, {})
        for p in rt_a["planes"]:
            gid = f"A{ap.index}-{p.id}"
            rt = rt_map.get(gid)
            airport_data["planes"].append({
                "id": p.id,
                "global_id": gid,
                "type": p.aircraft_type,
                "apron": p.apron_name,
                "slot": [round(p.slot_x, 1), round(p.slot_y, 1)]
                        if p.apron_name else None,
                "row": p.slot_row, "col": p.slot_col,
                "depart_time": fmt_time(p.depart_time) if p.apron_name else None,
                "arrive_slot_time": fmt_time(p.arrive_slot_time)
                    if p.arrive_slot_time > 0 else None,
                "service_start_time": fmt_time(p.service_start_time)
                    if p.service_start_time > 0 else None,
                "service_end_time": fmt_time(p.service_end_time)
                    if p.service_end_time > 0 else None,
                "ready_time": fmt_time(p.ready_time)
                    if p.ready_time > 0 else None,
                "takeoff_time": fmt_time(p.takeoff_time) if p.departed else None,
                "takeoff_time_sec": p.takeoff_time if p.departed else None,
                "runway": p.runway_id if p.departed else None,
                "channel": p.channel_name if p.departed else None,
                "wait_sec": round(p.wait_time, 1) if p.departed else None,
                "departed": p.departed,
                # 关联多机场返航阶段信息
                "round_trip": ({
                    "arrive_target_time": fmt_time(rt.arrive_target_time),
                    "loiter_sec": rt.loiter_sec,
                    "depart_target_time": fmt_time(rt.depart_target_time),
                    "return_airport": rt.return_airport,
                    "return_airport_name": rt.return_airport_name,
                    "arrive_return_time": fmt_time(rt.arrive_return_time),
                    "landing_runway": rt.landing_runway,
                    "total_round_trip_sec": round(rt.total_round_trip_sec, 1),
                    "landing_wait_sec": round(rt.landing_wait_sec, 1),
                } if rt else None),
                "timeline": [{
                    "state": ev["state"],
                    "start_time": fmt_time(ev["start"]),
                    "end_time": fmt_time(ev["end"]),
                    "duration_sec": round(ev["end"] - ev["start"], 1),
                    "description": ev["description"],
                } for ev in build_timeline(p)],
            })

        ap_json = ap_dir / "airport_schedule.json"
        ap_json.write_text(json.dumps(airport_data, ensure_ascii=False, indent=2),
                           encoding="utf-8")

        # 各机场时间线 CSV(同 main.py 的 module_a_timeline.csv 格式)
        timeline_lines = [
            f"# 机场 {ap.index} {fmt_time(0)} - {fmt_time(sim_end)} "
            f"起飞调度时间线",
            "plane_id,type,apron,state,start_time,end_time,duration_sec,description",
        ]
        for p in rt_a["planes"]:
            for ev in build_timeline(p):
                timeline_lines.append(",".join([
                    str(p.id), p.aircraft_type, p.apron_name or "",
                    ev["state"], fmt_time(ev["start"]), fmt_time(ev["end"]),
                    f"{ev['end']-ev['start']:.1f}",
                    f'"{ev["description"]}"',
                ]))
        ap_timeline = ap_dir / "airport_timeline.csv"
        ap_timeline.write_text("\n".join(timeline_lines), encoding="utf-8")

        # 各机场单机调度明细 CSV(同 main.py 的 schedule.csv 格式)
        csv_lines = [
            "plane_id,global_id,type,apron,slot_x,slot_y,row,col,"
            "depart_time,arrive_slot_time,service_start_time,service_end_time,"
            "ready_time,channel_entry_time,channel_exit_time,channel_taxi_time,"
            "channel_taxi_dist,arrive_runway_time,runway_wait_time,takeoff_time,"
            "takeoff_duration,runway,channel,apron_taxi_time,apron_taxi_dist,"
            "wait_sec,departed,arrive_target_time,depart_target_time,"
            "return_airport,arrive_return_time,landing_runway,total_round_trip_sec"
        ]
        for p in rt_a["planes"]:
            gid = f"A{ap.index}-{p.id}"
            rt = rt_map.get(gid)
            csv_lines.append(",".join([
                str(p.id), gid, p.aircraft_type, p.apron_name or "",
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
                fmt_time(rt.arrive_target_time) if rt else "",
                fmt_time(rt.depart_target_time) if rt else "",
                str(rt.return_airport) if rt else "",
                fmt_time(rt.arrive_return_time) if rt else "",
                rt.landing_runway or "" if rt else "",
                f"{rt.total_round_trip_sec:.1f}" if rt else "",
            ]))
        ap_csv = ap_dir / "airport_schedule.csv"
        ap_csv.write_text("\n".join(csv_lines), encoding="utf-8")

        ap_xml = ap_dir / "schedule_tasks.xml"
        xml_info = export_from_planes(
            rt_a["planes"],
            ap.scenario,
            ap_xml,
            hangar=args.hangar,
            task_delay=args.task_delay,
        )

        print(f"    机场 {ap.index} [{ap.name}]: "
              f"{airport_data['summary']['departed']} 架起飞, "
              f"batch={len(airport_data['batches'])}, "
              f"runway={len(ap.runway_lanes)} 条, "
              f"停机位={ap.apron_capacity}")
        print(f"      → {ap_json}")
        print(f"      → {ap_csv}")
        print(f"      → {ap_timeline}")
        print(f"      → {ap_xml} "
              f"(路径点 {xml_info['waypoints']}, "
              f"Dispatch {xml_info['dispatch_groups']}, "
              f"任务 {xml_info['total_tasks']})")

    full_data = {
        "target_latlon": list(sched.target_latlon),
        "loiter_sec": sched.loiter_sec,
        "cruise_speed_mps": sched.cruise_speed_mps,
        "single_airport_mode": sched.single_airport_mode,
        "airports": [{
            "index": ap.index,
            "name": ap.name,
            "xml_path": str(ap.xml_path),
            "centroid_latlon": list(ap.centroid_latlon),
            "distance_to_target_m": haversine_m(
                ap.centroid_latlon, sched.target_latlon),
            "takeoff_count": ap.result_b.get("departed_count", 0),
            "runway_lanes": len(ap.runway_lanes),
            "returned_to_here": sum(
                1 for pl in plans if pl.return_airport == ap.index),
        } for ap in airports],
        "summary": summary,
        "plans": [{
            "global_id": pl.global_id,
            "home_airport": pl.home_airport,
            "aircraft_type": pl.aircraft_type,
            "takeoff_time": pl.takeoff_time,
            "takeoff_runway": pl.takeoff_runway,
            "flight_to_target_sec": pl.flight_to_target_sec,
            "arrive_target_time": pl.arrive_target_time,
            "loiter_sec": pl.loiter_sec,
            "depart_target_time": pl.depart_target_time,
            "return_airport": pl.return_airport,
            "return_airport_name": pl.return_airport_name,
            "flight_from_target_sec": pl.flight_from_target_sec,
            "arrive_return_time": pl.arrive_return_time,
            "landing_runway": pl.landing_runway,
            "total_round_trip_sec": pl.total_round_trip_sec,
            "landing_wait_sec": pl.landing_wait_sec,
        } for pl in plans],
    }
    json_path = out_dir / "multi_airport_plan.json"
    json_path.write_text(json.dumps(full_data, ensure_ascii=False, indent=2),
                         encoding="utf-8")
    print(f"\n  完整方案已保存: {json_path}")

    csv_lines = [
        "global_id,home_airport,aircraft_type,takeoff_time,takeoff_runway,"
        "flight_to_target_sec,arrive_target_time,loiter_sec,depart_target_time,"
        "return_airport,return_airport_name,flight_from_target_sec,"
        "arrive_return_time,landing_runway,total_round_trip_sec,landing_wait_sec"
    ]
    for pl in plans:
        csv_lines.append(",".join([
            pl.global_id, str(pl.home_airport), pl.aircraft_type,
            f"{pl.takeoff_time:.1f}", pl.takeoff_runway or "",
            f"{pl.flight_to_target_sec:.1f}",
            f"{pl.arrive_target_time:.1f}", f"{pl.loiter_sec:.0f}",
            f"{pl.depart_target_time:.1f}",
            str(pl.return_airport), pl.return_airport_name,
            f"{pl.flight_from_target_sec:.1f}",
            f"{pl.arrive_return_time:.1f}", pl.landing_runway or "",
            f"{pl.total_round_trip_sec:.1f}",
            f"{pl.landing_wait_sec:.1f}",
        ]))
    csv_path = out_dir / "multi_airport_plan.csv"
    csv_path.write_text("\n".join(csv_lines), encoding="utf-8")
    print(f"  明细 CSV:        {csv_path}")

    print("\n" + "=" * 70)
    print(f"  多机场调度完成! 共 {summary.get('total_round_trips', 0)} 架完成往返, "
          f"makespan {summary.get('makespan_sec', 0)/3600:.2f} 小时")
    print("=" * 70)


def tomllib_load(path):
    import tomllib
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()