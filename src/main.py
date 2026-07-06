#!/usr/bin/env python3
"""机场飞机调度系统入口脚本。

串联模块A(停机坪分配与摆放)和模块B(起飞调度),
输出完整调度方案和统计报告。

用法:
  python src/main.py
  python src/main.py --allocation balanced --placement row_first
  python src/main.py --scheduling earliest_ready_first
"""
import argparse
import json
import sys
from pathlib import Path
from datetime import datetime, timedelta

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim.module_a import ModuleA
from airport_sim.module_b import ModuleB


def load_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def load_aircraft_specs(path):
    raw = load_json(path)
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


def main():
    parser = argparse.ArgumentParser(description="机场飞机调度系统")
    parser.add_argument("--xml", default="data/AirportSim2.xml")
    parser.add_argument("--specs", default="config/aircraft_specs.json")
    parser.add_argument("--config", default="config/sim_config.json")
    parser.add_argument("--allocation", default=None, choices=["balanced", "nearest", "capacity_first"])
    parser.add_argument("--placement", default=None, choices=["row_first", "compact"])
    parser.add_argument("--scheduling", default=None, choices=["earliest_ready_first", "priority_based"])
    parser.add_argument("--split", default=None, choices=["greedy_maximize", "conservative"])
    parser.add_argument("--output", default="output/schedules")
    args = parser.parse_args()

    xml_path = ROOT / args.xml
    specs = load_aircraft_specs(ROOT / args.specs)
    config = load_json(ROOT / args.config)

    if args.allocation:
        config["module_a"]["allocation_strategy"] = args.allocation
    if args.placement:
        config["module_a"]["placement_strategy"] = args.placement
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

    module_a = ModuleA(scenario, specs, config)
    result_a = module_a.run()

    print(f"  路线匹配:")
    for apron_name, route in module_a.apron_routes.items():
        print(f"    {apron_name} ← {route['name']} (路径长度 {route['length']:.0f}m)")

    tow_cfg = config["tow_vehicle"]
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

    svc_cfg = config.get("service", {})
    total_crew = svc_cfg.get("total_crew", 50)
    crew_per = svc_cfg.get("crew_per_plane", 3)
    transfer = svc_cfg.get("transfer_time", 300)
    max_concurrent = total_crew // crew_per
    print(f"\n  保障人员: {total_crew}人, 每架需{crew_per}人, "
          f"同时最多保障{max_concurrent}架, 转移时间{transfer}s, "
          f"{'24小时无休' if svc_cfg.get('always_on', True) else '有休息'}")

    print(f"\n  飞机保障时间线示例(前12架):")
    print(f"    {'ID':>3} {'到停车位':>10} {'排队等':>7} {'保障开始':>10} {'保障结束':>10} {'就绪':>10}")
    for p in result_a["planes"][:12]:
        if p.apron_name:
            print(f"    {p.id:>3} {fmt_time(p.arrive_slot_time):>10} "
                  f"{p.service_queue_wait:>6.0f}s {fmt_time(p.service_start_time):>10} "
                  f"{fmt_time(p.service_end_time):>10} {fmt_time(p.ready_time):>10}")

    print(f"\n  停机坪使用:")
    for name, count in result_a["apron_usage"].items():
        print(f"    {name}: {count} 架")

    placed = [p for p in result_a["planes"] if p.state == "placed"]
    print(f"\n  成功摆放: {len(placed)} / {len(result_a['planes'])} 架")
    if placed:
        print(f"  首批就绪时刻: {fmt_time(min(p.ready_time for p in placed))}")
        print(f"  末批就绪时刻: {fmt_time(max(p.ready_time for p in placed))}")

    print("\n" + "-" * 70)
    print("  模块B:起飞调度")
    print("-" * 70)

    module_b = ModuleB(scenario, specs, config, result_a)
    result_b = module_b.run()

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

    csv_lines = ["plane_id,type,apron,slot_x,slot_y,row,col,depart_time,ready_time,takeoff_time,runway,channel,wait_sec,departed"]
    for p in result_a["planes"]:
        csv_lines.append(",".join([
            str(p.id), p.aircraft_type, p.apron_name or "",
            f"{p.slot_x:.1f}", f"{p.slot_y:.1f}",
            str(p.slot_row), str(p.slot_col),
            fmt_time(p.depart_time) if p.apron_name else "",
            fmt_time(p.ready_time) if p.ready_time > 0 else "",
            fmt_time(p.takeoff_time) if p.departed else "",
            p.runway_id or "", p.channel_name or "",
            f"{p.wait_time:.1f}" if p.departed else "",
            str(p.departed),
        ]))
    csv_path = out_dir / "schedule.csv"
    csv_path.write_text("\n".join(csv_lines), encoding="utf-8")
    print(f"  CSV明细已保存:   {csv_path}")

    print("\n" + "=" * 70)
    print(f"  调度完成! 在 {scenario.duration_sec/60:.0f} 分钟内起飞 "
          f"{result_b['departed_count']} / {len(result_a['planes'])} 架飞机")
    print("=" * 70)


if __name__ == "__main__":
    main()
