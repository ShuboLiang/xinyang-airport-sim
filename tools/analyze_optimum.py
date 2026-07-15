#!/usr/bin/env python3
"""分析算法是否存在与参数无关的最优解。

做法:
  1. 解析场景得到固定几何/资源。
  2. 计算理论上界(throughput bottleneck 分析)。
  3. 扫描不同参数组合(牵引车数/容量、保障人员、跑道拆分、调度策略、
     摆放策略、滚动窗口),统计起飞数。
  4. 比较实际起飞数与上界,判断算法是否总能达到最优。
"""
import sys, copy, time
import tomllib
from pathlib import Path
from itertools import product

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim.module_a import ModuleA
from airport_sim.module_b import ModuleB
from airport_sim.models import AircraftSpec

SPEC_PATH = ROOT / "config" / "aircraft_specs.toml"
CFG_PATH = ROOT / "config" / "sim_config.toml"
XML_PATH = ROOT / "data" / "AirportSim2.xml"


def load_specs():
    raw = tomllib.loads(SPEC_PATH.read_text(encoding="utf-8"))
    return {
        name: AircraftSpec(
            name=d["name"], length=d["length"], width=d["width"],
            service_time=d["service_time"],
            takeoff_interval=d["takeoff_interval"],
            runway_occupancy=d["runway_occupancy"],
            taxi_speed=d["taxi_speed"],
            takeoff_roll_distance=d["takeoff_roll_distance"],
            description=d.get("description", ""),
        )
        for name, d in raw.items()
    }


def load_cfg():
    return tomllib.loads(CFG_PATH.read_text(encoding="utf-8"))


def run_once(cfg, window_size=300, duration_override=None):
    scenario = parse_scenario(XML_PATH)
    if duration_override is not None:
        scenario.duration_sec = float(duration_override)
    specs = load_specs()
    planes_total = sum(h.aircraft_count for h in scenario.hangars)

    module_a = ModuleA(scenario, specs, cfg)
    module_a._create_planes()
    module_b = ModuleB(scenario, specs, cfg, {"planes": module_a.planes})

    runway_lanes = None
    channel_state = None
    cur = 0.0
    while cur < scenario.duration_sec:
        wend = min(cur + window_size, scenario.duration_sec)
        for p in module_a.planes:
            if p.departed and p.takeoff_time <= cur:
                module_a.release_slot(p.apron_name, p.id)
        while True:
            n = module_a.run_batch(wend)
            if n == 0:
                break
        ready = [p for p in module_a.planes
                 if p.ready_time > 0 and not p.departed and p.ready_time <= wend]
        if ready:
            _, runway_lanes, channel_state = module_b.run_incremental(
                ready, runway_lanes, channel_state)
        cur = wend
        if not any(p.state == "hangar" for p in module_a.planes) and not any(
                p.ready_time > 0 and not p.departed for p in module_a.planes):
            break

    departed = sum(1 for p in module_a.planes if p.departed)
    last_ready = max((p.ready_time for p in module_a.planes if p.ready_time > 0), default=0)
    last_takeoff = max((p.takeoff_time for p in module_a.planes if p.departed), default=0)
    return {
        "total": planes_total,
        "departed": departed,
        "last_ready": last_ready,
        "last_takeoff": last_takeoff,
        "duration": scenario.duration_sec,
    }

def bottleneck_ub(cfg, scenario, specs):
    """基于瓶颈资源的理论上界(离散流水线模型,非稳态近似)。"""
    duration = scenario.duration_sec
    total_planes = sum(h.aircraft_count for h in scenario.hangars)

    spec = next(iter(specs.values()))
    tow = cfg["tow_vehicle"]
    svc = cfg["service"]
    from airport_sim.geo import path_length_m, distance_m, polygon_main_axes

    # --- 流水线时间轴 ---
    # 1) 牵引:取最短机库→停机坪路线(最优算法会用最短路线尽快送达首批)
    route_lens = [path_length_m(ch.route_xy) for ch in scenario.channels
                  if len(ch.route_xy) >= 2]
    min_route = min(route_lens) if route_lens else 300.0
    tow_travel = min_route / tow["speed_mps"]
    # 首架到达停机坪时刻(近似,忽略停机坪内滑行几十秒)
    t_first_arrive = tow_travel
    # 保障开始 ≈ 到达,首批就绪 = 到达 + service_time
    t_first_ready = t_first_arrive + spec.service_time

    # 2) 起飞后置时间:停机坪→通道→跑道滑行 + 跑道占用
    channel_lens = [path_length_m(ch.route_xy) for ch in scenario.channels
                    if len(ch.route_xy) >= 2]
    avg_channel = sum(channel_lens) / len(channel_lens) if channel_lens else 120.0
    post_taxi = avg_channel / spec.taxi_speed + cfg["channel"]["traversal_extra_time"]
    t_avail_end = duration - spec.runway_occupancy - post_taxi  # 末架可起飞的就绪时刻上限

    # --- 瓶颈A: 保障(离散轮次) ---
    max_concurrent = svc["total_crew"] // svc["crew_per_plane"]
    slot_cycle = spec.service_time + svc["transfer_time"]
    if t_avail_end < t_first_ready:
        svc_ub = 0
    else:
        n_rounds = int((t_avail_end - t_first_ready) // slot_cycle) + 1
        svc_ub = min(total_planes, n_rounds * max_concurrent)

    # --- 瓶颈B: 牵引车吞吐(累计可送达架数) ---
    # 每车一轮 = 2*travel + safety_gap, 一次送 capacity 架
    safety_gap = tow.get("safety_distance_m", 0) / tow["speed_mps"]
    cycle = 2 * tow_travel + safety_gap
    # 首轮不需要等回程,只算单程;后续按完整 cycle
    # 累计送达数 = capacity * (1 + floor((T - tow_travel) / cycle)) * count, 截断
    if duration < tow_travel:
        tow_ub = 0
    else:
        rounds_per_vehicle = 1 + int((duration - tow_travel) // cycle)
        tow_ub = min(total_planes, rounds_per_vehicle * tow["capacity"] * tow["count"])

    # --- 瓶颈C: 跑道吞吐(离散) ---
    cfg_split = cfg["runway_split"]
    min_w = max(cfg_split["min_lane_width"], spec.width * cfg_split.get("lane_width_multiplier", 1.5))
    seg_len = spec.takeoff_roll_distance + cfg_split["segment_safety_margin"]
    total_lanes = 0
    for rw in scenario.runways:
        _, long_len, _, short_len = polygon_main_axes(rw.polygon_xy)
        n_lane = max(1, int(short_len // min_w))
        n_seg = max(1, int(long_len // seg_len))
        if cfg_split.get("max_segments", 0) > 0:
            n_seg = min(n_seg, cfg_split["max_segments"])
        if cfg_split.get("max_lanes", 0) > 0:
            n_lane = min(n_lane, cfg_split["max_lanes"])
        total_lanes += n_lane * n_seg
    # 跑道可用窗口 = [t_first_ready + post_taxi, T - occupancy]
    runway_window = max(0, t_avail_end - t_first_ready)
    # 每 takeoff_interval 秒, total_lanes 条道各起 1 架
    runway_ub = min(total_planes, total_lanes * (int(runway_window // spec.takeoff_interval) + 1))

    ub = min(tow_ub, svc_ub, runway_ub, total_planes)
    bn = "tow" if ub == tow_ub else ("svc" if ub == svc_ub else ("runway" if ub == runway_ub else "total"))
    return {
        "total_planes": total_planes,
        "t_first_ready": round(t_first_ready, 1),
        "t_avail_end": round(t_avail_end, 1),
        "n_service_rounds": int((t_avail_end - t_first_ready) // slot_cycle) + 1 if t_avail_end >= t_first_ready else 0,
        "max_concurrent": max_concurrent,
        "tow_ub": tow_ub,
        "svc_ub": svc_ub,
        "runway_ub": runway_ub,
        "overall_ub": ub,
        "bottleneck": bn,
        "total_lanes_est": total_lanes,
    }


def main():
    scenario = parse_scenario(XML_PATH)
    specs = load_specs()
    base_cfg = load_cfg()

    print("=" * 78)
    print("  算法最优性分析")
    print("=" * 78)
    print(f"  场景: {scenario.name}, 时长 {scenario.duration_sec}s = {scenario.duration_sec/3600:.1f}h")
    print(f"  飞机总数: {sum(h.aircraft_count for h in scenario.hangars)}")
    print(f"  停机坪: {len(scenario.aprons)}, 跑道: {len(scenario.runways)}, 通道: {len(scenario.channels)}")
    print()

    print("-" * 78)
    print("  1. 瓶颈资源上界分析(默认参数)")
    print("-" * 78)
    ub = bottleneck_ub(base_cfg, scenario, specs)
    for k, v in ub.items():
        print(f"    {k:>18}: {v}")
    print()

    print("-" * 78)
    print("  2. 参数扫描:看起飞数是否恒等于上界(24h 充裕时长)")
    print("-" * 78)
    print(f"    {'牵引车':<8} {'容量':<6} {'保障人':<8} {'拆分':<16} {'调度':<20} {'摆放':<14} {'窗口':<6} {'起飞':<6} {'上界':<6} {'达优':<6}")
    print("    " + "-" * 100)

    sweeps = [
        # (tow_count, tow_cap, crew, split, sched, placement, window)
        (3, 8, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (1, 8, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (10, 8, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (3, 1, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (3, 20, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (3, 8, 6,  "greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (3, 8, 200,"greedy_maximize", "earliest_ready_first", "gap_filling", 300),
        (3, 8, 50, "conservative",    "earliest_ready_first", "gap_filling", 300),
        (3, 8, 50, "greedy_maximize", "priority_based",       "gap_filling", 300),
        (3, 8, 50, "greedy_maximize", "earliest_ready_first", "single_row",  300),
        (3, 8, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 60),
        (3, 8, 50, "greedy_maximize", "earliest_ready_first", "gap_filling", 1800),
    ]

    rows = []
    for tow_n, tow_c, crew, split, sched, place, win in sweeps:
        cfg = copy.deepcopy(base_cfg)
        cfg["tow_vehicle"]["count"] = tow_n
        cfg["tow_vehicle"]["capacity"] = tow_c
        cfg["service"]["total_crew"] = crew
        cfg["module_b"]["runway_split_strategy"] = split
        cfg["module_b"]["scheduling_strategy"] = sched
        cfg["module_a"]["placement_strategy"] = place

        t0 = time.time()
        r = run_once(cfg, window_size=win)
        dt = time.time() - t0
        u = bottleneck_ub(cfg, scenario, specs)
        opt = "YES" if r["departed"] >= u["overall_ub"] - 1e-6 else "NO"
        rows.append((r, u, opt))
        print(f"    {tow_n:<8} {tow_c:<6} {crew:<8} {split:<16} {sched:<20} {place:<14} {win:<6} "
              f"{r['departed']:<6} {u['overall_ub']:<6.0f} {opt:<6}  ({dt:.1f}s)")
    print()

    # ============ 紧时长扫描:这里才看得出算法是否真最优 ============
    print("-" * 78)
    print("  3. 紧时长扫描:不同仿真时长 T 下的实际起飞数 vs 上界")
    print("-" * 78)
    durations = [1800, 3600, 5400, 7200, 10800, 14400, 21600, 43200, 86400]
    print(f"    {'T(秒)':<8} {'T(时)':<6} {'起飞':<6} {'上界':<6} {'瓶颈':<8} {'达优':<6}")
    print("    " + "-" * 50)
    tight_rows = []
    for T in durations:
        cfg = copy.deepcopy(base_cfg)
        r = run_once(cfg, window_size=min(300, T), duration_override=T)
        # 重算上界用相同时长
        sc = parse_scenario(XML_PATH)
        sc.duration_sec = float(T)
        u = bottleneck_ub(cfg, sc, specs)
        opt = "YES" if r["departed"] >= u["overall_ub"] - 1e-6 else "NO"
        tight_rows.append((T, r, u, opt))
        print(f"    {T:<8} {T/3600:<6.1f} {r['departed']:<6} {u['overall_ub']:<6.0f} {u['bottleneck']:<8} {opt:<6}")
    print()

    # ============ 紧资源扫描:在紧时长下挤压各瓶颈资源 ============
    print("-" * 78)
    print("  3b. 紧资源扫描:固定 T=7200s,挤压牵引/保障/跑道")
    print("-" * 78)
    T = 7200
    stress = [
        ("默认",            {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":50}, "split":"greedy_maximize"}),
        ("牵引=1车×1架",    {"tow":{"count":1,"capacity":1}, "svc":{"total_crew":50}, "split":"greedy_maximize"}),
        ("牵引=1车×2架",    {"tow":{"count":1,"capacity":2}, "svc":{"total_crew":50}, "split":"greedy_maximize"}),
        ("保障=3人(1并发)", {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":3},  "split":"greedy_maximize"}),
        ("保障=9人(3并发)", {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":9},  "split":"greedy_maximize"}),
        ("跑道=conservative",{"tow":{"count":3,"capacity":8}, "svc":{"total_crew":50}, "split":"conservative"}),
    ]
    print(f"    {'场景':<20} {'起飞':<6} {'上界':<6} {'瓶颈':<8} {'达优':<6}")
    print("    " + "-" * 50)
    stress_rows = []
    for label, chg in stress:
        cfg = copy.deepcopy(base_cfg)
        if "count" in chg["tow"]: cfg["tow_vehicle"]["count"] = chg["tow"]["count"]
        if "capacity" in chg["tow"]: cfg["tow_vehicle"]["capacity"] = chg["tow"]["capacity"]
        if "total_crew" in chg["svc"]: cfg["service"]["total_crew"] = chg["svc"]["total_crew"]
        if chg.get("split"): cfg["module_b"]["runway_split_strategy"] = chg["split"]
        r = run_once(cfg, window_size=min(300, T), duration_override=T)
        sc = parse_scenario(XML_PATH); sc.duration_sec = float(T)
        u = bottleneck_ub(cfg, sc, specs)
        opt = "YES" if r["departed"] >= u["overall_ub"] - 1e-6 else "NO"
        stress_rows.append((label, r, u, opt))
        print(f"    {label:<20} {r['departed']:<6} {u['overall_ub']:<6.0f} {u['bottleneck']:<8} {opt:<6}")
    print()

    print("-" * 78)
    print("  4. 结论")
    print("-" * 78)
    n_yes = sum(1 for _, _, o in rows if o == "YES")
    n_yes_tight = sum(1 for _, _, _, o in tight_rows if o == "YES")
    n_yes_stress = sum(1 for _, _, _, o in stress_rows if o == "YES")
    total_tests = len(rows) + len(tight_rows) + len(stress_rows)
    total_yes = n_yes + n_yes_tight + n_yes_stress
    print(f"    充裕时长参数扫描: {n_yes}/{len(rows)} 达优")
    print(f"    紧时长扫描:       {n_yes_tight}/{len(tight_rows)} 达优")
    print(f"    紧资源扫描(T=7200): {n_yes_stress}/{len(stress_rows)} 达优")
    print(f"    总计: {total_yes}/{total_tests} 达优")
    if total_yes == total_tests:
        print("    => 算法在全部测试下都达到离散流水线上界(参数无关的全局最优起飞数)。")
    else:
        print("    => 未达优情形:")
        for (r, u, o), (tow_n, tow_c, crew, split, sched, place, win) in zip(rows, sweeps):
            if o == "NO":
                print(f"       参数 tow={tow_n},cap={tow_c},crew={crew}: 起飞 {r['departed']}, 上界 {u['overall_ub']:.0f}, 瓶颈 {u['bottleneck']}")
        for T, r, u, o in tight_rows:
            if o == "NO":
                print(f"       T={T}s: 起飞 {r['departed']}, 上界 {u['overall_ub']:.0f}, 瓶颈 {u['bottleneck']}")
        for label, r, u, o in stress_rows:
            if o == "NO":
                print(f"       {label}: 起飞 {r['departed']}, 上界 {u['overall_ub']:.0f}, 瓶颈 {u['bottleneck']}")


if __name__ == "__main__":
    main()
