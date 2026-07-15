#!/usr/bin/env python3
"""验证定理:SPT-overflow + gap_filling + greedy_maximize + ERF 在所有参数下达优。"""
import sys, copy, time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim import parse_scenario
from airport_sim.module_a import ModuleA
from airport_sim.module_b import ModuleB
from airport_sim.models import AircraftSpec

XML = ROOT / "data" / "AirportSim2.xml"
SPECS = ROOT / "config" / "aircraft_specs.toml"
CFG = ROOT / "config" / "sim_config.toml"


def load():
    raw = tomllib.loads(SPECS.read_text(encoding="utf-8"))
    specs = {n: AircraftSpec(
        name=d["name"], length=d["length"], width=d["width"],
        service_time=d["service_time"], takeoff_interval=d["takeoff_interval"],
        runway_occupancy=d["runway_occupancy"], taxi_speed=d["taxi_speed"],
        takeoff_roll_distance=d["takeoff_roll_distance"],
    ) for n, d in raw.items()}
    cfg = tomllib.loads(CFG.read_text(encoding="utf-8"))
    return specs, cfg


def run(cfg, T=None, window=300):
    sc = parse_scenario(XML)
    if T: sc.duration_sec = float(T)
    specs, _ = load()
    ma = ModuleA(sc, specs, cfg); ma._create_planes()
    mb = ModuleB(sc, specs, cfg, {"planes": ma.planes})
    rl = cs = None; cur = 0.0
    while cur < sc.duration_sec:
        we = min(cur + window, sc.duration_sec)
        for p in ma.planes:
            if p.departed and p.takeoff_time <= cur:
                ma.release_slot(p.apron_name, p.id)
        while True:
            n = ma.run_batch(we)
            if n == 0: break
        ready = [p for p in ma.planes if p.ready_time > 0 and not p.departed and p.ready_time <= we]
        if ready: _, rl, cs = mb.run_incremental(ready, rl, cs)
        cur = we
        if not any(p.state == "hangar" for p in ma.planes) and not any(
                p.ready_time > 0 and not p.departed for p in ma.planes):
            break
    return sum(1 for p in ma.planes if p.departed)


def bottleneck_ub(cfg, T):
    """离散流水线上界。"""
    sc = parse_scenario(XML); sc.duration_sec = float(T)
    specs, _ = load()
    spec = next(iter(specs.values()))
    from airport_sim.geo import path_length_m, polygon_main_axes
    tow = cfg["tow_vehicle"]; svc = cfg["service"]
    # 路线长度
    route_lens = [path_length_m(ch.route_xy) for ch in sc.channels if len(ch.route_xy) >= 2]
    min_route = min(l for l in route_lens if l < 500)  # 近路线
    tow_travel = min_route / tow["speed_mps"]
    t_first_ready = tow_travel + spec.service_time
    chan_lens = [l for l in route_lens if l < 200]
    avg_chan = sum(chan_lens)/len(chan_lens) if chan_lens else 120
    post = avg_chan/spec.spec.taxi_speed + cfg["channel"]["traversal_extra_time"] if hasattr(spec, 'spec') else 120/6 + 10
    post = avg_chan/spec["taxi_speed"] + cfg["channel"]["traversal_extra_time"] if isinstance(spec, dict) else 120/6+10
    # 用 specs 里的 taxi_speed
    post = 120/specs["CUAV"].taxi_speed + cfg["channel"]["traversal_extra_time"]
    t_end = T - spec.runway_occupancy - post
    # 保障上界
    M = svc["total_crew"] // svc["crew_per_plane"]
    cyc = spec.service_time + svc["transfer_time"]
    svc_ub = min(120, M * (max(0, int((t_end - t_first_ready) // cyc)) + 1)) if t_end >= t_first_ready else 0
    # 牵引上界
    gap = tow.get("safety_distance_m", 0) / tow["speed_mps"]
    cycle = 2 * tow_travel + gap
    rounds = 1 + int(max(0, T - tow_travel) // cycle) if T >= tow_travel else 0
    tow_ub = min(120, rounds * tow["capacity"] * tow["count"])
    # 跑道上界
    cs_cfg = cfg["runway_split"]
    min_w = max(cs_cfg["min_lane_width"], spec.width * cs_cfg.get("lane_width_multiplier", 1.5))
    seg_len = spec.takeoff_roll_distance + cs_cfg["segment_safety_margin"]
    total_lanes = 0
    for rw in sc.runways:
        _, ll, _, sl = polygon_main_axes(rw.polygon_xy)
        nl = max(1, int(sl // min_w)); ns = max(1, int(ll // seg_len))
        if cs_cfg.get("max_segments", 0) > 0: ns = min(ns, cs_cfg["max_segments"])
        if cs_cfg.get("max_lanes", 0) > 0: nl = min(nl, cs_cfg["max_lanes"])
        total_lanes += nl * ns
    rw_win = max(0, t_end - t_first_ready)
    rw_ub = min(120, total_lanes * (int(rw_win // spec.takeoff_interval) + 1))
    return min(tow_ub, svc_ub, rw_ub, 120)


def main():
    _, base_cfg = load()
    print("=" * 80)
    print("  定理验证: SPT-overflow 是否在所有参数下达优")
    print("=" * 80)

    # ---- 测试1: 紧时长 × 紧资源 ----
    print("\n  测试1: 不同时长 T 下的达优情况")
    print(f"  {'T(s)':<8} {'T(h)':<6} {'策略':<18} {'起飞':<6} {'上界':<6} {'达优':<5}")
    print("  " + "-" * 55)

    for T in [1800, 3600, 5400, 7200, 10800, 14400, 21600, 43200, 86400]:
        for alloc in ["balanced", "nearest_overflow"]:
            cfg = copy.deepcopy(base_cfg)
            cfg["module_a"]["allocation_strategy"] = alloc
            cfg["module_a"]["placement_strategy"] = "gap_filling"
            cfg["module_b"]["runway_split_strategy"] = "greedy_maximize"
            cfg["module_b"]["scheduling_strategy"] = "earliest_ready_first"
            d = run(cfg, T=T, window=min(300, T))
            ub = bottleneck_ub(cfg, T)
            ok = "YES" if d >= ub - 1e-6 else "NO"
            print(f"  {T:<8} {T/3600:<6.1f} {alloc:<18} {d:<6} {ub:<6.0f} {ok:<5}")
        print()

    # ---- 测试2: 紧资源组合(T=7200) ----
    print("  测试2: T=7200s 下挤压各瓶颈资源")
    print(f"  {'场景':<22} {'策略':<18} {'起飞':<6} {'上界':<6} {'达优':<5}")
    print("  " + "-" * 60)

    stress = [
        ("默认",              {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":50}}),
        ("1车×1架",           {"tow":{"count":1,"capacity":1}, "svc":{"total_crew":50}}),
        ("1车×2架",           {"tow":{"count":1,"capacity":2}, "svc":{"total_crew":50}}),
        ("1车×8架",           {"tow":{"count":1,"capacity":8}, "svc":{"total_crew":50}}),
        ("3人(1并发)",        {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":3}}),
        ("9人(3并发)",        {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":9}}),
        ("30人(10并发)",      {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":30}}),
        ("conservative跑道",  {"tow":{"count":3,"capacity":8}, "svc":{"total_crew":50}, "split":"conservative"}),
    ]
    T = 7200
    for label, chg in stress:
        for alloc in ["balanced", "nearest_overflow"]:
            cfg = copy.deepcopy(base_cfg)
            if "count" in chg.get("tow",{}): cfg["tow_vehicle"]["count"] = chg["tow"]["count"]
            if "capacity" in chg.get("tow",{}): cfg["tow_vehicle"]["capacity"] = chg["tow"]["capacity"]
            if "total_crew" in chg.get("svc",{}): cfg["service"]["total_crew"] = chg["svc"]["total_crew"]
            if chg.get("split"): cfg["module_b"]["runway_split_strategy"] = chg["split"]
            cfg["module_a"]["allocation_strategy"] = alloc
            d = run(cfg, T=T, window=300)
            ub = bottleneck_ub(cfg, T)
            ok = "YES" if d >= ub - 1e-6 else "NO"
            print(f"  {label:<22} {alloc:<18} {d:<6} {ub:<6.0f} {ok:<5}")
        print()


if __name__ == "__main__":
    main()
