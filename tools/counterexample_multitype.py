#!/usr/bin/env python3
"""不同机型反例:证明 SPT-overflow 在多机型下非通用最优。

构造两个机库(大机型 + 小机型),对比出库顺序:
  顺序1: 大机库先出(BIG 先)
  顺序2: 小机库先出(SMALL 先)
若起飞数不同 => 算法对机型顺序敏感 => 无固定通用最优。
"""
import sys, copy
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.models import (Scenario, Hangar, Apron, Runway, Channel,
                                 AircraftSpec)
from airport_sim.geo import polygon_to_xy, path_length_m, distance_m
from airport_sim.module_a import ModuleA
from airport_sim.module_b import ModuleB


def make_specs():
    return {
        "BIG": AircraftSpec(
            name="BIG", length=8.0, width=6.0,
            service_time=2400, takeoff_interval=60,
            runway_occupancy=30, taxi_speed=6.0,
            takeoff_roll_distance=150.0,
        ),
        "SMALL": AircraftSpec(
            name="SMALL", length=3.0, width=2.0,
            service_time=600, takeoff_interval=30,
            runway_occupancy=15, taxi_speed=8.0,
            takeoff_roll_distance=80.0,
        ),
    }


def make_scenario(big_count, small_count, big_first=True):
    sc = parse_base()
    hangars = []
    seq = [("BIG", big_count), ("SMALL", small_count)]
    if not big_first:
        seq = list(reversed(seq))
    for typ, cnt in seq:
        hangars.append(Hangar(
            name=f"机库_{typ}", position_latlon=[25.614, 119.465],
            polygon_latlon=[], capacity=cnt,
            aircraft_type=typ, aircraft_count=cnt,
        ))
    sc.hangars = hangars
    sc.duration_sec = 7200.0
    return sc


def parse_base():
    from airport_sim import parse_scenario
    sc = parse_scenario(ROOT / "data" / "AirportSim2.xml")
    return sc


def run(sc, specs, cfg, window=300):
    ma = ModuleA(sc, specs, cfg)
    ma._create_planes()
    mb = ModuleB(sc, specs, cfg, {"planes": ma.planes})
    rl = cs = None
    cur = 0.0
    while cur < sc.duration_sec:
        we = min(cur + window, sc.duration_sec)
        for p in ma.planes:
            if p.departed and p.takeoff_time <= cur:
                ma.release_slot(p.apron_name, p.id)
        while True:
            n = ma.run_batch(we)
            if n == 0:
                break
        ready = [p for p in ma.planes
                 if p.ready_time > 0 and not p.departed and p.ready_time <= we]
        if ready:
            _, rl, cs = mb.run_incremental(ready, rl, cs)
        cur = we
        if not any(p.state == "hangar" for p in ma.planes) and not any(
                p.ready_time > 0 and not p.departed for p in ma.planes):
            break
    dep = [p for p in ma.planes if p.departed]
    return len(dep), ma


def main():
    specs = make_specs()
    base_cfg = tomllib.loads((ROOT / "config" / "sim_config.toml").read_text("utf-8"))

    print("=" * 78)
    print("  不同机型反例实验")
    print("=" * 78)
    print(f"  BIG:   service=2400s, takeoff_int=60s, width=6m")
    print(f"  SMALL: service=600s,  takeoff_int=30s, width=2m")
    print()

    cases = [
        (60, 60, 7200,   "T=7200 60+60"),
        (60, 60, 5400,   "T=5400 60+60"),
        (60, 60, 3600,   "T=3600 60+60"),
        (60, 60, 14400,  "T=14400 60+60"),
        (10, 110, 7200,  "T=7200 10大+110小"),
        (1, 119, 7200,   "T=7200 1大+119小"),
        (1, 119, 3600,   "T=3600 1大+119小"),
        (1, 119, 5400,   "T=5400 1大+119小"),
    ]

    print(f"  {'场景':<22} {'大先出':<10} {'小先出':<10} {'差':<6} {'谁优':<10}")
    print("  " + "-" * 65)
    for big, small, T, label in cases:
        # 大先出
        sc1 = make_scenario(big, small, big_first=True)
        sc1.duration_sec = float(T)
        cfg1 = copy.deepcopy(base_cfg)
        cfg1["module_a"]["allocation_strategy"] = "nearest_overflow"
        d1, _ = run(sc1, specs, cfg1)

        # 小先出
        sc2 = make_scenario(big, small, big_first=False)
        sc2.duration_sec = float(T)
        cfg2 = copy.deepcopy(base_cfg)
        cfg2["module_a"]["allocation_strategy"] = "nearest_overflow"
        d2, ma2 = run(sc2, specs, cfg2)

        diff = d2 - d1
        who = "小先出" if diff > 0 else ("大先出" if diff < 0 else "相同")
        flag = " <<<" if diff != 0 else ""
        print(f"  {label:<22} {d1:<10} {d2:<10} {diff:<6} {who:<10}{flag}")

    # ---- 最小反例:2架飞机 ----
    print()
    print("  最小反例 (2 架飞机, 1 保障槽位 crew=3):")
    print("  " + "-" * 65)
    for big, small, T in [(1, 1, 1200), (1, 1, 1500), (1, 1, 2400), (1, 1, 3600)]:
        sc1 = make_scenario(big, small, big_first=True)
        sc1.duration_sec = float(T)
        cfg1 = copy.deepcopy(base_cfg)
        cfg1["module_a"]["allocation_strategy"] = "nearest_overflow"
        cfg1["service"]["total_crew"] = 3  # M=1
        cfg1["tow_vehicle"]["capacity"] = 2  # 同批出
        d1, ma1 = run(sc1, specs, cfg1, window=60)

        sc2 = make_scenario(big, small, big_first=False)
        sc2.duration_sec = float(T)
        cfg2 = copy.deepcopy(base_cfg)
        cfg2["module_a"]["allocation_strategy"] = "nearest_overflow"
        cfg2["service"]["total_crew"] = 3
        cfg2["tow_vehicle"]["capacity"] = 2
        d2, ma2 = run(sc2, specs, cfg2, window=60)

        diff = d2 - d1
        who = "小先出" if diff > 0 else ("大先出" if diff < 0 else "相同")
        flag = " <<<" if diff != 0 else ""
        print(f"  T={T:<6} 1大+1小          {d1:<10} {d2:<10} {diff:<6} {who:<10}{flag}")

    # ---- 看小先出能否被反过来打败 ----
    print()
    print("  反向验证:是否存在'大先出'更优的情形?")
    print("  " + "-" * 65)
    # 让大飞机少且跑道是瓶颈时,大先出可能更优?测一下
    for big, small, T in [(119, 1, 7200), (119, 1, 3600), (60, 60, 86400)]:
        sc1 = make_scenario(big, small, big_first=True)
        sc1.duration_sec = float(T)
        cfg1 = copy.deepcopy(base_cfg)
        cfg1["module_a"]["allocation_strategy"] = "nearest_overflow"
        d1, _ = run(sc1, specs, cfg1)

        sc2 = make_scenario(big, small, big_first=False)
        sc2.duration_sec = float(T)
        cfg2 = copy.deepcopy(base_cfg)
        cfg2["module_a"]["allocation_strategy"] = "nearest_overflow"
        d2, _ = run(sc2, specs, cfg2)

        diff = d2 - d1
        who = "小先出" if diff > 0 else ("大先出" if diff < 0 else "相同")
        flag = " <<<" if diff != 0 else ""
        print(f"  T={T:<6} {big}大+{small}小        {d1:<10} {d2:<10} {diff:<6} {who:<10}{flag}")


if __name__ == "__main__":
    main()
