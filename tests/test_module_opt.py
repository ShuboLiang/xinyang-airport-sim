"""算法2 (ModuleOpt, OR-Tools CP-SAT 精确调度) 测试。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.models import Scenario, Hangar, Apron, Runway, Channel, AircraftSpec
from airport_sim.geo import polygon_to_xy
from airport_sim import ModuleOpt


# --------------------------------------------------------------------------
# 场景与机型工厂
# --------------------------------------------------------------------------
BASE_LAT, BASE_LON = 25.615, 116.0
D10 = 10.0 / 111000.0
DL10 = 10.0 / (111000.0 * 0.9)


def _apron_latlon(dx=0, dy=0, w=4, h=2):
    return [
        [BASE_LAT + D10 * dy, BASE_LON + DL10 * dx],
        [BASE_LAT + D10 * dy, BASE_LON + DL10 * (dx + w)],
        [BASE_LAT + D10 * (dy + h), BASE_LON + DL10 * (dx + w)],
        [BASE_LAT + D10 * (dy + h), BASE_LON + DL10 * dx],
    ]


def _runway_latlon(dx=6, w=14, h=3):
    return [
        [BASE_LAT, BASE_LON + DL10 * dx],
        [BASE_LAT, BASE_LON + DL10 * (dx + w)],
        [BASE_LAT + D10 * h, BASE_LON + DL10 * (dx + w)],
        [BASE_LAT + D10 * h, BASE_LON + DL10 * dx],
    ]


def _channel_latlon(sx=2, sy=1, ex=13, ey=1):
    return [
        [BASE_LAT + D10 * sy, BASE_LON + DL10 * sx],
        [BASE_LAT + D10 * ey, BASE_LON + DL10 * ex],
    ]


def make_spec(name="CUAV", width=3.0, length=5.0, service_time=60.0,
              takeoff_interval=10.0, runway_occupancy=10.0, taxi_speed=5.0,
              takeoff_roll_distance=50.0):
    return AircraftSpec(
        name=name, length=length, width=width,
        service_time=service_time, takeoff_interval=takeoff_interval,
        runway_occupancy=runway_occupancy, taxi_speed=taxi_speed,
        takeoff_roll_distance=takeoff_roll_distance,
    )


def make_scenario(aircraft_counts, T, specs,
                  apron_defs=None, channel_defs=None,
                  crew_per_plane=1, total_crew=50,
                  tow_count=1, tow_capacity=2, tow_speed=10.0,
                  service_time_overrides=None):
    """构造测试场景。

    aircraft_counts: [(type_name, count), ...] 按出库顺序排列的机库。
    apron_defs: [(name, dx, dy), ...]; 默认 1 个停机坪。
    channel_defs: [(name, sx, sy, ex, ey), ...]; 默认 1 条通道(起于停机坪,终于跑道)。
    """
    apron_defs = apron_defs or [("Apron1", 0, 0)]
    channel_defs = channel_defs or [("Ch1", 2, 1, 13, 1)]

    aprons = [Apron(name=n, polygon_latlon=_apron_latlon(dx, dy),
                    polygon_xy=polygon_to_xy(_apron_latlon(dx, dy), BASE_LAT))
              for n, dx, dy in apron_defs]
    runways = [Runway(name="Runway1", polygon_latlon=_runway_latlon(),
                      polygon_xy=polygon_to_xy(_runway_latlon(), BASE_LAT))]
    channels = [Channel(name=n, route_latlon=_channel_latlon(sx, sy, ex, ey),
                        route_xy=polygon_to_xy(_channel_latlon(sx, sy, ex, ey), BASE_LAT))
                for n, sx, sy, ex, ey in channel_defs]

    hangars = []
    pid = 1
    for typ, cnt in aircraft_counts:
        hangars.append(Hangar(
            name=f"H_{typ}", position_latlon=[BASE_LAT, BASE_LON],
            polygon_latlon=[], capacity=cnt,
            aircraft_type=typ, aircraft_count=cnt,
        ))

    return Scenario(
        name="opt_test", start_time="", end_time="", duration_sec=T,
        hangars=hangars, aprons=aprons, runways=runways, channels=channels,
        ref_lat=BASE_LAT,
    )


def get_config(crew_per_plane=1, total_crew=50, transfer_time=0,
               tow_count=1, tow_capacity=2, tow_speed=10.0,
               time_limit=30, num_workers=4):
    return {
        "module_a": {"allocation_strategy": "balanced", "placement_strategy": "gap_filling"},
        "module_b": {"scheduling_strategy": "earliest_ready_first",
                     "runway_split_strategy": "conservative"},
        "tow_vehicle": {"count": tow_count, "capacity": tow_capacity,
                        "speed_mps": tow_speed, "safety_distance_m": 10},
        "apron": {"spacing_ratio": 0.5, "edge_margin": 2.0},
        "service": {"total_crew": total_crew, "crew_per_plane": crew_per_plane,
                    "transfer_time": transfer_time, "always_on": True},
        "runway_split": {"min_lane_width": 12.0, "segment_safety_margin": 10.0,
                         "max_segments": 0, "max_lanes": 0},
        "channel": {"capacity": 2, "traversal_extra_time": 0},
        "module_opt": {"time_limit_sec": time_limit, "num_workers": num_workers,
                       "log_search": False},
    }


# --------------------------------------------------------------------------
# 测试
# --------------------------------------------------------------------------
def test_opt_runs():
    """算法2 能正常求解并返回与算法1兼容的结果结构。"""
    spec = make_spec(service_time=60.0)
    sc = make_scenario([("CUAV", 6)], T=600, specs={"CUAV": spec})
    cfg = get_config(time_limit=20)
    opt = ModuleOpt(sc, {"CUAV": spec}, cfg)
    result_a, result_b = opt.run()

    assert result_a is not None and result_b is not None
    assert len(result_a["planes"]) == 6
    assert result_b["departed_count"] >= 0
    # 每架起飞飞机的关键字段都已填写
    for p in result_a["planes"]:
        if p.departed:
            assert p.takeoff_time > 0
            assert p.runway_id is not None
            assert p.channel_name is not None
            assert p.apron_name is not None
    print(f"  算法2 基本运行: 起飞 {result_b['departed_count']} / 6, "
          f"状态={opt.solve_info['status']}")
    print("✓ test_opt_runs 通过")


def test_opt_at_least_as_good_as_greedy():
    """算法2 的起飞数应不少于算法1(贪心)在相同场景下的结果。"""
    from airport_sim.event_scheduler import EventDrivenScheduler

    spec = make_spec(service_time=30.0)
    cfg = get_config(time_limit=20)

    sc_opt = make_scenario([("CUAV", 12)], T=500, specs={"CUAV": spec})
    opt = ModuleOpt(sc_opt, {"CUAV": spec}, cfg)
    _, rb_opt = opt.run()

    sc_ed = make_scenario([("CUAV", 12)], T=500, specs={"CUAV": spec})
    ed = EventDrivenScheduler(sc_ed, {"CUAV": spec}, cfg)
    _, rb_ed = ed.run()

    print(f"  算法2={rb_opt['departed_count']}  算法1(event)={rb_ed['departed_count']}")
    assert rb_opt["departed_count"] >= rb_ed["departed_count"], \
        f"算法2不应差于算法1: opt={rb_opt['departed_count']}, event={rb_ed['departed_count']}"
    print("✓ test_opt_at_least_as_good_as_greedy 通过")


def test_opt_single_type_ample_time():
    """单机型 + 充裕时长:算法2 应让全部飞机起飞。"""
    spec = make_spec(service_time=60.0)
    sc = make_scenario([("CUAV", 10)], T=3600, specs={"CUAV": spec})
    cfg = get_config(time_limit=20)
    opt = ModuleOpt(sc, {"CUAV": spec}, cfg)
    _, rb = opt.run()
    assert rb["departed_count"] == 10, \
        f"充裕时长下应全部起飞,实际 {rb['departed_count']}"
    print(f"  单机型充裕时长: 起飞 {rb['departed_count']} / 10")
    print("✓ test_opt_single_type_ample_time 通过")


def test_opt_multi_type_counterexample():
    """多机型反例:1 大 + 1 小, M=1 保障槽位, T=1200。

    论文表~\\ref{tab:multi}:大先出=0, 小先出=1, 最优=1。
    算法2 自由选择出库顺序,应得到最优 1(SMALL 先保障并起飞)。
    """
    big = make_spec(name="BIG", width=6.0, length=8.0, service_time=2400.0,
                    takeoff_interval=60.0, runway_occupancy=30.0,
                    taxi_speed=6.0, takeoff_roll_distance=150.0)
    small = make_spec(name="SMALL", width=2.0, length=3.0, service_time=600.0,
                     takeoff_interval=30.0, runway_occupancy=15.0,
                     taxi_speed=8.0, takeoff_roll_distance=80.0)
    specs = {"BIG": big, "SMALL": small}

    # 1 个保障槽位:crew=3, crew_per_plane=3 → M=1;牵引车一次载 2 架(同批出)
    sc = make_scenario([("BIG", 1), ("SMALL", 1)], T=1200, specs=specs)
    cfg = get_config(crew_per_plane=3, total_crew=3, tow_capacity=2,
                     time_limit=20)

    opt = ModuleOpt(sc, specs, cfg)
    _, rb = opt.run()

    print(f"  多机型反例(1大+1小, M=1, T=1200): 算法2 起飞 {rb['departed_count']} (最优=1)")
    assert rb["departed_count"] == 1, \
        f"算法2 应找到最优 1,实际 {rb['departed_count']}"
    # 起飞的应是 SMALL(BIG 的 2400s 保障在 1200s 内做不完)
    departed = [p for p in opt.planes if p.departed]
    assert all(p.aircraft_type == "SMALL" for p in departed), \
        f"应只有 SMALL 起飞,实际机型 {[p.aircraft_type for p in departed]}"
    print("✓ test_opt_multi_type_counterexample 通过")


def test_opt_solution_feasibility():
    """校验算法2 解的物理可行性:同 lane 起飞间隔、保障并发数、起飞截止。"""
    spec = make_spec(service_time=40.0, takeoff_interval=15.0, runway_occupancy=8.0)
    sc = make_scenario([("CUAV", 8)], T=400, specs={"CUAV": spec})
    cfg = get_config(crew_per_plane=2, total_crew=4,  # M_svc=2
                     time_limit=20)
    opt = ModuleOpt(sc, {"CUAV": spec}, cfg)
    _, rb = opt.run()

    departed = [p for p in opt.planes if p.departed]
    assert departed, "应至少有飞机起飞"

    # 1) 起飞截止:takeoff + runway_occupancy ≤ T
    for p in departed:
        assert p.takeoff_time + p.spec.runway_occupancy <= sc.duration_sec + 1e-6, \
            f"飞机 {p.id} 超过仿真截止时刻"

    # 2) 同一虚拟跑道上的起飞间隔 ≥ takeoff_interval
    from collections import defaultdict
    by_lane = defaultdict(list)
    for p in departed:
        by_lane[p.runway_id].append(p)
    for lane_id, planes in by_lane.items():
        times = sorted(p.takeoff_time for p in planes)
        for a, b in zip(times, times[1:]):
            assert b - a >= p.spec.takeoff_interval - 1e-6, \
                f"lane {lane_id} 上起飞间隔违反: {b-a} < {p.spec.takeoff_interval}"

    # 3) 保障并发数 ≤ M_svc = total_crew // crew_per_plane = 2
    M_svc = cfg["service"]["total_crew"] // cfg["service"]["crew_per_plane"]
    intervals = [(p.service_start_time, p.service_end_time) for p in departed]
    # 按起点扫描最大重叠
    events = []
    for s, e in intervals:
        events.append((s, 1))
        events.append((e, -1))
    events.sort()
    cur = max_overlap = 0
    for _, d in events:
        cur += d
        max_overlap = max(max_overlap, cur)
    assert max_overlap <= M_svc, \
        f"保障并发 {max_overlap} 超过槽位数 {M_svc}"

    print(f"  解可行性校验: {len(departed)} 架, 最大保障并发 {max_overlap}/{M_svc}, "
          f"lane 间隔/截止均满足")
    print("✓ test_opt_solution_feasibility 通过")


if __name__ == "__main__":
    test_opt_runs()
    test_opt_at_least_as_good_as_greedy()
    test_opt_single_type_ample_time()
    test_opt_multi_type_counterexample()
    test_opt_solution_feasibility()
    print("\n所有 ModuleOpt(算法2) 测试通过!")
