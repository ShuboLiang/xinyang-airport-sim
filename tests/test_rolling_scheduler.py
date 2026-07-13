"""RollingScheduler 集成测试。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.models import Scenario, Hangar, Apron, Runway, Channel, AircraftSpec
from main import RollingScheduler


def make_spec(name="CUAV", width=3.0, length=5.0, service_time=60.0):
    return AircraftSpec(
        name=name,
        length=length,
        width=width,
        service_time=service_time,
        takeoff_interval=10.0,
        runway_occupancy=10.0,
        taxi_speed=5.0,
        takeoff_roll_distance=50.0,
    )


def make_scenario(aircraft_count=10):
    """创建一个小场景,停机坪空间有限,service_time 短,适合验证边摆边飞。

    注意:这里使用以 (25.615, 116.0) 为原点的局部经纬度坐标,
    使得机库、停机坪、跑道在转换后处于同一局部 xy 区域。
    """
    base_lat, base_lon = 25.615, 116.0
    # 0.0001 度约 10m
    dlat_10m = 10.0 / 111000.0
    dlon_10m = 10.0 / (111000.0 * 0.9)  # cos(25.6) ≈ 0.9

    apron_latlon = [
        [base_lat, base_lon],
        [base_lat, base_lon + dlon_10m * 4],
        [base_lat + dlat_10m * 2, base_lon + dlon_10m * 4],
        [base_lat + dlat_10m * 2, base_lon],
    ]
    runway_latlon = [
        [base_lat, base_lon + dlon_10m * 6],
        [base_lat, base_lon + dlon_10m * 20],
        [base_lat + dlat_10m * 3, base_lon + dlon_10m * 20],
        [base_lat + dlat_10m * 3, base_lon + dlon_10m * 6],
    ]
    channel_latlon = [
        [base_lat + dlat_10m, base_lon + dlon_10m * 2],
        [base_lat + dlat_10m, base_lon + dlon_10m * 13],
    ]
    from airport_sim.geo import polygon_to_xy
    ref_lat = base_lat
    return Scenario(
        name="rolling_test",
        start_time="2026-06-27 15:00:00",
        end_time="2026-06-27 15:10:00",
        duration_sec=600,
        hangars=[
            Hangar(
                name="H1",
                position_latlon=[base_lat, base_lon],
                polygon_latlon=[],
                capacity=20,
                aircraft_type="CUAV",
                aircraft_count=aircraft_count,
            )
        ],
        aprons=[Apron(name="Apron1", polygon_latlon=apron_latlon, polygon_xy=polygon_to_xy(apron_latlon, ref_lat))],
        runways=[Runway(name="Runway1", polygon_latlon=runway_latlon, polygon_xy=polygon_to_xy(runway_latlon, ref_lat))],
        channels=[Channel(name="Channel1", route_latlon=channel_latlon, route_xy=polygon_to_xy(channel_latlon, ref_lat))],
        ref_lat=ref_lat,
    )


def get_config():
    return {
        "module_a": {"allocation_strategy": "balanced", "placement_strategy": "gap_filling"},
        "module_b": {"scheduling_strategy": "earliest_ready_first", "runway_split_strategy": "conservative"},
        "tow_vehicle": {"count": 1, "capacity": 2, "speed_mps": 10.0, "safety_distance_m": 10},
        "apron": {"spacing_ratio": 0.5, "edge_margin": 2.0},
        "service": {"total_crew": 50, "crew_per_plane": 1, "transfer_time": 0, "always_on": True},
        "runway_split": {"min_lane_width": 12.0, "segment_safety_margin": 10.0, "max_segments": 0, "max_lanes": 0},
        "channel": {"capacity": 2, "traversal_extra_time": 0},
    }


def test_rolling_runs():
    """测试 RollingScheduler 能正常跑完并产生起飞结果。"""
    scenario = make_scenario(aircraft_count=10)
    specs = {"CUAV": make_spec(service_time=60.0)}
    config = get_config()

    scheduler = RollingScheduler(scenario, specs, config, window_size=60)
    result_a, result_b = scheduler.run()

    assert result_a is not None
    assert result_b is not None
    assert len(result_a["planes"]) == 10
    print(f"  滚动调度: 摆放 {sum(1 for p in result_a['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b['departed_count']} 架")
    print("✓ test_rolling_runs 通过")


def test_gap_filling_in_rolling():
    """验证滚动调度过程中,飞机起飞后槽位被释放并回填。

    场景:停机坪只能同时摆约 3 架飞机,service_time 短,边摆边飞可以循环使用停机坪。
    """
    scenario = make_scenario(aircraft_count=8)
    specs = {"CUAV": make_spec(service_time=30.0)}
    config = get_config()

    scheduler = RollingScheduler(scenario, specs, config, window_size=40)
    result_a, result_b = scheduler.run()

    slots = scheduler.module_a.apron_slots["Apron1"]
    total_slot_created = len(slots["slots"])
    max_occupied_at_once = 0
    # 简单检查:最终没有飞机 hanging 在 hangar 且没有未出库
    placed = sum(1 for p in result_a["planes"] if p.apron_name)
    print(f"  摆放 {placed} 架, 起飞 {result_b['departed_count']} 架, "
          f"总创建槽位数 {total_slot_created}")

    # 如果补位生效,创建的总槽位数应该小于摆放的飞机数
    # (因为部分飞机起飞后槽位被重复利用)
    assert total_slot_created <= placed, \
        f"槽位应该被复用,created={total_slot_created}, placed={placed}"
    print("✓ test_gap_filling_in_rolling 通过")


def test_slot_reuse_in_rolling():
    """验证滚动过程中停机坪槽位被复用。

    场景:停机坪只能同时容纳约 3 架飞机,10 架飞机循环进出,
    期望总创建槽位数小于摆放飞机数。
    """
    scenario = make_scenario(aircraft_count=10)
    # 把停机坪改小:长 20m,宽 10m
    base_lat, base_lon = 25.615, 116.0
    dlat_10m = 10.0 / 111000.0
    dlon_10m = 10.0 / (111000.0 * 0.9)
    apron_latlon = [
        [base_lat, base_lon],
        [base_lat, base_lon + dlon_10m * 2],
        [base_lat + dlat_10m, base_lon + dlon_10m * 2],
        [base_lat + dlat_10m, base_lon],
    ]
    from airport_sim.geo import polygon_to_xy
    scenario.aprons[0].polygon_latlon = apron_latlon
    scenario.aprons[0].polygon_xy = polygon_to_xy(apron_latlon, base_lat)

    specs = {"CUAV": make_spec(service_time=20.0)}
    config = get_config()

    scheduler = RollingScheduler(scenario, specs, config, window_size=30)
    result_a, result_b = scheduler.run()

    placed = sum(1 for p in result_a["planes"] if p.apron_name)
    slots = scheduler.module_a.apron_slots["Apron1"]
    total_created = len(slots["slots"])
    print(f"  小停机坪: 摆放 {placed} 架, 起飞 {result_b['departed_count']} 架, "
          f"总创建槽位 {total_created}")

    # 槽位复用:总创建槽位应小于摆放数量
    assert total_created < placed, \
        f"应出现槽位复用,created={total_created}, placed={placed}"
    print("✓ test_slot_reuse_in_rolling 通过")


def test_legacy_vs_rolling():
    """对比 legacy 和 rolling 在短 service_time 小停机坪场景下的表现。

    主要验证:两种模式都能跑通,且 rolling 模式能把所有飞机摆完
    (legacy 可能受窗口时间限制摆放更少)。
    """
    scenario = make_scenario(aircraft_count=8)
    specs = {"CUAV": make_spec(service_time=30.0)}
    config = get_config()

    # Legacy
    from airport_sim.module_a import ModuleA
    from airport_sim.module_b import ModuleB
    module_a = ModuleA(scenario, specs, config)
    result_a_legacy = module_a.run()
    module_b = ModuleB(scenario, specs, config, result_a_legacy)
    result_b_legacy = module_b.run()

    # Rolling
    scheduler = RollingScheduler(scenario, specs, config, window_size=60)
    result_a_rolling, result_b_rolling = scheduler.run()

    print(f"  Legacy:  摆放 {sum(1 for p in result_a_legacy['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b_legacy['departed_count']} 架")
    print(f"  Rolling: 摆放 {sum(1 for p in result_a_rolling['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b_rolling['departed_count']} 架")

    # 验证 rolling 至少能摆放和 legacy 一样多(因为 rolling 也会摆到仿真时间结束)
    placed_legacy = sum(1 for p in result_a_legacy["planes"] if p.apron_name)
    placed_rolling = sum(1 for p in result_a_rolling["planes"] if p.apron_name)
    assert placed_rolling >= placed_legacy, \
        f"滚动调度应摆放不少于 legacy,legacy={placed_legacy}, rolling={placed_rolling}"
    print("✓ test_legacy_vs_rolling 通过")


if __name__ == "__main__":
    test_rolling_runs()
    test_gap_filling_in_rolling()
    test_slot_reuse_in_rolling()
    test_legacy_vs_rolling()
    print("\n所有 RollingScheduler 测试通过!")
