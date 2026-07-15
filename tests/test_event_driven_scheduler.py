"""EventDrivenScheduler 集成测试。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.models import Scenario, Hangar, Apron, Runway, Channel, AircraftSpec
from airport_sim.event_scheduler import EventDrivenScheduler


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
    """创建一个小场景,停机坪空间有限,service_time 短,适合验证事件驱动。"""
    base_lat, base_lon = 25.615, 116.0
    dlat_10m = 10.0 / 111000.0
    dlon_10m = 10.0 / (111000.0 * 0.9)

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
        name="event_driven_test",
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


def test_event_driven_runs():
    """测试 EventDrivenScheduler 能正常跑完并产生起飞结果。"""
    scenario = make_scenario(aircraft_count=10)
    specs = {"CUAV": make_spec(service_time=60.0)}
    config = get_config()

    scheduler = EventDrivenScheduler(scenario, specs, config)
    result_a, result_b = scheduler.run()

    assert result_a is not None
    assert result_b is not None
    assert len(result_a["planes"]) == 10
    print(f"  事件驱动调度: 摆放 {sum(1 for p in result_a['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b['departed_count']} 架")
    print("✓ test_event_driven_runs 通过")


def test_event_driven_vs_rolling():
    """验证事件驱动与滚动窗口在简单场景下结果一致或更优。"""
    from main import RollingScheduler

    scenario = make_scenario(aircraft_count=10)
    specs = {"CUAV": make_spec(service_time=60.0)}
    config = get_config()

    scheduler_ed = EventDrivenScheduler(scenario, specs, config)
    result_a_ed, result_b_ed = scheduler_ed.run()

    scenario2 = make_scenario(aircraft_count=10)
    scheduler_r = RollingScheduler(scenario2, specs, config, window_size=60)
    result_a_r, result_b_r = scheduler_r.run()

    print(f"  EventDriven: 摆放 {sum(1 for p in result_a_ed['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b_ed['departed_count']} 架")
    print(f"  Rolling:     摆放 {sum(1 for p in result_a_r['planes'] if p.apron_name)} 架, "
          f"起飞 {result_b_r['departed_count']} 架")

    assert result_b_ed["departed_count"] >= result_b_r["departed_count"], \
        f"事件驱动不应比滚动窗口差: ED={result_b_ed['departed_count']}, R={result_b_r['departed_count']}"
    print("✓ test_event_driven_vs_rolling 通过")


def test_gap_filling_in_event_driven():
    """验证事件驱动模式下,飞机起飞后槽位被释放并回填。"""
    scenario = make_scenario(aircraft_count=8)
    specs = {"CUAV": make_spec(service_time=30.0)}
    config = get_config()

    scheduler = EventDrivenScheduler(scenario, specs, config)
    result_a, result_b = scheduler.run()

    slots = scheduler.module_a.apron_slots["Apron1"]
    total_slot_created = len(slots["slots"])
    placed = sum(1 for p in result_a["planes"] if p.apron_name)
    print(f"  摆放 {placed} 架, 起飞 {result_b['departed_count']} 架, "
          f"总创建槽位数 {total_slot_created}")

    assert total_slot_created <= placed, \
        f"槽位应该被复用,created={total_slot_created}, placed={placed}"
    print("✓ test_gap_filling_in_event_driven 通过")


if __name__ == "__main__":
    test_event_driven_runs()
    test_event_driven_vs_rolling()
    test_gap_filling_in_event_driven()
    print("\n所有 EventDrivenScheduler 测试通过!")
