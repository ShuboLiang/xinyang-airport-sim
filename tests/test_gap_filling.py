"""GapFillingPlacement 摆放策略单元测试。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.models import Apron, AircraftSpec, Plane
from airport_sim.module_a.strategies import GapFillingPlacement


def make_apron():
    """创建一个长方形停机坪,长边沿 x 轴。"""
    # 100m x 40m 的矩形,原点在 (0,0)
    polygon_xy = [
        [0.0, 0.0],
        [100.0, 0.0],
        [100.0, 40.0],
        [0.0, 40.0],
    ]
    return Apron(name="TestApron", polygon_latlon=[], polygon_xy=polygon_xy)


def make_spec(name="CUAV", width=3.0, length=5.0):
    return AircraftSpec(
        name=name,
        length=length,
        width=width,
        service_time=100.0,
        takeoff_interval=10.0,
        runway_occupancy=10.0,
        taxi_speed=5.0,
        takeoff_roll_distance=50.0,
    )


def test_basic_placement():
    """测试基本摆放功能。"""
    apron = make_apron()
    strategy = GapFillingPlacement()
    spec = make_spec()
    planes = [Plane(id=i, aircraft_type="CUAV", spec=spec) for i in range(1, 4)]

    placed, slots = strategy.place(
        apron, planes,
        spacing_ratio=0.5,
        edge_margin=5.0,
    )

    assert placed == 3, f"期望摆放 3 架,实际 {placed}"
    assert len(slots["slots"]) == 3
    assert all(s["occupied"] for s in slots["slots"])
    assert slots["slots"][0]["start_u"] == 5.0  # edge_margin
    print("✓ test_basic_placement 通过")


def test_gap_filling():
    """测试释放槽位后新飞机优先回填。"""
    apron = make_apron()
    strategy = GapFillingPlacement()
    spec = make_spec()

    # 先摆 3 架飞机
    planes = [Plane(id=i, aircraft_type="CUAV", spec=spec) for i in range(1, 4)]
    placed, slots = strategy.place(apron, planes, spacing_ratio=0.5, edge_margin=5.0)
    assert placed == 3

    # 释放中间槽位 (slot_id=1, plane_id=2)
    slots["slots"][1]["occupied"] = False
    slots["slots"][1]["plane_id"] = None

    # 新来 1 架飞机,应该填到 slot_id=1,而不是新增 slot_id=3
    new_planes = [Plane(id=4, aircraft_type="CUAV", spec=spec)]
    placed, slots = strategy.place(apron, new_planes, spacing_ratio=0.5, edge_margin=5.0, slots=slots)

    assert placed == 1
    assert len(slots["slots"]) == 3, f"应该还是 3 个槽位,实际 {len(slots['slots'])}"
    assert slots["slots"][1]["occupied"] is True
    assert slots["slots"][1]["plane_id"] == 4
    print("✓ test_gap_filling 通过")


def test_extend_when_no_gap():
    """测试没有空位时向尾部扩展。"""
    apron = make_apron()
    strategy = GapFillingPlacement()
    spec = make_spec()

    # 摆满 3 架
    planes = [Plane(id=i, aircraft_type="CUAV", spec=spec) for i in range(1, 4)]
    placed, slots = strategy.place(apron, planes, spacing_ratio=0.5, edge_margin=5.0)
    assert placed == 3

    # 再来 1 架,没有空位,应该新增槽位
    new_planes = [Plane(id=4, aircraft_type="CUAV", spec=spec)]
    placed, slots = strategy.place(apron, new_planes, spacing_ratio=0.5, edge_margin=5.0, slots=slots)

    assert placed == 1
    assert len(slots["slots"]) == 4
    assert slots["slots"][3]["occupied"] is True
    print("✓ test_extend_when_no_gap 通过")


def test_release_slot_interface():
    """测试 ModuleA 的 release_slot 接口能正确释放槽位。"""
    from airport_sim.module_a import ModuleA
    from airport_sim.models import Scenario, Hangar

    scenario = Scenario(
        name="test",
        start_time="2026-06-27 15:00:00",
        end_time="2026-06-27 16:00:00",
        duration_sec=3600,
        hangars=[
            Hangar(
                name="H1",
                position_latlon=[25.615, 116.0],
                polygon_latlon=[],
                capacity=10,
                aircraft_type="CUAV",
                aircraft_count=3,
            )
        ],
        aprons=[make_apron()],
        ref_lat=25.615,
    )
    specs = {"CUAV": make_spec()}
    config = {
        "module_a": {"allocation_strategy": "balanced", "placement_strategy": "gap_filling"},
        "module_b": {"scheduling_strategy": "earliest_ready_first", "runway_split_strategy": "greedy_maximize"},
        "tow_vehicle": {"count": 1, "capacity": 8, "speed_mps": 8.0, "safety_distance_m": 200},
        "apron": {"spacing_ratio": 0.5, "edge_margin": 5.0},
        "service": {"total_crew": 50, "crew_per_plane": 3, "transfer_time": 300, "always_on": True},
        "runway_split": {"min_lane_width": 12.0, "segment_safety_margin": 50.0, "max_segments": 6, "max_lanes": 8},
        "channel": {"capacity": 2, "traversal_extra_time": 10},
    }

    module_a = ModuleA(scenario, specs, config)
    module_a._create_planes()
    module_a.run_batch(float("inf"))

    # 此时应该有 3 个 occupied 槽位
    slots = module_a.apron_slots["TestApron"]
    assert isinstance(slots, dict)
    assert len(slots["slots"]) == 3
    assert all(s["occupied"] for s in slots["slots"])

    # 释放飞机 id=2 的槽位
    module_a.release_slot("TestApron", 2)
    assert slots["slots"][1]["occupied"] is False
    assert slots["slots"][1]["plane_id"] is None
    print("✓ test_release_slot_interface 通过")


if __name__ == "__main__":
    test_basic_placement()
    test_gap_filling()
    test_extend_when_no_gap()
    test_release_slot_interface()
    print("\n所有 GapFilling 测试通过!")
