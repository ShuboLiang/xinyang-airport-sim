"""相邻 lane 不能同时起飞的约束测试。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.module_b.strategies import EarliestReadyFirst


def make_runways(n_lane=5):
    """创建 1 段 n 条虚拟跑道。"""
    runways = []
    for l in range(n_lane):
        runways.append({
            "id": f"R1-{l+1}",
            "segment": 0,
            "lane": l,
            "center_xy": [50.0, l * 10.0],
            "next_available_time": 0.0,
            "takeoff_count": 0,
            "occupancy": [],
        })
    return runways


def make_channel_state():
    return {
        "Ch1": {
            "name": "Ch1",
            "capacity": 10,
            "occupancy": [],
            "length": 100.0,
            "entry_xy": [0.0, 0.0],
            "apron_name": "Apron1",
        }
    }


def make_channels_map():
    return {
        "Apron1": [{
            "name": "Ch1",
            "length": 100.0,
            "entry_xy": [0.0, 0.0],
            "capacity": 10,
        }]
    }


def make_plane(pid, ready_time=1.0, runway_occupancy=10.0, takeoff_interval=0.0):
    from airport_sim.models import Plane, AircraftSpec
    spec = AircraftSpec(
        name="CUAV",
        length=5.0,
        width=3.0,
        service_time=0.0,
        takeoff_interval=takeoff_interval,
        runway_occupancy=runway_occupancy,
        taxi_speed=100.0,  # 滑行很快,ready 后几乎立刻到跑道
        takeoff_roll_distance=50.0,
    )
    p = Plane(id=pid, aircraft_type="CUAV", spec=spec)
    p.ready_time = ready_time
    p.apron_name = "Apron1"
    p.slot_x = 0.0
    p.slot_y = 0.0
    return p


def test_adjacent_lane_conflict():
    """5 架飞机同时 ready,相邻 lane 不能同时起飞。"""
    runways = make_runways(5)
    channel_state = make_channel_state()
    channels_map = make_channels_map()

    planes = [make_plane(i, ready_time=1.0, runway_occupancy=10.0, takeoff_interval=0.0) for i in range(1, 6)]

    scheduler = EarliestReadyFirst()
    result = scheduler.schedule(
        planes, runways, channels_map,
        sim_duration=1000.0,
        config={"channel": {"capacity": 10, "traversal_extra_time": 0}},
        aprons=None,
    )

    print(f"  起飞 {result['departed_count']} 架")
    for p in planes:
        if p.departed:
            print(f"    飞机 {p.id}: 跑道 {p.runway_id}, 起飞时刻 {p.takeoff_time:.1f}s")

    # 验证相邻 lane 的起飞时间不重叠
    occupied_intervals = {}
    for rw in runways:
        occupied_intervals[rw["id"]] = rw.get("occupancy", [])

    for rw in runways:
        rw_id = rw["id"]
        for occ in rw.get("occupancy", []):
            for nb in [r for r in runways if r is not rw and abs(r["lane"] - rw["lane"]) == 1]:
                for nb_occ in nb.get("occupancy", []):
                    assert occ[1] <= nb_occ[0] or occ[0] >= nb_occ[1], \
                        f"相邻跑道 {rw_id} 和 {nb['id']} 同时起飞: {occ} vs {nb_occ}"

    print("✓ test_adjacent_lane_conflict 通过")


def test_non_adjacent_can_overlap():
    """间隔一条 lane 的跑道可以同时起飞。"""
    runways = make_runways(5)
    channel_state = make_channel_state()
    channels_map = make_channels_map()

    # 2 架飞机同时 ready,跑道足够,应该能同时起飞在 R1-1 和 R1-3
    planes = [make_plane(1, ready_time=1.0), make_plane(2, ready_time=1.0)]

    scheduler = EarliestReadyFirst()
    result = scheduler.schedule(
        planes, runways, channels_map,
        sim_duration=1000.0,
        config={"channel": {"capacity": 10, "traversal_extra_time": 0}},
        aprons=None,
    )

    print(f"  起飞 {result['departed_count']} 架")
    for p in planes:
        if p.departed:
            print(f"    飞机 {p.id}: 跑道 {p.runway_id}, 起飞时刻 {p.takeoff_time:.1f}s")

    assert result["departed_count"] == 2
    # 两架飞机应该都能在 2.0s 起飞(ready 1s + 滑行 1s,跑道 R1-1 和 R1-3 不相邻)
    assert planes[0].takeoff_time == 2.0
    assert planes[1].takeoff_time == 2.0
    print("✓ test_non_adjacent_can_overlap 通过")


if __name__ == "__main__":
    test_adjacent_lane_conflict()
    test_non_adjacent_can_overlap()
    print("\n所有 lane 冲突测试通过!")
