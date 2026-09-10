"""CSimTask XML 导出单元测试。"""
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.csim_export import export_from_planes, entity_name, path_point_name
from airport_sim.geo import latlon_to_xy, xy_to_latlon
from airport_sim.models import (
    AircraftSpec, Apron, Hangar, Plane, Runway, Scenario,
)
from airport_sim.scn_parser import parse_scenario


def make_spec():
    return AircraftSpec(
        name="CUAV", length=5.0, width=3.0, service_time=60.0,
        takeoff_interval=10.0, runway_occupancy=10.0,
        taxi_speed=5.0, takeoff_roll_distance=50.0,
    )


def make_plane(pid, apron, row, col, slot_xy, depart, ready, takeoff, channel="通道1"):
    spec = make_spec()
    p = Plane(id=pid, aircraft_type="CUAV", spec=spec)
    p.apron_name = apron
    p.slot_row = row
    p.slot_col = col
    p.slot_x, p.slot_y = slot_xy
    p.depart_time = depart
    p.ready_time = ready
    p.takeoff_time = takeoff
    p.channel_name = channel
    p.departed = True
    return p


def make_scenario(ref_lat=25.615):
    apron_latlon = [
        [ref_lat, 119.46],
        [ref_lat, 119.47],
        [ref_lat + 0.001, 119.47],
        [ref_lat + 0.001, 119.46],
    ]
    from airport_sim.geo import polygon_to_xy
    return Scenario(
        name="csim_test",
        start_time="2026-06-27 15:00:00",
        end_time="2026-06-27 16:00:00",
        duration_sec=3600,
        hangars=[Hangar(
            name="机库 1", position_latlon=[ref_lat, 119.46],
            polygon_latlon=[], capacity=10, aircraft_type="CUAV",
            aircraft_count=2,
        )],
        aprons=[Apron(
            name="停机坪1", polygon_latlon=apron_latlon,
            polygon_xy=polygon_to_xy(apron_latlon, ref_lat),
            avg_height=11.5,
        )],
        runways=[Runway(name="跑道1", polygon_latlon=apron_latlon,
                        polygon_xy=polygon_to_xy(apron_latlon, ref_lat))],
        channels=[],
        ref_lat=ref_lat,
    )


def test_xy_latlon_roundtrip():
    ref_lat = 25.615
    lat, lon = 25.618, 119.470
    xy = latlon_to_xy([lat, lon], ref_lat)
    back = xy_to_latlon(xy, ref_lat)
    assert abs(back[0] - lat) < 1e-9
    assert abs(back[1] - lon) < 1e-9
    print("✓ test_xy_latlon_roundtrip 通过")


def test_export_from_planes_xml():
    scenario = make_scenario()
    slot_xy = latlon_to_xy([25.616, 119.468], scenario.ref_lat)
    planes = [
        make_plane(1, "停机坪1", 0, 0, slot_xy, depart=10, ready=100, takeoff=130),
        make_plane(2, "停机坪1", 0, 1, slot_xy, depart=10, ready=110, takeoff=140),
    ]
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "schedule_tasks.xml"
        info = export_from_planes(planes, scenario, out, task_delay=3)
        text = out.read_text(encoding="utf-8")

    assert info["entities"] == 2
    assert info["dispatch_groups"] == 1
    assert info["waypoints"] == 2
    assert info["total_tasks"] == 1 + 2 * 3
    assert 'TaskType" Value="Dispatch"' in text
    assert 'TaskType" Value="MoveToPoint"' in text
    assert 'TaskType" Value="MoveAlongRoute"' in text
    assert 'TaskType" Value="TakeOff"' in text
    assert "Support" not in text
    assert entity_name("CUAV", 1) in text
    assert entity_name("CUAV", 2) in text
    assert path_point_name("停机坪1", 0, 0) in text
    assert 'Executant" Value="飞机机库 1"' in text
    assert 'StartTime" Value="10"' in text
    assert 'StartTime" Value="13"' in text
    assert 'StartTime" Value="103"' in text
    assert 'StartTime" Value="133"' in text
    assert "11.500000" in text
    print("✓ test_export_from_planes_xml 通过")


def test_skip_not_departed():
    scenario = make_scenario()
    p = make_plane(1, "停机坪1", 0, 0, [0, 0], 10, 20, 30)
    p.departed = False
    with tempfile.TemporaryDirectory() as tmp:
        info = export_from_planes([p], scenario, Path(tmp) / "a.xml")
    assert info["entities"] == 0
    assert info["total_tasks"] == 0
    print("✓ test_skip_not_departed 通过")


def test_parse_apron_height_from_xml():
    xml_path = ROOT / "data" / "AirportSim2.xml"
    scenario = parse_scenario(xml_path)
    assert scenario.aprons
    for a in scenario.aprons:
        assert "停机坪" in a.name
        assert a.avg_height == 0.0
    print("✓ test_parse_apron_height_from_xml 通过")


if __name__ == "__main__":
    test_xy_latlon_roundtrip()
    test_export_from_planes_xml()
    test_skip_not_departed()
    test_parse_apron_height_from_xml()
    print("\n所有 CSim 导出测试通过!")
