import sys
sys.path.insert(0, 'src')
from airport_sim import parse_scenario
from airport_sim.geo import distance_m
from airport_sim.module_b import ModuleB
import json as _json
from airport_sim.models import AircraftSpec
from airport_sim.module_a import ModuleA

scn = parse_scenario('data/AirportSim2.xml')

raw = _json.load(open('config/aircraft_specs.json', encoding='utf-8'))
specs = {name: AircraftSpec(**{**d, 'description': d.get('description', '')}) for name, d in raw.items()}
config = _json.load(open('config/sim_config.json', encoding='utf-8'))

module_a = ModuleA(scn, specs, config)
result_a = module_a.run()

module_b = ModuleB(scn, specs, config, result_a)
module_b._split_runways()
module_b._match_channels()

print('=== 通道匹配结果 ===')
for apron_name, chs in module_b.channels_map.items():
    print(f'{apron_name}: {[c["name"] for c in chs]}')

print()
print('=== 各通道终点到跑道及各分段中心的距离 ===')
for rw in scn.runways:
    rw_center = [(rw.bounds['min_x'] + rw.bounds['max_x']) / 2,
                 (rw.bounds['min_y'] + rw.bounds['max_y']) / 2]
    print(f'跑道 {rw.name} 中心: {rw_center}')
    for lane in module_b.runway_lanes:
        print(f'  分段 {lane["id"]} 中心: {lane["center_xy"]}')
    print()
    for ch in scn.channels:
        ch_end = ch.route_xy[-1]
        d_rw = distance_m(ch_end, rw_center)
        print(f'  通道 {ch.name} 终点 {ch_end} 到跑道中心距离: {d_rw:.1f}m')
        for lane in module_b.runway_lanes[:4]:
            d_lane = distance_m(ch_end, lane['center_xy'])
            print(f'    到 {lane["id"]}: {d_lane:.1f}m')
        if len(module_b.runway_lanes) > 4:
            print(f'    ... 还有 {len(module_b.runway_lanes) - 4} 个分段')
        print()
