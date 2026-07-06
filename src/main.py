"""机场飞机调度算法示例运行脚本.

用法示例:
    python src/main.py --scn data/AirportSim2.xml --config config/aircraft_specs.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# 允许从 src/ 运行并导入 src/airport_sim
sys.path.insert(0, str(Path(__file__).resolve().parent))

from airport_sim.parking_allocator import (
    AircraftSpec,
    allocate_aircraft_to_aprons,
    parking_summary,
)
from airport_sim.scn_parser import parse_scn, scenario_duration_s, scenario_summary
from airport_sim.takeoff_scheduler import schedule_takeoffs, schedule_summary


def load_aircraft_specs(config_path: str, aircraft_type: str) -> dict[str, float]:
    """从 JSON 配置文件加载机型规格."""
    data = json.loads(Path(config_path).read_text(encoding="utf-8"))
    if aircraft_type not in data:
        raise ValueError(
            f"配置文件中没有机型 '{aircraft_type}'，可用机型: {list(data.keys())}"
        )
    return data[aircraft_type]


def build_args_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="机场飞机调度算法演示")
    parser.add_argument(
        "--scn",
        default="data/AirportSim2.xml",
        help="仿真场景文件路径（默认: data/AirportSim2.xml）",
    )
    parser.add_argument(
        "--config",
        default="config/aircraft_specs.json",
        help="机型规格配置文件路径（默认: config/aircraft_specs.json）",
    )
    parser.add_argument(
        "--aircraft-type",
        default=None,
        help="覆盖 scn 中的机型名称；不指定则使用机库中的 AircraftRecs",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=None,
        help="覆盖 scn 中的飞机数量；不指定则使用机库中的 AircraftRecCount",
    )
    parser.add_argument(
        "--tow-capacity",
        type=int,
        default=8,
        help="牵引车单次最大拖运数量（默认: 8）",
    )
    parser.add_argument(
        "--spacing-ratio",
        type=float,
        default=0.5,
        help="飞机间隔为宽度的多少倍（默认: 0.5）",
    )
    parser.add_argument(
        "--duration-min",
        type=float,
        default=None,
        help="仿真时长（分钟）；默认使用 scn 文件中的起止时间",
    )
    parser.add_argument(
        "--strategy",
        choices=["balanced", "fill_closest"],
        default="balanced",
        help="停机坪分配策略（默认: balanced）",
    )
    parser.add_argument(
        "--personnel-per-apron",
        type=int,
        default=4,
        help="每个停机坪同时保障的飞机数量/班组数（默认: 4）",
    )
    parser.add_argument(
        "--runway-occupancy-s",
        type=float,
        default=60.0,
        help="每次起飞占用跑道时长（秒，默认: 60）",
    )
    parser.add_argument(
        "--separation-s",
        type=float,
        default=30.0,
        help="同跑道相邻起飞最小间隔（秒，默认: 30）",
    )
    parser.add_argument(
        "--channel-capacity",
        type=int,
        default=1,
        help="每条停机坪-跑道通道同时可通行飞机数（默认: 1）",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_args_parser()
    args = parser.parse_args(argv)

    # 1. 解析场景
    scenario = parse_scn(args.scn)
    print(scenario_summary(scenario))
    print()

    if not scenario.hangars:
        print("错误：场景中没有机库", file=sys.stderr)
        return 1

    hangar = scenario.hangars[0]
    aircraft_type = args.aircraft_type or hangar.aircraft_type
    aircraft_count = args.count if args.count is not None else hangar.aircraft_count

    if not aircraft_type:
        print("错误：无法确定飞机机型，请使用 --aircraft-type 指定", file=sys.stderr)
        return 1

    # 2. 加载机型规格
    try:
        spec_data = load_aircraft_specs(args.config, aircraft_type)
    except (FileNotFoundError, ValueError) as e:
        print(f"错误：{e}", file=sys.stderr)
        return 1

    aircraft_specs = [
        AircraftSpec(aircraft_id=f"AC{i + 1:03d}", **spec_data)
        for i in range(aircraft_count)
    ]
    print(
        f"使用机型: {aircraft_type}, 数量: {aircraft_count}, "
        f"尺寸: {spec_data['length_m']}m x {spec_data['width_m']}m, "
        f"保障: {spec_data['service_time_s']}s"
    )
    print()

    # 3. 停机坪摆放
    allocation = allocate_aircraft_to_aprons(
        scenario,
        aircraft_specs,
        tow_capacity=args.tow_capacity,
        spacing_ratio=args.spacing_ratio,
        margin_m=3.0,
        strategy=args.strategy,
    )
    print(parking_summary(allocation))
    print()

    # 4. 起飞调度
    duration_s = (
        args.duration_min * 60.0
        if args.duration_min is not None
        else scenario_duration_s(scenario)
    )
    spec_map = {a.aircraft_id: a for a in aircraft_specs}
    schedule = schedule_takeoffs(
        scenario,
        allocation,
        spec_map,
        simulation_duration_s=duration_s,
        runway_occupancy_s=args.runway_occupancy_s,
        separation_s=args.separation_s,
        tow_speed_ms=3.0,
        personnel_per_apron=args.personnel_per_apron,
        channel_capacity_per_route=args.channel_capacity,
    )
    print(schedule_summary(schedule, duration_s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
