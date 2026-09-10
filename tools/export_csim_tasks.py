#!/usr/bin/env python3
"""离线把 schedule.csv / schedule_tasks.json 转为想定 CSimTask XML。

调度入口(src/main.py、src/multi_airport_main.py)已在跑完后直接写出
schedule_tasks.xml,一般不需要再走本脚本。本工具用于对已有 CSV/JSON 补导出。

用法:
  python tools/export_csim_tasks.py \\
      --tasks output/schedules/schedule.csv \\
      --scenario data/AirportSim2.xml \\
      --out output/schedules/schedule_tasks.xml
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from airport_sim.csim_export import export_from_file
from airport_sim.scn_parser import parse_scenario


def main() -> None:
    parser = argparse.ArgumentParser(description="离线导出想定路径点 + CSimTask XML")
    parser.add_argument(
        "--tasks",
        type=Path,
        default=ROOT / "output" / "schedules" / "schedule.csv",
        help="输入任务文件,支持 schedule.csv 或 schedule_tasks.json",
    )
    parser.add_argument(
        "--scenario",
        type=Path,
        default=ROOT / "data" / "AirportSim2.xml",
        help="想定 XML,用于读取停机坪高度、参考纬度与机库名",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "output" / "schedules" / "schedule_tasks.xml",
    )
    parser.add_argument("--hangar", default=None, help="Dispatch 执行体,默认「飞机机库 1」")
    parser.add_argument("--base-time", default="15:00:00", help="仿真起点 HH:MM:SS")
    parser.add_argument(
        "--task-delay",
        type=int,
        default=3,
        help="除 Dispatch 外的任务统一延后秒数 (默认 3)",
    )
    args = parser.parse_args()

    scenario = parse_scenario(args.scenario) if args.scenario and args.scenario.exists() else None
    info = export_from_file(
        args.tasks,
        args.out,
        scenario,
        args.hangar,
        args.base_time,
        args.task_delay,
    )
    print(f"已写入: {info['out_path']}")
    print(
        f"路径点 {info['waypoints']} | 实体 {info['entities']} | "
        f"Dispatch 批次 {info['dispatch_groups']} | 任务 {info['total_tasks']}"
    )
    print("停机坪平均高度:", info["apron_heights"])
    print(f"ref_lat={info['ref_lat']:.6f}")


if __name__ == "__main__":
    main()
