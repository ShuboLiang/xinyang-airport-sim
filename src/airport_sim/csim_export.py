"""将调度结果转为想定 CSimTask XML,并生成停机位 JSWayPoint。

任务类型:
  Dispatch / MoveToPoint / MoveAlongRoute / TakeOff
保障(Support)无对应想定任务类型,跳过。

StartTime: 相对仿真起点的秒数。
Dispatch 不偏移,其他任务统一延后 task_delay 秒。
实体名: {type}#{plane_id:02d}
MoveToPoint.CtrlObjName: 路径点「路径点 停机坪-row-col」
路径点坐标: 纬度,经度,高度(停机坪区域顶点高度平均值)

主入口 export_from_planes() 由 main.py / multi_airport_main.py 在调度完成后直接调用。
export_from_file() 保留 csv/json 离线转换(兼容旧输出)。
"""
from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

from .geo import xy_to_latlon
from .models import Plane, Scenario

TYPE_ORD = {
    "Dispatch": 0,
    "MoveToPoint": 1,
    "MoveAlongRoute": 2,
    "TakeOff": 3,
}

DEFAULT_HANGAR = "飞机机库 1"
DEFAULT_BASE_HMS = "15:00:00"


def parse_clock(t: str, base_sec: int) -> int:
    h, m, s = map(int, t.split(":"))
    return h * 3600 + m * 60 + s - base_sec


def parse_clock_optional(t: str | None, base_sec: int) -> int | None:
    if not t:
        return None
    return parse_clock(t, base_sec)


def entity_name(entity_type: str, plane_id: int) -> str:
    return f"{entity_type}#{plane_id:02d}"


def esc(s: object) -> str:
    return (
        str(s)
        .replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def path_point_name(apron: str, row: int, col: int) -> str:
    return f"路径点 {apron}-{row}-{col}"


def format_point(lat: float, lon: float, height: float) -> str:
    return f"{lat:.10f},{lon:.10f},{height:.6f},0,0,0,0,0,0,0,0"


def item_waypoint(name: str, lat: float, lon: float, height: float) -> str:
    return f"""      <Item ItemClass="JSWayPoint" Name="" ID="0">
        <Parameter Name="Side" Value="1"/>
        <Parameter Name="CtrlObjName" Value="{esc(name)}"/>
        <Parameter Name="Point" Value="{format_point(lat, lon, height)}"/>
      </Item>"""


def item_dispatch(start: int, hangar: str, group: list[dict]) -> str:
    names = ";".join(x["name"] for x in sorted(group, key=lambda x: x["pid"])) + ";"
    n = len(group)
    return f"""      <Item ItemClass="CSimTask" Name="" ID="-1">
        <Parameter Name="Executant" Value="{esc(hangar)}"/>
        <Parameter Name="TaskName" Value="任务"/>
        <Parameter Name="TaskType" Value="Dispatch"/>
        <Parameter Name="StartTime" Value="{start}"/>
        <Parameter Name="DispatchNum" Value="{n}"/>
        <Parameter Name="IsSpecifyName" Value="1"/>
        <Parameter Name="EntityName" Value="{esc(names)}"/>
        <Parameter Name="TakeOffNow" Value="0"/>
      </Item>"""


def item_moveto(e: dict) -> str:
    return f"""      <Item ItemClass="CSimTask" Name="" ID="-1">
        <Parameter Name="Executant" Value="{esc(e['name'])}"/>
        <Parameter Name="TaskName" Value="运动到点"/>
        <Parameter Name="TaskType" Value="MoveToPoint"/>
        <Parameter Name="StartTime" Value="{e['moveto_t']}"/>
        <Parameter Name="CtrlObjName" Value="{esc(e['path_point'])}"/>
      </Item>"""


def item_movealong(e: dict) -> str:
    return f"""      <Item ItemClass="CSimTask" Name="" ID="-1">
        <Parameter Name="Executant" Value="{esc(e['name'])}"/>
        <Parameter Name="TaskName" Value="任务"/>
        <Parameter Name="TaskType" Value="MoveAlongRoute"/>
        <Parameter Name="StartTime" Value="{e['movealong_t']}"/>
        <Parameter Name="CtrlObjName" Value="{esc(e['channel'])}"/>
        <Parameter Name="Checked" Value="0"/>
        <Parameter Name="RouteList" Value=""/>
      </Item>"""


def item_takeoff(e: dict) -> str:
    return f"""      <Item ItemClass="CSimTask" Name="" ID="-1">
        <Parameter Name="Executant" Value="{esc(e['name'])}"/>
        <Parameter Name="TaskName" Value="任务"/>
        <Parameter Name="TaskType" Value="TakeOff"/>
        <Parameter Name="StartTime" Value="{e['takeoff_t']}"/>
      </Item>"""


def _base_hms_from_start(start_time: str, fallback: str = DEFAULT_BASE_HMS) -> str:
    if not start_time:
        return fallback
    parts = start_time.strip().split()
    clock = parts[-1] if parts else ""
    if clock.count(":") == 2:
        return clock
    return fallback


def _base_sec(base_hms: str) -> int:
    bh, bm, bs = map(int, base_hms.split(":"))
    return bh * 3600 + bm * 60 + bs


def _hangar_name(scenario: Scenario | None, hangar: str | None) -> str:
    if hangar:
        return hangar
    return DEFAULT_HANGAR


def _apron_heights(scenario: Scenario | None) -> dict[str, float]:
    if scenario is None:
        return {}
    return {a.name: getattr(a, "avg_height", 0.0) for a in scenario.aprons}


def _write_simplan(
    out_path: Path,
    entities: list[dict],
    waypoints: dict[str, dict],
    hangar: str,
    base_hms: str,
    task_delay: int,
    apron_heights: dict[str, float],
    ref_lat: float,
) -> dict:
    wp_items = [
        item_waypoint(name, wp["lat"], wp["lon"], wp["height"])
        for name, wp in sorted(
            waypoints.items(),
            key=lambda kv: (kv[1]["apron"], kv[1]["row"], kv[1]["col"]),
        )
    ]

    disp_groups: dict[tuple, list] = defaultdict(list)
    for e in entities:
        disp_groups[(e["dispatch_t"], e["apron"])].append(e)

    task_items: list[tuple] = []
    for (start, _apron), group in disp_groups.items():
        task_items.append(
            (
                start,
                TYPE_ORD["Dispatch"],
                min(x["pid"] for x in group),
                item_dispatch(start, hangar, group),
            )
        )

    for e in entities:
        task_items.append((e["moveto_t"], TYPE_ORD["MoveToPoint"], e["pid"], item_moveto(e)))
        task_items.append(
            (e["movealong_t"], TYPE_ORD["MoveAlongRoute"], e["pid"], item_movealong(e))
        )
        task_items.append((e["takeoff_t"], TYPE_ORD["TakeOff"], e["pid"], item_takeoff(e)))

    task_items.sort(key=lambda x: (x[0], x[1], x[2]))
    task_body = "\n".join(x[3] for x in task_items)
    wp_body = "\n".join(wp_items)

    height_hint = "，".join(f"{k}={v:.3f}m" for k, v in sorted(apron_heights.items()))
    xml = f"""<?xml version="1.0" encoding="GB2312"?>
<!-- 由调度算法直接导出 -->
<!-- 路径点: JSWayPoint, Point=纬度,经度,高度(停机坪顶点高度均值: {height_hint or '无'}) -->
<!-- 任务: Dispatch / MoveToPoint / MoveAlongRoute / TakeOff; StartTime = 相对 {base_hms} + taskDelay({task_delay}) -->
<SimPlan>
{wp_body}
{task_body}
</SimPlan>
"""
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(xml, encoding="utf-8")

    return {
        "entities": len(entities),
        "dispatch_groups": len(disp_groups),
        "total_tasks": len(task_items),
        "waypoints": len(waypoints),
        "apron_heights": apron_heights,
        "ref_lat": ref_lat,
        "out_path": str(out_path),
    }


def _add_waypoint(waypoints: dict, name: str, lat: float, lon: float,
                  height: float, apron: str, row: int, col: int) -> None:
    if name not in waypoints:
        waypoints[name] = {
            "lat": lat,
            "lon": lon,
            "height": height,
            "apron": apron,
            "row": row,
            "col": col,
        }


def export_from_planes(
    planes: list[Plane],
    scenario: Scenario,
    out_path: Path,
    hangar: str | None = None,
    task_delay: int = 3,
    base_hms: str | None = None,
) -> dict:
    """从调度得到的 Plane 列表直接生成 CSimTask XML。

    时间已经是相对仿真起点的秒数,不再做时钟解析。
    仅导出已起飞(departed)且已分配停机坪的飞机。
    """
    hangar = _hangar_name(scenario, hangar)
    base_hms = base_hms or _base_hms_from_start(getattr(scenario, "start_time", ""))
    apron_heights = _apron_heights(scenario)
    ref_lat = getattr(scenario, "ref_lat", 25.615) or 25.615

    entities: list[dict] = []
    waypoints: dict[str, dict] = {}

    for p in planes:
        if not p.departed or not p.apron_name:
            continue
        lat, lon = xy_to_latlon([p.slot_x, p.slot_y], ref_lat)
        height = apron_heights.get(p.apron_name, 0.0)
        row_idx = int(p.slot_row or 0)
        col_idx = int(p.slot_col or 0)
        pp_name = path_point_name(p.apron_name, row_idx, col_idx)
        _add_waypoint(waypoints, pp_name, lat, lon, height, p.apron_name, row_idx, col_idx)

        depart_t = int(round(p.depart_time))
        ready_t = int(round(p.ready_time))
        takeoff_t = int(round(p.takeoff_time))
        entities.append(
            {
                "pid": p.id,
                "name": entity_name(p.aircraft_type, p.id),
                "dispatch_t": depart_t,
                "moveto_t": depart_t + task_delay,
                "apron": p.apron_name,
                "path_point": pp_name,
                "movealong_t": ready_t + task_delay,
                "channel": p.channel_name or "",
                "takeoff_t": takeoff_t + task_delay,
            }
        )

    return _write_simplan(
        out_path, entities, waypoints, hangar, base_hms, task_delay,
        apron_heights, ref_lat,
    )


def export_from_file(
    tasks_path: Path,
    out_path: Path,
    scenario: Scenario | None = None,
    hangar: str | None = None,
    base_hms: str = DEFAULT_BASE_HMS,
    task_delay: int = 3,
) -> dict:
    """从 schedule.csv 或 schedule_tasks.json 转换(离线兼容)。"""
    tasks_path = Path(tasks_path)
    hangar = _hangar_name(scenario, hangar)
    apron_heights = _apron_heights(scenario)
    ref_lat = getattr(scenario, "ref_lat", 25.615) if scenario else 25.615
    base_sec = _base_sec(base_hms)

    entities: list[dict] = []
    waypoints: dict[str, dict] = {}

    if tasks_path.suffix.lower() == ".csv":
        with tasks_path.open(encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                if not row.get("depart_time"):
                    continue
                departed = str(row.get("departed", "")).strip().lower()
                if departed not in {"1", "true", "yes", "y"}:
                    continue

                pid = int(row["plane_id"])
                apron = row.get("apron", "")
                if not apron:
                    continue

                depart_t = parse_clock_optional(row.get("depart_time"), base_sec)
                ready_t = parse_clock_optional(row.get("ready_time"), base_sec)
                takeoff_t = parse_clock_optional(row.get("takeoff_time"), base_sec)
                if depart_t is None or ready_t is None or takeoff_t is None:
                    continue

                row_idx = int(row.get("row", 0) or 0)
                col_idx = int(row.get("col", 0) or 0)
                slot_lat = float(row.get("slot_lat", 0.0) or 0.0)
                slot_lon = float(row.get("slot_lon", 0.0) or 0.0)
                if slot_lat == 0.0 and slot_lon == 0.0:
                    slot_x = float(row.get("slot_x", 0.0) or 0.0)
                    slot_y = float(row.get("slot_y", 0.0) or 0.0)
                    slot_lat, slot_lon = xy_to_latlon([slot_x, slot_y], ref_lat)

                height = apron_heights.get(apron, 0.0)
                pp_name = path_point_name(apron, row_idx, col_idx)
                _add_waypoint(
                    waypoints, pp_name, slot_lat, slot_lon, height,
                    apron, row_idx, col_idx,
                )

                channel = row.get("channel") or row.get("channel_name") or ""
                ac_type = row.get("type") or row.get("aircraft_type") or ""
                entities.append(
                    {
                        "pid": pid,
                        "name": entity_name(ac_type, pid),
                        "dispatch_t": depart_t,
                        "moveto_t": depart_t + task_delay,
                        "apron": apron,
                        "path_point": pp_name,
                        "movealong_t": ready_t + task_delay,
                        "channel": channel,
                        "takeoff_t": takeoff_t + task_delay,
                    }
                )
    else:
        with tasks_path.open(encoding="utf-8") as f:
            data = json.load(f)
        for e in data["entities"]:
            pid = e["plane_id"]
            tasks = {t["action"]: t for t in e["tasks"]}
            dest = tasks["MoveTo"]["destination"]
            apron = dest["apron"]
            row = int(dest.get("row", 0))
            col = int(dest.get("col", 0))
            pos = dest["position"]
            lat, lon = xy_to_latlon([pos["x"], pos["y"]], ref_lat)
            height = apron_heights.get(apron, 0.0)
            pp_name = path_point_name(apron, row, col)
            _add_waypoint(waypoints, pp_name, lat, lon, height, apron, row, col)

            entities.append(
                {
                    "pid": pid,
                    "name": entity_name(e["type"], pid),
                    "dispatch_t": parse_clock(tasks["Dispatch"]["time"], base_sec),
                    "moveto_t": parse_clock(tasks["MoveTo"]["start_time"], base_sec) + task_delay,
                    "apron": apron,
                    "path_point": pp_name,
                    "movealong_t": parse_clock(tasks["MoveAlong"]["start_time"], base_sec)
                    + task_delay,
                    "channel": tasks["MoveAlong"]["route"],
                    "takeoff_t": parse_clock(tasks["TakeOff"]["time"], base_sec) + task_delay,
                }
            )

    return _write_simplan(
        out_path, entities, waypoints, hangar, base_hms, task_delay,
        apron_heights, ref_lat,
    )


def _cli() -> None:
    from .scn_parser import parse_scenario

    parser = argparse.ArgumentParser(description="导出想定路径点 + CSimTask XML")
    parser.add_argument(
        "--tasks",
        type=Path,
        default=None,
        help="离线输入: schedule.csv 或 schedule_tasks.json;省略则请走调度入口直接导出",
    )
    parser.add_argument(
        "--scenario",
        type=Path,
        default=None,
        help="想定 XML,用于读取停机坪高度、参考纬度与机库名",
    )
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--hangar", default=None)
    parser.add_argument("--base-time", default=DEFAULT_BASE_HMS, help="仿真起点 HH:MM:SS")
    parser.add_argument("--task-delay", type=int, default=3)
    args = parser.parse_args()

    if args.tasks is None:
        parser.error("离线转换需要 --tasks;调度完成后请直接运行 src/main.py")

    scenario = parse_scenario(args.scenario) if args.scenario else None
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
    _cli()
