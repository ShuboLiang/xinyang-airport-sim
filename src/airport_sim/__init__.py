"""AirportSim 机场调度算法包。"""
from .models import (
    Scenario, Hangar, Apron, Runway, Channel,
    AircraftSpec, Plane,
)
from .scn_parser import parse_scenario
from .csim_export import export_from_planes, export_from_file

try:
    from .module_opt import ModuleOpt
except ImportError:  # 未安装 ortools 时仍可跑算法1与想定导出
    ModuleOpt = None

__all__ = [
    "Scenario", "Hangar", "Apron", "Runway", "Channel",
    "AircraftSpec", "Plane", "parse_scenario",
    "ModuleOpt",
    "export_from_planes", "export_from_file",
]
