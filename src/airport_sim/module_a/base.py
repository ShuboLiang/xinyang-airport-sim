"""算法A可扩展策略接口。"""
from abc import ABC, abstractmethod
from ..models import Apron, Plane


class AllocationStrategy(ABC):
    """停机坪分配策略:给定一批飞机和各停机坪当前状态,选一个停机坪。"""

    @abstractmethod
    def select(self, aprons, current_counts, scenario) -> Apron:
        ...


class PlacementStrategy(ABC):
    """停机坪内摆放策略:在停机坪多边形内为飞机分配不重叠的坐标。
    offset 表示该停机坪已有多少架飞机(跳过这些已占用的槽位)。
    """

    @abstractmethod
    def place(self, apron, planes, spacing_ratio, edge_margin, offset=0) -> int:
        ...
