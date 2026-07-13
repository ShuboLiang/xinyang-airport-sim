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

    多机型支持:
      - planes 列表中每架飞机携带自身的 spec(长度/宽度),按自身尺寸摆放。
      - 所有飞机沿停机坪长轴(u轴)摆成一排。
      - 相邻飞机间距 = max(本批 u 尺寸) × spacing_ratio。
      - 跨批次连续:通过 start_u 跟踪停机坪局部坐标系下已占用到的 u 边界,
        新批次从 start_u 之后继续摆放,保证同一停机坪在同一排连续。
      - 支持槽位表 slots,用于 GapFilling 等可回填的摆放策略。

    参数:
      start_u: 停机坪局部坐标系下已占用到的 u 边界,新批次从该位置之后开始。
               单排摆放策略使用。
      slots: 停机坪槽位表,用于支持飞机起飞后释放槽位并回填。
             GapFilling 策略使用。如果为 None,则由策略自行初始化。

    返回:
      (placed_count, state): placed_count 为本次成功摆放架数,
      state 是策略相关的状态对象。
        - SingleRowPlacement 返回 end_u(float)。
        - GapFillingPlacement 返回槽位表(list)。
    """

    @abstractmethod
    def place(self, apron, planes, spacing_ratio, edge_margin, start_u=0.0,
              slots=None, unload_point=None, channel_entry=None) -> tuple:
        ...
