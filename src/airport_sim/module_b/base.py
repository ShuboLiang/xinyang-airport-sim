"""算法B可扩展策略接口。"""
from abc import ABC, abstractmethod


class RunwaySplitStrategy(ABC):
    """跑道拆分策略:把大跑道拆成若干段×条。"""

    @abstractmethod
    def split(self, runway, spec, config) -> list:
        ...


class SchedulingStrategy(ABC):
    """起飞调度策略:为每架飞机分配跑道和起飞时刻。"""

    @abstractmethod
    def schedule(self, planes, runways, channels_map, sim_duration, config, aprons=None) -> dict:
        ...
