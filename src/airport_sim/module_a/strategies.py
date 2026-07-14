"""停机坪分配策略 + 摆放策略的具体实现。

摆放策略使用停机坪的局部坐标系:
  把全局坐标转换到停机坪主轴方向(长边为u轴,短边为v轴),
  在局部坐标系里沿长轴摆成一排,再转回全局坐标。

多机型支持(每架飞机携带自身 spec):
  - 所有飞机沿 u(长轴)方向排成一条直线。
  - 飞机长度方向沿 v(短轴),即 orient='wide'(朝外)。
  - 相邻飞机间距 = max(本批 u 尺寸) × spacing_ratio。
  - 跨批次:通过 start_u 跟踪停机坪已占用到的 u 边界,新批次从该位置之后继续,
    保证同一停机坪上的飞机在同一排连续摆放。
  - 每架飞机四角必须在停机坪多边形内,否则跳过该架。
"""
from .base import AllocationStrategy, PlacementStrategy

from ..geo import (
    point_in_polygon,
    polygon_main_axes,
    to_global_coords,
)


class BalancedAllocation(AllocationStrategy):
    """均衡负载:往当前飞机数最少的停机坪送。"""

    def select(self, aprons, current_counts, scenario):
        return min(aprons, key=lambda a: current_counts.get(a.name, 0))


class NearestOverflowAllocation(AllocationStrategy):
    """最近优先+溢出:总是选距离机库最近的停机坪;
    若最近的没有空位(已满),选次近的。
    等价于牵引任务的 SPT(最短处理时间优先)调度。
    """

    def __init__(self):
        self._dist_cache = {}

    def _dist(self, apron, scenario):
        key = apron.name
        if key not in self._dist_cache:
            from ..geo import distance_m, polygon_to_xy
            hangar_xy = polygon_to_xy(
                [scenario.hangars[0].position_latlon], scenario.ref_lat
            )[0]
            self._dist_cache[key] = distance_m(apron.centroid_xy, hangar_xy)
        return self._dist_cache[key]

    def select(self, aprons, current_counts, scenario):
        return min(aprons, key=lambda a: self._dist(a, scenario))


ALLOCATION_STRATEGIES = {
    "balanced": BalancedAllocation,
    "nearest_overflow": NearestOverflowAllocation,
}


class SingleRowPlacement(PlacementStrategy):
    """单排摆放:飞机长度垂直于停机坪长边(朝外),沿长边方向逐架排列成一排。"""

    def _get_axes(self, apron):
        long_v, long_len, short_v, short_len = polygon_main_axes(apron.polygon_xy)
        origin = apron.polygon_xy[0]
        return origin, long_v, long_len, short_v, short_len

    def place(self, apron, planes, spacing_ratio=0.5, edge_margin=5.0, start_u=0.0,
              slots=None, unload_point=None, channel_entry=None):
        if not planes:
            return 0, start_u

        origin, long_v, long_len, short_v, short_len = self._get_axes(apron)

        # orient='wide': 长度沿 v(短轴), 宽度沿 u(长轴)
        def dims(p):
            return p.spec.width, p.spec.length

        u_min = edge_margin
        u_max = long_len - edge_margin
        v_center = short_len / 2.0

        placed = 0
        assignments = []
        u_cursor = max(u_min, start_u)
        remaining = list(planes)

        max_u_dim = max((dims(p)[0] for p in remaining), default=0.0)
        gap = max_u_dim * spacing_ratio

        while remaining:
            p = remaining[0]
            u_dim, v_dim = dims(p)
            u_center = u_cursor + u_dim / 2
            if u_center + u_dim / 2 > u_max + 1e-6:
                break
            remaining.pop(0)

            half_u, half_v = u_dim / 2, v_dim / 2
            corners = [
                to_global_coords([u_center - half_u, v_center - half_v], origin, long_v, short_v),
                to_global_coords([u_center + half_u, v_center - half_v], origin, long_v, short_v),
                to_global_coords([u_center + half_u, v_center + half_v], origin, long_v, short_v),
                to_global_coords([u_center - half_u, v_center + half_v], origin, long_v, short_v),
            ]
            if not all(point_in_polygon(c[0], c[1], apron.polygon_xy) for c in corners):
                u_cursor = u_center + u_dim / 2 + gap
                continue

            col_idx = len(assignments)
            assignments.append((p, u_center, v_center, 0, col_idx))
            gx, gy = to_global_coords([u_center, v_center], origin, long_v, short_v)
            p.slot_x = gx
            p.slot_y = gy
            p.slot_row = 0
            p.slot_col = col_idx
            p.state = "placed"
            p.orient = 'wide'
            placed += 1

            u_cursor = u_center + u_dim / 2 + gap

        end_u = u_cursor
        return placed, end_u


class GapFillingPlacement(PlacementStrategy):
    """补位摆放:优先填入已释放的空槽位,没有空位时再向尾部扩展。

    每个停机坪维护一个槽位表,每个槽位记录 start_u/end_u、占用飞机、占用状态。
    槽位宽度按最宽机型(含间距)统一预留,小飞机可以占用大槽位。
    飞机起飞后释放槽位,下一批飞机优先回填这些空位。
    """

    def _get_axes(self, apron):
        long_v, long_len, short_v, short_len = polygon_main_axes(apron.polygon_xy)
        origin = apron.polygon_xy[0]
        return origin, long_v, long_len, short_v, short_len

    @staticmethod
    def _slot_width(planes, spacing_ratio):
        if not planes:
            return 0.0
        max_width = max(p.spec.width for p in planes)
        return max_width * (1.0 + spacing_ratio)

    def _init_slots(self, long_len, edge_margin, slot_width):
        """初始为空槽位表,返回 end_u 边界。"""
        return {
            "slots": [],
            "end_u": edge_margin,
            "long_len": long_len,
            "edge_margin": edge_margin,
            "slot_width": slot_width,
        }

    def _find_free_slot(self, slots_state, plane_width):
        """找一个能容纳该飞机宽度的 free 槽位,返回槽位索引或 None。"""
        slots = slots_state["slots"]
        for idx, slot in enumerate(slots):
            if not slot["occupied"] and slot["end_u"] - slot["start_u"] >= plane_width - 1e-6:
                return idx
        return None

    def _append_slot(self, slots_state, plane_width):
        """在尾部新增一个足够宽的槽位,返回索引。"""
        start_u = slots_state["end_u"]
        slot_width = max(plane_width, slots_state["slot_width"])
        end_u = start_u + slot_width
        slots_state["end_u"] = end_u
        idx = len(slots_state["slots"])
        slots_state["slots"].append({
            "slot_id": idx,
            "start_u": start_u,
            "end_u": end_u,
            "plane_id": None,
            "occupied": False,
        })
        return idx

    def _place_in_slot(self, apron, slot, p, origin, long_v, short_v, v_center):
        """把飞机放入指定槽位,设置坐标和状态。"""
        u_center = (slot["start_u"] + slot["end_u"]) / 2.0
        u_dim, v_dim = p.spec.width, p.spec.length
        half_u, half_v = u_dim / 2, v_dim / 2
        corners = [
            to_global_coords([u_center - half_u, v_center - half_v], origin, long_v, short_v),
            to_global_coords([u_center + half_u, v_center - half_v], origin, long_v, short_v),
            to_global_coords([u_center + half_u, v_center + half_v], origin, long_v, short_v),
            to_global_coords([u_center - half_u, v_center + half_v], origin, long_v, short_v),
        ]
        if not all(point_in_polygon(c[0], c[1], apron.polygon_xy) for c in corners):
            return False

        gx, gy = to_global_coords([u_center, v_center], origin, long_v, short_v)
        p.slot_x = gx
        p.slot_y = gy
        p.slot_row = 0
        p.slot_col = slot["slot_id"]
        p.state = "placed"
        p.orient = 'wide'

        slot["plane_id"] = p.id
        slot["occupied"] = True
        return True

    def place(self, apron, planes, spacing_ratio=0.5, edge_margin=5.0, start_u=0.0,
              slots=None, unload_point=None, channel_entry=None):
        if not planes:
            return 0, slots

        origin, long_v, long_len, short_v, short_len = self._get_axes(apron)
        u_min = edge_margin
        u_max = long_len - edge_margin
        v_center = short_len / 2.0

        # 槽位宽度按本批最宽飞机 + 间距预留
        slot_width = self._slot_width(planes, spacing_ratio)

        if slots is None:
            slots = self._init_slots(long_len, edge_margin, slot_width)

        placed = 0
        remaining = list(planes)

        for p in remaining:
            # 优先找已有空槽位
            idx = self._find_free_slot(slots, p.spec.width)
            if idx is None:
                # 没有空位,尝试在尾部新增
                idx = self._append_slot(slots, p.spec.width)

            slot = slots["slots"][idx]
            # 检查新增槽位是否超出安全边界
            if slot["end_u"] > u_max + 1e-6:
                # 超出边界,移除该槽位并停止
                if not slot["occupied"]:
                    slots["slots"].pop()
                    slots["end_u"] = slot["start_u"]
                break

            if self._place_in_slot(apron, slot, p, origin, long_v, short_v, v_center):
                placed += 1
            else:
                # 四角不在多边形内,跳过这架
                if not slot["occupied"]:
                    slots["slots"].pop()
                    slots["end_u"] = slot["start_u"]
                continue

        return placed, slots


PLACEMENT_STRATEGIES = {
    "single_row": SingleRowPlacement,
    "gap_filling": GapFillingPlacement,
}
