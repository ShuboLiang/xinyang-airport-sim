"""停机坪分配策略 + 摆放策略的具体实现。

摆放策略使用停机坪的局部坐标系:
  把全局坐标转换到停机坪主轴方向(长边为u轴,短边为v轴),
  在局部坐标系里按网格生成槽位,再转回全局坐标。
  这样飞机排列方向跟停机坪方向一致,不浪费空间。
"""
from .base import AllocationStrategy, PlacementStrategy
from ..models import Apron, Plane
from ..geo import (
    point_in_polygon, edge_vector_and_length,
    polygon_main_axes, to_local_coords, to_global_coords,
)


class BalancedAllocation(AllocationStrategy):
    """均衡负载:往当前飞机数最少的停机坪送。"""

    def select(self, aprons, current_counts, scenario):
        return min(aprons, key=lambda a: current_counts.get(a.name, 0))


class NearestAllocation(AllocationStrategy):
    """最近优先:往离机库最近的停机坪送。"""

    def select(self, aprons, current_counts, scenario):
        hangar = scenario.hangars[0]
        from ..geo import distance_m, polygon_to_xy
        h_xy = polygon_to_xy([hangar.position_latlon], scenario.ref_lat)[0]

        def dist_to(apron):
            return distance_m(h_xy, apron.centroid_xy)

        return min(aprons, key=dist_to)


class CapacityFirstAllocation(AllocationStrategy):
    """容量优先:往剩余容量最大的停机坪送(面积剩余)。"""

    def select(self, aprons, current_counts, scenario):
        def remaining(apron):
            used = current_counts.get(apron.name, 0)
            return apron.area_m2 - used * 30
        return max(aprons, key=remaining)


ALLOCATION_STRATEGIES = {
    "balanced": BalancedAllocation,
    "nearest": NearestAllocation,
    "capacity_first": CapacityFirstAllocation,
}


class _LocalCoordPlacement:
    """基类:在停机坪局部坐标系(沿主轴)里生成网格槽位。"""

    def _get_axes(self, apron):
        long_v, long_len, short_v, short_len = polygon_main_axes(apron.polygon_xy)
        origin = apron.polygon_xy[0]
        return origin, long_v, long_len, short_v, short_len

    def _generate_slots_local(self, apron, spec, spacing_ratio, edge_margin,
                              step_u_local, step_v_local, half_u, half_v):
        """在局部坐标系生成网格槽位,返回全局坐标列表。
        step_u_local/step_v_local: 局部坐标系下的步距
        half_u/half_v: 飞机在局部坐标系下的半宽
        """
        origin, long_v, long_len, short_v, short_len = self._get_axes(apron)

        u_start = edge_margin + half_u
        v_start = edge_margin + half_v
        u_max = long_len - edge_margin - half_u
        v_max = short_len - edge_margin - half_v

        if u_max < u_start or v_max < v_start:
            return []

        slots = []
        row = 0
        while True:
            v = v_start + row * step_v_local
            if v > v_max:
                break
            col = 0
            while True:
                u = u_start + col * step_u_local
                if u > u_max:
                    break
                center = to_global_coords([u, v], origin, long_v, short_v)
                corners = [
                    to_global_coords([u - half_u, v - half_v], origin, long_v, short_v),
                    to_global_coords([u + half_u, v - half_v], origin, long_v, short_v),
                    to_global_coords([u + half_u, v + half_v], origin, long_v, short_v),
                    to_global_coords([u - half_u, v + half_v], origin, long_v, short_v),
                ]
                if all(point_in_polygon(c[0], c[1], apron.polygon_xy) for c in corners):
                    slots.append((center[0], center[1], row, col))
                col += 1
            row += 1
        return slots


class RowFirstPlacement(PlacementStrategy, _LocalCoordPlacement):
    """行优先摆放:沿停机坪长边方向逐架排列,一行满换下一行。
    使用停机坪局部坐标系,飞机排列方向与停机坪主轴对齐。
    """

    def _generate_slots(self, apron, spec, spacing_ratio, edge_margin):
        w = spec.width
        l = spec.length
        gap = w * spacing_ratio
        return self._generate_slots_local(
            apron, spec, spacing_ratio, edge_margin,
            step_u_local=l + gap, step_v_local=w + gap,
            half_u=l / 2, half_v=w / 2,
        )

    def place(self, apron, planes, spacing_ratio=0.5, edge_margin=5.0, offset=0):
        if not planes:
            return 0
        spec = planes[0].spec
        slots = self._generate_slots(apron, spec, spacing_ratio, edge_margin)
        available = slots[offset:]
        placed = 0
        for i, plane in enumerate(planes):
            if i >= len(available):
                break
            cx, cy, row, col = available[i]
            plane.slot_x = cx
            plane.slot_y = cy
            plane.slot_row = row
            plane.slot_col = col
            plane.state = "placed"
            placed += 1
        return placed


class CompactPlacement(PlacementStrategy, _LocalCoordPlacement):
    """紧凑摆放:尝试两种方向(长边/短边朝向),选能放更多架的。
    使用停机坪局部坐标系。
    """

    def place(self, apron, planes, spacing_ratio=0.5, edge_margin=5.0, offset=0):
        if not planes:
            return 0
        spec = planes[0].spec
        w = spec.width
        l = spec.length
        gap = w * spacing_ratio

        best_slots = []
        for orient in ("long", "wide"):
            if orient == "long":
                slots = self._generate_slots_local(
                    apron, spec, spacing_ratio, edge_margin,
                    step_u_local=l + gap, step_v_local=w + gap,
                    half_u=l / 2, half_v=w / 2,
                )
            else:
                slots = self._generate_slots_local(
                    apron, spec, spacing_ratio, edge_margin,
                    step_u_local=w + gap, step_v_local=l + gap,
                    half_u=w / 2, half_v=l / 2,
                )
            if len(slots) > len(best_slots):
                best_slots = slots

        available = best_slots[offset:]
        placed = 0
        for i, plane in enumerate(planes):
            if i >= len(available):
                break
            cx, cy, row, col = available[i]
            plane.slot_x = cx
            plane.slot_y = cy
            plane.slot_row = row
            plane.slot_col = col
            plane.state = "placed"
            placed += 1
        return placed


PLACEMENT_STRATEGIES = {
    "row_first": RowFirstPlacement,
    "compact": CompactPlacement,
}
