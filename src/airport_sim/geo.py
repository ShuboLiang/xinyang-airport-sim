"""地理计算工具:经纬度转米、距离、多边形面积、路径长度。"""
import math

EARTH_RADIUS_M = 6371000.0
METERS_PER_DEG_LAT = 111000.0


def meters_per_deg_lon(lat):
    return METERS_PER_DEG_LAT * math.cos(math.radians(lat))


def latlon_to_xy(point, ref_lat):
    """[lat, lon] -> [x_meters_east, y_meters_north] 相对参考纬度的平面坐标。"""
    lat, lon = point[0], point[1]
    x = lon * meters_per_deg_lon(ref_lat)
    y = lat * METERS_PER_DEG_LAT
    return [x, y]


def xy_to_latlon(point_xy, ref_lat):
    """[x_meters_east, y_meters_north] -> [lat, lon],latlon_to_xy 的逆变换。"""
    x, y = point_xy[0], point_xy[1]
    lat = y / METERS_PER_DEG_LAT
    lon = x / meters_per_deg_lon(ref_lat)
    return [lat, lon]


def polygon_to_xy(polygon_latlon, ref_lat=None):
    if ref_lat is None:
        ref_lat = sum(p[0] for p in polygon_latlon) / len(polygon_latlon)
    return [latlon_to_xy(p, ref_lat) for p in polygon_latlon]


def distance_m(p1, p2):
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def path_length_m(points_xy):
    total = 0.0
    for i in range(1, len(points_xy)):
        total += distance_m(points_xy[i - 1], points_xy[i])
    return total


def polygon_area_m2(poly_xy):
    n = len(poly_xy)
    area = 0.0
    for i in range(n):
        j = (i + 1) % n
        area += poly_xy[i][0] * poly_xy[j][1]
        area -= poly_xy[j][0] * poly_xy[i][1]
    return abs(area) / 2.0


def polygon_centroid(poly_xy):
    n = len(poly_xy)
    cx = sum(p[0] for p in poly_xy) / n
    cy = sum(p[1] for p in poly_xy) / n
    return [cx, cy]


def polygon_bounds(poly_xy):
    xs = [p[0] for p in poly_xy]
    ys = [p[1] for p in poly_xy]
    return {
        "min_x": min(xs), "max_x": max(xs),
        "min_y": min(ys), "max_y": max(ys),
        "width": max(xs) - min(xs),
        "height": max(ys) - min(ys),
    }


def point_in_polygon(px, py, poly_xy):
    n = len(poly_xy)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly_xy[i]
        xj, yj = poly_xy[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi + 1e-18) + xi):
            inside = not inside
        j = i
    return inside


def edge_vector_and_length(poly_xy):
    """返回多边形第一条边和第二条边的方向向量与长度(用于判断主轴方向)。"""
    e1 = (poly_xy[1][0] - poly_xy[0][0], poly_xy[1][1] - poly_xy[0][1])
    e2 = (poly_xy[3][0] - poly_xy[0][0], poly_xy[3][1] - poly_xy[0][1])
    l1 = math.hypot(*e1)
    l2 = math.hypot(*e2)
    return e1, l1, e2, l2


def project_point_onto_segment(px, py, ax, ay, bx, by):
    """将点P垂直投影到线段AB上,返回投影点坐标和到线段的垂直距离。"""
    abx = bx - ax
    aby = by - ay
    ab_len2 = abx * abx + aby * aby
    if ab_len2 < 1e-12:
        return [ax, ay], distance_m([px, py], [ax, ay])
    t = ((px - ax) * abx + (py - ay) * aby) / ab_len2
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    dist = math.hypot(px - proj_x, py - proj_y)
    return [proj_x, proj_y], dist


def nearest_long_edge_projection(point, poly_xy):
    """把点垂直投影到多边形最靠近的那条长边上。
    返回 (连接点坐标, 垂直连接路长度)。
    "长边"= 多边形4条边中较长的两条。
    """
    n = len(poly_xy)
    edges = []
    for i in range(n):
        a = poly_xy[i]
        b = poly_xy[(i + 1) % n]
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        edges.append((i, a, b, length))
    edges.sort(key=lambda e: e[3], reverse=True)
    long_edges = edges[:2]

    best_proj = None
    best_dist = float("inf")
    for _, a, b, _ in long_edges:
        proj, dist = project_point_onto_segment(point[0], point[1], a[0], a[1], b[0], b[1])
        if dist < best_dist:
            best_dist = dist
            best_proj = proj
    return best_proj, best_dist


def nearest_edge_point(point, poly_xy):
    """找到多边形边上离给定点最近的点(投影到所有边,取最近)。
    用于找"牵引车卸货点"——停机坪边缘上离路线终点最近的点。
    返回 (边缘点坐标, 到边缘点的距离)。
    """
    n = len(poly_xy)
    best_proj = None
    best_dist = float("inf")
    for i in range(n):
        a = poly_xy[i]
        b = poly_xy[(i + 1) % n]
        proj, dist = project_point_onto_segment(point[0], point[1], a[0], a[1], b[0], b[1])
        if dist < best_dist:
            best_dist = dist
            best_proj = proj
    return best_proj, best_dist


def polygon_main_axes(poly_xy):
    """返回平行四边形的主轴(长边)方向和副轴(短边)方向。
    返回 (long_axis_unit_vector, long_length, short_axis_unit_vector, short_length)。
    """
    e1, l1, e2, l2 = edge_vector_and_length(poly_xy)
    if l1 >= l2:
        long_v = (e1[0] / l1, e1[1] / l1)
        short_v = (e2[0] / l2, e2[1] / l2)
        return long_v, l1, short_v, l2
    else:
        long_v = (e2[0] / l2, e2[1] / l2)
        short_v = (e1[0] / l1, e1[1] / l1)
        return long_v, l2, short_v, l1


def to_local_coords(point, origin, long_axis, short_axis):
    """把全局坐标点转换到停机坪局部坐标系(沿主轴方向)。
    返回 [u, v],u沿长边方向,v沿短边方向。
    """
    dx = point[0] - origin[0]
    dy = point[1] - origin[1]
    u = dx * long_axis[0] + dy * long_axis[1]
    v = dx * short_axis[0] + dy * short_axis[1]
    return [u, v]


def to_global_coords(point_uv, origin, long_axis, short_axis):
    """从停机坪局部坐标系转回全局坐标。"""
    x = origin[0] + point_uv[0] * long_axis[0] + point_uv[1] * short_axis[0]
    y = origin[1] + point_uv[0] * long_axis[1] + point_uv[1] * short_axis[1]
    return [x, y]


def segment_intersects_rect(a, b, rect_center, rect_w, rect_h):
    """检查线段AB是否与轴对齐矩形相交(rect_w/rect_h是半宽半高)。"""
    cx, cy = rect_center
    rx, ry = rect_w, rect_h
    if abs(a[0] - cx) <= rx and abs(a[1] - cy) <= ry:
        return True
    if abs(b[0] - cx) <= rx and abs(b[1] - cy) <= ry:
        return True
    t_values = []
    for denom_idx in range(4):
        pass
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    if abs(dx) > 1e-9:
        for edge_x in [cx - rx, cx + rx]:
            t = (edge_x - a[0]) / dx
            if 0 <= t <= 1:
                y_at = a[1] + t * dy
                if abs(y_at - cy) <= ry:
                    return True
    if abs(dy) > 1e-9:
        for edge_y in [cy - ry, cy + ry]:
            t = (edge_y - a[1]) / dy
            if 0 <= t <= 1:
                x_at = a[0] + t * dx
                if abs(x_at - cy) <= rx:
                    return True
    return False
