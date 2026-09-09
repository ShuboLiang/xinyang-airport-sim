#!/usr/bin/env python3
"""机场想定文件生成器。

把 `data/AirportSim2.xml` 当作"模板机场",整体平移到不同经纬度,
**机场内部布局(停机坪、跑道、机库、通道之间的相对几何形状)保持完全不变**。
各机场规模相同,只是地球上的位置不同,这正是多机场往返调度想定所需的输入。

原理:
  1. 读模板 XML,收集所有 `Parameter Name="WayPoint"` 的 (lat, lon);
  2. 算出模板机场的所有点几何中心 c0 = (mean_lat, mean_lon);
  3. 给定新机场的新中心 c1 = (new_lat, new_lon),
     每个点的偏移 d_lat = new_lat - c0_lat, d_lon = new_lon - c0_lon;
  4. 对每个 WayPoint 的 lat/lon 同步加上这个偏移(忽略 0,0 占位点)。
     —— 在上百公里尺度内,把机场当作平面平移足够精确。

用法:
  # 默认:基于 data/AirportSim2.xml 生成 3 个示例机场
  python tools/gen_airport_samples.py

  # 自定义新机场的中心经纬度(逗号分隔的 lat,lon,可放多个)
  python tools/gen_airport_samples.py \
      --template data/AirportSim2.xml \
      --out_dir data/airports \
      --centers 25.6,119.5 24.5,118.0 26.5,120.5

输出文件:Airport_<i>__<lat>_N_<lon>_E.xml
"""
import argparse
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# WayPoint 和 Position 的 Value 都是 "lat,lon,..." 格式,都需要被平移
WAYPOINT_RE = re.compile(
    r'(<Parameter\s+Name="(?:WayPoint|Position)"\s+Value=")([^"]+)(")',
    re.IGNORECASE)
FIRST_NUM = re.compile(r'^\s*([+-]?(?:\d+\.\d*|\.\d+|\d+))\s*,\s*'
                       r'([+-]?(?:\d+\.\d*|\.\d+|\d+))')


def collect_latlons(xml_text):
    latlons = []
    for m in WAYPOINT_RE.finditer(xml_text):
        val = m.group(2)
        mm = FIRST_NUM.match(val)
        if not mm:
            continue
        lat = float(mm.group(1))
        lon = float(mm.group(2))
        if abs(lat) < 1e-9 and abs(lon) < 1e-9:
            continue  # 占位 0,0 点不动
        latlons.append((lat, lon))
    return latlons


def shift_xml(xml_text, new_lat, new_lon):
    latlons = collect_latlons(xml_text)
    if not latlons:
        raise ValueError("模板 XML 中没有找到有效 WayPoint/Position")
    c0_lat = sum(p[0] for p in latlons) / len(latlons)
    c0_lon = sum(p[1] for p in latlons) / len(latlons)
    d_lat = new_lat - c0_lat
    d_lon = new_lon - c0_lon

    def repl(m):
        prefix, val, suffix = m.group(1), m.group(2), m.group(3)
        mm = FIRST_NUM.match(val)
        if not mm:
            return m.group(0)
        lat = float(mm.group(1))
        lon = float(mm.group(2))
        if abs(lat) < 1e-9 and abs(lon) < 1e-9:
            return m.group(0)  # 占位点不变
        new_lat_pt = lat + d_lat
        new_lon_pt = lon + d_lon
        # 拼回原格式,保持其余逗号项不变(包括高度项)
        rest_starts = mm.end()  # 第二个数末尾索引
        head = f"{new_lat_pt:.12f},{new_lon_pt:.12f}"
        tail = val[rest_starts:]
        return f"{prefix}{head}{tail}{suffix}"

    return WAYPOINT_RE.sub(repl, xml_text)


def main():
    parser = argparse.ArgumentParser(description="生成多机场想定文件(整体平移)")
    parser.add_argument("--template", default="data/AirportSim2.xml",
                        help="模板机场文件路径")
    parser.add_argument("--out_dir", default="data/airports",
                        help="输出目录")
    parser.add_argument("--centers", nargs="+",
                        default=["25.6,119.5",
                                 "24.5,118.0",
                                 "26.5,120.5"],
                        help="新机场中心经纬度,逗号分隔,空格分开多个")
    args = parser.parse_args()

    template_path = ROOT / args.template
    out_dir = ROOT / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    xml_text = template_path.read_text(encoding="utf-8")
    latlons = collect_latlons(xml_text)
    c0_lat = sum(p[0] for p in latlons) / len(latlons) if latlons else 0
    c0_lon = sum(p[1] for p in latlons) / len(latlons) if latlons else 0
    print(f"模板机场: {template_path}")
    print(f"  模板 centroid: ({c0_lat:.6f}, {c0_lon:.6f})")
    print(f"  含 WayPoint 数: {len(latlons)}")
    print(f"输出目录: {out_dir}")

    for i, center in enumerate(args.centers):
        parts = center.split(",")
        if len(parts) != 2:
            print(f"  跳过非法 center: {center}")
            continue
        new_lat = float(parts[0])
        new_lon = float(parts[1])
        out_xml = shift_xml(xml_text, new_lat, new_lon)
        fname = f"Airport_{i}__{new_lat:.4f}N_{new_lon:.4f}E.xml"
        out_path = out_dir / fname
        out_path.write_text(out_xml, encoding="utf-8")
        # 距离模板中心的欧氏偏移(粗略)
        import math
        dlat_km = (new_lat - c0_lat) * 111.0
        dlon_km = (new_lon - c0_lon) * 111.0 * math.cos(math.radians(c0_lat))
        d_km = math.hypot(dlat_km, dlon_km)
        print(f"  机场 {i}: centroid=({new_lat:.4f},{new_lon:.4f}), "
              f"距模板 {d_km:.0f} km → {out_path.name}")


if __name__ == "__main__":
    main()