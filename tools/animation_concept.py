#!/usr/bin/env python3
"""生成机场调度流程概念动画（不对应真实数据）。"""
import math
from PIL import Image, ImageDraw, ImageFont

# ---------- 配置 ----------
W, H = 1000, 560
FPS = 12
DURATION_SEC = 10
N_FRAMES = FPS * DURATION_SEC
OUT_PATH = "output/scheduling_concept.gif"

# 颜色
C_BG = (245, 247, 250)
C_HANGAR = (200, 220, 240)
C_APRON = (210, 235, 210)
C_RUNWAY = (180, 180, 180)
C_CHANNEL = (150, 150, 150)
C_TEXT = (40, 40, 40)
C_PLANE = {
    "hangar": (120, 120, 120),
    "tow": (70, 130, 220),
    "service": (250, 180, 60),
    "taxi": (60, 170, 160),
    "takeoff": (220, 80, 80),
    "done": None,
}

# 几何布局
HANGAR = (60, 120, 180, 360)
APRON = (320, 100, 520, 380)
RUNWAY = (720, 80, 940, 400)

# 通道：从停机坪右侧中心到跑道左侧中心
CH_START = (520, 240)
CH_END = (720, 240)

# 跑道分段和车道（示意：2段 x 3车道）
N_SEG = 2
N_LANE = 3
seg_w = (RUNWAY[2] - RUNWAY[0]) / N_SEG
lane_h = (RUNWAY[3] - RUNWAY[1]) / N_LANE


def lane_center(seg, lane):
    x = RUNWAY[0] + seg * seg_w + seg_w / 2
    y = RUNWAY[1] + lane * lane_h + lane_h / 2
    return x, y


# ---------- 飞机调度计划（示意） ----------
# 状态: hangar -> tow -> service -> taxi -> takeoff -> done
planes = [
    {"id": 1, "tow_start": 0.0, "tow_dur": 1.5, "svc_dur": 3.0,
     "taxi_dur": 0.8, "tk_dur": 1.2, "lane": (0, 0)},
    {"id": 2, "tow_start": 1.8, "tow_dur": 1.5, "svc_dur": 3.2,
     "taxi_dur": 0.8, "tk_dur": 1.2, "lane": (0, 1)},
    {"id": 3, "tow_start": 0.9, "tow_dur": 1.5, "svc_dur": 2.8,
     "taxi_dur": 0.8, "tk_dur": 1.2, "lane": (1, 2)},
    {"id": 4, "tow_start": 3.5, "tow_dur": 1.5, "svc_dur": 3.0,
     "taxi_dur": 0.8, "tk_dur": 1.2, "lane": (1, 0)},
    {"id": 5, "tow_start": 5.0, "tow_dur": 1.5, "svc_dur": 2.5,
     "taxi_dur": 0.8, "tk_dur": 1.2, "lane": (0, 2)},
]

# 每个状态的关键时间点
for p in planes:
    p["tow_end"] = p["tow_start"] + p["tow_dur"]
    p["svc_start"] = p["tow_end"]
    p["svc_end"] = p["svc_start"] + p["svc_dur"]
    p["taxi_start"] = p["svc_end"]
    p["taxi_end"] = p["taxi_start"] + p["taxi_dur"]
    p["tk_start"] = p["taxi_end"]
    p["tk_end"] = p["tk_start"] + p["tk_dur"]

SIM_END = max(p["tk_end"] for p in planes) + 1.0


def get_state(p, t):
    if t < p["tow_start"]:
        return "hangar"
    if t < p["tow_end"]:
        return "tow"
    if t < p["svc_end"]:
        return "service"
    if t < p["taxi_end"]:
        return "taxi"
    if t < p["tk_end"]:
        return "takeoff"
    return "done"


def lerp(a, b, u):
    return a + (b - a) * max(0.0, min(1.0, u))


def pos_along(p1, p2, u):
    return (lerp(p1[0], p2[0], u), lerp(p1[1], p2[1], u))


def plane_pos(p, t):
    state = get_state(p, t)
    if state == "hangar":
        # 在机库内排成一队
        return (120, 160 + (p["id"] - 1) * 40)
    if state == "tow":
        u = (t - p["tow_start"]) / p["tow_dur"]
        return pos_along((120, 200), (420, 240), u)
    if state == "service":
        # 在停机坪内随机分布
        return (360 + (p["id"] % 3) * 50, 150 + (p["id"] % 2) * 80)
    if state == "taxi":
        u = (t - p["taxi_start"]) / p["taxi_dur"]
        return pos_along((420, 240), CH_END, u)
    if state == "takeoff":
        u = (t - p["tk_start"]) / p["tk_dur"]
        cx, cy = lane_center(*p["lane"])
        return pos_along((cx - 40, cy), (RUNWAY[2] + 60, cy), u)
    return (RUNWAY[2] + 100, 240)  # done


def draw_layout(draw):
    # 机库
    draw.rectangle(HANGAR, fill=C_HANGAR, outline=C_TEXT, width=2)
    draw.text((HANGAR[0] + 20, HANGAR[1] - 30), "机库", fill=C_TEXT)

    # 停机坪
    draw.rectangle(APRON, fill=C_APRON, outline=C_TEXT, width=2)
    draw.text((APRON[0] + 20, APRON[1] - 30), "停机坪（保障）", fill=C_TEXT)

    # 通道
    draw.line([CH_START, CH_END], fill=C_CHANNEL, width=12)
    draw.text(((CH_START[0] + CH_END[0]) // 2 - 30, CH_START[1] + 15),
              "滑行通道", fill=C_TEXT)

    # 跑道
    draw.rectangle(RUNWAY, fill=C_RUNWAY, outline=C_TEXT, width=2)
    draw.text((RUNWAY[0] + 20, RUNWAY[1] - 30), "跑道（分段×车道）", fill=C_TEXT)

    # 跑道分段线
    for s in range(1, N_SEG):
        x = RUNWAY[0] + s * seg_w
        draw.line([(x, RUNWAY[1]), (x, RUNWAY[3])], fill=(100, 100, 100), width=2)

    # 跑道车道线
    for l in range(1, N_LANE):
        y = RUNWAY[1] + l * lane_h
        draw.line([(RUNWAY[0], y), (RUNWAY[2], y)], fill=(100, 100, 100), width=1)

    # 标注段/车道
    for s in range(N_SEG):
        for l in range(N_LANE):
            cx, cy = lane_center(s, l)
            draw.text((cx - 20, cy - 8), f"R{s + 1}-{l + 1}", fill=(80, 80, 80))


def draw_plane(draw, p, t):
    state = get_state(p, t)
    if state == "done":
        return
    x, y = plane_pos(p, t)
    r = 14
    color = C_PLANE[state]
    draw.ellipse([x - r, y - r, x + r, y + r], fill=color, outline=C_TEXT, width=2)
    draw.text((x - 4, y - 6), str(p["id"]), fill=(255, 255, 255))

    # 服务保障进度圈
    if state == "service":
        progress = (t - p["svc_start"]) / p["svc_dur"]
        draw.arc([x - r - 6, y - r - 6, x + r + 6, y + r + 6],
                 start=-90, end=-90 + int(360 * progress),
                 fill=(50, 150, 50), width=3)

    # 牵引车（只在拖运时显示）
    if state == "tow":
        draw.rectangle([x - 28, y + 10, x - 10, y + 22],
                       fill=(100, 100, 100), outline=C_TEXT)


def draw_legend(draw):
    items = [
        ("等待", C_PLANE["hangar"]),
        ("牵引", C_PLANE["tow"]),
        ("保障", C_PLANE["service"]),
        ("滑行", C_PLANE["taxi"]),
        ("起飞", C_PLANE["takeoff"]),
    ]
    x0, y0 = 60, 440
    for i, (label, color) in enumerate(items):
        x = x0 + i * 90
        draw.ellipse([x, y0, x + 18, y0 + 18], fill=color, outline=C_TEXT)
        draw.text((x + 24, y0 + 1), label, fill=C_TEXT)


def make_frame(t):
    img = Image.new("RGB", (W, H), C_BG)
    draw = ImageDraw.Draw(img)
    draw_layout(draw)

    for p in planes:
        draw_plane(draw, p, t)

    draw_legend(draw)

    # 时间标尺
    bar_x, bar_y, bar_w = 60, 490, 400
    draw.rectangle([bar_x, bar_y, bar_x + bar_w, bar_y + 12],
                   outline=C_TEXT, width=1)
    ratio = min(1.0, t / SIM_END)
    draw.rectangle([bar_x, bar_y, bar_x + bar_w * ratio, bar_y + 12],
                   fill=(100, 160, 220))
    draw.text((bar_x, bar_y + 16), f"时间: {t:.1f}s / {SIM_END:.1f}s", fill=C_TEXT)

    # 标题
    draw.text((W // 2 - 160, 20),
              "机场三级流水线调度示意（牵引→保障→起飞）",
              fill=C_TEXT)

    return img


def main():
    frames = []
    for i in range(N_FRAMES):
        t = SIM_END * i / (N_FRAMES - 1)
        frames.append(make_frame(t))

    frames[0].save(
        OUT_PATH,
        save_all=True,
        append_images=frames[1:],
        duration=int(1000 / FPS),
        loop=0,
        optimize=False,
    )
    print(f"动画已保存: {OUT_PATH}")


if __name__ == "__main__":
    main()
