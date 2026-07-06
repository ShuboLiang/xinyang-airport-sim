#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""将 AirportSim2.xml 渲染为一张带语法高亮和算法相关参数高亮的 PNG 图片。"""

import re
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from pygments import lex
from pygments.lexers import XmlLexer
from pygments.token import Token

XML_PATH = Path(__file__).resolve().parent.parent / "data" / "AirportSim2.xml"
OUT_PATH = Path(__file__).resolve().parent.parent / "output" / "AirportSim2_scenario.png"

FONT_PATH = Path("C:/Windows/Fonts/consola.ttf")
BOLD_FONT_PATH = Path("C:/Windows/Fonts/consolab.ttf")
FALLBACK_FONT_PATH = Path("C:/Windows/Fonts/msyh.ttc")
FALLBACK_BOLD_FONT_PATH = Path("C:/Windows/Fonts/msyhbd.ttc")
FONT_SIZE = 14

# 配色（VS Code 暗色风格）
COLORS = {
    "bg": "#1e1e1e",
    "line_number": "#6e7681",
    "text": "#d4d4d4",
    "tag": "#569cd6",
    "attr": "#9cdcfe",
    "string": "#ce9178",
    "comment": "#6a9955",
    "punct": "#d4d4d4",
    "highlight_bg": "#4a3a00",
    "header_bg": "#252526",
    "header_text": "#cccccc",
    "legend_text": "#9cdcfe",
}

# 每个 ItemClass 对应的算法相关参数
RELEVANT_PARAMS = {
    "JSScnProfile": {"ScnName", "ScnStartTime", "ScnEndTime"},
    "CAAGuardField": {"EntityName", "Position", "Capacity", "AircraftRecs", "AircraftRecCount"},
    "JSPolygon": {"CtrlObjName", "Side", "PointCount", "WayPoint"},
    "JSRoute": {"CtrlObjName", "Side", "PointCount", "WayPoint"},
}


class FontSet:
    """管理代码字体与中文回退字体。"""
    def __init__(self, size):
        self.regular = ImageFont.truetype(str(FONT_PATH), size)
        self.bold = ImageFont.truetype(str(BOLD_FONT_PATH), size)
        self.fallback = ImageFont.truetype(str(FALLBACK_FONT_PATH), size, index=0)
        self.fallback_bold = ImageFont.truetype(str(FALLBACK_BOLD_FONT_PATH), size, index=0)

    def needs_fallback(self, text):
        return any(ord(ch) > 127 for ch in text)

    def get(self, text, bold=False):
        if self.needs_fallback(text):
            return self.fallback_bold if bold else self.fallback
        return self.bold if bold else self.regular


def token_color(ttype):
    if ttype in Token.Comment:
        return COLORS["comment"]
    if ttype in Token.Name.Tag:
        return COLORS["tag"]
    if ttype in Token.Name.Attribute:
        return COLORS["attr"]
    if ttype in Token.Literal.String:
        return COLORS["string"]
    if ttype in Token.Punctuation:
        return COLORS["punct"]
    return COLORS["text"]


def highlight_spans(line, current_class):
    """返回当前行的 (text, fg_color, bg_color, bold) 列表。"""
    relevant = RELEVANT_PARAMS.get(current_class, set())
    tokens = list(lex(line, XmlLexer()))
    spans = []
    i = 0
    pending_value_param = None

    while i < len(tokens):
        ttype, text = tokens[i]
        fg = token_color(ttype)

        # 只处理属性名/值对的高亮
        if ttype in Token.Name.Attribute:
            attr_name = text.rstrip("=")
            # 向前跳过空白找到属性值
            j = i + 1
            while j < len(tokens) and tokens[j][0] in Token.Text:
                j += 1

            is_relevant = False
            if j < len(tokens) and tokens[j][0] in Token.Literal.String:
                val_token = tokens[j]
                val = val_token[1].strip('"')

                if attr_name == "Name" and val in relevant:
                    is_relevant = True
                    pending_value_param = val
                elif attr_name == "Value" and pending_value_param:
                    is_relevant = True
                    pending_value_param = None
                elif attr_name in relevant:
                    is_relevant = True

                if is_relevant:
                    # 高亮属性名
                    spans.append((text, fg, COLORS["highlight_bg"], True))
                    # 中间空白保持默认
                    for k in range(i + 1, j):
                        spans.append((tokens[k][1], token_color(tokens[k][0]), None, False))
                    # 高亮属性值
                    spans.append((val_token[1], token_color(val_token[0]), COLORS["highlight_bg"], True))
                    i = j + 1
                    continue

        # 普通 token
        spans.append((text, fg, None, False))
        i += 1

    return spans


def span_width(fontset, text, bold):
    return fontset.get(text, bold).getlength(text)


def main():
    fontset = FontSet(FONT_SIZE)
    title_fontset = FontSet(18)

    lines = XML_PATH.read_text(encoding="utf-8").splitlines()
    n_lines = len(lines)

    # 计算行号宽度
    line_num_width = fontset.regular.getlength(str(n_lines)) + 24

    # 先遍历一遍，确定图片尺寸
    current_class = None
    line_data = []
    max_width = 0
    line_height = FONT_SIZE + 6
    margin_x = 12
    margin_y = 12
    header_height = 80

    for raw_line in lines:
        # 更新当前 ItemClass（简单栈跟踪，XML 中 Item 不嵌套）
        m = re.search(r'<Item\b[^>]*ItemClass="([^"]+)"', raw_line)
        if m:
            current_class = m.group(1)
        if re.search(r'</Item>', raw_line):
            # 关闭标签本身仍属于当前 Item，处理完这行再清空
            clear_after = True
        else:
            clear_after = False

        spans = highlight_spans(raw_line, current_class)
        line_data.append((spans, clear_after))
        w = margin_x + line_num_width + sum(span_width(fontset, t, b) for t, _, _, b in spans) + margin_x
        if w > max_width:
            max_width = w

        if clear_after:
            current_class = None

    width = int(max_width) + 1
    height = header_height + margin_y + n_lines * line_height + margin_y

    img = Image.new("RGB", (width, height), COLORS["bg"])
    draw = ImageDraw.Draw(img)

    # 绘制标题栏
    draw.rectangle([0, 0, width, header_height], fill=COLORS["header_bg"])
    title = "AirportSim2.xml — 算法相关参数高亮"
    title_font = title_fontset.get(title, bold=True)
    draw.text((margin_x, 16), title, font=title_font, fill=COLORS["header_text"])
    legend = "黄色底 = 与算法相关的参数（名称、阵营、坐标、容量、机型、数量、时间等）"
    legend_font = fontset.get(legend, bold=False)
    draw.text((margin_x, 48), legend, font=legend_font, fill=COLORS["legend_text"])

    # 绘制代码
    y = header_height + margin_y
    for idx, (spans, _) in enumerate(line_data, start=1):
        # 行号
        draw.text((margin_x, y), str(idx), font=fontset.regular, fill=COLORS["line_number"])

        x = margin_x + line_num_width
        for text, fg, bg, bold in spans:
            f = fontset.get(text, bold)
            w = f.getlength(text)
            if bg:
                # 画高亮背景
                draw.rectangle([x, y, x + w, y + line_height], fill=bg)
            # 绘制文字
            draw.text((x, y), text, font=f, fill=fg)
            x += w

        y += line_height

    img.save(OUT_PATH)
    print(f"Generated: {OUT_PATH.resolve()} ({width}x{height})")


if __name__ == "__main__":
    main()
