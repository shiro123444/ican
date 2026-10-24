#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 car/favicon.ico（16/32/48/64 多尺寸）。

    python tools/make_favicon.py

设计：深色圆角底 + 白色俯视小车 + 橙色前翼。小尺寸下仍能看出是一台车。
只用 Pillow，不参与车端运行。
"""
import os

from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "car", "favicon.ico")

BG = (15, 17, 21, 255)
WHITE = (247, 248, 250, 255)
INK = (27, 31, 36, 255)
ORANGE = (249, 115, 22, 255)
GREY = (180, 186, 196, 255)


def rounded(draw, box, radius, fill):
    draw.rounded_rectangle(box, radius=radius, fill=fill)


def make_master(size=512):
    img = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    s = size / 512.0

    def r(*v):
        return tuple(int(x * s) for x in v)

    # 底
    rounded(d, r(12, 12, 500, 500), r(112)[0], BG)

    # 前翼（橙色）
    rounded(d, r(170, 52, 342, 94), r(20)[0], ORANGE)
    # 车体（白色胶囊）
    rounded(d, r(186, 76, 326, 446), r(70)[0], WHITE)
    # 车轮
    rounded(d, r(148, 132, 186, 212), r(18)[0], GREY)
    rounded(d, r(326, 132, 364, 212), r(18)[0], GREY)
    rounded(d, r(148, 316, 186, 396), r(18)[0], GREY)
    rounded(d, r(326, 316, 364, 396), r(18)[0], GREY)
    # 前挡风
    rounded(d, r(206, 148, 306, 250), r(24)[0], INK)
    # 座舱
    rounded(d, r(222, 296, 290, 342), r(16)[0], INK)
    # 橙色鼻锥条纹
    rounded(d, r(244, 92, 268, 140), r(10)[0], ORANGE)
    return img


def main():
    master = make_master(512)
    sizes = [(16, 16), (32, 32), (48, 48), (64, 64)]
    master.save(OUT, format="ICO", sizes=sizes)
    print("favicon ->", OUT)
    for s in sizes:
        print("  %dx%d" % s)


if __name__ == "__main__":
    main()
