# -*- coding: utf-8 -*-
"""
黑线停车检测 —— 纯 OpenCV，独立于 vision_track.py 与 state/hsv.json。

为什么要单独写一个模块
----------------------
循迹视觉（黄边线 + 蓝底 + 灰白路面）走的是 vision_track 的 HSV 阈值，
而"地上横着的黑线"是另一个视觉任务：它要在一帧里同时排除
    - 蓝色场外（高饱和，V 中等）
    - 黑色「终点」汉字（方块，宽高比小）
    - 褶皱高光（亮，V 高）
所以不能复用循迹阈值，也不改 state/hsv.json —— 两者互不干扰。

黑线的可判别特征
----------------
    1) 颜色：V 低且 S 低（黑）
    2) 形状：横向长条，宽高比大，宽度跨越车道 1/3 以上
    3) 位置：画面下半部（车在靠近时由远及近）
    4) 时序：连续 N 帧命中才算数（挡住一次阴影/车轮印不会误停）

对外接口
--------
    det = StopLineDetector().feed(frame)
    # det = {"hit":bool, "confirmed":bool, "count":int,
    #        "y":float, "x":int, "w":int, "h":int,
    #        "aspect":float, "coverage":float}
"""
import cv2
import numpy as np

import config


def _rotated_geometry(contour):
    """Return long-axis aspect, dark fill and tilt for a possibly diagonal line.

    An axis-aligned bounding box rejects a real transverse line whenever the car
    approaches at an angle.  minAreaRect measures the tape itself; contour fill
    tolerates small specular gaps after the horizontal close operation.
    """
    _, (rw, rh), _ = cv2.minAreaRect(contour)
    length = max(float(rw), float(rh))
    thickness = max(1.0, min(float(rw), float(rh)))
    box = cv2.boxPoints(cv2.minAreaRect(contour))
    longest = None
    for i in range(4):
        delta = box[(i + 1) % 4] - box[i]
        size = float(np.hypot(delta[0], delta[1]))
        if longest is None or size > longest[0]:
            longest = (size, delta)
    delta = longest[1]
    tilt = abs(float(np.degrees(np.arctan2(delta[1], delta[0]))))
    tilt = min(tilt, abs(180.0 - tilt))
    area = abs(float(cv2.contourArea(contour)))
    fill = max(0.0, min(1.0, area / max(1.0, length * thickness)))
    return length, length / thickness, fill, tilt


def detect(frame, p=None):
    """在单帧里找一条横向黑线。找不到返回 {"hit": False, ...}。

    ``line_rotated=True`` enables the stop-line-specific geometry path.  The
    default remains the legacy detector so old replay/calibration callers keep
    their original behavior.
    """
    p = dict(config.MISSION) if p is None else dict(p)
    h, w = frame.shape[:2]

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    v_chan = hsv[:, :, 2]
    s_chan = hsv[:, :, 1]

    # 黑色：V 低且 S 低。S 上限是排除蓝底的关键（蓝 S≈176，黑 S<90）。
    dark = ((v_chan < p["line_v_max"]) &
            (s_chan < p["line_s_max"])).astype(np.uint8) * 255

    y0 = int(h * p["line_y0"])
    if y0 >= h - 2:
        return {"hit": False, "count": 0, "confirmed": False}
    roi = dark[y0:, :]

    # 横向闭运算：把被轮胎印/纹理打断的线重新连成一条。
    kx = max(3, int(p["line_close_kx"]))
    ky = max(1, int(p["line_close_ky"]))
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (kx, ky))
    joined = cv2.morphologyEx(roi, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(joined, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    rotated = bool(p.get("line_rotated", False))
    best = None
    best_score = None
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        if bw < w * p["line_min_w_ratio"]:
            continue
        # A short dark segment clipped by either image edge is commonly an
        # off-track robot/equipment base.  A real transverse line may also be
        # clipped, but by the stopping distance it spans much more of the image.
        # Keep the general 18% minimum unchanged for interior diagonal lines.
        if ((x <= 0 or x + bw >= w)
                and bw < w * float(p.get("line_border_min_w_ratio", 0.0))):
            continue
        if not rotated and bh > h * p["line_max_h_ratio"]:
            continue
        near_y = y0 + y + bh
        # 真车底部有黑色车体/炮座；黑线停车阈值远高于此。贴近底边的候选
        # 既不能安全刹车，又会让越过黑线后的 CLEAR 永远等不到黑线消失。
        if near_y >= h * float(p.get("line_max_near_y", 1.01)):
            continue
        tilt = 0.0
        if rotated:
            length, aspect, cov, tilt = _rotated_geometry(c)
            if length < w * p["line_min_w_ratio"]:
                continue
            # A diagonal tape's axis-aligned bounding box is tall even when the
            # tape itself is thin.  Limit the rotated rectangle's short side,
            # not that projection; large close-target dark regions stay rejected.
            thickness = length / max(float(aspect), 1e-6)
            max_thickness = float(p.get("line_max_thickness_ratio",
                                        p["line_max_h_ratio"]))
            if thickness > h * max_thickness:
                continue
            if tilt > float(p.get("line_max_tilt_deg", 35.0)):
                continue
        else:
            aspect = bw / float(max(bh, 1))
            band = dark[y0 + y:y0 + y + bh, x:x + bw]
            if band.size == 0:
                continue
            cov = float(np.count_nonzero(band)) / float(band.size)
        if aspect < p["line_min_aspect"]:
            continue
        if cov < p["line_min_coverage"]:
            continue
        cand = {"hit": True, "x": x, "y": y0 + y + bh / 2.0,
                "w": bw, "h": bh, "aspect": aspect, "coverage": cov,
                "tilt": tilt}
        # 反光断开时，较长的一段比“小块但填满”的阴影更接近真实停车线。
        score = float(bw) if rotated else cov
        if best is None or score > best_score:
            best = cand
            best_score = score

    if best is None and p.get("line_color_v_max") is not None:
        # 2026-12-04 的真实第三条黑线偏蓝绿，原 S<90 掩膜把线抹掉了。
        # 原路没有任何合格候选时，才用更低的 V 独立补算；两路不合并掩膜，
        # 避免新增暗蓝像素把原来的细线并成厚块，且保留原结果的最高优先级。
        fallback = dict(p)
        fallback["line_v_max"] = float(p["line_color_v_max"])
        fallback["line_s_max"] = float(p.get("line_color_s_max", 255))
        # 深色补算只接受更完整的横线：既有机器人底座/靶纸下沿负例宽 31~33%，
        # 真实第三条在有效停车距离内宽 45% 以上，aspect>=25、coverage>=0.59。
        fallback["line_min_w_ratio"] = float(p.get(
            "line_color_min_w_ratio", p["line_min_w_ratio"]))
        fallback["line_border_min_w_ratio"] = max(
            float(fallback.get("line_border_min_w_ratio", 0.0)),
            fallback["line_min_w_ratio"])
        fallback["line_min_aspect"] = float(p.get(
            "line_color_min_aspect", p["line_min_aspect"]))
        fallback["line_min_coverage"] = float(p.get(
            "line_color_min_coverage", p["line_min_coverage"]))
        fallback.pop("line_color_v_max", None)
        fallback.pop("line_color_s_max", None)
        best = detect(frame, fallback)
        if best.get("hit"):
            best["color_mode"] = "dark_color"
    if best is None or not best.get("hit"):
        return {"hit": False, "count": 0, "confirmed": False}
    best.setdefault("color_mode", "low_saturation")
    return best


class StopLineDetector(object):
    """带连续帧确认的黑线检测器；每帧喂一张图，命中后 `confirmed` 变 True。"""

    def __init__(self, p=None):
        self.p = dict(config.MISSION) if p is None else dict(p)
        self.count = 0
        self.last = None

    def feed(self, frame):
        r = detect(frame, self.p)
        if r.get("hit"):
            self.count += 1
            self.last = dict(r)
        else:
            self.count = 0
        out = dict(r)
        out["count"] = self.count
        out["confirmed"] = self.count >= int(self.p["line_confirm"])
        return out

    def reset(self):
        self.count = 0
        self.last = None
