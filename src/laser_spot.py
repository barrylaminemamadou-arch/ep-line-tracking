#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
laser_spot.py — 自动找"激光打在哪"（发射瞬间的绿色光斑）

为什么不能用阈值直接找
--------------------
你说的是"发射瞬间闪一下、能看到绿色的一片光"。这意味着：

  * **稳态阈值不可用**：不打的时候什么都没有，打的那一下才有；而且靶纸中心的照片
    本身可能就有偏绿的区域（草地、夜景里的灯），稳态找会找错。
  * **不能拿单帧去比比看**：必须**打之前先存几帧当底板，打完再连读几帧**，
    两两相减，只有"突然亮起来、而且是绿的"那块才留下 → 这就是光斑。

所以对外只暴露一个函数：

    detect(before, after)  ->  dict 或 None
        before : 发射**前**连读的若干帧（list of BGR ndarray）
        after  : 发射**后**连读的若干帧
        返回   : {"x","y","area","peak","frame"}  或 None（没看到光斑）

坐标是**整幅图**的像素坐标（和 08 里画准星用的是同一套坐标系）。

判定"是绿的"
-----------
    green_excess = G - max(R, B)          # 纯绿光远大于 0；白光/黄光≈0
只保留 green_excess 高、并且"比底板亮"的像素，再取加权质心。
这样暖色灯光、白色反光都不会被当成光斑。

只在发射那一下有用
----------------
本模块不做任何发射动作，调用方负责：读 before → fire() → 读 after → detect()。
"""

from __future__ import print_function

import cv2
import numpy as np


def _green_excess(bgr):
    """BGR → "比红蓝高出多少" 的单通道图（int16，可为负）。"""
    b = bgr[:, :, 0].astype(np.int16)
    g = bgr[:, :, 1].astype(np.int16)
    r = bgr[:, :, 2].astype(np.int16)
    return g - np.maximum(r, b)


def detect(before, after, min_peak=22, min_area=6, blur=7):
    """
    在 after 里找相比 before **新出现的绿色亮点**。

    before / after 都是同一分辨率的 BGR ndarray 列表。返回整幅图坐标。
    """
    if not before or not after:
        return None
    h, w = after[0].shape[:2]
    for f in list(before) + list(after):
        if f is None or f.shape[:2] != (h, w):
            return None

    # 底板：中值图（比均值抗单帧噪点/压缩块）
    base = np.median(np.stack([f.astype(np.float32) for f in before]), axis=0)

    best = None
    for i, f in enumerate(after):
        cur = f.astype(np.float32)
        dg = _green_excess(cur) - _green_excess(base)      # 绿光的"增量"
        dl = cur.mean(axis=2) - base.mean(axis=2)          # 亮度增量
        # 只要"明显更绿"就算；整体变暗扣一半分（防止整帧变绿/变暗时误判）。
        # 不能硬要求"同时更亮"——白墙/白靶纸上的绿斑可能比背景平均亮度更低。
        score = np.clip(dg, 0, 255) - 0.5 * np.clip(-dl, 0, 255)
        score = np.clip(score, 0, 255)
        score = cv2.GaussianBlur(score.astype(np.uint8), (blur, blur), 0)
        _, peak, _, loc = cv2.minMaxLoc(score)
        if peak < min_peak:
            continue
        if best is None or peak > best["peak"]:
            best = {"peak": float(peak), "loc": loc, "score": score,
                    "frame": i}
    if best is None:
        return None

    # 以峰值点为中心取一小块，用 score 当权重求质心（"一片光"取中心，不取最亮那个像素）
    score = best["score"]
    cx0, cy0 = best["loc"]
    half = max(24, int(0.045 * min(h, w)))
    x0, y0 = max(0, cx0 - half), max(0, cy0 - half)
    x1, y1 = min(w, cx0 + half + 1), min(h, cy0 + half + 1)
    patch = score[y0:y1, x0:x1].astype(np.float32)
    thr = max(8.0, best["peak"] * 0.45)          # 只算"够亮"的那部分
    wgt = np.where(patch >= thr, patch, 0.0)
    tot = float(wgt.sum())
    if tot <= 0:
        return None
    ys, xs = np.nonzero(wgt)
    area = int(len(xs))
    if area < min_area:
        return None
    mx = x0 + float((wgt[ys, xs] * xs).sum() / tot)
    my = y0 + float((wgt[ys, xs] * ys).sum() / tot)
    return {"x": mx, "y": my, "area": area, "peak": best["peak"],
            "frame": best["frame"]}


def make_test_frame(w, h, spot=None, bg=None):
    """造一张测试图：纯色底 + 可选绿色光斑（给离线自检用，不碰真车）。"""
    img = np.zeros((h, w, 3), dtype=np.uint8)
    if bg is not None:
        img[:] = bg
    else:
        img[:] = (40, 45, 48)
    if spot is not None:
        x, y, rad = int(spot[0]), int(spot[1]), int(spot[2] if len(spot) > 2 else 12)
        cv2.circle(img, (x, y), rad + 6, (0, 90, 0), -1)
        cv2.circle(img, (x, y), rad, (0, 235, 40), -1)
        cv2.circle(img, (x, y), max(1, rad // 2), (120, 255, 160), -1)
    return img


if __name__ == "__main__":
    # 离线自检：造 6 帧底板 + 6 帧带光斑，看能不能定位到真值
    import sys
    w, h = 1280, 720
    truth = (812, 431, 14)
    before = [make_test_frame(w, h) for _ in range(6)]
    after = [make_test_frame(w, h) for _ in range(3)] + \
            [make_test_frame(w, h, truth) for _ in range(6)]
    r = detect(before, after)
    print("[自检] 真值 (812,431)  测得 %s" % (r,))
    if r is None:
        print("[自检] 失败：没找到光斑")
        sys.exit(1)
    err = ((r["x"] - truth[0]) ** 2 + (r["y"] - truth[1]) ** 2) ** 0.5
    print("[自检] 误差 %.2f px  → %s" % (err, "OK" if err < 3.0 else "偏差过大"))
    # 反例：只有背景变化、没有绿光 → 必须返回 None
    b2 = [make_test_frame(w, h) for _ in range(6)]
    a2 = [make_test_frame(w, h, bg=(90, 92, 95)) for _ in range(6)]
    print("[自检] 无绿光的纯亮度变化 → %s（应为 None）" % (detect(b2, a2),))
    sys.exit(0 if err < 3.0 else 1)
