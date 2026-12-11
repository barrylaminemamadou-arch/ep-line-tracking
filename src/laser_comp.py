#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
laser_comp.py — 激光落点补偿（激光打的点 和 摄像头轴线 不是一回事）

为什么需要它
-----------
激光/红外发射器装在云台上、紧挨着摄像头，但**不在摄像头光轴上**：
横向/纵向间距 d（几厘米），而且两者轴线还有几度夹角 θ。所以
"画面中心压在靶心上"只代表**摄像头**对准了，激光会打在旁边。

偏移的物理形式
-------------
    像素偏移 = F * (θ + d / D)        F = 焦距(px)，D = 距离
把 1/D 换成"靶纸占画面的比例" span_rel（靶纸真实边长固定 40 cm），就得
    偏移 = a + b * span_rel           a 管角度(与距离无关)，b 管间距(∝1/D)
这正是本模块的模型：**两个参数、一个自变量**，所以两个距离各标一次就能插值。

为什么用 span_rel = max(w_rel, h_rel)，不用 w_rel
-----------------------------------------------
这是本模块唯一一处和旧版不同、但很关键的地方。

靶纸是 **40×40 cm 正方形**。当靶纸绕竖轴被摆成 ±20° 时，它在画面里的**宽度**
只剩 cos20° = 0.94 倍，而**高度不变**。旧版拿 w_rel 当距离尺子，就会把
"靶纸转过去了一点"误读成"距离变远了 6%"，补偿量跟着算小 → 角度一变就不准。

但因为靶纸是正方形，任一方向的旋转都只会把**其中一个**维度压小：
    绕竖轴转 θ → w 变小、h 不变   →  max(w,h) = h  = 真实边长 ✓
    绕横轴转 φ → h 变小、w 不变   →  max(w,h) = w  = 真实边长 ✓
所以用 max(w_rel, h_rel) 当尺子，对"靶纸没正对"这件事是免疫的。
正方形是前提，见 set_square()。

标定怎么做
----------
用 12_laser_probe.py（自动找光斑，不用手拖）：
    1) 在 0.6 / 1.0 / 1.5 / 2.0 / 2.5 m 各打几发，每个距离再分 0°/±20° 摆角
    2) 工具自动量出"激光实际落在哪"与"画面中心"的差，存成样本
    3) fit() 解出 a、b；offset_for() 之后任何距离都能插值

一条样本也能用：那时 b=0，只按 a 补偿——同一距离准，换距离会偏。

探针闭环（残差项）
----------------
模型再好也有残余。所以 08 打靶时会做"第 1 发当探针"：量出这一发实际偏了多少，
把残差记进 bias 里，第 2、3 发先扣掉它。bias 只在**同一个靶、同一段距离**内有效，
换靶自动清零（见 reset_bias）。
"""

from __future__ import print_function

import json
import os
import time

# 正方形靶纸边长（cm）。只用于打印"偏移等于多少毫米"，不参与模型计算。
TARGET_SIDE_CM = 40.0


def empty():
    return {"samples": [], "a": [0.0, 0.0], "b": [0.0, 0.0], "enabled": True,
            "updated": "", "square": True, "bias": [0.0, 0.0],
            "bias_n": 0}


def load(path):
    """读 state/laser.json；没有或坏了就返回空模型（偏移 0 = 不补偿）。"""
    try:
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
    except Exception:
        return empty()
    out = empty()
    out.update({k: d[k] for k in ("samples", "a", "b", "enabled",
                                  "square", "bias", "bias_n") if k in d})
    out["updated"] = d.get("updated", "")
    if not isinstance(out["samples"], list):
        out["samples"] = []
    for k in ("a", "b", "bias"):
        v = out.get(k) or [0.0, 0.0]
        try:
            out[k] = [float(v[0]), float(v[1])]
        except Exception:
            out[k] = [0.0, 0.0]
    return out


def save(path, data):
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    data = dict(data)
    data["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    return data


# --------------------------------------------------------------- 距离尺子
def span_rel(w_rel, h_rel=None, square=True):
    """
    把 bbox 的宽/高占比换成"距离尺子"。正方形靶纸取两者最大（对旋转免疫）；
    非正方形只能退化为宽，此时角度一变就会偏，见模块说明。
    """
    w_rel = float(w_rel)
    if h_rel is None or not square:
        return w_rel
    return max(w_rel, float(h_rel))


def side_mm(span, frame_w, frame_h, side_cm=TARGET_SIDE_CM):
    """靶纸边长 span(px) → 一个像素等于多少毫米（用来把偏移换算成物理长度）。"""
    span = float(span)
    if span <= 1.0:
        return 0.0
    return float(side_cm) * 10.0 / span


def px_to_mm(px, span, side_cm=TARGET_SIDE_CM):
    """画面上 px 像素，在靶纸所在平面上等于多少毫米。"""
    return float(px) * side_mm(span, 0, 0, side_cm)


# --------------------------------------------------------------- 拟合
def add_sample(data, w_rel, dx, dy, h_rel=None, angle=0.0, dist_m=0.0,
               extra=None):
    """
    记一条：在"靶纸这么宽/这么高"的位置上，激光落点相对画面中心偏了 (dx,dy) 像素。

    angle / dist_m 只用于记录和事后排查，不参与 a、b 的求解
    （模型只认 span_rel，见模块说明）。
    """
    s = span_rel(w_rel, h_rel, data.get("square", True))
    rec = {"w_rel": round(float(w_rel), 4),
           "h_rel": round(float(h_rel), 4) if h_rel is not None else None,
           "span_rel": round(s, 4),
           "dx": round(float(dx), 1), "dy": round(float(dy), 1),
           "angle": round(float(angle), 1),
           "dist_m": round(float(dist_m), 2) if dist_m else None,
           "ts": time.strftime("%H:%M:%S")}
    if extra:
        rec.update(extra)
    data.setdefault("samples", []).append(rec)
    fit(data)
    return data


# 拟合斜率至少要覆盖这么宽的 span_rel 范围，否则一律退化成常数。
# 原因：三个点都在同一距离（跨度 0.004）时，分母 sxx 极小，最小二乘会解出
# b=1125 这种离谱斜率，把 1.5 m 处的补偿算成 -189 px，直接打飞。
MIN_SPREAD = 0.08


def _fit_one(vals):
    """vals = [(x, y)]，解 y = a + b*x。返回 (a, b)。

    跨度不够就退化成均值（b=0，只做同距离补偿），这是安全的一侧：
    宁可不同距离都不补偿，也不能解出一个把瞄准点推到画面外的斜率。
    """
    n = float(len(vals))
    if not vals:
        return 0.0, 0.0
    if len(vals) == 1:
        return vals[0][1], 0.0
    mx = sum(v[0] for v in vals) / n
    my = sum(v[1] for v in vals) / n
    spread = max(v[0] for v in vals) - min(v[0] for v in vals)
    if spread < MIN_SPREAD:            # 样本挤在同一距离 → 不拟合斜率
        return my, 0.0
    sxx = sum((v[0] - mx) ** 2 for v in vals)
    if sxx < 1e-9:
        return my, 0.0
    b = sum((v[0] - mx) * (v[1] - my) for v in vals) / sxx
    return my - b * mx, b


def _xy_of(p):
    """取样本的自变量与 (dx,dy)。兼容老样本（只有 w_rel）。"""
    x = p.get("span_rel")
    if x is None:
        x = p.get("w_rel", 0.0)
    return float(x), float(p.get("dx", 0.0)), float(p.get("dy", 0.0))


# 一个样本被模型解释后还剩多少像素算"坏点"。超过这个值就踢出拟合，
# 但仍保留在 samples 里（备查），只是不参与 a/b。
OUTLIER_PX = 25.0


def _fit_robust(vals, iters=6):
    """解 y = a+b*x，并把严重偏离的点踢出去重解。

    标定现场很难保证每一发都量对：激光可能打在靶纸外、环境光可能让
    光斑检测偏几十像素。一条 dy 偏 100 px 的坏点就能把斜率 b 带歪
    （实测：20 条样本里 2 条坏点 → 残差 28 px，b 差一倍）。
    所以迭代剔除 |残差| > OUTLIER_PX 的点；每轮踢掉当前最坏的那一条
    （而不是一次踢掉所有超标的），防止好点被坏点拉出的斜率误伤。

    返回 (a, b, kept_idx, dropped_idx)。
    """
    idx = list(range(len(vals)))
    a = b = 0.0
    dropped = []
    for _ in range(max(1, iters)):
        a, b = _fit_one([vals[i] for i in idx])
        if len(idx) <= 2:
            break
        worst, worst_r = None, 0.0
        for i in idx:
            r = abs(vals[i][1] - (a + b * vals[i][0]))
            if r > worst_r:
                worst, worst_r = i, r
        if worst is None or worst_r <= OUTLIER_PX:
            break
        idx = [i for i in idx if i != worst]
        dropped.append(worst)
    return a, b, idx, dropped


def fit(data):
    """最小二乘解 dx = a + b*span_rel（x/y 各一组），坏点自动剔除。

    剔除是**联合**做的：一条样本只要 dx 或 dy 任一轴被模型解释不了
    （残差 > OUTLIER_PX），就从两个轴里一起剔掉。理由：这种点通常是
    "光斑压根打偏出靶纸"或"靶心检测错了"，它在两个轴上都不该算数。

    结果写进 data["dropped"]（样本下标），样本上打 outlier=True 备查。
    """
    s = data.get("samples") or []
    idx = list(range(len(s)))
    dropped = []
    a = [0.0, 0.0]
    b = [0.0, 0.0]

    def _solve(ii):
        xs = [_xy_of(s[i]) for i in ii]
        out = []
        for k in (0, 1):
            vals = [(x, (dx, dy)[k]) for (x, dx, dy) in xs]
            out.append(_fit_one(vals))
        return out

    for _ in range(8):
        if not idx:
            break
        sol = _solve(idx)
        if len(idx) <= 3:
            break
        # 找当前残差(两轴取大)最大的点
        worst, worst_r = None, 0.0
        for i in idx:
            x, dx, dy = _xy_of(s[i])
            r = max(abs(dx - (sol[0][0] + sol[0][1] * x)),
                    abs(dy - (sol[1][0] + sol[1][1] * x)))
            if r > worst_r:
                worst, worst_r = i, r
        if worst is None or worst_r <= OUTLIER_PX:
            break
        idx = [i for i in idx if i != worst]
        dropped.append(worst)

    sol = _solve(idx) if idx else [(0.0, 0.0), (0.0, 0.0)]
    a = [sol[0][0], sol[1][0]]
    b = [sol[0][1], sol[1][1]]
    data["a"] = a
    data["b"] = b
    for p in s:
        p.pop("outlier", None)
    for k in dropped:
        if 0 <= k < len(s):
            s[k]["outlier"] = True
    data["dropped"] = sorted(dropped)
    return data


def residual(data):
    """
    各样本被模型解释后还剩多少（像素，RMS）。用来判断标定质量：
    < 8 px 算好，> 20 px 说明样本里混进了量错的点（或靶纸不方）。

    已标 outlier 的点不参与统计（它们已经被 fit() 踢出拟合了）。
    """
    s = [p for p in (data.get("samples") or []) if not p.get("outlier")]
    if not s:
        return 0.0, 0.0
    a, b = data.get("a") or [0, 0], data.get("b") or [0, 0]
    sx = sy = 0.0
    for p in s:
        x, dx, dy = _xy_of(p)
        sx += (dx - (a[0] + b[0] * x)) ** 2
        sy += (dy - (a[1] + b[1] * x)) ** 2
    n = float(len(s))
    return (sx / n) ** 0.5, (sy / n) ** 0.5


# --------------------------------------------------------------- 查询
def offset_for(data, w_rel, clamp=400.0, h_rel=None):
    """
    给定靶纸占比（w_rel，有 h_rel 就一起用），返回该补偿的 (dx, dy) 像素。

    clamp 只防"模型被一条坏样本带飞"；正方形靶纸在 0.6 m 处的偏移可能上百像素，
    所以默认放到 400，不要用小值（旧版 60 会把近处的真实偏移削掉）。
    """
    if not data or not data.get("enabled", True):
        return 0.0, 0.0
    a = data.get("a") or [0.0, 0.0]
    b = data.get("b") or [0.0, 0.0]
    x = span_rel(w_rel, h_rel, data.get("square", True))
    dx = a[0] + b[0] * x
    dy = a[1] + b[1] * x
    return max(-clamp, min(clamp, dx)), max(-clamp, min(clamp, dy))


# --------------------------------------------------------------- 探针闭环
def reset_bias(data):
    """换靶/换距离时清掉上一发的残差。"""
    data["bias"] = [0.0, 0.0]
    data["bias_n"] = 0
    return data


def add_bias(data, ex, ey):
    """
    记一次实测残差。ex,ey = "激光实际落点 - 我瞄准的点"（像素）。
    多次测量取指数平滑，避免一发的抖动把后面几发带偏。
    """
    bx, by = data.get("bias") or [0.0, 0.0]
    n = int(data.get("bias_n") or 0)
    alpha = 1.0 if n == 0 else 0.5
    data["bias"] = [bx + alpha * (float(ex) - bx),
                    by + alpha * (float(ey) - by)]
    data["bias_n"] = n + 1
    return data


def bias_of(data):
    if not data or not data.get("enabled", True):
        return 0.0, 0.0
    b = data.get("bias") or [0.0, 0.0]
    return float(b[0]), float(b[1])


# --------------------------------------------------------------- 说明
def describe(data):
    """一行人类可读的说明，日志里打这个。"""
    if not data or not data.get("enabled", True):
        return "激光补偿：关闭"
    s = data.get("samples") or []
    a, b = data.get("a") or [0, 0], data.get("b") or [0, 0]
    rx, ry = residual(data)
    nd = len([p for p in s if p.get("outlier")])
    txt = ("激光补偿：a=(%+.1f,%+.1f)px  b=(%+.1f,%+.1f)px/span  "
           "样本 %d 条  残差(%.1f,%.1f)px"
           % (a[0], a[1], b[0], b[1], len(s), rx, ry))
    if nd:
        txt += "  [剔除了 %d 条坏点]" % nd
    kept = [p for p in s if not p.get("outlier")]
    if len(kept) >= 2:
        xs = [_xy_of(p)[0] for p in kept]
        spread = max(xs) - min(xs)
        if spread < MIN_SPREAD:
            txt += ("  [!]样本都在同一距离（span 跨度 %.3f < %.2f）："
                    "b 已强制为 0，换距离要重新标" % (spread, MIN_SPREAD))
    if not data.get("square", True):
        txt += "  [!]非正方形靶纸：换角度会偏"
    if data.get("bias_n"):
        bx, by = data.get("bias") or [0, 0]
        txt += "  探针残差=(%+.1f,%+.1f)px" % (bx, by)
    return txt


if __name__ == "__main__":
    # 离线自检：造两组"真值"样本，看拟合能不能还原
    import sys
    truth_a, truth_b = (12.0, -34.0), (210.0, 96.0)
    d = empty()
    for wr, hr in [(0.55, 0.58), (0.30, 0.31), (0.20, 0.21), (0.40, 0.40)]:
        x = span_rel(wr, hr)
        add_sample(d, wr, truth_a[0] + truth_b[0] * x,
                   truth_a[1] + truth_b[1] * x, h_rel=hr)
    a, b = d["a"], d["b"]
    ok = (abs(a[0] - truth_a[0]) < 0.5 and abs(b[0] - truth_b[0]) < 1.0 and
          abs(a[1] - truth_a[1]) < 0.5 and abs(b[1] - truth_b[1]) < 1.0)
    print("[自检] 真值 a=%s b=%s" % (truth_a, truth_b))
    print("[自检] 拟合 a=(%.2f,%.2f) b=(%.2f,%.2f)  %s"
          % (a[0], a[1], b[0], b[1], "OK" if ok else "FAIL"))
    print("[自检] " + describe(d))
    # 角度免疫检查：yaw 20° 时 w_rel 掉 6%，span_rel 应保持不变
    w0, h0 = 0.50, 0.50
    print("[自检] 正对 span=%.3f  转20° span=%.3f  差 %.1f%%（应≈0）"
          % (span_rel(w0, h0), span_rel(w0 * 0.94, h0),
             100.0 * (span_rel(w0, h0) - span_rel(w0 * 0.94, h0))
             / span_rel(w0, h0)))
    sys.exit(0 if ok else 1)
