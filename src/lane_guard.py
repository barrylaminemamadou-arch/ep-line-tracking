# -*- coding: utf-8 -*-
"""
车道守卫 lane_guard —— 在 vision_track 之外复核「这一行的空隙到底是不是车道」

为什么需要它（实拍证据见 docs/10_参考资料库/13_实拍赛道分析.md）
  场地是印刷 PVC 垫：灰白路面 + 两侧黄色实线，**场外是大面积饱和蓝**。
  vision_track.row_gap_center 的 v2 规则是「谁宽谁是走廊」，而实拍实测：
      真车道宽 376–582 px，场外蓝区宽 314–1198 px  —— 宽度区间**重叠**
  于是压线那一瞬间它会选中 1186 px 的蓝区（车道的 3 倍），直接把车带出场。
  但同一批空隙的蓝像素占比是 0% vs 91–99%，**颜色能一刀切开**。

本模块只做三件事，且不改 vision_track.py 与 state/hsv.json 任何一行：
  1. 蓝区否决   —— 空隙内蓝占比 > blue_veto 的候选直接踢掉
  2. 车道宽先验 —— 用本帧「零蓝空隙」拟合 pw(y) = a*y + b（近宽远窄的透视规律，
                   LT-P15 的 basis curve 简化版）；宽度不在 [0.55, 1.90]*pw(y)
                   之内的候选踢掉：物理上它不可能是车道
  3. 单边镜像   —— 一行只剩一条黄线时，用 pw(y) 把另一侧「补」出来：
                   u_c = u_edge ± pw(y)/2（左右由这条线相对参考线在哪边决定）

顺带给出两个几何量（供 PID 做前馈/阻尼，都换算成 640 等效像素）：
  head_px  远端中心相对近端中心的横移；>0 表示前方车道向右偏
           —— 与队友 lane_geometry 的 heading 同量纲，可直接加进 error
  curv_px  近/中/远三段的二阶差分（曲率代理）；符号未实车验证，默认不参与控制

设计约束（必须遵守，否则会和 SDK / 打靶流程打架）
  * 只读 frame 与 TrackCenter，不写回任何全局状态（唯一的例外是
    TrackCenter.center / .held，由调用方决定是否采纳，见 06_pid_track.py）；
  * 不碰云台、不发底盘指令、不做任何 I/O；
  * 纯 numpy + cv2，无第三方依赖，可在 Python 3.8 下跑。
"""
import cv2
import numpy as np

import vision_track as vt          # 复用 _bridge / _gaps，避免同项目里出现两份实现
import track_control

# 默认值。06_pid_track.py 会按需覆盖；单独用也可直接 LaneGuard()。
DEFAULT = {
    # ---- 扫描 ----
    "rows": 12,                    # 扫描行数（比 vision_track 的 9 行密一点，拟合更稳）
    "bridge_gap": None,            # None = 跟随 vision_track 参数
    "gap_min": None,               # None = 跟随 vision_track 参数
    # ---- 蓝色判据（实拍：蓝底 H110[109,112] S176[148,193] V162[126,188]）----
    "blue_h_min": 100, "blue_h_max": 125,
    "blue_s_min": 130, "blue_v_min": 60,
    "blue_veto": 0.35,             # 空隙内蓝占比超过它 -> 判定为场外，否决
    "blue_clean": 0.10,            # 蓝占比低于它 -> 当成「真车道样点」用来学宽度
    # ---- 宽度先验 ----
    "width_lo": 0.55,              # 相对 pw(y) 的下限：比这窄 -> 不是车道
    "width_hi": 1.90,              # 相对 pw(y) 的上限：比这宽 -> 不是车道
    "fit_resid": 0.15,             # RANSAC 内点判据：相对偏差在此之内算同一条车道
    "min_fit_rows": 3,             # 内点数少于这个就不建宽度模型（退化为只做蓝否决）
    "min_width_px": 24,            # 宽度模型给出的 pw 小于它就认为不可信
    "model_ema": 0.35,             # 新模型的融合权重（0.35 = 新占三成，慢慢跟）
    "model_max_frames": 120,       # 多久没能重新拟合就丢弃旧模型（按帧，约 4 秒）
                                   # 2026-12-02 实测：原来 25 帧(≈0.8s) 太短。发夹弯内侧
                                   # 压线时整帧没有"两侧夹住"的候选（只有一条边线），
                                   # 先验一旦过期，"单边镜像"就失去唯一依据 -> 守卫 0 行
                                   # -> HOLD 2s -> 丢线退出，进弯后无法自救。
                                   # 车道宽是慢变量，宁可留着略过期的先验也不要没有。
    # ---- 锁路（同一帧里可能同时看得见 2~3 条平行车道）----
    "lock_span": 1.20,             # 候选中点离「上一帧中心」超过 lock_span*lane_w 就否决
    # ---- 单边镜像 ----
    "mirror": True,
    "mirror_weight": 0.6,          # 镜像行的权重（中位数加权时为省钱只用于计数判定）
    # ---- 弯中外边线权重（左转右线、右转左线；直道严格居中）----
    # 注意：06 实际用的是 config.LANE_GUARD 那一份，这里只作为缺省兜底，两处要保持一致。
    "outside_line_weight": 0.70,
    "outside_line_start": 45.0,
    "outside_line_full": 100.0,
    "outside_max_shift_frac": 0.12,  # 目标离几何中心的上限（车道宽比例）
    # ---- 时序 ----
    "ema_alpha": 0.45,
    "max_step": 80,
    # ---- 输出 ----
    "min_rows": 2,                 # 有效行少于它 -> 本帧判无效
}


def _clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def blue_mask(band_bgr, p):
    """只对 ROI 条带算蓝色掩膜（比整帧换算 HSV 省一半时间）。返回 bool 数组。"""
    hsv = cv2.cvtColor(band_bgr, cv2.COLOR_BGR2HSV)
    lo = np.array([p["blue_h_min"], p["blue_s_min"], p["blue_v_min"]], dtype=np.uint8)
    hi = np.array([p["blue_h_max"], 255, 255], dtype=np.uint8)
    return cv2.inRange(hsv, lo, hi) > 0


def _blue_ratio(row_blue, start, end):
    """空隙内的蓝占比。

    取「三段均值的中位数」而不是整段均值：PVC 垫的褶皱高光会把蓝底压暗、
    使蓝像素在一段内忽高忽低（实测 99% 可掉到 30~40%），整段均值容易被
    一条高光带拉到 0.35 以下而漏判；分三段取中位数能扛住「一段被高光吃掉」。
    """
    seg = row_blue[start:end + 1]
    n = int(seg.size)
    if n <= 0:
        return 1.0
    k = 3 if n >= 6 else 1
    parts = [seg[i * n // k:(i + 1) * n // k] for i in range(k)]
    vals = [float(x.mean()) for x in parts if x.size]
    return float(np.median(vals)) if vals else 1.0


def _row_cands(row_yellow, row_blue, ref_x, gap_min, bridge_gap):
    """把一行的黄色掩膜拆成候选空隙，并附上宽度/中点/蓝占比/是否被两侧夹住。"""
    row = vt._bridge(row_yellow > 0, bridge_gap)
    xs = np.nonzero(row)[0]
    if xs.size < 6:                        # 这一行几乎没有黄线像素
        return [], xs, False
    runs = 1 + int(np.count_nonzero(np.diff(xs) > 1))
    cands = []
    for start, end, bounded in vt._gaps(xs, row.shape[0]):
        width = end - start + 1
        if width < gap_min:
            continue
        cands.append({
            "start": int(start), "end": int(end), "w": float(width),
            "mid": (start + end) * 0.5, "bounded": bool(bounded),
            "blue": _blue_ratio(row_blue, start, end),
        })
    return cands, xs, runs == 1


def _fit_width_model(samples, min_inliers=3, tol=0.25, prefer_w=None):
    """用 RANSAC 思路拟合 pw(y) = a*y + b，取「内点最多」的那条线。

    为什么不能直接最小二乘：画面里常同时有 2~3 条平行车道，它们的宽度各自
    随 y 变化、截距也不同（离车的远近不同），一条最小二乘线会把几条道平均成
    一条谁都不像的线（实测：实拍图上拟合出 lane_w=169，与任何一条车道都不符）。
    这里改成「枚举两点定线 + 数内点」，留下的必然是**某一条真实车道**。

    多解怎么裁决（prefer_w）：几条车道往往行数相同，内点数会打平。此时用
    「ref_x 落在其中的那条候选的宽度」当裁判，选宽度最接近的那种车道——
    车在自己道里，这是最强的身份证据。

    图像 y 向下增大：越近（y 越大）车道在画面里越宽，所以正常 a >= 0。
    a 明显为负说明样点被杂物污染，那条线直接不要。
    """
    n = len(samples)
    if n < 2:
        return None
    ys = np.array([s[0] for s in samples], dtype=np.float64)
    ws = np.array([s[1] for s in samples], dtype=np.float64)
    best = None                                  # (内点数, 与 prefer_w 的差距, a, b)
    for i in range(n):
        for j in range(i + 1, n):
            dy = ys[j] - ys[i]
            if abs(dy) < 20.0:                   # 两行挨太近，斜率病态
                continue
            a = (ws[j] - ws[i]) / dy
            if a < -1e-6:
                continue
            b = ws[i] - a * ys[i]
            pred = a * ys + b
            if (pred <= 1.0).any():
                continue
            inl = np.abs(ws - pred) <= tol * pred
            cnt = int(inl.sum())
            if cnt < min_inliers:
                continue
            margin = (abs(float(np.median(ws[inl])) - float(prefer_w))
                      if prefer_w else 0.0)
            if best is not None:
                if cnt < best[0]:
                    continue
                if cnt == best[0] and margin >= best[1]:
                    continue
            try:
                a2, b2 = np.polyfit(ys[inl], ws[inl], 1)
            except Exception:
                continue
            pred2 = a2 * ys + b2
            if a2 < -1e-6 or (pred2 <= 1.0).any():
                continue
            best = (cnt, margin, float(a2), float(b2))
    if best is None:
        return None
    return best[2], best[3]


def _pick(cands, ref_x, pw, p, lock_mid=None, lane_w=None):
    """在一行的候选里挑「最像车道」的那个；挑不到返回 None。

    排序键（实拍调过顺序）：
      ① ref_x 是否落在空隙里 —— 车在自己车道里是最强证据
      ② 是否被两侧黄线夹住   —— 通到画面边缘的「空隙」多半是场外
      ③ 离上一帧中心多近     —— **锁路**：终点直道上有两条并排车道，
                                宽度完全一样，只有"我本来就在这一条"能区分
      ④ 宽度与 pw(y) 的相对偏差
      ⑤ 中点离 ref_x 多远     —— 最后才看距离
    蓝区在进门处就被否决，所以不参与排序。
    """
    best = None
    for c in cands:
        if c["blue"] > p["blue_veto"]:
            continue
        if pw is not None:
            if not (p["width_lo"] * pw <= c["w"] <= p["width_hi"] * pw):
                continue
        if lock_mid is not None and lane_w:
            if abs(c["mid"] - lock_mid) > p["lock_span"] * lane_w:
                continue                      # 锁路：离上帧中心一个车道宽以上，不是我的道
        inside = bool(c["start"] <= ref_x <= c["end"])
        dpen = (abs(c["mid"] - lock_mid) / lane_w) if (lock_mid is not None and lane_w) else 0.0
        wpen = (abs(c["w"] - pw) / pw) if pw else 0.0
        score = (0 if inside else 1,
                 0 if c["bounded"] else 1,
                 dpen,
                 wpen,
                 abs(c["mid"] - ref_x))
        if best is None or score < best[0]:
            best = (score, c)
    return None if best is None else best[1]


class LaneGuard(object):
    """单帧复核 + 时序平滑。update() 每帧调用一次，返回 dict（永不抛异常）。"""

    def __init__(self, params=None):
        self.p = dict(DEFAULT)
        if params:
            self.p.update(params)
        self.center = None
        self.head_px = 0.0
        self.curv_px = 0.0
        self.lane_w = None          # 本帧学到的车道宽（band 中部的 pw）
        self.pw_a = None            # 宽度模型 pw(y)=a*y+b（跨帧保留，见 update）
        self.pw_b = None
        self.model_age = 0          # 距上次成功拟合的帧数
        self.rows = []              # 调试：[(y, mid, w, blue, mirror), ...]
        self.n_veto = 0             # 本帧被蓝区否决的候选数
        self.n_rows = 0
        self.n_mirror = 0

    def reset(self):
        self.center = None
        self.head_px = 0.0
        self.curv_px = 0.0
        self.lane_w = None
        self.rows = []
        # 注意：不重置 pw_a/pw_b —— 车道宽是场地的属性，不随「重新开始」而变

    # ------------------------------------------------------------------ 主入口
    def update(self, frame, tc, frame_w=None):
        p = self.p
        out = {"valid": False, "center": None, "err": None, "head_px": 0.0,
               "curv_px": 0.0, "lane_w": None, "n_rows": 0, "n_mirror": 0,
               "veto_all": False, "src": "guard"}
        if frame is None or tc is None or tc.mask is None:
            return out
        h, w = frame.shape[:2]
        w = int(frame_w or w)
        band = tc.band or (int(h * 0.55), int(h * 0.75))
        top = max(0, min(int(band[0]), h - 2))
        bottom = max(top + 1, min(int(band[1]), h - 1))

        vp = tc.p or {}
        gap_min = int(p["gap_min"] if p["gap_min"] is not None else vp.get("gap_min", 40))
        bridge_gap = int(p["bridge_gap"] if p["bridge_gap"] is not None
                         else vp.get("bridge_gap", 0))
        ref_x = float(vp.get("ref_x", w / 2.0))

        # ---- 蓝色掩膜（只算 ROI 条带）----
        band_blue = blue_mask(frame[top:bottom + 1], p)
        yellow = tc.mask

        rows = max(2, int(p["rows"]))
        ys = [int(top + (bottom - top) * i / (rows - 1)) for i in range(rows)]

        # ---- 第一遍：逐行取候选，并用「零蓝且被夹住」的样点学宽度模型 ----
        per_row = []
        samples = []
        n_veto = 0
        for y in ys:
            cands, xs, single_run = _row_cands(yellow[y], band_blue[y - top],
                                               ref_x, gap_min, bridge_gap)
            per_row.append((y, cands, xs, single_run))
            # 只有「干净、被两侧夹住、宽度不夸张」的空隙才拿来学宽度
            for c in cands:
                if c["blue"] <= p["blue_clean"] and c["bounded"] and c["w"] <= 0.75 * w:
                    samples.append((y, c["w"]))
            n_veto += sum(1 for c in cands if c["blue"] > p["blue_veto"])

        # ---- 基准中心 anchor：只依赖蓝否决，不依赖宽度模型，所以先算 ----
        # 为什么先算：宽度模型要在「几条车道行数打平」时做 tie-break，而判断
        # "哪条是我这条道"最可靠的证据就是 ref_x 落在谁里面（相机轴线朝哪）。
        inside_mids, inside_ws = [], []
        for _y, cands, _xs, _sr in per_row:
            for c in cands:
                if c["blue"] > p["blue_veto"]:
                    continue
                if c["start"] <= ref_x <= c["end"]:
                    inside_mids.append(c["mid"])
                    inside_ws.append(c["w"])
        if inside_mids:
            anchor = float(np.median(inside_mids))
            prefer_w = float(np.median(inside_ws))
        elif self.center is not None:
            anchor, prefer_w = float(self.center), None   # 跨帧锁路：进弯后靠它不掉道
        else:
            anchor, prefer_w = float(ref_x), None

        # ---- 宽度模型：本帧新拟合的与旧的按 model_ema 融合；拟合不出来就沿用旧的 ----
        # 为什么要跨帧保留：进弯后一侧黄线整段出画，本帧可能一个干净样点都没有，
        # 这时「上一秒学到的车道宽」就是把另一侧补出来的唯一依据
        # （EP2492888A2 的 second estimation / LT-P19）。
        model = (_fit_width_model(samples,
                                 min_inliers=max(3, int(p["min_fit_rows"])),
                                 tol=float(p["fit_resid"]),
                                 prefer_w=prefer_w)
                 if len(samples) >= p["min_fit_rows"] else None)
        if model is not None:
            if self.pw_a is None:
                self.pw_a, self.pw_b = model
            else:
                m = float(p["model_ema"])
                self.pw_a = (1.0 - m) * self.pw_a + m * model[0]
                self.pw_b = (1.0 - m) * self.pw_b + m * model[1]
            self.model_age = 0
        elif self.pw_a is not None:
            self.model_age += 1
            if self.model_age > int(p["model_max_frames"]):
                self.pw_a = self.pw_b = None    # 太久没对上，丢掉过期宽度
        pw_a, pw_b = self.pw_a, self.pw_b

        def pw_at(y):
            if pw_a is None:
                return None
            v = pw_a * y + pw_b
            return float(v) if v >= p["min_width_px"] else None

        # ---- 第二遍：先按「颜色 + 宽度」筛出每行全部合格候选 ----
        viable = []                  # [(y, keep, xs, single_run, pw)]
        for y, cands, xs, single_run in per_row:
            pw = pw_at(y)
            keep = []
            for c in cands:
                if c["blue"] > p["blue_veto"]:
                    continue                     # 场外蓝区
                if pw is not None and not (p["width_lo"] * pw <= c["w"] <= p["width_hi"] * pw):
                    continue                     # 物理上不可能是车道
                c["pw"] = pw
                keep.append(c)
            viable.append((y, keep, xs, single_run, pw))

        # 本帧车道宽的估计：模型有就用模型；没模型就取「靠近基准的候选」的中位宽
        lane_w_now = pw_at((top + bottom) * 0.5)
        if lane_w_now is None:
            near_w = [c["w"] for (_y, keep, _xs, _sr, _pw) in viable
                      for c in keep if abs(c["mid"] - anchor) <= max(40.0, 0.15 * w)]
            lane_w_now = float(np.median(near_w)) if near_w else None

        # ---- 第三遍：逐行定中点（锁路挑 / 外边线权重 / 单边镜像）----
        # 用上一帧的原始几何 head 定弯向，避免加权目标反过来放大弯向估计。
        # 左转提高右边线权重，右转提高左边线权重；直道仍是严格的双线居中。
        picked = []          # 加权控制目标：[(y, mid, w, blue, mirror)]
        geometry_picked = [] # 未加权几何中心：只用于 head / curv
        outside_shifts = []
        n_mirror = 0

        def weighted_center(start, end):
            return track_control.outside_line_center(
                start, end, self.head_px,
                max_weight=p["outside_line_weight"],
                start_head=p["outside_line_start"],
                full_head=p["outside_line_full"],
                max_shift_frac=p.get("outside_max_shift_frac", 0.12))

        for y, keep, xs, single_run, pw in viable:
            c = _pick(keep, ref_x, pw, p, anchor, lane_w_now)
            if c is not None:
                raw_mid = c["mid"]
                mid = raw_mid
                if c["bounded"]:
                    mid, shift = weighted_center(c["start"], c["end"])
                    outside_shifts.append(shift)
                geometry_picked.append((y, raw_mid, c["w"], c["blue"], False))
                picked.append((y, mid, c["w"], c["blue"], False))
                continue
            if not p["mirror"] or not single_run or pw is None:
                continue
            # 单边镜像：只有可见的正好是外边线时才加权；仅看见内边线时
            # 保持原来的半宽镜像，不根据一条内边线猜测外侧余量。
            e0, e1 = float(xs[0]), float(xs[-1])
            shift = 0.0
            if e1 < ref_x:                       # 只有左边线 -> 中心在它右边半个车道宽
                raw_mid = e1 + pw / 2.0
                mid = raw_mid
                if self.head_px > p["outside_line_start"]:
                    mid, shift = weighted_center(e1, e1 + pw)
            elif e0 > ref_x:                     # 只有右边线 -> 中心在它左边半个车道宽
                raw_mid = e0 - pw / 2.0
                mid = raw_mid
                if self.head_px < -p["outside_line_start"]:
                    mid, shift = weighted_center(e0 - pw, e0)
            else:
                # 车身正压在这条线上：ref_x 落在黄带内部（e0 <= ref_x <= e1）。
                # 原来这里直接放弃，后果很重——发夹弯内侧压线时，整帧一行都产不出，
                # 守卫返回无效 -> 06 进 HOLD -> 2 s 后按丢线退出（2026-12-02 实测）。
                # 改法：用上一帧采纳的走廊中心判断这条可见线是左边界还是右边界，
                # 往「走廊那一侧」让出半条车道宽。没有历史就仍然不猜，保持原行为。
                if self.center is None:
                    continue
                run_mid = (e0 + e1) / 2.0
                if self.center > run_mid:        # 走廊在右侧 -> 这条是左边界
                    raw_mid = mid = e1 + pw / 2.0
                else:                            # 走廊在左侧 -> 这条是右边界
                    raw_mid = mid = e0 - pw / 2.0
            if not (0.0 <= mid <= w - 1.0):
                continue
            geometry_picked.append((y, raw_mid, pw, 0.0, True))
            picked.append((y, mid, pw, 0.0, True))
            outside_shifts.append(shift)
            n_mirror += 1

        self.rows = picked
        self.n_rows = len(picked)
        self.n_mirror = n_mirror
        self.n_veto = n_veto
        self.lane_w = lane_w_now
        self.pw_a, self.pw_b = pw_a, pw_b

        out.update({"n_rows": len(picked), "n_mirror": n_mirror,
                    "lane_w": self.lane_w,
                    "outside_shift": (float(np.median(outside_shifts)) * 640.0 / w
                                      if outside_shifts else 0.0),
                    "veto_all": (n_veto > 0 and not picked)})
        if len(picked) < max(2, int(p["min_rows"])):
            return out

        # ---- 横移 + 曲率（都用 640 等效像素，和 PID 的误差同一量纲）----
        # head / curv 必须来自未加权几何中心；加权只改变最终横向目标。
        scale = 640.0 / float(w)
        picked.sort(key=lambda r: r[0])          # 按 y 从小到大 = 从远到近
        geometry_picked.sort(key=lambda r: r[0])
        third = max(1, len(geometry_picked) // 3)
        far_mid = float(np.median([r[1] for r in geometry_picked[:third]]))
        near_mid = float(np.median([r[1] for r in geometry_picked[-third:]]))
        mid_mid = float(np.median([r[1] for r in geometry_picked]))
        head_px = (far_mid - near_mid) * scale
        curv_px = (far_mid - 2.0 * mid_mid + near_mid) * scale

        # ---- 中位数 + MAD 剔除离群（和 vision_track 同一套稳健化）----
        arr = np.array([r[1] for r in picked], dtype=np.float64)
        med = float(np.median(arr))
        if arr.size >= 4:
            mad = float(np.median(np.abs(arr - med))) or 1.0
            keep = np.abs(arr - med) <= 3.0 * 1.4826 * mad + 10.0
            if keep.any():
                med = float(np.median(arr[keep]))

        # ---- 时序：先限幅再指数平滑（顺序不能反：先平滑会把大跳变摊成慢偏移）----
        a = float(p["ema_alpha"])
        if self.center is None:
            self.center = int(round(med))        # 首帧直接采纳，不从上一次的位置爬
        else:
            step = _clip(med - self.center, -p["max_step"], p["max_step"])
            target = self.center + step
            if a <= 0:
                self.center = int(round(target))
            else:
                self.center = int(round((1.0 - a) * self.center + a * target))

        self.head_px = float(head_px)
        self.curv_px = float(curv_px)
        out.update({
            "valid": True,
            "center": self.center,
            "err": int(round(self.center - ref_x)),
            "head_px": self.head_px,
            "curv_px": self.curv_px,
        })
        return out
