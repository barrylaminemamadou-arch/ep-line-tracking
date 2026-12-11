# -*- coding: utf-8 -*-
"""
赛道视觉共享管线（S6-① 二值化 + S6-② 求中心）

为什么单独抽一个模块
  「调参时有效、接上 PID 又失效」几乎都发生在这一步：调参脚本里一套算法，
  循迹脚本里另写一套。这里把管线做成唯一实现，05_hsv_tuner.py 和后面的
  06_pid_track.py 都 import 它，所以**你在窗口里看到的中心，就是 PID 用的那个中心**。

四层，逐层消掉一类误检（对应本次「地板反光被算进来」的问题）
  1. 阈值      —— 颜色层面先砍掉灰白反光（S 抬高是关键）
  2. 形态学    —— 去掉碎点、补上车道线断裂
  3. 连通域筛选 —— 用**填充率**区分「细长车道线」和「成片反光块」，这是颜色砍不掉的那类
  4. 行扫描 + 空隙取中 + 中位数/MAD + 时序滤波 —— 让单帧噪点进不了输出

中心求法（第 4 层）用「赛道内部空隙的中点」而不是「所有白点的平均值」：
  行内白点按位置排序后，取两段白之间的**空隙**，选离画面中心最近的那个空隙，
  其几何中点就是这一行该走的中心。反光块只会让空隙变窄，不会把中心拉到自己身上。
  PPT 第 7 页说的「行扫描取白像素平均值」在只有两条边线时等价于这个中点，
  但在有反光/杂物时，空隙法的抗干扰性明显更好。
"""
import json
import os

import cv2
import numpy as np

# 默认值：05 里拖滑条调的就是这些字段，一起存进 state/hsv.json
DEFAULT = {
    # ---- 阈值 ----
    "h_min": 25, "h_max": 40,
    "s_min": 90, "s_max": 255,     # S 起点从 50 提到 90：灰白反光的 S 通常 < 80
    "v_min": 90, "v_max": 255,
    # ---- 连通域筛选 ----
    "area_min": 150,               # 小于这个面积的碎片当噪点
    "fill_max": 0.55,              # 填充率 = 面积/外接矩形；碎斑/实心块高，斜向细线低
    "blob_k": 0,                   # >0 时启用「厚块剥离」：开运算核边长，0=关闭（见 remove_thick_blobs）
    # ---- 行扫描 ----
    "band_top": 0.55,              # ROI 上边界（占画面高度），只信近处地面
    "band_bottom": 0.75,           # ROI 下边界：本车实测最底 25% 只有一条边（胶带已出画），砍掉
    "rows": 9,                     # 扫描行数
    "min_rows": 3,                 # 有效行少于这个数就不更新中心，沿用上一帧
    "bridge_gap": 39,              # 单行内相隔 <=39px 的白段先接起来：胶带被高光打断时，
                                   # 段间窄缝会被误当成赛道走廊。
                                   # 必须 < gap_min：否则"宽 40 就算车道"和"60 以内先并掉"
                                   # 自相矛盾——发夹弯内侧 47px 的真车道会被当成胶带断开并掉。
                                   # row_gap_center 里还有一道强制 clamp，改这里也不会越界。
    "gap_min": 40,                 # 赛道内部空隙最小宽度（像素）
    # ---- 时序 ----
    "ref_x": 320,
    "ema_alpha": 0.35,             # 0 表示不平滑；越小越平滑越迟钝
    "max_step": 60,                # 单帧中心最大跳变（像素），超了按上一帧 + 限幅走
    # ---- 版本号 ----
    # 这是「参数方案的版本」。读取旧 json 时若版本对不上就整份忽略，
    # 免得老调好的松阈值（S min 50）把新写的默认值盖掉，导致你以为改了其实没生效。
    "preset": 3,
}


def load_params(path, base=None):
    p = dict(base or DEFAULT)
    if path and os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                d = json.load(f)
            if d.get("preset") != p["preset"]:
                print("  [i] %s 是旧版参数（preset=%s，当前 %s），本次忽略，使用新的默认值"
                      % (os.path.basename(path), d.get("preset"), p["preset"]))
                return p
            for k in p:
                if k in d:
                    p[k] = d[k]
        except Exception as e:
            print("  [!] %s 读取失败（%s），用默认值" % (path, e))
    return p


def save_params(path, p):
    d = {k: p[k] for k in DEFAULT}
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
    return path


# ---------------------------------------------------------------- 第 1、2 层
def build_mask(frame, p):
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    lo = np.array([p["h_min"], p["s_min"], p["v_min"]], dtype=np.uint8)
    hi = np.array([p["h_max"], p["s_max"], p["v_max"]], dtype=np.uint8)
    mask = cv2.inRange(hsv, lo, hi)
    # 先开后闭：开运算铲掉孤立噪点，闭运算把断开的车道线接上
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return mask


def build_blue_mask(frame, p):
    """场外蓝色场地的二值图。阈值与 lane_guard 的蓝区否决同源（由 06 注入 p）。

    只在 p["blue_veto"] <= 1 时才调用；没注入阈值的独立用法（05/07 等）返回 None，
    行为与改动前完全一致。
    """
    if p.get("blue_h_min") is None:
        return None
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lo = np.array([p["blue_h_min"], p["blue_s_min"], p["blue_v_min"]], dtype=np.uint8)
    hi = np.array([p["blue_h_max"], 255, 255], dtype=np.uint8)
    return cv2.inRange(hsv, lo, hi) > 0


def _near_tape_exempt(w, h, fill, p):
    """近场胶带豁免：车离边线很近时，胶带在画面里就是一块**实心厚带**，
    填充率能到 0.55~0.65，会被 fill_max 当成"地板反光"整条删掉。

    2026-12-02 实测（发夹弯压线丢线帧）：近场那条黄带
        x=308 y=263 w=50 h=67 area=1862 fill=0.56
    仅因 0.56 > fill_max(0.55) 被判死，而它是那一帧唯一的近场证据；
    删掉后整帧只剩远处一小块，守卫 0 行 -> HOLD -> 丢线退出。

    区分依据不是填充率（两者太接近），而是**朝向**：
      · 近场边线从车头前方往画面下缘走，在外接矩形里"高 >= 宽"；
      · 地板反光铺在地面上，被透视压扁，典型是"宽 > 高"的扁块。
    再留 fill 上限兜住"近乎实心矩形"的极端情况。
    """
    if p.get("near_tape_exempt", True) is False:
        return False
    return (h >= 1.1 * w) and (fill <= float(p["fill_max"]) + 0.20)


# ---------------------------------------------------------------- 第 3 层
def filter_components(mask, p):
    """
    用连通域的**填充率**筛：车道线是斜的细长条，外接矩形很大但实际像素很少（填充率低）；
    地板反光是一片实心色块（填充率高）。颜色阈值分不开的东西，这一层能分开。
    返回 (净化的 mask, 保留下来的 [(x,y,w,h,area,fill), ...])
    """
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    h_img, w_img = mask.shape[:2]
    area_cap = 0.30 * h_img * w_img
    kept_ids, kept = [], []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < p["area_min"] or area > area_cap:
            continue
        fill = float(area) / float(max(w * h, 1))
        if fill > p["fill_max"] and not _near_tape_exempt(w, h, fill, p):
            continue
        kept_ids.append(i)
        kept.append((int(x), int(y), int(w), int(h), int(area), fill))
    if not kept_ids:
        return np.zeros_like(mask), []
    out = np.isin(labels, kept_ids).astype(np.uint8) * 255
    return out, kept


# ---------------------------------------------------------------- 第 4 层
def _gaps(xs, w):
    """白点位置 -> 白像素之间的空隙区间 [(start, end, 是否被两侧白点夹住), ...]"""
    out = []
    if xs.size == 0:
        return []                       # 整行全黑：没有边线，不能算出一个「整幅宽的空隙」
    if xs[0] > 0:
        out.append((0, int(xs[0]) - 1, False))
    run_end = int(xs[0])
    for i in range(1, xs.size):
        x = int(xs[i])
        if x - run_end > 1:
            out.append((run_end + 1, x - 1, True))
        run_end = x
    if run_end < w - 1:
        out.append((run_end + 1, w - 1, False))
    return out


def _bridge(row_bool, bridge_gap):
    """
    把同一行里「相隔不超过 bridge_gap 像素」的两段白接成一段。

    为什么需要：胶带被灯光高光打出一串白点断开时，一行会读出 4~6 段白，
    于是「段与段之间」也会被当成赛道空隙，求出来的中点跑到胶带内部去了。
    这些假空隙都很窄（几像素到几十像素），而真正的赛道走廊有上百像素宽，
    所以「先按宽度把小缝补上，再找空隙」比加颜色条件便宜也更稳。
    """
    if bridge_gap <= 0:
        return row_bool
    xs = np.nonzero(row_bool)[0]
    if xs.size < 2:
        return row_bool
    out = row_bool.copy()
    for gi in np.nonzero(np.diff(xs) > 1)[0]:
        a, b = int(xs[gi]), int(xs[gi + 1])
        if b - a - 1 <= bridge_gap:
            out[a:b + 1] = True
    return out


def row_gap_center(row_bool, ref_x, gap_min, bridge_gap=0,
                   blue_row=None, blue_veto=1.01):
    """
    单行：从「赛道内部空隙」（两侧都被白点夹住）里挑一个当中点。

    挑法（v3，2026-12-02 改）：
      0) **蓝占比超过 blue_veto 的空隙不是车道**，直接剔除。
         为什么必须在这一层做：场外的蓝色场地被两条黄线夹着，形态上和"车道"一模一样。
         以前只在 lane_guard 里否决，结果是 vision 选出蓝空隙 -> 守卫毙掉 -> 0 行 ->
         HOLD -> 丢线退出。两个模块对"什么是车道"的判据必须一致，否则就是自相矛盾。
         2026-12-02 实测（发夹弯出口丢线帧）：每行只有两个候选，
         真车道蓝=0%，场外蓝=78~88%，而旧排序把"被夹住"排在第一位 -> 选中场外。
      1) 如果 ref_x 就落在某个空隙里 -> 直接用它（车在赛道里，最正常的情况）
      2) ref_x 不在任何空隙里（车压线 / 跑偏 / 胶带断成多段）-> 取**最宽**的那个空隙
         因为真走廊在近场永远有上百像素宽，而胶带内部的白点缝最多几十像素，
         「谁宽谁是走廊」比「谁离 320 近谁是走廊」稳得多——后者会被窄缝骗走。

    bridge_gap 会被强制压到 gap_min-1 以内。原因：这两个参数含义冲突——
    "宽 >= gap_min 就算一条车道" 与 "gap_min 以内的缝先并掉" 不能同时成立。
    2026-12-02 实测：发夹弯内侧车道宽 47 px（>= gap_min 40，本该是合法车道），
    却被 bridge_gap=60 当成"同一条胶带被高光打断"并进了黄带里，
    于是这一行再无车道 -> 只剩场外蓝空隙 -> 丢线退出。
    返回 (center_x 或 None, (g_start, g_end) 或 None)
    """
    w = row_bool.shape[0]
    if bridge_gap and gap_min:
        bridge_gap = min(int(bridge_gap), int(gap_min) - 1)
    row_bool = _bridge(row_bool, bridge_gap)
    xs = np.nonzero(row_bool)[0]
    if xs.size < 6:                      # 这一行几乎没有边线像素，直接判无效
        return None, None
    runs = 1 + int(np.count_nonzero(np.diff(xs) > 1))   # 这一行有几段白
    cands = []
    for start, end, bounded in _gaps(xs, w):
        width = end - start + 1
        if width < gap_min:
            continue
        if blue_row is not None and blue_veto <= 1.0:
            if float(blue_row[start:end + 1].mean()) > blue_veto:
                continue                 # 场外蓝区，不是车道
        mid = (start + end) / 2.0
        inside = bool(start <= ref_x <= end)
        dist = 0.0 if inside else min(abs(start - ref_x), abs(end - ref_x))
        cands.append((0 if bounded else 1, 0 if inside else 1, -width, dist, mid, start, end))
    if not cands:
        return None, None
    if all(c[0] == 1 for c in cands) and runs < 2:
        # 只有一条边（或一条边都没有）时，所谓「空隙」一直通到画面边缘，中点毫无意义
        return None, None
    # 排序键：先「被两侧夹住」，再「ref_x 是否在其中」，再「更宽」，最后「更近」
    cands.sort(key=lambda c: (c[0], c[1], c[2], c[3]))
    _, _, _, _, mid, start, end = cands[0]
    return int(mid), (start, end)


def remove_thick_blobs(mask, k):
    """
    把「厚度大于 k 像素」的块从 mask 里剥掉（k=0 关闭）。
    做法：用 k×k 开运算求出只有厚块才活得下来的部分，再稍微膨胀回去当遮罩减掉。
    为什么需要它：反光块和胶带一旦连成一片，连通域就变成一个「细线+实心块」的混合体，
    填充率被拉低到 0.4 左右，单靠 fill_max 已经分不开了；厚度才是真正稳定的区别。

    代价（务必知道）：车离胶带很近时，胶带在画面里本身也会变粗（360p 下可能到 20~30 px），
    这时开运算会把**近处边线一起吃掉**。所以默认关闭；真被反光块逼到没办法再打开，
    而且 k 要从大往小试，出现「近处边线消失 / rows 变少」就说明 k 太大。
    """
    if not k or k < 3:
        return mask
    k = int(k) | 1                      # 核边长取奇数
    kernel = np.ones((k, k), np.uint8)
    thick = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    if not thick.any():
        return mask
    zone = cv2.dilate(thick, np.ones((5, 5), np.uint8), iterations=1)   # 只向外补 2 px，尽量不碰边线
    out = cv2.bitwise_and(mask, cv2.bitwise_not(zone))
    return out if out.any() else mask


def naive_band_mean(mask, band):
    """
    仅用于**对照显示**：老的「ROI 内所有白像素取平均」做法。
    留着它是为了让你在窗口里一眼看出新算法到底改善了多少，不参与 PID。
    """
    if not band:
        return None
    top, bottom = band
    ys, xs = np.nonzero(mask[top:bottom + 1])
    if xs.size < 20:
        return None
    return int(xs.mean())


class TrackCenter(object):
    """带状态的中心估计：多行 -> 中位数 -> MAD 剔除离群 -> 限幅 -> 指数平滑"""

    def __init__(self, params):
        self.p = params
        self.center = None          # 平滑后的中心（给 PID 用）
        self.raw = None             # 本帧原始中位数（调试用）
        self.rows_used = []
        self.band = None
        self.mask = None
        self.mask_raw = None
        self.blue = None            # 场外蓝区二值图（只在注入了 blue_* 阈值时非 None）
        self.kept = []
        self.naive = None           # 对照：老的平均值法给出的中心
        self.held = False           # 本帧是否沿用上一帧

    def reset(self):
        self.center = None
        self.raw = None
        self.rows_used = []

    def update(self, frame):
        p = self.p
        h, w = frame.shape[:2]
        top = max(0, min(int(h * p["band_top"]), h - 2))
        bottom = max(top + 1, min(int(h * p.get("band_bottom", 1.0)), h - 1))
        self.band = (top, bottom)

        raw_mask = build_mask(frame, p)
        raw_mask = remove_thick_blobs(raw_mask, p.get("blob_k", 0))
        self.mask_raw = raw_mask
        if p.get("use_components", True):
            mask, self.kept = filter_components(raw_mask, p)
        else:
            mask, self.kept = raw_mask, []
        self.mask = mask
        self.naive = naive_band_mean(raw_mask, (top, bottom))

        # 场外蓝区：空隙判据必须和 lane_guard 一致，否则会出现
        # "vision 选蓝区 -> 守卫否决 -> 0 行 -> HOLD -> 丢线退出"
        self.blue = build_blue_mask(frame, p) if float(p.get("blue_veto", 1.01)) <= 1.0 else None

        rows = max(1, int(p["rows"]))
        ys = [int(top + (bottom - top) * i / max(rows - 1, 1)) for i in range(rows)]
        mids, used = [], []
        for y in ys:
            mid, gap = row_gap_center(mask[y], p["ref_x"], p["gap_min"],
                                      p.get("bridge_gap", 0),
                                      blue_row=(None if self.blue is None else self.blue[y]),
                                      blue_veto=float(p.get("blue_veto", 1.01)))
            if mid is not None:
                mids.append(mid)
                used.append((y, mid, gap))

        self.rows_used = used
        if len(mids) < p["min_rows"]:
            self.held = True
            return self.center

        self.held = False
        arr = np.array(mids, dtype=np.float64)
        med = float(np.median(arr))
        if arr.size >= 4:
            mad = float(np.median(np.abs(arr - med))) or 1.0
            keep = np.abs(arr - med) <= 3.0 * 1.4826 * mad + 10.0
            if keep.any():
                med = float(np.median(arr[keep]))
        self.raw = int(round(med))

        if self.center is None:
            self.center = self.raw
        else:
            step = self.raw - self.center
            step = max(-p["max_step"], min(p["max_step"], step))
            target = self.center + step
            a = float(p["ema_alpha"])
            self.center = target if a <= 0 else (1.0 - a) * self.center + a * target
            self.center = int(round(self.center))
        return self.center

    @property
    def err(self):
        return None if self.center is None else int(round(self.center - self.p["ref_x"]))


def draw_debug(frame, tc, show_mask_overlay=True, labels=True, band=True):
    """在原图上画出：中心参考线、ROI、扫描行中点、空隙、平滑中心

    labels=False 时不画左上角那两行英文（"center=... HOLD"/"NO TARGET"），
    给 08_mission 用：那边左上角要放自己的中文状态条，英文会重叠。
    band=False 时不画 ROI 的上下边框——底盘不动（循迹关掉）时那两条绿线
    横穿整个画面，只是噪音，没有参考价值。
    """
    p = tc.p
    view = frame.copy()
    h, w = view.shape[:2]
    ref = int(p["ref_x"])
    # 参考中线 / 扫描点 / 底部中心红点都属于"循迹调试"元素：
    # 只有调参（labels=True）或真在循迹（band=True）时才画，
    # 否则在打靶画面上就是一根蓝线横穿靶纸。
    track_mode = bool(labels or band)
    if track_mode:
        cv2.line(view, (ref, 0), (ref, h), (255, 0, 0), 2)
    if band and tc.band:
        top, bottom = tc.band
        cv2.rectangle(view, (0, top), (w - 1, bottom), (0, 180, 0), 1)
    for y, mid, gap in tc.rows_used:
        cv2.circle(view, (mid, y), 3, (0, 255, 255), -1)
        if gap:
            cv2.line(view, (gap[0], y), (gap[1], y), (0, 255, 0), 1)
    if tc.center is not None:
        if track_mode:
            cv2.circle(view, (int(tc.center), h - 40), 10, (0, 0, 255), -1)
        if labels:
            cv2.putText(view, "center=%d err=%+d rows=%d%s" %
                        (tc.center, tc.err, len(tc.rows_used), "  HOLD" if tc.held else ""),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    elif labels:
        cv2.putText(view, "NO TARGET (hold)", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    if show_mask_overlay and tc.mask is not None:
        overlay = np.zeros_like(view)
        overlay[tc.mask > 0] = (0, 0, 255)
        view = cv2.addWeighted(view, 1.0, overlay, 0.35, 0)
    return view
