#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
08_mission.py —— 打靶段状态机（循迹 → 停车 → 识别 → 瞄准 → 红外 → 继续）

它把三条已经单独验过的东西串起来：
    06_pid_track 的循迹      （vision_track.TrackCenter + PD）
    07_target_demo 的识别    （target_detect.TargetClient → 推理服务）
    05_hsv_tuner 调出的阈值   （state/hsv.json）

不做的事：不负责整趟 20–40 m 的计时与回终点判定（那是 S7 的活），
只负责"看到一个靶 → 停 → 认 → 瞄 → 打 → 继续走"这一个循环，最多打 3 个靶。

默认行为（不写任何参数 = 这一套）：
    720p 图传 + 对准圆靶心就连续发射 + 显示窗口 + 看到靶纸就停 + 打完自动回中。
    要空跑请显式加 --no-fire；第一次上赛道仍建议先 --no-fire 走一遍，
    确认停车位置/云台方向都对。

用法
    # 干跑（不发射，但识别框、瞄准准星、终端输出全都照常）
    D:\\Anaconda\\envs\\ep\\python.exe src\\08_mission.py --no-fire

    # 真跑（默认就是真跑，参数都不用写）
    ... src\\08_mission.py

    # 只测识别+瞄准段（车不动，人把靶纸举到镜头前）
    ... src\\08_mission.py --no-drive --res 720p

状态机（每个状态都有超时，超时进 RESUME/FAIL_SAFE）
    WAIT   倒计时 → 等 Enter
    TRACK  循迹；同一帧发现"够大的靶纸"→ STOP
    STOP   下发零速度，等车停稳
    RECOGNIZE 连拍 vote_window 帧投票，定类
    ENGAGE 跟随+连续发射：每帧重新检测 → 找蓝环靶心 → 云台增量对准 →
           对准就打一发 → 接着追 → 打满 shots 发
    RESUME 云台回中，回 TRACK（已打靶数 +1）
    DONE   打满 3 个或时间到 → 停车退出
"""
import argparse
import os
import sys
import time

import config


def say(*a):
    print(*a, flush=True)



# 瞄准点来源，终端/画面里标出来，方便判断"到底瞄的是靶心还是兜底"
AIM_SRC_CN = {"inner": "内圈照片质心", "ellipse": "蓝环椭圆中心",
              "hough": "蓝环圆心", "centroid": "蓝环质心", "bbox": "框中心(兜底)"}

# 状态机各状态的中文名（画面顶栏用；cv2.putText 画不了中文，走 put_cn）
STATE_CN = {"WAIT": "等待", "TRACK": "循迹/搜索", "STOP": "停车",
            "RECOGNIZE": "识别投票", "ENGAGE": "对准连发",
            "RESUME": "恢复", "DONE": "完成", "FAIL": "失败"}


# ── 代码内开关：打靶结束后是否让云台自动复位 ────────────────────────
# True  = 每个靶打完后云台从当前朝向退回中位（由 --recenter 控制，
#         默认也是开；命令行加 --no-recenter 可临时关掉）
# False = 全局关掉（写死程序里，命令行开不回来）
AUTO_RECENTER = True

# 复位/回中用的姿态容差与超时
RECENTER_TOL_DEG = 2.0
RECENTER_TIMEOUT = 2.5
RECENTER_SPEED = 18.0

# 窗口状态（只需要建一次，之后就 resize 不生效了）
_WIN = {"ready": False, "name": "08 mission  (q quit)"}

# 键盘/打印节流用的小状态：空格 = 不管多大都强制识别眼前这个靶（调视觉时用）
_KEYS = {"space": False, "pct": -999.0, "t": 0.0}

# 识别内容打印节流：命中就打印一行，但最多每 DET_PRINT_INTERVAL 秒一行；
# 类别/置信度变了立刻打印（换靶、翻类这种事件不能被节流吞掉）。
DET_PRINT_INTERVAL = 0.5
_DET = {"t": 0.0, "key": None}

# ── 中文上屏 ───────────────────────────────────────────────────────
# cv2.putText 用的是 Hershey 矢量字体，**没有中文字形**，塞中文上去只会得到
# 一串 `???`（之前"按 空格 识别这个靶""aim:蓝环圆心"上屏都是白方块）。
# 所以中文单独走 PIL：在内存里画一张小图，再贴回 BGR 数组的对应区域。
# 只画标签那一小块（不是整帧），1280x720 上一枚标签约 0.3 ms，可以每帧画。
_CN_FONT = {"cache": {}, "path": None}


def _cn_font(size):
    """按字号取一个能显示中文的字体；一个都找不到就返回 None（退回英文）。"""
    from PIL import ImageFont
    key = int(size)
    if key in _CN_FONT["cache"]:
        return _CN_FONT["cache"][key]
    if _CN_FONT["path"] is None:
        for p in ("C:/Windows/Fonts/msyh.ttc",       # 微软雅黑
                  "C:/Windows/Fonts/msyhbd.ttc",
                  "C:/Windows/Fonts/simhei.ttf",     # 黑体
                  "C:/Windows/Fonts/simsun.ttc"):    # 宋体
            if os.path.isfile(p):
                _CN_FONT["path"] = p
                break
        else:
            _CN_FONT["path"] = ""
    if not _CN_FONT["path"]:
        _CN_FONT["cache"][key] = None
        return None
    try:
        f = ImageFont.truetype(_CN_FONT["path"], key)
    except Exception:
        f = None
    _CN_FONT["cache"][key] = f
    return f


def put_cn(img, text, org, size=22, color=(0, 255, 0), bg=(0, 0, 0)):
    """在 img（BGR ndarray）的 org 处画一行带中文的字，返回 img。

    color/bg 都用 BGR 顺序（跟 cv2 一致），内部转成 RGB 交给 PIL。
    画完之后 img 是被就地修改的，直接 imshow 即可。
    """
    import numpy as np
    if not text:
        return img
    x, y = int(org[0]), int(org[1])
    f = _cn_font(size)
    if f is None:                     # 没有中文字体：退回英文，至少不崩
        try:
            import cv2
            cv2.putText(img, text.encode("ascii", "replace").decode("ascii"),
                        (x, y + size), cv2.FONT_HERSHEY_SIMPLEX,
                        size / 30.0, color, 2)
        except Exception:
            pass
        return img
    try:
        l, t, r, b = f.getbbox(text)
    except Exception:
        l, t, r, b = 0, 0, len(text) * size, size
    pad = 4
    tw, th = max(1, r - l), max(1, b - t)
    H, W = th + pad * 2, tw + pad * 2
    h, w = img.shape[:2]
    x0, y0 = max(0, min(w - 1, x)), max(0, min(h - 1, y))
    x1, y1 = min(w, x0 + W), min(h, y0 + H)
    cw, ch = x1 - x0, y1 - y0
    if cw <= 0 or ch <= 0:
        return img
    from PIL import Image, ImageDraw
    tile = Image.new("RGB", (W, H), (bg[2], bg[1], bg[0]))
    ImageDraw.Draw(tile).text((pad - l, pad - t), text, font=f,
                              fill=(color[2], color[1], color[0]))
    arr = np.array(tile)[:ch, :cw][:, :, ::-1]      # RGB → BGR
    img[y0:y1, x0:x1] = arr
    return img


def det_line(d, index=None):
    """format_det 去掉 "[靶] " 前缀，供 "[识别] …" "[发射] …" 这类已有前缀的行内联用。"""
    from target_detect import format_det
    line = format_det(d, index)
    return line[4:] if line.startswith("[靶] ") else line


def log_dets(dets, w, h, interval=DET_PRINT_INTERVAL):
    """把这一帧的识别结果打到终端（同时进日志）。节奏：命中一行，50 ms 内不重复。

    换靶 / 换类 / 置信度跳变 会立刻打印，不被节流吃掉；
    从"有靶"变成"没有靶"也打一行，方便对照。
    多目标时每个靶各占一行，编号 [靶1] [靶2]…
    """
    now = time.time()
    if not dets:
        if _DET["key"] is not None:
            _DET["key"] = None
            _DET["t"] = now
            say("[识别] 无目标")
        return
    key = tuple(sorted((d.get("cls"), round(float(d.get("conf", 0)), 2))
                       for d in dets))
    if key == _DET["key"] and (now - _DET["t"]) < interval:
        return
    _DET["key"], _DET["t"] = key, now
    for i, d in enumerate(dets, 1):
        x1, y1, x2, y2 = d.get("xyxy", [0, 0, 0, 0])
        pct = 100.0 * (x2 - x1) / float(w) if w else 0.0
        line = det_line(d, len(dets) if len(dets) > 1 else None)
        if d.get("geom_ok"):
            flag = ""
        else:
            flag = "  [!] 不像靶纸(%s)" % (d.get("geom_reason") or "几何校验未过")
        say("[识别] %s  靶宽 %.0f%%%s" % (line, pct, flag))

# 云台实时姿态（sub_angle 订阅填），复位要用它做反馈
_ANG = {"pitch": 0.0, "yaw": 0.0, "got": False}


class _Tee(object):
    """把终端输出同时写一份到 state/logs/08_*.log —— 事后能回看，不用靠截图。"""

    def __init__(self, stream, path):
        self.stream = stream
        self.f = open(path, "a", encoding="utf-8", buffering=1)

    def write(self, s):
        try:
            self.stream.write(s)
        except Exception:
            pass
        try:
            self.f.write(s)
        except Exception:
            pass
        return len(s)

    def flush(self):
        for t in (self.stream, self.f):
            try:
                t.flush()
            except Exception:
                pass

    def isatty(self):
        return False


def start_log():
    """把 stdout/stderr 复制一份到 state\\logs\\08_<时间>.log，返回文件路径。"""
    import sys as _sys
    import time as _time
    from pathlib import Path as _P
    import config as _cfg
    d = _P(_cfg.STATE_DIR) / "logs"
    d.mkdir(parents=True, exist_ok=True)
    p = d / ("08_%s.log" % _time.strftime("%Y%m%d_%H%M%S"))
    if isinstance(_sys.stdout, _Tee):
        return str(p)
    _sys.stdout = _Tee(_sys.stdout, str(p))
    _sys.stderr = _sys.stdout
    return str(p)


def drive_to_angle(ep, w=0.0, p_=0.0, tol=RECENTER_TOL_DEG,
                   timeout=None, speed=RECENTER_SPEED, say_=None):
    """
    用**速度指令**把云台开回 (w, p_) 这个姿态，不用 gimbal.recenter()/moveto()。

    为什么不直接用 gimbal.recenter()
    -------------------------------
    那三个方法走 SDK 的动作队列（action_dispatcher），会占住唯一的 action 槽：
        ERROR action.py:355 Robot is already performing 1 action(s) action_id:1
    占槽期间后续的 drive_speed 会被拒，现场表现是"云台不受控地按 recenter 自己
    的速度转"，整条跟随链路断掉。所以这里改成：
        sub_angle 拿实时角度 → 算偏差 → drive_speed 负反馈 → 到位就发 0,0
    全程只用异步速度指令，不占 action 槽，也不阻塞其它指令。

    timeout=None 时按"还剩多少度 / 转速"现算（附 1.6 倍余量 + 1 秒），
    免得转角大时被写死的 2.5 s 截断（实测 +51.6°→0 就是被截断停在 +7.7°）。

    返回 (yaw, pitch) 结束时的实测角度；没订阅到角度就返回 None。
    """
    import time as _time
    if ep is None or not _ANG["got"]:
        return None

    if timeout is None:
        need = max(abs(_ANG["yaw"] - w), abs(_ANG["pitch"] - p_))
        timeout = max(2.0, need / max(1.0, speed) * 1.6 + 1.0)

    t0 = _time.time()
    while _time.time() - t0 < timeout:
        ey = _ANG["yaw"] - w
        ep_ = _ANG["pitch"] - p_
        if abs(ey) <= tol and abs(ep_) <= tol:
            break
        # 快到的时候降速，别冲过头再荡回来
        k = 2.0 if max(abs(ey), abs(ep_)) > 8.0 else 1.0
        yaw_sp = max(-speed, min(speed, -ey * k))
        pitch_sp = max(-speed, min(speed, -ep_ * k))
        try:
            ep.gimbal.drive_speed(pitch_speed=pitch_sp, yaw_speed=yaw_sp)
        except Exception:
            break
        _time.sleep(0.05)

    try:
        ep.gimbal.drive_speed(0, 0)          # 按住，让它彻底停下
    except Exception:
        pass
    _time.sleep(0.25)                        # 惯性沉降后再读一次真实角度
    try:
        ep.gimbal.drive_speed(0, 0)
    except Exception:
        pass

    if say_:
        say_("[复位] 云台回到 yaw=%+.1f pitch=%+.1f（目标 %+.0f,%+.0f，%.1f s）"
             % (_ANG["yaw"], _ANG["pitch"], w, p_, _time.time() - t0))
    return _ANG["yaw"], _ANG["pitch"]


# ----------------------------------------------------------------- 瞄准
def _fill_holes(mask):
    """把 mask 里被围住的洞填出来（洞 = 内圈那张照片的圆形区域）。"""
    import cv2
    import numpy as np
    pad = cv2.copyMakeBorder(mask, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    ff = pad.copy()
    m2 = np.zeros((ff.shape[0] + 2, ff.shape[1] + 2), np.uint8)
    cv2.floodFill(ff, m2, (0, 0), 255)
    holes = cv2.bitwise_not(ff)[1:-1, 1:-1]
    return cv2.bitwise_and(holes, cv2.bitwise_not(mask))


def find_ring_center(frame, bbox):
    """
    在 bbox 里找蓝色同心圆环的圆心 —— 也就是靶心（最内环）。

    返回 (cx, cy, r, src)，src 说明用的是哪一路：
        inner    内圈照片（被蓝环围住的那块）的质心      ← 最稳，首选
        ellipse  最外层蓝环轮廓的椭圆拟合中心
        hough    HoughCircles 找到的圆
        centroid 蓝环面积质心
        bbox     框中心（最后的兜底）

    为什么不再只用 Hough
    -------------------
    靶纸被人斜着举、或被画面裁掉一角时，圆被压成椭圆/断成弧，Hough 会锁到某段弧上，
    实测偏 44–54 px，比直接瞄框中心还差；而"内圈照片"是个**圆盘**，圆盘质心在旋转、
    轻微透视下都基本不动，且它只依赖**内圈**那条边界（外环被裁掉也不影响）。
    所以优先级：内圈质心 > 椭圆中心 > Hough > 蓝环质心 > 框中心。

    所有候选都要过"锚点门限"：离框中心超过 18% 板宽就丢弃（同心圆必然在板中间，
    跑太远的一定是锁错了）。最差也只是回到框中心，不会瞄准一个乱飞的点。
    """
    import cv2
    import math
    import numpy as np

    x1, y1, x2, y2 = [int(v) for v in bbox]
    h, w = frame.shape[:2]
    bx1, by1 = max(0, x1), max(0, y1)
    bx2, by2 = min(w, x2), min(h, y2)
    if bx2 - bx1 < 40 or by2 - by1 < 40:
        return None

    anchor = ((bx1 + bx2) / 2.0, (by1 + by2) / 2.0)
    span = float(min(bx2 - bx1, by2 - by1))
    tol = 0.18 * span                     # 允许偏离框中心的最大距离

    crop = frame[by1:by2, bx1:bx2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (100, 55, 55), (132, 255, 255))
    mask = cv2.medianBlur(mask, 5)

    def ok(pt):
        return (pt[0] - anchor[0]) ** 2 + (pt[1] - anchor[1]) ** 2 <= tol * tol

    cands = []

    # 1) 内圈照片的质心：圆盘，旋转/被裁外环都不影响
    #    注意 mask 里的"洞"不止内圈照片，圆环之间的白缝也是洞；
    #    用亮度把它排除掉（照片是照片，白缝 V 高）。
    holes = _fill_holes(mask)
    if holes.any():
        n, lab, st, cen = cv2.connectedComponentsWithStats(holes, 8)
        best = None
        for i in range(1, n):
            area = float(st[i, cv2.CC_STAT_AREA])
            frac = area / float(mask.size)
            if not (0.03 <= frac <= 0.35):
                continue
            bw, bh = float(st[i, cv2.CC_STAT_WIDTH]), float(st[i, cv2.CC_STAT_HEIGHT])
            if bw <= 0 or bh <= 0:
                continue
            if not (0.55 <= bw / bh <= 1.80):        # 圆盘应该是方的外接框
                continue
            if area / (bw * bh) < 0.55:              # 圆盘填充率≈0.785；碎块会很低
                continue
            sel = (lab == i)
            if float(hsv[:, :, 2][sel].mean()) > 200.0:      # 太亮 = 白缝，不是照片
                continue
            if best is None or area > best[0]:
                best = (area, i)
        if best is not None:
            i = best[1]
            cands.append(("inner", bx1 + float(cen[i][0]), by1 + float(cen[i][1]),
                          math.sqrt(best[0] / math.pi)))

    # 2) Hough：正对、边缘干净时最准
    r_min = int(0.30 * span)
    r_max = int(0.62 * span)
    circles = cv2.HoughCircles(
        cv2.GaussianBlur(mask, (7, 7), 1.5), cv2.HOUGH_GRADIENT,
        dp=1.2, minDist=mask.shape[0] / 2,
        param1=110, param2=45, minRadius=r_min, maxRadius=r_max,
    )
    if circles is not None:
        c = circles[0][0]
        cands.append(("hough", bx1 + float(c[0]), by1 + float(c[1]), float(c[2])))

    # 3) 蓝环面积质心
    m = cv2.moments(mask, binaryImage=True)
    if m["m00"] > 0.03 * mask.size:
        cands.append(("centroid", bx1 + m["m10"] / m["m00"],
                      by1 + m["m01"] / m["m00"],
                      0.5 * ((mask.shape[1] + mask.shape[0]) / 4.0)))

    # 4) 最外层蓝环轮廓的椭圆拟合（只在上面都不行时用；外环被裁时它偏得厉害）
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if cnts:
        c = max(cnts, key=cv2.contourArea)
        if len(c) >= 5 and cv2.contourArea(c) > 0.01 * mask.size:
            (ex, ey), (ma, mi), _ang = cv2.fitEllipse(c)
            cands.append(("ellipse", bx1 + float(ex), by1 + float(ey),
                          float(max(ma, mi) / 2.0)))

    for src, px, py, r in cands:
        if ok((px, py)):
            return px, py, r, src

    # 5) 兜底：框中心
    return anchor[0], anchor[1], span * 0.4, "bbox"


# ----------------------------------------------------------------- 选靶
def pick_target(dets, want_cls, ref=None, why=None):
    """
    在检测结果里挑"正在打的那个靶"。

    关键：**锁定靶不能因为类别跳变而丢**。
    实机日志证明同一块靶纸会 tent ↔ armored_vehicle 来回翻（改动视角/光线就翻），
    如果这里硬要求 cls == 投票定下的类，翻一次就 cand=None，1.5 s 后判"丢目标"，
    打靶流程直接报废。所以：

      1) 有同类就优先同类（大多数时候都走这条）；
      2) 没有同类，就按**空间连续性**接住（离上一帧瞄准点最近的那个），
         跟踪不断；打印/计分仍用投票定下的类，类别变了只在这里记一笔。

    ref：上一帧的瞄准点 (cx, cy)，用来做空间连续性。
    why：传 list 会把没挑中的原因填进去（排障用）。
    """
    pool = []
    for d in dets:
        if not d.get("geom_ok"):
            if why is not None:
                why.append("几何:%s" % (d.get("geom_reason") or "?"))
            continue
        pool.append(d)
    if not pool:
        if why is not None and not dets:
            why.append("一个都没检出")
        return None

    same = [d for d in pool if d.get("cls") == want_cls]
    if same:
        pool = same
    elif why is not None:
        why.append("类别变了:%s" % "、".join(sorted({d.get("cls") for d in pool})))

    def center(d):
        x1, y1, x2, y2 = d["xyxy"]
        return ((x1 + x2) / 2.0, (y1 + y2) / 2.0)

    if ref is not None:
        rx, ry = ref[0], ref[1]
        return min(pool, key=lambda d: (center(d)[0] - rx) ** 2 + (center(d)[1] - ry) ** 2)
    return max(pool, key=lambda d: d.get("conf", 0.0))


# ----------------------------------------------------------------- 状态机
class Mission(object):
    TRACK, STOP, RECOGNIZE, ENGAGE, RESUME, DONE, FAIL = (
        "TRACK", "STOP", "RECOGNIZE", "ENGAGE", "RESUME", "DONE", "FAIL")

    def __init__(self, args):
        self.args = args
        self.state = "WAIT"
        self.t_state = time.time()
        self.t0 = time.time()
        self.fired = 0          # 已经打完的靶数（按靶计，用于"只打 3 个"）
        self.shots_done = 0     # 当前这个靶已经打了多少发
        self.shots_total = 0    # 全程累计发射发数
        self.attempted = 0
        self.aim_iters = 0
        self.round_dets = []
        self.last_seen = 0.0    # 最近一次看到目标的时间
        self.last_ratio = 0.0
        self.last_cls = None
        self.last_shot = 0.0    # 最近一次发射的时间
        self.gain = 1.0         # 对准增益，超调后自动衰减
        self.prev_sign = 0
        self.aim_dbg = None     # (cx, cy, is_ring) 给画面画准星
        self.laser = None       # state/laser.json 的激光落点补偿模型
        self.laser_dbg = (0.0, 0.0)   # 本帧用了多少 (ldx, ldy)
        # 本帧用的人工微调 (adx, ady)：控制、环数、截图、画面标记都用这一份。
        # 必须在 __init__ 里就给默认值——画面绘制每帧都读它，
        # 而它原来只在 ENGAGE 分支里被赋值，TRACK/RECOGNIZE 阶段一读就 AttributeError。
        self.aim_off = (0.0, 0.0)
        self.recent = []        # 最近几帧（探针要"打之前"的底板）
        self.probe_miss = False  # 上一发没量到光斑，别每发都重复提醒
        self.laser_base = (0.0, 0.0)  # 本靶用的模型补偿量（不含探针残差）
        self.last_probe = None  # 上一发探针量到的"激光落点相对画面中心"，给画面显示
        # ── 发射闸门：连续 N 帧都在精容差内、且稳住了才允许开火
        self.lock_t0 = None     # 连续命中的起始时刻（掉出容差就清空）
        self.lock_frames = 0    # 连续命中帧数
        self.lock_dbg = None    # (帧数, 要求帧数, 已稳秒, 要求秒, 是否已放宽) 给画面显示
        self.t_tight = None     # "这一发"开始瞄的时刻（放宽计时从它算，不从进 ENGAGE 算）
        self.relax_said = False # [放宽] 只提示一次
        # ── 跟随用的缓存（Hough 很贵，不必每帧算）
        self.ring_cache = None  # (aim_x, aim_y, bbox_cx, bbox_cy, src)
        self.engage_frames = 0
        self.prev_ex = None
        self.prev_ey = None
        self.prev_t = None
        self.prof = {"n": 0, "frame": 0.0, "detect": 0.0, "ring": 0.0,
                     "draw": 0.0, "read": 0.0, "read_max": 0.0, "detect_max": 0.0}

    # ---- 工具
    def go(self, state):
        say("[状态] %s → %s  (在 %s 待了 %.1fs)"
            % (self.state, state, self.state, time.time() - self.t_state))
        self.state = state
        self.t_state = time.time()
        self.aim_iters = 0
        if state == self.RECOGNIZE:
            self.round_dets = []
        if state == Mission.ENGAGE:
            self.shots_done = 0
            self.gain = 1.0
            self.prev_sign = 0
            self.last_seen = time.time()
            self.last_ratio = 0.0
            self.last_shot = 0.0
            self.aim_dbg = None
            self.ring_cache = None
            self.engage_frames = 0
            self.prev_ex = None
            self.prev_ey = None
            self.prev_t = None
            self.recent = []
            self.probe_miss = False
            self.last_probe = None
            self.lock_t0 = None
            self.lock_frames = 0
            self.lock_dbg = None
            self.t_tight = None
            self.relax_said = False
            # 换靶 = 距离变了 = 上一靶的探针残差作废（模型 a/b 仍然有效）
            if self.laser is not None:
                self.laser["bias"] = [0.0, 0.0]
                self.laser["bias_n"] = 0
        elif state in (Mission.RESUME, Mission.DONE, Mission.FAIL):
            self.ring_cache = None
            self.prev_ex = None
            self.prev_ey = None
            self.prev_t = None

    def timeout(self):
        return time.time() - self.t_state

    def resume_after_stream_wait(self, paused_s):
        """断流时间不计入任务/状态超时；恢复瞄准前清掉旧帧闭环证据。"""
        paused_s = max(0.0, float(paused_s))
        self.t0 += paused_s
        self.t_state += paused_s
        if self.last_seen > 0.0:
            self.last_seen += paused_s
        if self.last_shot > 0.0:
            self.last_shot += paused_s
        # 断流前的连续命中、PD 微分和探针底板都属于旧画面，不能用于恢复后发射。
        self.lock_t0 = None
        self.lock_frames = 0
        self.lock_dbg = None
        self.t_tight = None
        self.relax_said = False
        self.ring_cache = None
        self.engage_frames = 0
        self.prev_ex = None
        self.prev_ey = None
        self.prev_t = None
        self.recent = []

    def mission_over(self):
        return (self.fired >= self.args.max_targets
                or (time.time() - self.t0) > self.args.mission_timeout)

    def should_stop_for_target(self, dets, frame_w):
        """够大、够正、过闸门的靶纸 → 该停车了。"""
        self.last_ratio = 0.0
        self.last_cls = None
        for d in dets:
            if not d.get("geom_ok"):
                continue
            x1, y1, x2, y2 = d["xyxy"]
            width_ratio = (x2 - x1) / float(frame_w)
            if width_ratio > self.last_ratio:
                self.last_ratio = width_ratio
                self.last_cls = d.get("cls")
            if self.args.auto_stop or width_ratio >= self.args.approach_ratio:
                self.pending = d
                return True
        return False


def run(args, ep=None, client=None, angle_shared=None, should_abort=None,
        fire_policy=None, on_quit=None, return_result=False):
    """运行原版打靶状态机；可选复用主程序的车辆、识别客户端和姿态订阅。"""
    import cv2

    import config as cfg
    import laser_comp
    from target_detect import (TargetClient, VoteWindow,
                               imwrite_unicode, CLASS_CN)
    from vision_track import TrackCenter, draw_debug, load_params

    global _ANG
    external_ep = ep is not None
    if angle_shared is not None:
        # 主程序的 sub_angle 持续更新同一 dict，drive_to_angle 闭环保留实时反馈。
        _ANG = angle_shared
    own_client = client is None
    cli = TargetClient() if own_client else client
    config.banner("打靶段状态机 S6-④/S6-⑤/S7-①")
    try:
        cli.ensure()
    except Exception as e:
        say("[X] 推理服务起不来：%s" % e)
        return 5

    tc = TrackCenter(load_params(config.HSV_FILE))
    vote = VoteWindow(window=args.vote_window, min_votes=int(args.vote_window * 0.6))
    # 嵌入 06 时保留识别证据，但不改变 VoteWindow / 瞄准 / 发射算法。
    # 只记录 RECOGNIZE 阶段，避免持续保存 ENGAGE 的每帧数据增加卡顿。
    recognition_trace = ({"frames": [], "lock": None, "fire_policy": None}
                         if return_result else None)
    m = Mission(args)
    m.laser = laser_comp.load(cfg.LASER_FILE)
    print("  %s" % laser_comp.describe(m.laser))

    if ep is None and not args.no_drive:
        try:
            from robomaster import robot, camera
        except ImportError as e:
            # 只可能是解释器选错：robomaster 在 PyPI 只有 cp36/37/38 的 wheel，没有源码包，
            # 3.9+ 装了也 import 不到。别丢 traceback，直接说怎么改。
            #
            # 注意：这里要打「绝对路径」，不能写 src\08_mission.py ——
            # 用户很可能已经在 D:\ep_car\src 里，再拼一层 src\ 就成了
            # D:\ep_car\src\src\08_mission.py，报 [Errno 2] No such file or directory。
            _self = os.path.abspath(__file__)
            _root = os.path.dirname(os.path.dirname(_self))
            print("")
            cfg.sdk_missing_hint(e)
            print("")
            print("  当前这个解释器完全没有 robomaster（连不上车的脚本都跑不了）：")
            print("    现在用的是 : %s" % sys.executable)
            print("    必须改成   : D:\\Anaconda\\envs\\ep\\python.exe")
            print("")
            print("  直接复制这条（绝对路径，在哪个目录执行都行）：")
            _more = " ".join(sys.argv[1:])
            print("    D:\\Anaconda\\envs\\ep\\python.exe \"%s\"%s"
                  % (_self, (" " + _more) if _more else ""))
            print("  （不带参数就是默认行为：720p + 干跑不发射 + 显示画面 + 看到靶纸就停）")
            print("")
            print("  想缩短的话（推荐，最省事）：")
            print("    cd /d \"%s\"" % os.path.join(_root, "src"))
            print("    D:\\Anaconda\\envs\\ep\\python.exe 08_mission.py")
            print("  但不要停在 src 目录里还带 src\\ 前缀 —— 那会变成 src\\src\\08_mission.py，")
            print("  报 can't open file ... [Errno 2] No such file or directory")
            print("")
            print("  VSCode     : Ctrl+Shift+P → Python: Select Interpreter → 选 ep (3.8.20)")
            print("                 然后按 F5 用 launch.json（里面的解释器是写死的）")
            print("")
            print("  只是想看画面/跑回放（不连车）的话，加 --no-drive 也能跑：")
            print("    D:\\Anaconda\\envs\\ep\\python.exe \"%s\" --no-drive --replay "
                  "\"%s\" --show"
                  % (_self, os.path.join(_root, "state", "track_clip.avi")))
            return 3

        cfg.apply_robot_ip()
        cfg.patch_sdk_quirks()
        ip = cfg.car_ip()
        if ip and not cfg.probe_robot(ip):
            say("[X] %s:%d 连不通" % (ip, cfg.ROBOT_DEVICE_PORT))
            cfg.robot_offline_hint(ip)
            return 4
        ep = robot.Robot()
        try:
            ep.initialize(conn_type="sta")
        except Exception as e:
            say("  initialize 抛异常：%r" % (e,))
        if not ep.get_version():
            say("[X] 没连上")
            ep.close()
            return 3

    res = "720p"
    if ep is not None:
        if not external_ep:
            from robomaster import camera as cam_mod
            res = {"360p": cam_mod.STREAM_360P, "540p": cam_mod.STREAM_540P,
                   "720p": cam_mod.STREAM_720P}[args.res]
            ep.camera.start_video_stream(display=False, resolution=res)
            say("[车] 图传已开 %s" % args.res)

            # 独立运行时才自己订阅；接入主程序时复用 angle_shared，避免顶掉回调。
            def _on_angle(a):
                try:
                    _ANG["pitch"] = float(a[0])
                    _ANG["yaw"] = float(a[1])
                    _ANG["got"] = True
                except Exception:
                    pass
            try:
                ep.gimbal.sub_angle(freq=10, callback=_on_angle)
                say("[车] 已订阅云台姿态（freq=10Hz），自动复位可用")
            except Exception as e:
                say("[车][!] sub_angle 订阅失败，自动复位将不可用：%r" % (e,))
        else:
            say("[接入] 复用主程序车辆、720p 图传和云台姿态订阅")
        say("  云台自动复位：%s"
            % ("开（打完一个靶退回中位）"
               if (AUTO_RECENTER and args.recenter) else "关"))

    say("")
    say("  这次会打 %d 个靶，每靶连续 %d 发（间隔 %.1fs），合计最多 %d 发；发射：%s"
        % (args.max_targets, args.shots, args.shot_interval,
           args.max_targets * args.shots,
           "开" if args.fire else "关（干跑，只瞄准不发射）"))
    say("  底盘：%s" % ("循迹跑起来（--track）" if args.track
                      else "不动，原地只转云台（默认；要开车加 --track）"))
    say("  图传：%s    停车判据：%s    画面：%s"
        % (args.res,
           "看到靶纸就停（--auto-stop 默认开）" if args.auto_stop
           else "靶宽 ≥%.0f%% 才停（--no-auto-stop）" % (args.approach_ratio * 100),
           "显示窗口（x%.2f）" % args.win_scale if args.show else "不显示（--no-show）"))
    # 瞄准点的人工微调，写给横幅用
    if args.aim_dy > 0.5:
        _off = "下方 %.0fpx" % args.aim_dy
    elif args.aim_dy < -0.5:
        _off = "上方 %.0fpx" % (-args.aim_dy)
    else:
        _off = "正中"
    if args.aim_dx > 0.5:
        _off += "、偏右 %.0fpx" % args.aim_dx
    elif args.aim_dx < -0.5:
        _off += "、偏左 %.0fpx" % (-args.aim_dx)
    say("  瞄准：靶心停在白十字%s%s"
        % (_off,
           "（不补偿激光偏移）" if not args.laser_comp
           else " + 激光补偿 (ldx,ldy)（--laser-comp）"))
    say("        微调含义：靶心停在白十字%s%.0f 像素处"
        % (("下方 " if args.aim_dy > 0 else ("上方 " if args.aim_dy < 0 else "正中，偏移 ")),
           abs(args.aim_dy)))
    say("  开火闸门：偏差 ≤%.0fpx 且连续 %d 帧、稳 %.2fs 才打；"
        "%.1fs 都没锁住就放宽到 %.0fpx"
        % (args.fire_tol, args.lock_frames, args.lock_wait,
           args.tight_timeout, args.aim_tol))
    if not args.fire:
        say("  提示：当前是干跑，真打靶时加 --fire")
    if args.auto_start:
        say("  （--auto-start：跳过等待，直接开始）")
    else:
        say("  准备好了按 Enter 开始，Ctrl+C 随时停")
        try:
            input()
        except KeyboardInterrupt:
            say("已取消。")
            return 0
        except EOFError:
            say("  （标准输入不可读，直接开始）")

    frame_src = None
    cap = None
    if ep is None:
        # 不连车：从录像/摄像头取帧，只验状态机逻辑
        src = args.replay
        cap = cv2.VideoCapture(0 if src == "webcam" else src)
        if not cap.isOpened():
            say("[X] 打不开视频源：%s（--no-drive 时需要 --replay）" % src)
            return 2
        frame_src = "replay:%s" % src
    m.go(Mission.TRACK)

    last_print = 0.0
    aborted = False
    frame_fault_since = None
    frame_fault_streak = 0
    frame_resume_ok = 0

    def stream_zero():
        # 两条指令独立尝试；底盘写失败也不能挡住云台刹停。
        try:
            ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.2)
        except Exception:
            pass
        try:
            ep.gimbal.drive_speed(0, 0)
        except Exception:
            pass

    try:
        while True:
            if should_abort is not None and should_abort():
                aborted = True
                say("[中止] 主程序请求退出/手动/急停，结束本次打靶")
                break
            if m.state in (Mission.DONE, Mission.FAIL):
                break
            if (frame_fault_since is None and m.mission_over()
                    and m.state == Mission.TRACK):
                say("[结束] 已打 %d 个靶 / 超时" % m.fired)
                m.go(Mission.DONE)
                break

            # ---- 取帧
            # strategy="newest" 很关键：pipeline 是"按顺序取缓存帧"，消费者一慢就积压，
            # 画面会延迟好几秒（云台早转过去了、视频还在原地，2026-11-30 实测 1 ms 取出 1000+ fps
            # 就是积压的证据）。newest 只取最新一帧，丢掉旧帧 → 延迟恒定在一帧。
            t_read = time.time()
            t_iter = t_read
            read_error = None
            if ep is not None:
                try:
                    img = ep.camera.read_cv2_image(timeout=1.0, strategy="newest")
                except Exception as e:
                    # SDK 的 Empty() 是常见瞬时异常；不能让一次无帧作废整次打靶。
                    img = None
                    read_error = e
            else:
                ok, img = cap.read()
                if not ok or img is None:
                    break
            m.prof["read"] += time.time() - t_read
            m.prof["read_max"] = max(m.prof["read_max"], time.time() - t_read)
            if ep is not None and (read_error is not None or img is None):
                fault_now = time.time()
                if frame_fault_since is None:
                    frame_fault_since = fault_now
                    frame_resume_ok = 0
                    say("[图传] 打靶无有效帧：底盘和云台停车等待，不结束本靶；"
                        "连续 %d 个有效帧后继续"
                        % max(1, int(getattr(args, "stream_resume_frames", 5))))
                frame_fault_streak += 1
                frame_resume_ok = 0
                if frame_fault_streak == 1 or frame_fault_streak % 10 == 0:
                    say("[图传] 打靶连续第 %d 次无帧：%s；已等待 %.1fs"
                        % (frame_fault_streak,
                           repr(read_error) if read_error is not None else "None",
                           fault_now - frame_fault_since))
                stream_zero()
                continue
            if img is None:
                continue
            if frame_fault_since is not None:
                frame_resume_ok += 1
                frame_fault_streak = 0
                if frame_resume_ok < max(
                        1, int(getattr(args, "stream_resume_frames", 5))):
                    stream_zero()
                    continue
                recovered_now = time.time()
                paused_s = max(0.0, recovered_now - frame_fault_since)
                m.resume_after_stream_wait(paused_s)
                say("[图传] 打靶连续 %d 个有效帧，等待 %.1fs 后继续；"
                    "重新积累瞄准与发射证据" % (frame_resume_ok, paused_s))
                frame_fault_since = None
                frame_fault_streak = 0
                frame_resume_ok = 0
            h, w = img.shape[:2]
            # 留最近 4 帧当"打之前"的底板（探针差分用）。只在对准段需要，
            # 别的状态不存——每帧 copy 一张 1280x720 有 ~1ms 开销。
            if m.state == Mission.ENGAGE:
                m.recent.append(img.copy())
                if len(m.recent) > 4:
                    del m.recent[0]

            # ---- 循迹（ref_x=320 绑 640 宽，720p 必须先缩回去）
            small = img if w == 640 else cv2.resize(img, (640, 360))
            center = tc.update(small)      # None 表示这一帧不可信（HOLD）
            err = 0.0 if center is None else (center - tc.p["ref_x"])

            # ---- 识别（每 detect_every 帧跑一次）
            dets = []
            if m.state in (Mission.TRACK, Mission.STOP, Mission.RECOGNIZE) \
                    and (int(time.time() * 10) % max(1, args.detect_every) == 0):
                t_d = time.time()
                dets = cli.detect(img, conf=args.conf, iou=args.iou)
                m.prof["detect"] += time.time() - t_d
                m.prof["detect_max"] = max(m.prof["detect_max"], time.time() - t_d)

            # ---- 状态处理
            n_rows = len(tc.rows_used)      # rows_used 是 [(y, mid, gap), ...]，不是计数
            if m.state == Mission.TRACK:
                if not args.track:
                    # 默认：车一步不动，只做识别与云台瞄准（调视觉阶段用这个）
                    if ep is not None:
                        ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.2)
                elif ep is not None and n_rows >= tc.p["min_rows"]:
                    z = args.kp * err
                    z = max(-args.z_max, min(args.z_max, z))
                    ep.chassis.drive_speed(x=args.speed, y=0, z=z, timeout=0.3)
                elif ep is not None:
                    ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.2)

                # 空格：强制识别眼前这个靶（不看宽度阈值）——调视觉/靶纸小的时候用
                forced = None
                if _KEYS["space"]:
                    _KEYS["space"] = False
                    pool = [d for d in dets if d.get("geom_ok")] or dets
                    if pool:
                        forced = max(pool, key=lambda d: d["xyxy"][2] - d["xyxy"][0])

                if forced is not None:
                    say("[手动] 空格：强制识别 %s（靶宽 %.0f%%，阈值 %.0f%%）"
                        % (forced.get("cls"),
                           100.0 * (forced["xyxy"][2] - forced["xyxy"][0]) / w,
                           args.approach_ratio * 100.0))
                    m.pending = forced
                    if ep is not None:
                        ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.3)
                    m.go(Mission.STOP)
                elif m.should_stop_for_target(dets, w):
                    if ep is not None:
                        ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.3)
                    m.go(Mission.STOP)

            elif m.state == Mission.STOP:
                if m.timeout() > args.settle:
                    vote.reset()
                    m.retries = 0          # 新靶重新计数
                    m.go(Mission.RECOGNIZE)

            elif m.state == Mission.RECOGNIZE:
                cls, conf, votes = vote.feed(dets)
                if recognition_trace is not None:
                    recognition_trace["frames"].append({
                        "t": round(time.time() - m.t0, 3),
                        "frame_size": [int(w), int(h)],
                        "dets": [{
                            "cls": d.get("cls"), "ds_cls": d.get("ds_cls"),
                            "conf": float(d.get("conf", 0.0)),
                            "xyxy": [float(v) for v in d.get("xyxy", [])],
                            "geom_ok": bool(d.get("geom_ok")),
                            "geom_reason": d.get("geom_reason", ""),
                        } for d in dets],
                        "votes": dict(vote.votes),
                        "vote_cls": cls, "vote_count": int(votes),
                    })
                if m.timeout() > args.recognize_timeout:
                    say("[识别] 超时，%s 的票：%s → 放弃这个靶"
                        % (Mission.RECOGNIZE, vote.votes))
                    m.go(Mission.RESUME)
                elif cls:
                    best = next((d for d in dets if d.get("cls") == cls), None)
                    if best:
                        say("[识别] 投票锁定 %s   (%d 票)" % (det_line(best), votes))
                        m.current = best
                        m.attempted += 1
                        if fire_policy is not None:
                            # 类别投票确定后再套用白名单/只识别名单；不改变原版瞄准算法。
                            args.fire = bool(fire_policy(cls))
                        if recognition_trace is not None:
                            recognition_trace["lock"] = {
                                "cls": cls, "conf": float(conf), "votes": int(votes)}
                            recognition_trace["fire_policy"] = {
                                "cls": cls, "enabled": bool(args.fire),
                                "custom_policy": fire_policy is not None}
                        m.go(Mission.ENGAGE)

            elif m.state == Mission.ENGAGE:
                # ── 跟随 + 连续发射 ───────────────────────────────────
                # 每帧重新检测：云台一动，框会跟着走，所以不能拿旧框算偏差。
                t_d = time.time()
                dets = cli.detect(img, conf=args.conf, iou=args.iou)
                m.prof["detect"] += time.time() - t_d
                m.prof["detect_max"] = max(m.prof["detect_max"], time.time() - t_d)
                want = getattr(m, "current", None)
                want = want.get("cls") if want else None
                why = []
                ref = (m.aim_dbg[0], m.aim_dbg[1]) if m.aim_dbg else None
                cand = pick_target(dets, want, ref=ref, why=why)

                if cand is None:
                    m.aim_dbg = None
                    if time.time() - getattr(m, "last_why", 0.0) > 0.6:
                        m.last_why = time.time()
                        say("[跟随] 没锁定：检出 %d 个靶纸，原因 %s"
                            % (len(dets), "、".join(why[:3]) if why else "一个都没检出"))
                    if ep is not None:
                        try:
                            ep.gimbal.drive_speed(0, 0)   # 丢目标立刻停转，别让它继续转
                        except Exception:
                            pass
                    if time.time() - m.last_seen > args.lose_timeout:
                        tries = getattr(m, "retries", 0)
                        if tries < args.retry:
                            m.retries = tries + 1
                            say("[跟随] 目标丢了 %.1f s，云台回中重新找"
                                "（第 %d/%d 次：多半是转过头把靶甩出画面了）"
                                % (args.lose_timeout, m.retries, args.retry))
                            if ep is not None:
                                try:
                                    # 不要用 recenter()：它走动作队列（action_dispatcher），
                                    # 会占住 action 槽，之后几秒内的 drive_speed 会被 SDK 拒掉
                                    # （ERROR action.py:355 Robot is already performing 1 action(s)）。
                                    # 改成"朝反方向倒退半秒再停"——转过去了就往回退一点。
                                    back = -1.0 if getattr(m, "last_yaw_cmd", 0.0) >= 0 else 1.0
                                    ep.gimbal.drive_speed(pitch_speed=0,
                                                          yaw_speed=back * abs(args.gimbal_speed))
                                    time.sleep(0.5)
                                    ep.gimbal.drive_speed(0, 0)
                                except Exception as e:
                                    say("[跟随][!] 回扫失败：%r" % (e,))
                            vote.reset()
                            m.go(Mission.RECOGNIZE)
                        else:
                            say("[跟随] 目标丢了 %.1f s，已经重找 %d 次，放弃这个靶"
                                "（已打 %d/%d 发）"
                                % (args.lose_timeout, tries, m.shots_done, args.shots))
                            m.retries = 0
                            m.fired += 1
                            m.go(Mission.RESUME)
                    elif m.timeout() > args.engage_timeout:
                        say("[跟随] 超时，结束这个靶（已打 %d/%d 发）"
                            % (m.shots_done, args.shots))
                        m.fired += 1
                        m.go(Mission.RESUME)
                else:
                    m.current = cand
                    m.last_seen = time.time()
                    dets = [cand]                      # 画面只框正在打的那个
                    m.engage_frames += 1

                    # Hough 很贵（720p 上二三十毫秒），不必每帧算：
                    # 每 ring_every 帧算一次，其余帧按框中心位移平移补偿。
                    bxc, byc = cand["center"][0], cand["center"][1]
                    t_r = time.time()
                    if (m.ring_cache is None
                            or m.engage_frames % max(1, args.ring_every) == 1):
                        ring = find_ring_center(img, cand["xyxy"])
                        if ring:
                            m.ring_cache = (ring[0], ring[1], bxc, byc, ring[3])
                        else:
                            m.ring_cache = None
                    m.prof["ring"] += time.time() - t_r

                    if m.ring_cache is not None:
                        rcx, rcy, rbx, rby, aim_src = m.ring_cache
                        cx = rcx + (bxc - rbx)      # 框移了多少，靶心就移多少
                        cy = rcy + (byc - rby)
                    else:
                        cx, cy, aim_src = bxc, byc, "bbox"
                    # 激光发射器不在摄像头轴线上：把"该让靶心出现在画面的位置"
                    # 从画面中心挪开 (ldx, ldy)，这样激光才落在靶心上。
                    # 模型见 state/laser.json（12_laser_probe.py 标的）。
                    # 靶纸是 40×40 正方形，距离尺子用 max(w_rel, h_rel)，
                    # 这样靶纸被摆成 ±20° 时算出来的距离不会跟着变（见 laser_comp）。
                    if args.laser_comp:
                        w_rel = (cand["xyxy"][2] - cand["xyxy"][0]) / float(w)
                        h_rel = (cand["xyxy"][3] - cand["xyxy"][1]) / float(h)
                        ldx, ldy = laser_comp.offset_for(m.laser, w_rel,
                                                         h_rel=h_rel)
                        # 探针残差：本靶第 1 发量出来的实际偏差，第 2 发起扣掉
                        bx, by = laser_comp.bias_of(m.laser)
                        ldx += bx
                        ldy += by
                        m.laser_base = (ldx - bx, ldy - by)
                    else:
                        ldx, ldy = 0.0, 0.0
                        m.laser_base = (0.0, 0.0)
                    # 瞄准点 = 画面中心 + 激光补偿 (ldx, ldy) + 人工微调 (adx, ady)
                    #   --aim-dy > 0 → 靶心停在白十字【下方】ady 像素，
                    #     也就是画面看起来白十字落在靶心上方一点；
                    #   --aim-dx > 0 → 瞄准点往右挪。
                    # 这两个偏移是"唯一的瞄准点定义"：控制误差、环数估算、截图、
                    # 画面标记全部用同一份 (adx, ady)，绝不出现"算环数用一个点、
                    # 控制用另一个点"。
                    adx, ady = args.aim_dx, args.aim_dy
                    aim_x = w / 2.0 + ldx + adx
                    aim_y = h / 2.0 + ldy + ady
                    ex = cx - aim_x
                    ey = cy - aim_y
                    m.aim_dbg = (cx, cy, aim_src)
                    m.laser_dbg = (ldx, ldy)
                    m.aim_off = (adx, ady)

                    # ── 发射闸门 ──────────────────────────────────────────
                    # 之前的问题：只要某一帧偏差掉进 --aim-tol(25px) 就立刻打，
                    # 而 25 px ≈ 1 环，云台又还在惯性滑动 → "白十字还没到位就开了"。
                    # 现在改成三级：
                    #   in_zone = |偏差| ≤ --fire-tol(8px)  → 进精容差，立刻刹车
                    #   可以打   = 连续 --lock-frames 帧都在精容差内，且已经稳了
                    #              --lock-wait 秒（这期间每帧都发 drive_speed(0,0)，
                    #              所以"稳"是刹住之后的帧，不是还在滑的帧）
                    # 兜底：本发从开始瞄算起超过 --tight-timeout 还没锁住，
                    #       就退回 --aim-tol 打，并打印 [放宽]，
                    #       免得一个靶死等耗到 ENGAGE 超时一发没打。
                    # 注意 relaxed 的计时要从"这一发开始瞄"算，不能从进 ENGAGE 算：
                    # 前一发可能已经耗掉几秒，否则第 2 发一进 ENGAGE 就直接放宽了。
                    now = time.time()
                    if m.t_tight is None:
                        m.t_tight = now
                    relaxed = (now - m.t_tight) > args.tight_timeout
                    tol_now = args.aim_tol if relaxed else args.fire_tol
                    in_zone = (ep is None) or (abs(ex) <= tol_now
                                               and abs(ey) <= tol_now)
                    if in_zone:
                        if m.lock_t0 is None:
                            m.lock_t0 = now
                            m.lock_frames = 0
                            if relaxed and not m.relax_said:
                                say("[放宽] 这一发 %.1fs 内没锁进 %dpx，"
                                    "改按 %dpx 容差打"
                                    % (args.tight_timeout, int(args.fire_tol),
                                       int(args.aim_tol)))
                                m.relax_said = True
                        m.lock_frames += 1
                    else:
                        m.lock_t0 = None
                        m.lock_frames = 0
                    held = (now - m.lock_t0) if m.lock_t0 is not None else 0.0
                    aligned = bool(in_zone
                                   and m.lock_frames >= args.lock_frames
                                   and held >= args.lock_wait)
                    m.lock_dbg = (m.lock_frames, args.lock_frames,
                                  held, args.lock_wait, relaxed)

                    if aligned:
                        m.lock_t0 = None                    # 打完重新攒
                        m.lock_frames = 0
                        # 对准了就每帧都发 0，把云台"按住"——
                        # drive_speed 是速度指令，不按住的话它会以最后一次的速度一直转
                        if ep is not None:
                            try:
                                ep.gimbal.drive_speed(0, 0)
                            except Exception:
                                pass
                        if (now - m.last_shot) >= args.shot_interval:
                            # 识别、锁定等待和刹车之后、真正发射前再接收一次中止。
                            if should_abort is not None and should_abort():
                                aborted = True
                                say("[中止] 发射前收到退出/手动/急停，本次不发射")
                                break
                            m.shots_done += 1
                            m.shots_total += 1
                            m.last_shot = now
                            # 下一发的"放宽计时"重新开始
                            m.t_tight = None
                            m.relax_said = False
                            # 打之前先留几帧底板：探针要靠"打前/打后"的差分找光斑
                            base = list(m.recent)
                            if ep is not None and args.fire:
                                try:
                                    ep.blaster.fire(fire_type=_ir_fire_type(), times=1)
                                    tag = "已打"
                                except Exception as e:
                                    say("[发射][!] 失败：%r" % (e,))
                                    tag = "发射失败"
                            else:
                                tag = "空跑·应打"
                            # 估计这一发落在第几环（按靶心到瞄准点的距离 / 环距）
                            # 注意瞄准点必须和上面控制环算 ex/ey 用的是同一个：
                            # 画面中心 + 激光补偿 (ldx,ldy) + 人工微调 (adx,ady)。
                            ring_txt = _estimate_ring(cx, cy, w, h, cand["xyxy"],
                                                      ldx + adx, ldy + ady)
                            say("[发射] 第 %d/%d 发  %s  %s  偏差=(%+.0f,%+.0f)px  %s  瞄=%s"
                                % (m.shots_done, args.shots, tag, det_line(cand),
                                   ex, ey, ring_txt, AIM_SRC_CN.get(aim_src, aim_src)))
                            # ── 探针：把这一发打在哪量出来，转成残差给下一发扣掉
                            # 这是"最后一公里"：模型再好也有残余（装配公差、靶纸不方、
                            # 距离落在样本点之间）。每靶第 1 发当探针，实测一次即可消掉。
                            if (args.probe and ep is not None and args.fire
                                    and m.shots_done <= args.probe_shots):
                                off = _probe_spot(ep, base, args)
                                if off is None:
                                    if not m.probe_miss:
                                        say("[探针] 没量到光斑（跳过，后续发用模型值）")
                                        m.probe_miss = True
                                else:
                                    m.probe_miss = False
                                    # 画面显示用：这一发激光实际落在白十字外多远
                                    m.last_probe = (off[0] - w / 2.0,
                                                    off[1] - h / 2.0)
                                    # base 补偿量（不含 bias）作为基准，
                                    # 这样多量几次也是收敛到同一个总值，不会互相吃掉
                                    ttl = (off[0] - w / 2.0 - m.laser_base[0],
                                           off[1] - h / 2.0 - m.laser_base[1])
                                    if args.laser_comp:
                                        laser_comp.add_bias(m.laser, ttl[0], ttl[1])
                                        tail = "→ 下一发按此修正"
                                    else:
                                        # 不补偿模式：光斑相对画面中心偏移就是
                                        # "激光打在十字外多远"，只报不修正
                                        tail = "→ 记录（不补偿模式，不修正）"
                                    d_px = (ttl[0] ** 2 + ttl[1] ** 2) ** 0.5
                                    span_px = max(cand["xyxy"][2] - cand["xyxy"][0],
                                                  cand["xyxy"][3] - cand["xyxy"][1])
                                    say("[探针] 落点=(%d,%d) 偏画面中心=(%+.1f,%+.1f)px "
                                        "= %.1f mm %s"
                                        % (int(off[0]), int(off[1]), ttl[0], ttl[1],
                                           laser_comp.px_to_mm(d_px, span_px), tail))
                            # 存一张带准星的截图，事后能回看得准不准
                            if args.shot_snap:
                                # shift = 瞄准点相对画面中心的完整偏移
                                # （激光补偿 ldx,ldy + 人工微调 aim_off），
                                # 与控制环算 ex/ey 用的是同一份。
                                _sh = (ldx + m.aim_off[0], ldy + m.aim_off[1])
                                _save_shot(img, cand, (cx, cy), m.fired + 1,
                                           m.shots_done, ring_txt, shift=_sh)
                            if m.shots_done >= args.shots:
                                m.fired += 1
                                m.go(Mission.RESUME)
                    elif m.timeout() > args.engage_timeout:
                        say("[跟随] 超时，结束这个靶（已打 %d/%d 发）"
                            % (m.shots_done, args.shots))
                        m.fired += 1
                        m.go(Mission.RESUME)
                    elif in_zone and ep is not None:
                        # 已进精容差但还没连够帧数 / 还没稳够时间：
                        # 立刻刹车并原地等，绝不边走边打（这就是"还没到位就开火"的正解）
                        try:
                            ep.gimbal.drive_speed(0, 0)
                        except Exception:
                            pass
                        m.aim_iters += 1
                        # 只在"刚进容差"和之后每 20 帧提示一次，否则刷屏
                        if m.lock_frames == 1 or m.lock_frames % 20 == 0:
                            say("[锁定] 偏差=(%+.0f,%+.0f)px 已在 %dpx 内，"
                                "等稳 %d/%d 帧  已稳 %.2f/%.2f s"
                                % (ex, ey, int(tol_now), m.lock_frames,
                                   args.lock_frames, held, args.lock_wait))
                    elif ep is not None:
                        # ── 速度跟随（PD）──────────────────────────────
                        # 绝不能每帧调 gimbal.move()：它是"动作"，要等遥测回包，
                        # 会撞 "Robot is already performing 1 action(s)" 并卡死整条链路。
                        # drive_speed() 是异步速度指令，适合闭环。
                        # 纯 P 一定过冲（图传+处理有几十毫秒延迟），所以加 D 阻尼。
                        now_t = time.time()
                        dt = max(1e-3, now_t - m.prev_t) if m.prev_t else (1.0 / 30.0)
                        de_x = 0.0 if m.prev_ex is None else (ex - m.prev_ex) / dt
                        de_y = 0.0 if m.prev_ey is None else (ey - m.prev_ey) / dt
                        m.prev_ex, m.prev_ey, m.prev_t = ex, ey, now_t

                        yaw_sp = (args.aim_vel_gain * ex
                                  + args.aim_vel_kd * de_x) * m.gain
                        pitch_sp = -(args.aim_vel_gain * ey
                                     + args.aim_vel_kd * de_y) * m.gain
                        if args.invert_yaw:
                            yaw_sp = -yaw_sp
                        if args.invert_pitch:
                            pitch_sp = -pitch_sp

                        # 快到了就别冲：偏差进 2 倍容差就把上限压到 8 °/s
                        lim = abs(args.gimbal_speed)
                        if abs(ex) <= args.aim_tol * 2 and abs(ey) <= args.aim_tol * 2:
                            lim = min(lim, 8.0)
                        yaw_sp = max(-lim, min(lim, yaw_sp))
                        pitch_sp = max(-lim, min(lim, pitch_sp))

                        try:
                            ep.gimbal.drive_speed(pitch_speed=pitch_sp,
                                                  yaw_speed=yaw_sp)
                            m.last_yaw_cmd = yaw_sp      # 供"跟丢了往回退"用
                        except Exception as e:
                            say("[瞄准][!] 云台指令失败：%r" % (e,))
                        m.aim_iters += 1
                        if m.aim_iters % 5 == 1:
                            say("[瞄准] 靶心=(%d,%d) 偏差=(%+.0f,%+.0f)px → 云台 "
                                "yaw%+.1f°/s pitch%+.1f°/s（瞄=%s）"
                                % (cx, cy, ex, ey, yaw_sp, pitch_sp,
                                   AIM_SRC_CN.get(aim_src, aim_src)))
                        if args.aim_settle > 0:
                            time.sleep(args.aim_settle)

            elif m.state == Mission.RESUME:
                if ep is not None:
                    try:
                        # 只停转，绝不用 gimbal.recenter()：
                        # recenter()/move()/moveto() 走动作队列，会占住唯一的 action 槽，
                        # 之后几秒内的 drive_speed 会被拒
                        #（日志里的 ERROR action.py:355 Robot is already performing 1 action(s)）。
                        ep.gimbal.drive_speed(0, 0)
                    except Exception as e:
                        say("[停转][!] 失败：%r" % (e,))
                    # 打靶结束让云台回中位：用速度指令闭环，不占 action 槽
                    if AUTO_RECENTER and args.recenter:
                        drive_to_angle(ep, 0.0, 0.0, say_=say)
                time.sleep(0.6)
                if m.mission_over():
                    m.go(Mission.DONE)
                else:
                    m.go(Mission.TRACK)

            # ---- 识别内容：终端 + 日志（命中一行，50ms 内不重复）
            log_dets(dets, w, h)

            # ---- 显示（识别框 + 靶心准星 + 状态）
            if args.show:
                # draw_debug 是按 640x360（mask 尺寸）画的，720p 要把底图缩放回去再贴框
                # labels=False：不要它左上角那两行英文（"center=... HOLD"/"NO TARGET"），
                # 位置和下面的中文状态条冲突，状态条自己会说明当前状态。
                # 不循迹（底盘不动）时 ROI 框线和红色 mask 叠加都是纯噪音（画面没在
                # 循迹，那条带子跟靶纸无关），一起关掉，免得绿线横穿靶纸。
                _dbg_kw = dict(labels=False,
                               band=bool(args.track),
                               show_mask_overlay=bool(args.track))
                if (w, h) != (640, 360):
                    view = cv2.resize(draw_debug(small.copy(), tc, **_dbg_kw), (w, h))
                else:
                    view = draw_debug(img.copy(), tc, **_dbg_kw)
                # 当前锁定/投票中的类，画粗框突出显示
                _locked = None
                if m.state in (Mission.RECOGNIZE, Mission.ENGAGE):
                    _cur = getattr(m, "current", None)
                    _locked = _cur.get("cls") if _cur else None
                for d in dets:
                    x1, y1, x2, y2 = [int(v) for v in d["xyxy"]]
                    is_locked = (_locked is not None and d.get("cls") == _locked)
                    if not d.get("geom_ok"):
                        col, thick = (0, 165, 255), 2      # 橙 = 几何不像靶纸
                    elif is_locked:
                        col, thick = (0, 255, 0), 3        # 亮绿 = 当前锁定的靶
                    else:
                        col, thick = (0, 200, 0), 2        # 绿 = 检出
                    cv2.rectangle(view, (x1, y1), (x2, y2), col, thick)
                    # 框上标注：中文类名 + 置信度（+ 锁标记 / 几何告警）
                    cn, _wt = CLASS_CN.get(d.get("cls"), (d.get("cls"), 0))
                    tag = "%s %.2f" % (cn, float(d.get("conf", 0)))
                    if is_locked:
                        tag += "  ●锁定"
                    if not d.get("geom_ok"):
                        tag += "  [!]"
                    put_cn(view, tag, (x1, max(0, y1 - 29)), size=24, color=col)
                # 画面中心十字 = 摄像头轴线（白十字本身不动，它是光轴）
                cxm, cym = w // 2, h // 2
                cv2.line(view, (cxm - 22, cym), (cxm + 22, cym), (255, 255, 255), 1)
                cv2.line(view, (cxm, cym - 22), (cxm, cym + 22), (255, 255, 255), 1)
                put_cn(view, "光轴(画面中心)", (cxm + 26, cym - 34), size=18,
                       color=(255, 255, 255))
                # 真正的瞄准点 = 画面中心 + 激光补偿 (ldx,ldy) + 人工微调 (adx,ady)。
                # 与 ENGAGE 控制环算 ex/ey 用的是【同一份】偏移，不是另算一套。
                ldx, ldy = m.laser_dbg
                adx, ady = m.aim_off
                apx = int(round(cxm + ldx + adx))
                apy = int(round(cym + ldy + ady))
                # 瞄准点与光轴不一致时画出它，并连一条竖线，避免误以为"十字就是靶心"
                if abs(apx - cxm) > 0.5 or abs(apy - cym) > 0.5:
                    cv2.line(view, (cxm, cym), (apx, apy), (0, 200, 255), 1)
                    cv2.drawMarker(view, (apx, apy), (0, 200, 255),
                                   cv2.MARKER_TILTED_CROSS, 14, 1)
                    cv2.circle(view, (apx, apy), 11, (0, 200, 255), 1)
                    put_cn(view, "瞄准点 (中心%+d,%+d)"
                           % (int(round(ldx + adx)), int(round(ldy + ady))),
                           (apx + 14, apy + 6), size=18, color=(0, 200, 255))
                # 上一发探针实测的激光落点（相对画面中心）——不补偿时也能看见差多少
                if m.last_probe is not None:
                    pdx, pdy = m.last_probe
                    px2, py2 = int(cxm + pdx), int(cym + pdy)
                    cv2.drawMarker(view, (px2, py2), (0, 100, 255),
                                   cv2.MARKER_TILTED_CROSS, 16, 1)
                    put_cn(view, "上一发落点 %+.0f,%+.0f" % (pdx, pdy),
                           (px2 + 12, py2 + 6), size=18, color=(0, 100, 255))
                if m.aim_dbg:
                    ax, ay, aim_src = m.aim_dbg
                    acc = (0, 255, 255) if aim_src == "hough" else (0, 200, 255)
                    cv2.drawMarker(view, (int(ax), int(ay)), acc,
                                   cv2.MARKER_CROSS, 34, 2)
                    cv2.circle(view, (int(ax), int(ay)),
                               int(max(abs(ax - apx), abs(ay - apy))), acc, 1)
                    # 标签放到准星右下方，别压在十字上（否则看不清瞄的到底是不是圆心）
                    put_cn(view, "靶心·%s" % AIM_SRC_CN.get(aim_src, aim_src),
                           (int(ax) + 22, int(ay) + 18), size=20, color=acc)
                # TRACK 里看到了靶但没够阈值：直接在画面上提示怎么把它推进去
                if m.state == Mission.TRACK and m.last_ratio > 0:
                    hint = ("按 空格 → 识别这个靶（当前 %.0f%%）"
                            % (m.last_ratio * 100.0)) if not args.auto_stop else "即将停车识别"
                    put_cn(view, hint, (10, view.shape[0] - 44), size=26,
                           color=(0, 220, 255))
                # 顶部状态条：中文状态 + 计数 + 发射开关
                put_cn(view, "%s  靶 %d/%d  弹 %d/%d  %s  %.0fs"
                       % (STATE_CN.get(m.state, m.state), m.fired, args.max_targets,
                          m.shots_done, args.shots,
                          "发射开" if args.fire else "干跑",
                          time.time() - m.t0),
                       (10, 6), size=22, color=(255, 255, 255))
                # 第二行：对准进度。用户反馈"白十字还没到位就打"——把闸门状态
                # 直接写在画面上，一眼能看出现在到底是"还在瞄"还是"已锁定可开火"。
                if m.state == Mission.ENGAGE and m.lock_dbg is not None:
                    lf, lf_need, held, held_need, relaxed = m.lock_dbg
                    ready = (lf >= lf_need and held >= held_need)
                    tol_txt = int(args.aim_tol if relaxed else args.fire_tol)
                    put_cn(view, "%s  偏差容差 ≤%dpx  稳 %d/%d 帧  %.2f/%.2fs"
                           % ("√ 已锁定·可开火" if ready else "… 对准中",
                              tol_txt, lf, lf_need, held, held_need),
                           (10, 34), size=20,
                           color=(0, 255, 0) if ready else (0, 200, 255))
                if not _WIN["ready"]:
                    cv2.namedWindow(_WIN["name"], cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(_WIN["name"],
                                     int(view.shape[1] * args.win_scale),
                                     int(view.shape[0] * args.win_scale))
                    _WIN["ready"] = True
                cv2.imshow(_WIN["name"], view)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    aborted = True
                    if on_quit is not None:
                        on_quit()
                    break
                if key == 32:               # 空格 = 强制识别眼前这个靶
                    _KEYS["space"] = True

            if args.profile:
                m.prof["frame"] += time.time() - t_iter
                m.prof["n"] += 1
                if m.prof["n"] >= 30:
                    n = float(m.prof["n"])
                    say("[性能] %.1f ms/帧（%.1f fps）｜取帧 %.1f(最慢 %.0f)｜"
                        "推理 %.1f(最慢 %.0f)｜找圆 %.1f"
                        % (1000.0 * m.prof["frame"] / n, n / max(1e-3, m.prof["frame"]),
                           1000.0 * m.prof["read"] / n, 1000.0 * m.prof["read_max"],
                           1000.0 * m.prof["detect"] / n, 1000.0 * m.prof["detect_max"],
                           1000.0 * m.prof["ring"] / n))
                    if m.prof["read_max"] > 0.15 or m.prof["detect_max"] > 0.30:
                        say("      ↑ 有卡顿：取帧或推理出现过 >150/300 ms 的尖峰，"
                            "这一帧的画面/瞄准会滞后")
                    m.prof.update({"n": 0, "frame": 0.0, "detect": 0.0, "ring": 0.0,
                                   "read": 0.0, "read_max": 0.0, "detect_max": 0.0})

            if time.time() - last_print > 3.0:
                last_print = time.time()
                say("[心跳] %s  帧 %dx%d  中心=%s  err=%+.0f  rows=%d  已打 %d"
                    % (m.state, w, h,
                       "HOLD" if center is None else "%.0f" % center,
                       err, n_rows, m.fired))
                if m.last_ratio > 0:
                    pct = m.last_ratio * 100.0
                    if abs(pct - _KEYS["pct"]) >= 3.0 or time.time() - _KEYS["t"] > 10.0:
                        _KEYS["pct"] = pct
                        _KEYS["t"] = time.time()
                        say("      看到 %s，靶宽占画面 %.0f%%"
                            "（≥%.0f%% 才自动停车；按空格强制识别这个靶）"
                            % (m.last_cls, pct, args.approach_ratio * 100.0))

    except KeyboardInterrupt:
        aborted = True
        if on_quit is not None:
            on_quit()
        say("\n[中止] 收到 Ctrl+C")
    finally:
        try:
            if ep is not None:
                ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.3)
                ep.chassis.stop() if hasattr(ep.chassis, "stop") else None
                ep.gimbal.drive_speed(0, 0)
        except Exception:
            pass
        try:
            if ep is not None and not external_ep:
                ep.camera.stop_video_stream()
                ep.close()
        except Exception:
            pass
        if cap is not None:
            cap.release()
        if args.show and _WIN["ready"] and not external_ep:
            cv2.destroyAllWindows()
            _WIN["ready"] = False
        # 接入 06 时保留同一个 08 窗口供下一条黑线复用；MissionBridge.close()
        # 在整趟结束时只关闭这个窗口，避免反复创建/销毁原生 HighGUI 窗口。
        if own_client:
            cli.shutdown()
        say("[汇总] 打靶 %d 个（每靶 %d 发，共打 %d 发%s），用时 %.0f s"
            % (m.fired, args.shots, m.shots_total,
               "" if args.fire else "·干跑未发射", time.time() - m.t0))
    if return_result:
        current = getattr(m, "current", None) or {}
        return {
            "cls": current.get("cls"),
            "conf": float(current.get("conf", 0.0)),
            "fired": int(m.shots_total if args.fire else 0),
            "aimed_shots": int(m.shots_total),
            "targets": int(m.fired),
            "aborted": bool(aborted),
            "fire_enabled": bool(args.fire),
            "error": None,
            "recognition_trace": recognition_trace,
        }
    return 0


def _estimate_ring(cx, cy, w, h, xyxy, ldx=0.0, ldy=0.0):
    """
    粗估这一发打在第几环。
    落点 = 画面中心 + 激光偏移 (ldx, ldy)（不补偿时 ldx=ldy=0，就是白十字）；
    "落点离靶心多远"才是误差。靶纸宽 = 整张靶板（含 5 个环），按 R/5 当每环宽度折算。
    这只是估计（靶纸有白边、透视也有影响），但足够判断"偏了几环"。
    """
    import math
    x1, y1, x2, y2 = xyxy
    r_outer = max(1.0, (x2 - x1) / 2.0)
    px, py = w / 2.0 + ldx, h / 2.0 + ldy      # 激光实际落点
    dist = math.hypot(cx - px, cy - py)
    ring = 5 - int(round(dist / (r_outer / 5.0)))
    ring = max(1, min(5, ring))
    if dist > r_outer:
        return "预计脱靶（偏 %.0fpx，靶半径 %.0fpx）" % (dist, r_outer)
    return "预计 %d 环（偏 %.0fpx/靶半径 %.0fpx）" % (ring, dist, r_outer)


def _save_shot(img, cand, aim, target_idx, shot_idx, ring_txt, shift=(0.0, 0.0)):
    """存一张带准星/框的截图，事后能回看这一发瞄在哪。

    文字走 put_cn（PIL 贴图），所以能写中文。cv2.putText 的 Hershey 字体
    没有中文字形，塞中文只会得到 `????`，这里一律不用它写字。
    """
    try:
        import cv2
        import config as cfg
        from pathlib import Path
        from target_detect import imwrite_unicode, CLASS_CN
        d = Path(cfg.STATE_DIR) / "shots"
        d.mkdir(parents=True, exist_ok=True)
        canvas = img.copy()
        x1, y1, x2, y2 = [int(v) for v in cand["xyxy"]]
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 220, 0), 2)
        ax, ay = int(aim[0]), int(aim[1])
        cv2.drawMarker(canvas, (ax, ay), (0, 255, 255), cv2.MARKER_CROSS, 30, 2)
        h, w = canvas.shape[:2]
        cv2.line(canvas, (w // 2 - 24, h // 2), (w // 2 + 24, h // 2),
                 (255, 255, 255), 1)
        cv2.line(canvas, (w // 2, h // 2 - 24), (w // 2, h // 2 + 24),
                 (255, 255, 255), 1)
        cv2.line(canvas, (w // 2, h // 2), (ax, ay), (0, 255, 255), 1)

        # ring_txt 形如 "预计 4 环（偏 43px/靶半径 206px）"，取数字重排
        nums = [int(s) for s in __import__("re").findall(r"\d+", ring_txt or "")]
        ring_no = nums[0] if nums else -1
        dist = nums[1] if len(nums) > 1 else -1
        rad = nums[2] if len(nums) > 2 else -1
        ex, ey = int(ax - w // 2), int(ay - h // 2)
        # 上面的 ex/ey 是"靶心离光轴(白十字)多远"，只是给人看画面位置；
        # 真正该看的偏差是"靶心离【瞄准点】多远" —— 瞄准点比白十字低 shift。
        sx, sy = int(round(ex - shift[0])), int(round(ey - shift[1]))
        cn, _wt = CLASS_CN.get(cand.get("cls"), (cand.get("cls", "?"), 0))
        lines = [
            "靶%d 第%d发   %s %.2f" % (target_idx, shot_idx, cn,
                                      cand.get("conf", 0.0)),
            "靶心=(%d,%d)  偏差=(%+d,%+d)px" % (ax, ay, sx, sy),
            ("脱靶  偏 %dpx / 靶半径 %dpx" % (dist, rad)) if ring_no < 0
            else ("预计 %d 环  偏 %dpx / 靶半径 %dpx" % (ring_no, dist, rad)),
        ]
        for i, s in enumerate(lines):
            put_cn(canvas, s, (10, h - 78 + i * 26), size=22,
                   color=(0, 255, 255))

        name = "t%d_s%d_%s.jpg" % (target_idx, shot_idx,
                                   time.strftime("%H%M%S"))
        imwrite_unicode(d / name, canvas)
        say("      截图 → %s" % (d / name))
    except Exception as e:
        say("[截图][!] %r" % (e,))


def _ir_fire_type():
    from robomaster import blaster
    return getattr(blaster, "INFRARED_FIRE", "ir")


def _probe_spot(ep, base, args):
    """
    打完之后立刻连读几帧，量出"这一发打在哪"。返回整幅图坐标 (x, y) 或 None。

    为什么要差分
    -----------
    激光只在发射瞬间闪几十毫秒，稳态阈值抓不到（靶纸白底、室内灯也亮）。
    所以拿"打之前"的几帧做底板，逐帧看哪里**突然变绿变亮**，
    见 laser_spot.detect()。找不到就返回 None，后面照常用模型值，不影响打靶。

    为什么放在 08 里而不是每次开 12
    ---------------------------
    这样打靶当场就能闭环：第 1 发量出来，第 2、3 发扣掉残差。
    12_laser_probe.py 是"专门标定"用的（一次量几十个点，标出 a、b）；
    这里是"每靶补一刀"，只补当前这个距离上的残余。
    """
    try:
        import laser_spot
    except Exception:
        return None
    after = []
    t0 = time.time()
    while time.time() - t0 < args.probe_ms / 1000.0:
        try:
            f = ep.camera.read_cv2_image(timeout=1.0, strategy="newest")
        except Exception:
            # 探针找不到光斑可以跳过；主循环会在下一帧进入停车等待，不误发射。
            f = None
        if f is not None:
            after.append(f)
    if not base or not after:
        return None
    spot = laser_spot.detect(base, after)
    if spot is None:
        return None
    return spot["x"], spot["y"]


def build_parser():
    ap = argparse.ArgumentParser(description="打靶段状态机")
    ap.add_argument("--res", default="720p", choices=["360p", "540p", "720p"],
                    help="图传分辨率（默认 720p；360p 中心照片只有 ~50px 认不出）")
    ap.add_argument("--fire", dest="fire", action="store_true", default=True,
                    help="真的发射红外。默认开（对准靶心就连发）；要干跑请加 --no-fire")
    ap.add_argument("--laser-comp", dest="laser_comp", action="store_true", default=False,
                    help="按 state/laser.json 补偿激光落点：把靶心挪到 (640+ldx,360+ldy)，"
                         "这样激光才压在靶心上。默认关——直接让靶心对齐画面中心白十字"
                         "（实测代价：近距约 2.6 环、中远距 0.3~0.9 环）")
    ap.add_argument("--no-laser-comp", dest="laser_comp", action="store_false",
                    help="靶心对齐画面中心的白十字，不补偿激光偏移（当前默认）")
    ap.add_argument("--no-fire", dest="fire", action="store_false",
                    help="只瞄准不发射（干跑）：识别框/终端/日志照常，只是不打红外")
    ap.add_argument("--no-drive", action="store_true", help="不连车，用 --replay 取帧")
    ap.add_argument("--replay", default=config.CLIP_RUN, help="--no-drive 时的视频源")
    ap.add_argument("--max-targets", type=int, default=3, help="PDF：只能自主选 3 个靶射击")
    ap.add_argument("--shots", type=int, default=3, help="每个靶打几发（连续发射）")
    ap.add_argument("--shot-snap", dest="shot_snap", action="store_true", default=True,
                    help="每发一张截图存到 state\\shots\\，事后检查打在哪一环（默认开）")
    ap.add_argument("--no-shot-snap", dest="shot_snap", action="store_false",
                    help="不存截图")
    ap.add_argument("--shot-interval", type=float, default=1.5,
                    help="两发之间的间隔秒数（跟着目标走，边追边打）")
    ap.add_argument("--probe", dest="probe", action="store_true", default=True,
                    help="发射后自动量落点、修正后面几发（默认开）。只在真发射时生效")
    ap.add_argument("--no-probe", dest="probe", action="store_false",
                    help="不量落点：只按 state/laser.json 的模型补偿")
    ap.add_argument("--probe-ms", type=float, default=320.0,
                    help="发射后连读多少毫秒找光斑（默认 320；图传 30fps 约 9 帧）")
    ap.add_argument("--probe-shots", type=int, default=1,
                    help="每个靶用前几发做探针（默认 1：只量第 1 发，2、3 发用修正值）")
    ap.add_argument("--track", dest="track", action="store_true", default=False,
                    help="开启循迹（底盘会真的开起来）。默认关闭：车不动，只转云台，方便调视觉")
    ap.add_argument("--no-track", dest="track", action="store_false",
                    help="（兼容旧写法，现在就是默认行为）")
    ap.add_argument("--speed", type=float, default=0.12)
    ap.add_argument("--kp", type=float, default=0.5)
    ap.add_argument("--z-max", type=float, default=40.0)
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--detect-every", type=int, default=1, help="每 N 个 0.1s 跑一次检测")
    ap.add_argument("--approach-ratio", type=float, default=0.25,
                    help="靶纸宽度占画面比例超过它就停车")
    ap.add_argument("--auto-stop", dest="auto_stop", action="store_true", default=True,
                    help="看到任何靶纸就停（不看宽度）；默认开，调视觉时最省事")
    ap.add_argument("--no-auto-stop", dest="auto_stop", action="store_false",
                    help="关掉「看到就停」，改回按 --approach-ratio 的宽度阈值判断")
    ap.add_argument("--recenter", dest="recenter", action="store_true",
                    default=True,
                    help="打完一个靶让云台自动回中位（默认开）")
    ap.add_argument("--no-recenter", dest="recenter", action="store_false",
                    help="关掉自动复位，云台停在原地")
    ap.add_argument("--settle", type=float, default=1.2, help="停稳等待秒数")
    ap.add_argument("--stream-resume-frames", type=int, default=5,
                    help="打靶图传中断后连续几个有效帧才继续（默认 5；等待不限时）")
    ap.add_argument("--recognize-timeout", type=float, default=6.0)
    ap.add_argument("--vote-window", type=int, default=10)
    ap.add_argument("--aim-tol", type=float, default=25.0, help="对准判定的像素容差")
    # ── 瞄准点的人工微调：这是【唯一】一份瞄准点定义 ────────────────────
    # 控制误差 ex/ey、_estimate_ring() 的落点、画面上的瞄准点标记、
    # 发射截图里的"偏差"全部由同一组 (aim_dx, aim_dy) 决定。
    # 绝不要再另开一套（曾同时存在 --aim-offset-y 与 aim_dx/aim_dy，
    # 结果控制用一套、画面用另一套，正是这件事要避免的）。
    ap.add_argument("--aim-dy", dest="aim_dy", type=float, default=14.0,
                    help="瞄准点相对画面中心的竖直偏移（px，正=往下）。"
                         "正数 → 靶心停在白十字【下方】这么多像素，"
                         "画面看起来就是'白十字略高于靶心'。"
                         "默认 14（10~20 都合适）；填 0 = 靶心正对白十字。"
                         "与 --laser-comp 的 ldy 叠加，不冲突")
    ap.add_argument("--aim-dx", dest="aim_dx", type=float, default=0.0,
                    help="瞄准点相对画面中心的水平偏移（px，正=往右）。"
                         "默认 0；只有激光在水平方向也明显偏时才用")
    ap.add_argument("--fire-tol", type=float, default=8.0,
                    help="开火用的精容差（px）。偏差进到这个范围才允许开火，"
                         "比 --aim-tol 严一倍多。真车量过 25px ≈ 1 环，"
                         "8px ≈ 0.3 环；想更准就调小、想打快就调大")
    ap.add_argument("--lock-frames", type=int, default=3,
                    help="开火前要求连续多少帧都进 --fire-tol。"
                         "帧率 25~30fps 时 3 帧 ≈ 0.1s，配合 --lock-wait 用")
    ap.add_argument("--lock-wait", type=float, default=0.35,
                    help="开火前要求已经稳住多少秒（这期间一直在发 drive_speed(0,0)）。"
                         "治'白十字还没到位就开火'——云台惯性滑动时偏差会瞬间穿过容差窗")
    ap.add_argument("--tight-timeout", type=float, default=4.0,
                    help="这一发从开始瞄算起，这么多秒还锁不进 --fire-tol，"
                         "就放宽回 --aim-tol 打（会打印 [放宽]），"
                         "免得一个靶耗到 ENGAGE 超时一发没打")
    ap.add_argument("--aim-settle", type=float, default=0.08, help="两次云台指令之间的间隔秒数")
    ap.add_argument("--aim-vel-gain", type=float, default=0.35,
                    help="每像素偏差给多少 °/s 的云台速度（越大追得越快、越容易过冲）。"
                         "这就是原来 --k-per-px 的角色：T5 标定改调它")
    ap.add_argument("--aim-vel-kd", type=float, default=0.12,
                    help="阻尼项：按偏差变化率刹车，专治转过头还在转")
    ap.add_argument("--ring-every", type=int, default=3,
                    help="每几帧算一次圆靶心（Hough 很贵，其余帧按框位移平移补偿）")
    ap.add_argument("--profile", action="store_true",
                    help="每 30 帧打印一次耗时拆解（取帧/推理/找圆/绘制）")
    ap.add_argument("--engage-timeout", type=float, default=12.0, help="单个靶跟随+发射的总时长上限")
    ap.add_argument("--lose-timeout", type=float, default=1.5, help="连续多少秒看不到目标算丢")
    ap.add_argument("--gimbal-speed", type=int, default=12,
                    help="云台最大转速 °/s（速度跟随的上限，也是回中速度）；"
                         "35 太快会转过头把靶甩出画面，12 稳")
    ap.add_argument("--retry", type=int, default=2,
                    help="目标跟丢时回中重找的次数；0=丢了就放弃这个靶")
    ap.add_argument("--invert-yaw", action="store_true",
                    help="云台左右方向反了就加这个（标定第一步先确认方向）")
    ap.add_argument("--invert-pitch", action="store_true",
                    help="云台上下方向反了就加这个")
    ap.add_argument("--mission-timeout", type=float, default=300.0)
    ap.add_argument("--auto-start", action="store_true", help="不等 Enter，立即开始（脚本化测试用）")
    ap.add_argument("--show", dest="show", action="store_true", default=True,
                    help="显示识别框与准星窗口（默认开）")
    ap.add_argument("--no-show", dest="show", action="store_false",
                    help="不开窗口（纯终端）")
    ap.add_argument("--win-scale", type=float, default=0.8,
                    help="窗口显示缩放（1280x720 太大装不下就调这个，默认 0.8）")
    return ap


def main():
    args = build_parser().parse_args()
    return run(args)


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    try:
        _logp = start_log()
        print("[日志] 本次输出同时写入：%s" % _logp)
    except Exception as _e:
        print("[日志][!] 写日志失败（不影响运行）：%r" % (_e,))
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except BaseException:
        import traceback
        traceback.print_exc()
        raise
