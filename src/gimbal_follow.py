# -*- coding: utf-8 -*-
"""云台跟随 + 启动复位（06_pid_track.py 专用）。

要解决的两件事
--------------
0. **默认姿态**：yaw **低速锁定在车头正前方**（目标恒为 0，死区 2°、回正 ≤20°/s、
   带反向迟滞，不左右摆头）。旧的「激进跟随」（2.5 增益 / 60 °/s）默认关闭，
   `follow=True` 或 `--follow` 才启用。

1. **循迹时云台不跟着车头转**：EP 的云台在 FREE 模式上是"地面稳定"的——
   底盘转了，云台靠电机反向补偿保持原来的朝向，画面里的赛道就横向滑走。
   `gimbal.sub_angle` 回调给的 `yaw_angle` 就是"相对底盘的 yaw"，
   把它闭环拉回 0，云台就始终看向车头正前方（= 画面跟着车走）。
2. **每次开跑前姿态是未知的**：上一轮可能停在 ±90°、也可能低头抬头过。
   启动时先做一次复位：yaw → 0°（车头正前）、pitch → `reset_pitch`（默认 -20°）。

硬约束
------
- **只用 `gimbal.drive_speed`**。`recenter` / `moveto` 走 SDK 唯一的 action 槽，
  一调就把槽占住，之后所有指令都会被拒（``Robot is already performing 1 action(s)``）。
- 跟随是**非阻塞**的：`step()` 每帧调一次，内部按 `follow_hz` 限流发指令，
  不含任何 sleep，不拖慢循迹主循环。
- `follow=False`（`--no-follow`）只关 yaw 跟随，**俯角闭环照旧**。
- `--no-drive` / `--replay` 模式**完全不碰云台**（这种模式下调用方根本不创建本对象）。

角度约定（来自 SDK 源码 `_ref/sdk/x/robomaster/gimbal.py:265-277`）
------------------------------------------------------------------
`sub_angle` 回调 `(pitch_angle, yaw_angle, pitch_ground_angle, yaw_ground_angle)`：

- `pitch_angle` / `yaw_angle` —— **相对底盘**的角度（← 我们闭环用的就是它）
- `pitch_ground_angle` / `yaw_ground_angle` —— 相对上电时刻的角度

所以"居中平视"在这里的定义是：`yaw_angle = 0`（对着车头正前方），
`pitch_angle = reset_pitch`（俯角，默认 -20° 看赛道；配 0 就是水平）。
"""

import math
import time
from collections import deque

import config

DEFAULT = {
    # ---- yaw：默认低速锁定在车头正前方（目标恒为 0）----
    "follow": False,             # 旧的「激进跟随」：默认关，--follow 才开
    "follow_gain": 2.5,          # °/s per °（仅 follow=True）
    "follow_max_rate": 60.0,     # °/s（仅 follow=True）
    "follow_deadband": 1.0,      # °（仅 follow=True）
    "follow_sign": 1.0,
    "follow_hz": 20.0,
    "divergence_deg": 120.0,
    # ---- yaw 锁定（默认生效）----
    "yaw_hold_gain": 1.2,        # °/s per °
    "yaw_hold_rate": 20.0,       # 回正上限 °/s
    "yaw_hold_deadband": 1.5,    # 死区 °
    "yaw_hold_hyst": 1.0,        # 反向迟滞 °
    "yaw_hold_reverse_ms": 400.0,
    # --- yaw trim（前馈开启时的低速反馈）---
    "yaw_trim_deadband": 0.8,    # 死区 °（实际取与 yaw_hold_deadband 的较大值）
    "yaw_trim_gain": 0.4,        # °/s per °
    "yaw_trim_rate": 8.0,        # 上限 °/s
    # --- 仅返程 LEFT 后小右弯：姿态角速度明显滞后时的指令兜底与大误差回正 ---
    "curve_ff_cmd_min": 15.0,     # 底盘命令至少这么大才允许兜底 °/s
    "curve_ff_cmd_ratio": 0.50,   # 实测不足命令一半且方向不冲突才兜底
    "curve_yaw_boost_deg": 10.0,  # 进入快速回正的相对 yaw 误差 °
    "curve_yaw_release_deg": 6.0, # 回到此误差内才恢复 trim，带迟滞防抖
    # --- 底盘角速度前馈（v9）：EP 云台 FREE 模式是"地面稳定"的，底盘转 θ，
    #     云台电机反向补偿，相对底盘的 yaw 就漂 −θ。纯反馈（上限 20 °/s）
    #     追不上底盘蛇行/转弯时 30 °/s 的漂移，所以必须前馈把它抵消掉。
    "yaw_ff": 1.0,               # 前馈系数（物理上是 1.0；--no-yaw-ff 置 0）
    "yaw_ff_max": 60.0,          # 前馈角速度上限 °/s
    "yaw_ff_latency": 0.08,      # 指令链路延迟 s（外推用）
    # ★ 2026-12-02 真车实测：默认必须 False。drate 由"已低通过的角速度"再差分
    #   得到，dt≈13 ms 时把量化噪声放大 50~100 倍（实测 |drate| 达 1372°/s²，
    #   乘 0.08 s 后外推项 109.8°/s，比真实角速度还大 3 倍）。
    #   Δrel/Δch 实测：外推开 +0.82（过冲）/ 关 -0.04（≈0，正确跟随）。
    "yaw_ff_predict": False,     # 是否用角加速度外推这 80 ms
    "yaw_ff_guard_deg": 9.0,     # 前馈自保护的误差门限 °
    "yaw_ff_guard_hold": 1.5,    # 连续超限多久才把前馈折半 s
    "yaw_kd": 0.6,               # 速率阻尼：°/(°/s)，按实测 dyaw/dt 刹车
    "yaw_cmd_min": 0.6,          # 指令量化下限 °/s（小于它当 0，别蹭动）
    "yaw_sample_timeout": 0.30,  # 姿态样本超时 s（超了就不发指令）
    "chassis_hz": 50,            # 底盘姿态订阅频率 Hz（只能是 1/5/10/20/50，且必须是
                                 # int：float 会被 SDK 拒掉，见 attach_chassis）
    "chassis_rate_window": 0.10,  # 角速度差分时间窗 s（不能用相邻样本差分，见 _on_chassis）
    "chassis_rate_alpha": 0.8,    # 差分角速度的一阶低通系数
    "chassis_drate_alpha": 0.3,   # 角加速度的一阶低通系数（外推用）
    "pitch_rate": 12.0,          # 俯角跟随速度上限 °/s
    # ---- 启动复位 ----
    "reset_on_start": True,
    "reset_pitch": None,         # None = 用 MISSION['track_pitch_deg']（当前 -20）
    "reset_yaw": 0.0,            # 车头正前方
    "reset_tol": 1.0,            # 到位容差 °
    "reset_timeout": 25.0,       # 15°/s 从 ±270° 机械限位附近回正也留有裕量
    "reset_wait_data": 0.8,      # 等姿态数据的最长时间 s
    "remember_pitch": True,      # 是否沿用 state/track_pitch.json 的记忆俯角
}


def wrap_deg(a):
    """把角度折到 (-180, 180]，避免 ±180 附近绕圈。"""
    a = math.fmod(a, 360.0)
    if a > 180.0:
        a -= 360.0
    elif a <= -180.0:
        a += 360.0
    return a


class GimbalFollow(object):
    """云台跟随 / 复位。只发 `drive_speed`，从不碰 action 槽。"""

    def __init__(self, ep, params=None, say=print, clock=None):
        p = dict(DEFAULT)
        p.update(getattr(config, "GIMBAL_FOLLOW", {}) or {})
        p.update(params or {})
        self.p = p
        self.ep = ep
        self.say = say
        # 时钟可注入：真机用 time.time，离线自测传一个虚拟时钟，
        # 这样"样本时间戳 / 样本超时"能在仿真里被精确复现（v9）。
        self._now = clock or time.time
        self.pitch_target = float(p.get("reset_pitch") or
                                  config.MISSION.get("track_pitch_deg", -20.0))
        self.yaw_target = 0.0            # 相对底盘：0 = 车头正前方
        self._yaw_rate_override = None   # 直角探视时临时提高云台回转速度
        self._intentional_yaw_move = False  # 大角度探视/回正不触发前馈误降级
        self._recovering_yaw = False   # 直角后独立回正：禁用前馈，误差不做 ±180° 折叠
        self._ang = {"pitch": 0.0, "yaw": 0.0, "got": False, "t": 0.0}
        self._own_sub = False
        self._ch = {"yaw": 0.0, "rate": 0.0, "drate": 0.0, "got": False, "t": 0.0}
        self._ch_hist = deque(maxlen=40)   # (t, yaw) 环形缓冲，供固定窗差分
        self._ch_own_sub = False
        self._t0 = self._now()        # 建对象时刻，用于"订阅后多久还没数据"的判断
        self._ch_warned = False       # 降级告警只说一次，别刷屏
        # 底盘指令源（ChassisCommand）：姿态订阅拿不到角速度时，
        # 用"我们刚下发给底盘的 z"做前馈（见 _yaw_ff）。
        self._cmd_src = None
        # 仅绑定 ReturnFinishGuide 的 CURVE 阶段启用两项临时增强；其他弯保持原律。
        self._curve_guide = None
        self._curve_boost = False
        self._ff_cmd_assist = False
        self._seen_t = 0.0            # 上一次「已消费」的姿态样本时间戳
        self._corr = 0.0              # 最近一次反馈输出（前馈每拍都发，反馈按样本刷新）
        self._ang_rate = 0.0          # 实测 dyaw/dt（°/s），供速率阻尼用
        self._seen_yaw = 0.0
        self._seen_yaw_t = None
        self._stale = 0
        # 前馈自保护：万一机型不是"地面稳定"（前馈反而有害），
        # 只要相对 yaw 的误差持续偏大就自动把前馈折半、再关掉。
        self._ff_scale = 1.0
        self._err_ema = 0.0
        self._err_bad_t = None
        self._ff_guard_done = 0
        self._log_fh = None
        self._last_log = 0.0
        self.last_ff = 0.0      # 上一条指令里的前馈分量（HUD/日志用）
        self._paused = False
        self._auto_off = False           # 发散保护触发后置 True（这一轮不再跟随）
        self._last_cmd = 0.0
        self._fail = 0
        self._n_cmd = 0
        self._diverged = 0
        self._yaw_dir = 0            # 上一次 yaw 指令的方向（+1/-1/0），用于反向迟滞
        self._yaw_reverse_t = 0.0

    # ------------------------------------------------------------------ 接入
    def attach(self, shared=None):
        """接入姿态数据。

        :param shared: 已有的 dict（含 pitch/yaw/got/t）。`mission_bridge` 已经订阅过
                       `sub_angle`，这里直接复用那份数据，避免同一 subject 重复订阅
                       把对方的回调顶掉（SDK 对同一 uid 只挂一份）。
                       传 None 则自己订阅。
        """
        if shared is not None:
            self._ang = shared
        else:
            try:
                self.ep.gimbal.sub_angle(freq=20, callback=self._on_angle)
                self._own_sub = True
            except Exception as e:                  # 订阅失败：不跟随，但不影响循迹
                self.say("  [云台] 姿态订阅失败，跟随关闭：%r" % (e,))
                self.p["follow"] = False
                self.p["reset_on_start"] = False
                return False
        self.attach_chassis()
        return True

    def attach_chassis(self):
        """订阅底盘姿态（yaw 角速度），用于前馈抵消"地面稳定"造成的相对漂移。

        ★ freq 必须是 **int**。SDK 的 sub_xxx 把 freq 原样塞进 proto 再走一次同步
        RPC（`dds.add_subject_info` → `_send_sync_proto`，host 0x0900）；传 float
        （如 50.0）时设备直接回 0x48/0x03 超时、返回 False、一帧数据都不来。
        2026-12-02 实测对照：`freq=50` → 返回 True、69 帧/1.5s；`freq=50.0` →
        返回 False、0 帧 + 一行 `cmdid:0x03 timeout`。此前 `state/yaw_*.csv` 里
        `ch_yaw / ch_rate` 恒为 0，根因就是这个 float，不是"这台车不支持"。

        失败不影响任何功能：前馈退回"下发的 z"（见 attach_cmd_source）。
        """
        if not float(self.p.get("yaw_ff", 0.0)):
            return False
        allowed = (1, 5, 10, 20, 50)
        hz = float(self.p.get("chassis_hz", 50) or 50)
        freq = min(allowed, key=lambda v: abs(v - hz))     # 只能是 SDK 认的那几档
        try:
            ok = self.ep.chassis.sub_attitude(freq=freq, callback=self._on_chassis)
        except Exception as e:
            self.say("  [云台] 底盘姿态订阅失败，前馈关闭（只剩反馈）：%r" % (e,))
            return False
        if not ok:
            # 以前这里不看返回值，于是"订阅被拒"和"订阅成功但没数据"长得一模一样，
            # 现场只能看到前馈悄悄变成 0。现在必须说清楚。
            self.say("  [云台] 底盘姿态订阅被拒（freq=%d），前馈退回'下发的 z'"
                     "（弯道摆头会比实测角速度时大）" % freq)
            return False
        self._ch_own_sub = True
        self.say("  [云台] 底盘姿态已订阅（%d Hz）：前馈用实测角速度" % freq)
        return True

    def attach_cmd_source(self, src):
        """接入底盘指令源（06 的 ChassisCommand，有 last_z / last_z_t 属性）。

        这是前馈的**备用**信号源：通常在 chassis.sub_attitude 订阅不到、
        或实测姿态样本超时（`yaw_sample_timeout`）时使用；返程 CURVE 中，
        实测明显滞后且满足方向/幅值条件时也会临时兜底，并写入 ff_cmd 日志。
        （2026-12-02 修正：此前这里写"本机订阅必然超时"，实际是 freq 传 float
         导致订阅被拒，把 int 修好后实测 50 Hz 正常出数，见 attach_chassis。）

        EP 底盘对角速度指令的跟踪较快，循迹工况下"下发的 z"近似就是要补偿的
        底盘转速 —— 但它比实测角速度少了机械滞后，转弯起步/收尾的瞬间会失配。
        """
        self._cmd_src = src
        return True

    def attach_curve_guide(self, guide):
        """只在 ReturnFinishGuide.CURVE 内允许临时前馈兜底和快速回正。"""
        self._curve_guide = guide
        self._curve_boost = False
        self._ff_cmd_assist = False
        return True

    def _curve_active(self):
        return bool(self._curve_guide is not None
                    and getattr(self._curve_guide, "stage", "WAIT") == "CURVE")

    def _on_angle(self, a):
        try:
            self._ang["pitch"] = float(a[0])
            self._ang["yaw"] = float(a[1])
            self._ang["ground_yaw"] = float(a[3])
            self._ang["got"] = True
            self._ang["t"] = self._now()
        except Exception:
            pass

    def _on_chassis(self, a):
        """底盘姿态回调 (yaw, pitch, roll) → 存 yaw，并用**固定时间窗**差分角速度。

        ★ 不能逐样本差分。实车 WiFi 会把 2~4 个姿态包攒在一起突发投递
        （实测 1.5 s 收到 87~93 帧，比订阅的 50 Hz 还多），相邻样本的 dt
        会掉到 1~3 ms，角速度被放大成几百 °/s 的假尖峰；而中间真正的
        147 ms 断流期间又完全不更新。这两种噪声都会原样进到前馈里
        （实测 A 段"角速度积分"比"yaw 累加"虚高 42%）。

        改成"取 window 秒之前那一帧做端点差分"：两端都是真实时间戳，
        突发投递不改变斜率；窗内确实没数据就不更新（零阶保持）。
        """
        try:
            y = float(a[0])
            now = self._now()
            hist = self._ch_hist
            hist.append((now, y))
            win = float(self.p.get("chassis_rate_window", 0.10))
            while len(hist) > 2 and now - hist[1][0] > win * 2.0:
                hist.popleft()
            if len(hist) >= 2:
                # 找"仍在窗口内"的最老一帧作为差分起点
                i = 0
                while i + 1 < len(hist) and now - hist[i + 1][0] >= win:
                    i += 1
                t_old, y_old = hist[i]
                span = now - t_old
                if span >= 0.04:          # 端点太近就当没数据，别放大噪声
                    raw = _clip(wrap_deg(y - y_old) / span, -300.0, 300.0)
                    old = self._ch["rate"]
                    a_r = float(self.p["chassis_rate_alpha"])
                    rate = old + a_r * (raw - old)
                    self._ch["rate"] = rate
                    a_d = float(self.p["chassis_drate_alpha"])
                    d_new = self._ch["drate"] + a_d * ((rate - old) / span -
                                                       self._ch["drate"])
                    # 限幅：drate 是二阶差分，噪声尖峰能到几千 °/s²；真车
                    # 加减速不会超过 ~300 °/s²（25°/s 在 0.1 s 内建立）。
                    self._ch["drate"] = _clip(d_new, -400.0, 400.0)
            self._ch["yaw"] = y
            self._ch["t"] = now
            self._ch["got"] = True
        except Exception:
            pass

    @property
    def ready(self):
        return bool(self._ang.get("got"))

    @property
    def yaw(self):
        return float(self._ang.get("yaw", 0.0))

    @property
    def pitch(self):
        return float(self._ang.get("pitch", 0.0))

    @property
    def ground_yaw(self):
        value = self._ang.get("ground_yaw")
        return None if value is None else float(value)

    @property
    def ground_fresh(self):
        return bool(self.ready and self.ground_yaw is not None
                    and self._now() - float(self._ang.get("t", 0.0))
                    <= float(self.p.get("yaw_sample_timeout", 0.30)))

    @property
    def chassis_yaw(self):
        """底盘姿态 yaw；与摄像头地面朝向 ground_yaw 严格区分。"""
        return float(self._ch["yaw"]) if self._ch.get("got") else None

    @property
    def chassis_fresh(self):
        return bool(self.chassis_yaw is not None
                    and self._now() - float(self._ch.get("t", 0.0))
                    <= float(self.p.get("yaw_sample_timeout", 0.30)))

    # ------------------------------------------------------------- 启动复位
    def reset(self, wait_data=None):
        """启动复位：yaw→0°、pitch→`pitch_target`，全程只有 `drive_speed`。

        回正速率压到 `reset_rate`（默认 15 °/s）、增益用 `yaw_hold_gain`（1.2），
        到位就发 (0,0) 停手——**不做冲过头的钟摆式修正**。
        复位期间底盘静止，前馈自然为 0，不额外引入摆动。

        这是**绝对目标**复位，不是"相对当前姿态归零"：
        复位后云台一定在 `yaw_angle=0 / pitch_angle=reset_pitch`，
        与上一轮停在哪一无关——这正是"每次开跑都是已知初始姿态"的含义。

        超时只告警、不抛异常：真机偶尔抖动，不能因为复位没到位就不让跑。
        """
        if not self.p.get("reset_on_start", True):
            self.say("  [云台] 启动复位已关闭（--no-reset / GIMBAL_FOLLOW.reset_on_start）")
            return True
        wt = float(self.p["reset_wait_data"] if wait_data is None else wait_data)
        t0 = time.time()
        while not self.ready and time.time() - t0 < wt:
            time.sleep(0.02)
        if not self.ready:
            self.say("  [云台] 等不到姿态数据（%.1fs），跳过复位；跟随也一并关闭" % wt)
            self.p["follow"] = False
            return False

        tol = float(self.p["reset_tol"])
        gain_y = float(self.p["yaw_hold_gain"])      # yaw 慢慢回正
        gain_p = float(self.p["follow_gain"])        # 俯角照常用 2.5（有 pitch_rate 兜着）
        ysign = float(self.p["follow_sign"])
        ymax = float(self.p.get("reset_rate", self.p["yaw_hold_rate"]))
        pmax = float(self.p["pitch_rate"])
        print("  [云台] 启动复位：yaw %+.1f° → %+.1f°，pitch %+.1f° → %+.1f°"
              % (self.yaw, self.yaw_target, self.pitch, self.pitch_target))
        t0 = time.time()
        while True:
            # 这里是回到绝对 0°，不能取 ±180° 最短角差：云台可能停在
            # -267.9° 机械限位附近，折成 -92.1° 会继续向限位外侧转。
            # 运行期小误差闭环才使用 wrap_deg；启动复位必须沿原圈数退绕。
            e_y = self.yaw_target - self.yaw
            e_p = self.pitch_target - self.pitch
            if abs(e_y) <= tol and abs(e_p) <= tol:
                self._send(0.0, 0.0)
                print("  [云台] 复位完成（用时 %.2fs，yaw %+.1f° / pitch %+.1f°）"
                      % (time.time() - t0, self.yaw, self.pitch))
                self._last_cmd = time.time()
                return True
            sp_y = _clip(ysign * gain_y * e_y, -ymax, ymax)
            sp_p = _clip(gain_p * e_p, -pmax, pmax)
            self._send(sp_p, sp_y)
            if time.time() - t0 > float(self.p["reset_timeout"]):
                self._send(0.0, 0.0)
                self.say("  [云台] 复位超时 %.1fs（yaw %+.1f° / pitch %+.1f°），本轮不起跑"
                         % (float(self.p["reset_timeout"]), self.yaw, self.pitch))
                self._last_cmd = time.time()
                return False
            time.sleep(0.03)

    # --------------------------------------------------------------- 每帧步进
    def _bump_rate(self, now):
        """由云台 yaw 样本差分出实测角速度（°/s），供速率阻尼用。"""
        y = self.yaw
        t_prev = self._seen_yaw_t
        if t_prev is not None:
            dt = now - t_prev
            if 1e-3 < dt < 0.5:
                raw = _clip(wrap_deg(y - self._seen_yaw) / dt, -300.0, 300.0)
                self._ang_rate += 0.45 * (raw - self._ang_rate)
        self._seen_yaw = y
        self._seen_yaw_t = now

    def _yaw_ff(self, now):
        """底盘 yaw 角速度前馈（含 80 ms 延迟外推）。

        EP 云台 FREE 模式是"地面稳定"的：底盘左转，云台电机反向补偿，
        相对底盘的 yaw 就漂 −ω_chassis。要让云台**跟着车头**，
        就必须持续命令 +ω_chassis 把它顶回来——这正是前馈项。
        """
        self._ff_cmd_assist = False
        ff_gain = float(self.p.get("yaw_ff", 0.0))
        if not ff_gain:
            return 0.0
        r = None
        # 首选：底盘姿态订阅的实测角速度（含 80 ms 延迟外推）
        if self._ch.get("got") and \
                (now - float(self._ch.get("t", 0.0))) <= float(self.p["yaw_sample_timeout"]):
            r = float(self._ch["rate"])
            if self.p.get("yaw_ff_predict", True):
                r += float(self._ch["drate"]) * float(self.p.get("yaw_ff_latency", 0.08))
        # 指令源超过 0.5 s 没更新说明车已经不在听我们指挥，不能用于前馈。
        src = self._cmd_src
        cmd_r = None
        if (src is not None
                and now - float(getattr(src, "last_z_t", 0.0)) <= 0.5):
            cmd_r = float(getattr(src, "last_z", 0.0))
        if r is None:
            # 原有的无姿态/超时降级保持不变。
            r = 0.0 if cmd_r is None else cmd_r
        elif cmd_r is not None and self._curve_active():
            # 2026-12-04 实跑：此弯 z=60 时实测 rate 一度只有 0.57，随后角度
            # 突然跳变。仅在命令足够大、实测不足一半且不与命令明显反向时兜底；
            # 真实反向转动仍信实测，避免拿旧命令硬顶着车身补偿。
            lagging = abs(r) < float(self.p["curve_ff_cmd_ratio"]) * abs(cmd_r)
            same_way = r * cmd_r >= 0.0 or abs(r) <= 2.0
            if (abs(cmd_r) >= float(self.p["curve_ff_cmd_min"])
                    and lagging and same_way):
                r = cmd_r
                self._ff_cmd_assist = True
        lim = float(self.p["yaw_ff_max"])
        return _clip(float(self.p["follow_sign"]) * ff_gain * self._ff_scale * r,
                     -lim, lim)

    def step(self, now=None):
        """非阻塞跟随：把 yaw 拉回车头正前、把 pitch 拉向 `pitch_target`。

        每帧都调也只在 `follow_hz` 到点时真正发一次指令；不含 sleep。

        节奏（v9，与 v8 的关键区别）：
          · **前馈**按 `follow_hz`（20 Hz）每拍都发，值由底盘角速度外推 —— 
            它必须连续，否则抵消不了稳定器的反向补偿；
          · **反馈**只在新姿态样本到货时刷新一次（样本 10 Hz，别拿同一帧旧角度
            连发两次，那等于把 100 ms 前的误差当现在用）。

        `follow=False`（--no-follow）只关 **yaw 控制**，俯角闭环照旧。
        """
        if self._paused or not self.ready:
            return
        now = self._now() if now is None else now
        # 订阅"注册成功"不等于"真有数据"：1.5 s 还没收到过一帧就明确告警一次。
        # 弯道摆头的大小直接取决于前馈用的是实测角速度还是下发的 z，这一句能让人
        # 一眼看出当前跑的是哪一档，而不是像以前那样悄悄降级。
        if (not self._ch_warned) and (now - self._t0 > 1.5) and not self._ch.get("got"):
            self._ch_warned = True
            self.say("  [云台] 底盘姿态 1.5s 无数据 → 前馈改用'下发的 z'"
                     "（降级模式，弯道摆头会比实测角速度时大）")
        hz = max(1.0, float(self.p["follow_hz"]))
        if now - self._last_cmd < 1.0 / hz:
            return

        # 姿态样本超时：不知道云台在哪，就别发 yaw 指令（否则拿旧角度乱补）
        t_ang = float(self._ang.get("t", 0.0) or 0.0)
        if t_ang and (now - t_ang) > float(self.p["yaw_sample_timeout"]):
            self._stale += 1
            if self._stale == max(1, int(hz)):
                self.say("  [云台] 姿态数据 %.2fs 没更新，先不发 yaw 指令"
                         % (now - t_ang))
            return
        self._stale = 0

        e_p = self.pitch_target - self.pitch
        sp_y = 0.0
        ff = 0.0
        e_y = 0.0          # 供 _ff_guard/_log 用；下面若在控制分支里会重算
        recovering = self._recovering_yaw
        if not self._auto_off:
            # 普通跟随仍取最短角差；直角后的绝对回正必须沿原圈数退回 0。
            # 后者与启动复位同理：不能从 -181° 折成 +179° 后反向撞限位。
            e_y = ((self.yaw_target - self.yaw) if recovering else
                   wrap_deg(self.yaw_target - self.yaw))
            # 发散保护：符号接反时会一路转到 ±250° 限位，这里直接停 yaw 控制并告警
            if abs(e_y) > float(self.p["divergence_deg"]):
                self._diverged += 1
                if self._diverged == max(1, int(hz * 0.5)):   # 连续约 0.5s 才判定
                    self._auto_off = True
                    self._send(0.0, 0.0)
                    self.say("  [云台] yaw 偏差 %.0f° 持续超过阈值，已自动停 yaw 控制"
                             "（若确认方向反了，用 --follow-sign -1）" % abs(e_y))
                    return
            else:
                self._diverged = 0
            # 反馈：只在新样本到货时刷新
            if not t_ang or t_ang != self._seen_t:
                self._seen_t = t_ang
                self._bump_rate(now)
                self._corr = self._yaw_speed(e_y, now)
            # RECOVER 底盘已停，实测角速度前馈没有补偿对象；上一轮实测它在
            # 零速指令期间仍出现 ±40°/s 的估计波动，必须从回正回路里隔离。
            ff = 0.0 if recovering else self._yaw_ff(now)
            lim = max(1.0, float(self.p["yaw_ff_max"]) + float(self.p["yaw_hold_rate"]))
            sp_y = _clip(ff + self._corr, -lim, lim)
        if abs(e_p) <= 0.5:
            sp_p = 0.0
        else:
            sp_p = _clip(float(self.p["follow_gain"]) * e_p,
                         -float(self.p["pitch_rate"]), float(self.p["pitch_rate"]))
        if not recovering:
            self._ff_guard(e_y, now, ff)
        self._log(e_y, ff if not self._auto_off else 0.0, sp_y, now)
        self.last_ff = ff
        self._send(sp_p, sp_y)
        self._last_cmd = now

    def _yaw_speed(self, e_y, now):
        """yaw **反馈**部分。

        两种模式：
          · **trim（前馈开启时，默认）**：漂移已被前馈抵消，反馈只做小幅微调。
            所以死区压到 `yaw_trim_deadband`（0.8°）、**不要**反向迟滞、
            **不要** 400 ms 反向锁——在 1 Hz 级别的摆动上，那套"锁"只会
            让反馈顶着反向误差硬推 0.4 s，反而制造摆动。
          · **lock（前馈关闭时 = v8 行为）**：保留死区 1.5° + 反向迟滞 +
            400 ms 锁，避免纯反馈时 ±1° 锯齿。

        两种模式都叠加：速率阻尼 `yaw_kd`、每拍位移预算、指令量化。
        `follow=True`（--follow）换回 v7 的激进跟随，逻辑不变。
        """
        follow = bool(self.p.get("follow", False))
        # guard 真正关闭前馈后必须退回完整 lock 反馈；否则旧逻辑仍把
        # trim 当成开启，只有 8°/s，首弯里物理上不可能追上车头。
        ff_on = (float(self.p.get("yaw_ff", 0.0)) > 0.0 and self._ff_scale > 0.0)
        # yaw_hold_rate=0 视为"彻底不碰 yaw"（--no-follow 就是这么实现的）：
        # 这种情况下连 trim 也不做，只保留俯角闭环。
        yaw_on = float(self.p["yaw_hold_rate"]) > 0.0
        # 独立回正即便在前馈已被保护关掉后，也不能落回带反向锁的普通 lock。
        trim = self._recovering_yaw or ((not follow) and ff_on and yaw_on)
        if trim:
            # 死区取两者较大值：既认 yaw_trim_deadband，也尊重 yaw_hold_deadband，
            # 免得现场调了 --yaw-hold-deadband 却在 trim 模式下不起作用。
            dead = max(float(self.p["yaw_trim_deadband"]),
                       float(self.p["yaw_hold_deadband"]))
            # A right-angle scan is a deliberate large slew, not a small trim.
            # The ordinary 0.4 gain left the real gimbal at only 69.7/90 deg
            # after 6 s. Use the existing large-angle follow gain only while
            # set_yaw(..., rate=...) is active; the explicit 20 deg/s cap remains.
            gain = (float(self.p["follow_gain"])
                    if self._yaw_rate_override is not None
                    else float(self.p["yaw_trim_gain"]))
            rate = float(self._yaw_rate_override if self._yaw_rate_override is not None
                         else self.p["yaw_trim_rate"])
        else:
            dead = float(self.p["follow_deadband"] if follow else self.p["yaw_hold_deadband"])
            gain = float(self.p["follow_gain"] if follow else self.p["yaw_hold_gain"])
            rate = float(self.p["follow_max_rate"] if follow else self.p["yaw_hold_rate"])
        # 返程小右弯若已被甩开，8°/s trim 无法及时追回。超过 10° 才临时
        # 使用原 yaw_hold 的增益和 20°/s 上限，回到 6° 内恢复精细跟随。
        if trim and self._curve_active():
            if abs(e_y) >= float(self.p["curve_yaw_boost_deg"]):
                self._curve_boost = True
            elif abs(e_y) <= float(self.p["curve_yaw_release_deg"]):
                self._curve_boost = False
            if self._curve_boost:
                gain = max(gain, float(self.p["yaw_hold_gain"]))
                rate = max(rate, float(self.p["yaw_hold_rate"]))
        else:
            self._curve_boost = False
        sign = float(self.p["follow_sign"])
        want = 1 if e_y > 0 else -1                 # 应该往哪个方向转

        # 死区：不动。清掉方向记忆，下次重新起步
        if abs(e_y) <= dead:
            self._yaw_dir = 0
            return 0.0

        # 反向迟滞（只在 lock 模式；trim 模式由前馈托底，不需要）
        if (not trim) and self._yaw_dir and want != self._yaw_dir:
            if abs(e_y) < dead + float(self.p["yaw_hold_hyst"]):
                return 0.0
            if (now - self._yaw_reverse_t) * 1000.0 < float(self.p["yaw_hold_reverse_ms"]):
                return 0.0
            self._yaw_reverse_t = now

        self._yaw_dir = want
        sp = sign * gain * e_y
        if not follow:
            sp -= float(self.p.get("yaw_kd", 0.0)) * self._ang_rate      # 速率阻尼
            period = 1.0 / max(1.0, float(self.p["follow_hz"]))
            cap = abs(e_y) / 2.0 / (period + 0.06)                       # 位移预算
            lim = min(rate, max(1.0, cap))
            sp = _clip(sp, -lim, lim)
            if sp * e_y < 0.0:          # 阻尼不许把方向带反
                sp = 0.0
            if abs(sp) < float(self.p.get("yaw_cmd_min", 0.0)):
                sp = 0.0
        return _clip(sp, -rate, rate)

    def _ff_guard(self, e_y, now, ff=0.0):
        """降级只会把误差推大的前馈，不惩罚正在抵抗底盘扰动的前馈。

        e_y = target - yaw，因此 ff * e_y > 0 表示前馈正在把云台拉回目标；
        首弯中即使误差暂时很大，这种前馈也是必需的，绝不能据此折半。
        只有 ff * e_y < 0（前馈把误差继续推大）且误差持续超限时才降级。
        静止或前馈为零时不评估，避免历史姿态误触发保护。
        """
        if not float(self.p.get("yaw_ff", 0.0)) or self._ff_scale <= 0.0:
            return
        if abs(ff) < 1.0 or ff * e_y >= 0.0:
            self._err_bad_t = None
            self._err_ema *= 0.9          # 有益前馈/非评估期让误差记忆衰减
            return
        guard = float(self.p["yaw_ff_guard_deg"])
        hold = float(self.p["yaw_ff_guard_hold"])
        self._err_ema += 0.15 * (abs(e_y) - self._err_ema)   # ~1 s 时间常数
        if self._err_ema <= guard:
            self._err_bad_t = None
            return
        if self._err_bad_t is None:
            self._err_bad_t = now
        elif now - self._err_bad_t >= hold:
            self._ff_scale *= 0.5
            self._err_bad_t = now
            self._ff_guard_done += 1
            if self._ff_scale < 0.2:
                self._ff_scale = 0.0
                self.say("  [云台] 前馈已自动关闭（相对 yaw 长期偏大 %.0f°，"
                         "这台可能是锁相对角的机型；要强制开启用 --yaw-ff 1）"
                         % self._err_ema)
            else:
                self.say("  [云台] 前馈系数降到 %.2f（相对 yaw 均值 %.0f° 偏大）"
                         % (self._ff_scale, self._err_ema))

    def set_log(self, path):
        """打开现场探针日志（CSV）。

        用途：真机上分不清"是云台被底盘带着走"还是"我们自己控抖"时，
        跑一次 `--yaw-log` 把这几个量记下来，一眼就能看出来：
            t, ch_yaw, ch_rate, gyaw, e_y, ff, corr, cmd, curve, ff_cmd, boost
        curve=1 表示返程小右弯；ff_cmd=1 表示本拍使用指令兜底；boost=1 表示快速回正。
        """
        if not path:
            return False
        try:
            self._log_fh = open(path, "w", encoding="utf-8")
            self._log_fh.write("t,ch_yaw,ch_rate,gyaw,e_y,ff,corr,cmd,curve,ff_cmd,boost\n")
            self._log_fh.flush()
            self.say("  [云台] 探针日志 -> %s" % path)
            return True
        except Exception as e:
            self.say("  [云台] 打不开日志 %r：%r" % (path, e))
            self._log_fh = None
            return False

    def _log(self, e_y, ff, sp_y, now):
        if self._log_fh is None:
            return
        if now - self._last_log < 0.1:          # 10 Hz 足够看波形
            return
        self._last_log = now
        try:
            self._log_fh.write("%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d\n"
                               % (now, float(self._ch.get("yaw", 0.0)),
                                  float(self._ch.get("rate", 0.0)), self.yaw,
                                  e_y, ff, self._corr, sp_y,
                                  int(self._curve_active()), int(self._ff_cmd_assist),
                                  int(self._curve_boost)))
            self._log_fh.flush()
        except Exception:
            pass

    @property
    def chassis_rate(self):
        """底盘 yaw 角速度（°/s，滤波后）。现场判断掉头幅度用。"""
        return float(self._ch.get("rate", 0.0))

    def _send(self, pitch_speed, yaw_speed):
        try:
            self.ep.gimbal.drive_speed(pitch_speed=pitch_speed, yaw_speed=yaw_speed)
            self._n_cmd += 1
            self._fail = 0
        except Exception as e:
            self._fail += 1
            if self._fail == 1:
                self.say("  [云台] drive_speed 被拒/异常：%r" % (e,))

    # ------------------------------------------------------------------ 开关
    def pause(self, why=""):
        """暂停跟随（打靶流程期间用），并让云台停住等外部接管。"""
        if not self._paused:
            self._paused = True
            self._send(0.0, 0.0)
            if why:
                print("  [云台] 暂停跟随：%s" % why)

    def resume(self, why=""):
        if self._paused:
            self._paused = False
            self._last_cmd = 0.0          # 立刻发一次，别等下一个周期
            if why:
                print("  [云台] 恢复跟随：%s" % why)

    def stop(self):
        self._send(0.0, 0.0)

    def set_pitch(self, v):
        self.pitch_target = float(v)

    def recover_forward(self, rate=20.0):
        """直角后的独立回正：屏蔽前馈，沿未折叠的相对角误差回到 0。

        只有从普通跟随/探视首次进入 RECOVER 时清一次历史动态；主循环随后
        每帧重复调用不会重置发散保护。正常 set_yaw(0) 会退出这个模式。
        """
        if not self._recovering_yaw:
            self._recovering_yaw = True
            self._auto_off = False
            self._diverged = 0
            self._corr = 0.0
            self._ang_rate = 0.0
            self._seen_yaw = self.yaw
            self._seen_yaw_t = None
            self._yaw_dir = 0
            self._yaw_reverse_t = 0.0
            self._err_bad_t = None
            self._err_ema = 0.0
        self.set_yaw(0.0, rate=rate)
        self._recovering_yaw = True

    def set_yaw(self, v, rate=None):
        """Set relative yaw target; an optional rate is used for gimbal-first scan."""
        target = max(-100.0, min(100.0, float(v)))
        override = (None if rate is None else max(1.0, min(30.0, float(rate))))
        changed = target != self.yaw_target or override != self._yaw_rate_override
        self.yaw_target = target
        self._yaw_rate_override = override
        if override is None or target != 0.0:
            self._recovering_yaw = False
        if changed:
            self._diverged = 0
            self._last_cmd = 0.0

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        if self._own_sub:
            try:
                self.ep.gimbal.unsub_angle()
            except Exception:
                pass
        if self._log_fh is not None:
            try:
                self._log_fh.close()
            except Exception:
                pass
            self._log_fh = None
        if self._ch_own_sub:
            try:
                self.ep.chassis.unsub_attitude()
            except Exception:
                pass

    # ------------------------------------------------------------------ 状态
    def status(self):
        if self._auto_off:
            return "off(diverged)"
        if self._paused:
            return "paused"
        if not self.ready:
            return "no-data"
        if self.p.get("follow", False):
            return "follow"
        return "lock" if float(self.p.get("yaw_ff", 0.0)) else "lock(no-ff)"


def _clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)
