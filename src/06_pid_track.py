"""S6-③ PID 视觉循迹（v9：v8 + 云台 yaw 前馈锁定）

v9 新增（2026-12-02）：**云台 yaw 前馈**（见 src/gimbal_follow.py）
  - 根因：EP 云台 FREE 模式"地面稳定" ⇒ 底盘转 θ，云台相对 yaw 漂 −θ；
    底盘蛇行 ±8°@0.6Hz 时漂移角速度峰值 ±30°/s，而 v8 反馈上限只有 20°/s，
    纯反馈物理上追不上 ⇒ 必然摆头。
  - 修法五件套：底盘 yaw 角速度前馈（`yaw_ff 1.0`，物理上精确抵消）+
    反馈只在新姿态样本上刷新 + 速率阻尼 `yaw_kd` + 每拍位移预算 + trim 弱反馈；
    底盘采样 50 Hz（`--chassis-hz`）。
  - 保险：`_ff_guard` 发现相对 yaw 长期偏大就自动把前馈折半、再关掉
    （万一这台其实是"锁相对角"的机型）；`--no-yaw-ff` 一键回到 v8 的 lock 律。
  - 现场探针：`--yaw-log state\yaw.csv` 记 10 Hz 波形，用来分辨
    "被底盘带着走"还是"我们自己控抖"。
  - 仿真实测（`_ref/_test_yaw_ff.py`，含 80 ms 链路延迟）：
    摆头 RMS 4.94°→1.64°、峰峰 14.80°→5.24°（降 65%）。
v8 新增（2026-12-02）：
  - HSV 实时调试界面（src/hsv_debug.py）：6 个滑条直接挂在正在跑的 TrackCenter.p 上，
    拖一下下一帧生效、松手自动存回 state/hsv.json；`s` 立刻存、`r` 从文件恢复、
    `h` 隐藏/唤回、`Esc` 关闭。`--replay` / `--no-drive` 也能用（拿录像回放调参）。
  - 云台 yaw 改为**低速锁定在车头正前方**（目标恒 0，死区 2°、回正 ≤20°/s、带反向迟滞，
    不左右摆头）；上一版那套「激进跟随」（2.5 增益 / 60 °/s）默认关闭，`--follow` 才开。
v7 新增（2026-12-02）：云台跟随 + 启动复位（src/gimbal_follow.py）
  - 跟随：EP 云台在 FREE 模式上是「地面稳定」的，底盘转了云台不转，画面里的赛道
    会横向滑走。把 sub_angle 的 `yaw_angle`（相对底盘）闭环拉回 0，镜头就始终看向
    车头正前方 —— 车怎么转，云台就跟着看哪儿。
  - 复位：每次开跑前 yaw→0°、pitch→`MISSION.track_pitch_deg`（默认 -20°），
    保证每轮起始姿态一致，不带上一轮残留。**绝对目标复位**，不是相对归零。
  - 只用 gimbal.drive_speed（recenter/moveto 会占掉 SDK 唯一 action 槽）；
    跟随是非阻塞步进（默认 20 Hz，不含 sleep），打靶流程期间自动暂停。
  - 参数在 config.GIMBAL_FOLLOW；--no-follow / --no-reset 单项关闭，
    `g` 键运行中切换跟随，`--follow-sign -1` 纠正方向。
v6 新增（2026-12-02）：车道守卫（src/lane_guard.py）
  - 蓝像素占比否决：场外蓝区实测 91%~99%，真车道 0%，一刀切开
  - 车道宽先验 pw(y)=a*y+b（RANSAC 拟合，跨帧保留）：宽度越界即淘汰
  - 跨帧锁路：候选中心离上一帧超过 1.2 个车道宽就否决（防跳到邻道）
  - 单边镜像：弯道只剩一条黄线时，用宽度先验把另一侧补出来
  - 航向项 --head-gain：把「前方车道往哪偏」加进误差（默认 0.35）
  - --center-source tc 一键回退到 vision_track 原规则；vision_track.py 与
    state/hsv.json 一行未改；--res 720p 时 ref_x/gap_min 等自动等比缩放
  - 参数集中在 config.LANE_GUARD
v5 新增（2026-12-01）：
  - 循迹中摄像头识别到地上横向黑线 → 停车 → 云台抬头至 pitch=0（枪管平行地面）
    → 视觉识别五类靶 → 优先只打桥梁、装甲车、坦克，其他类别仍识别并打印；
      五次中按实际发射成功处数补足三处，剩余机会不足时允许其他类别补打
    → 云台回 track_pitch（默认 -20°，运行中可实时按键微调）→ 继续循迹。
  - 现场可选 --recognize-only CLS1 CLS2：指定恰好 2 类只识别/打印 [靶]/不发射，
    其余照常打 3 发（默认值在 config.MISSION['recognize_only_classes']，现在留空不写死）。
  - 新增 --replay（离线视频回放，不连车）与 --no-mission（关闭视觉流程）。
  - 原三条命令（--test-turn / --no-drive / --drive）零变化，100% 兼容。
  - 黑线检测独立于 vision_track.py 与 state/hsv.json（见 stop_line.py）。

与 v3 的关系：
  - 保留 v3 的全部启动方式、CLI 参数、Phase 流程、倒计时/确认、录像与丢线存图；
  - 融合了队友 `ep_track_pid.py` 的三处控制改进：
      ① PID 类：不完全微分 + 条件积分抗饱和 + 大转向减速（原 ep_track_pid.py:120-153）
      ② 误差按 640px 宽度归一化（原 ep_track_pid.py:174-215）
         —— 360p 画面本身就是 640px 宽，所以默认行为与 v3 完全一致；
      ③ 丢线不再 `break` 终止本轮，改为「记忆直行 → 零速保持 → 摆头 → 优雅停车」
         并在连续 N 帧有效后自动续跑（原 RunState 218-297 / yaw_search 恢复思路）。
  - 视觉（vision_track.py / state/hsv.json / cv2 图像处理）一律不并入，接口不变。

用法（顺序别变）：
    python src\\06_pid_track.py                       # ★ 直接跑完整流程（不写模式=真跑）
    python src\\06_pid_track.py --test-turn            # ① 定 z 的正负
    python src\\06_pid_track.py --no-drive             # ② 看 err 符号
    python src\\06_pid_track.py --drive --record       # ③ 真跑 + 录像

按键：q 退出；CONFIRM 阶段按 Enter/空格开跑；
      `,` 低头 2°／`.` 抬头 2°（循迹时实时调俯角），`k` 把当前俯角记住（存 state\\track_pitch.json）。
自动停车：达到 --duration 秒、丢线 HOLD 超过 --lost-timeout 秒、Ctrl+C。
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config            # noqa: E402
import vision_track as vt  # noqa: E402
import lane_guard        # noqa: E402
import reference_track   # noqa: E402  参考文档的双线取中，独立可选，不影响旧模式
import gimbal_follow     # noqa: E402
import hsv_debug         # noqa: E402
import stop_line         # noqa: E402
import mission_bridge    # noqa: E402
import manual_override   # noqa: E402  手动遥控仲裁层（见该文件头：为什么必须挂在写入口上）
import track_control     # noqa: E402  近处车道优先 + 本场地图路线提示
import lateral_turn as lateral_control  # noqa: E402  第三/第四处麦轮横移直角
import finish_fusion       # noqa: E402  终点：真实里程 + 右车道两边界选道 + 横线停车
import stream_decoder      # noqa: E402  解码隔离 + 持续无帧时后台重建 SDK 图传


# ---------------------------------------------------------------- 小工具
def _clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def frame_fault_expired(started_at, now, timeout_s):
    """连续无有效帧是否已达退出阈值；None 表示当前没有故障计时。"""
    if started_at is None:
        return False
    return max(0.0, float(now) - float(started_at)) >= max(2.0, float(timeout_s))


class TrackPID:
    """并行 PID（含滤波微分与条件积分抗饱和）。

    融合自队友 `ep_track_pid.py:120-153` 的 PID 类，改动：
      - 参数改成我方 kebab-case CLI 对应的属性名（kp/kd/ki/...）；
      - 我方误差是「像素」，队友是「640 等效像素」，在 main 里先归一化再喂进来；
      - 保留我方 `sign` 的实测默认值（z>0 右转 → +1）。
    """

    def __init__(self, args):
        self.kp = args.kp
        self.ki = args.ki
        self.kd = args.kd
        self.sign = args.sign
        self.z_max = args.z_max
        self.i_limit = args.i_limit
        self.d_tau = args.d_tau
        self.turn_slowdown = args.turn_slowdown
        self.min_speed = args.min_speed
        self.base_speed = args.x
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous = None
        self.derivative = 0.0
        self.terms = (0.0, 0.0, 0.0)

    def update(self, error, dt, integrate=True):
        """返回 (speed, z)。error 为 640 等效像素的横向偏差。"""
        dt = _clip(dt, 0.001, 0.2)
        raw_d = 0.0 if self.previous is None else (error - self.previous) / dt
        a = dt / (self.d_tau + dt)                       # 不完全微分（队友 L136-137）
        self.derivative += a * (raw_d - self.derivative)
        self.previous = error
        proportional = self.kp * error
        differential = self.kd * self.derivative
        if not integrate:
            self.integral = 0.0
        candidate = (_clip(self.integral + self.ki * error * dt,
                           -self.i_limit, self.i_limit)
                     if self.ki and integrate else 0.0)
        total = proportional + candidate + differential
        # 只在未饱和、或积分增量能缓解饱和时才写入积分（队友 L147）
        if abs(total) <= self.z_max or (candidate - self.integral) * total < 0:
            self.integral = candidate
        self.terms = (proportional, self.integral, differential)
        z = self.sign * _clip(sum(self.terms), -self.z_max, self.z_max)
        ratio = abs(z) / self.z_max if self.z_max > 0 else 0.0
        speed = max(self.min_speed,
                    self.base_speed * (1.0 - self.turn_slowdown * ratio))
        return speed, z


class ChassisCommand:
    """底盘写入唯一出口（队友 MotionGuard 的轻量版，不引入线程）。

    所有 drive_speed 调用都走这里，保证：
      - 同一帧不会有两个地方写底盘；
      - 相同指令 0.08 s 内不重发（SDK 动作冲突的常见来源）；
      - 退出时必定发一次零速。
    """

    def __init__(self, chassis, dry_run):
        self.chassis = chassis
        self.dry_run = dry_run
        self._last = None
        self._last_t = 0.0
        # 最近一次下发给底盘的 z（°/s）与时刻：云台前馈的备用信号源
        # （本机底盘姿态订阅超时，拿不到实测角速度，见 gimbal_follow.attach_cmd_source）
        self.last_z = 0.0
        self.last_z_t = 0.0

    def set(self, x, z, timeout=0.3, force=False, y=0.0):
        now = time.time()
        self.last_z, self.last_z_t = float(z), now
        key = (round(float(x), 4), round(float(y), 4), round(float(z), 3))
        if not force and key == self._last and now - self._last_t < 0.08:
            return
        self._last, self._last_t = key, now
        if self.dry_run or self.chassis is None:
            return
        self.chassis.drive_speed(x=float(x), y=float(y), z=float(z), timeout=timeout)

    def stop(self):
        self.last_z, self.last_z_t = 0.0, time.time()
        if self.chassis is None or self.dry_run:
            return
        try:
            self.chassis.drive_speed(x=0, y=0, z=0, timeout=0.5)
            self.chassis.stop()
        except Exception:
            pass


def backup_default_args():
    """备份主程序无参数启动时，自动使用 2026-12-04 本次实跑配置。"""
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return [
        "--center-source", "reference",
        "--warmup-timeout", "0",
        "--duration", "240",
        "--x", "0.16",
        "--kp", "0.36",
        "--kd", "0.0045",
        "--d-tau", "0.02",
        "--z-max", "60",
        "--bend-z-max", "0",
        "--turn-slowdown", "0.75",
        "--min-speed", "0.08",
        "--err-max", "400",
        "--head-gain", "0",
        "--outside-bias", "0",
        "--two-bend-margin", "52",
        "--second-bend-margin", "60",
        "--third-bend-margin", "36",
        "--return-bend-margin", "40",
        "--finish-lane-bias", "18",
        "--no-route",
        "--no-exit-assist",
        "--lost-timeout", "4",
        "--yaw-log", os.path.join("state", "yaw_" + stamp + ".csv"),
        "--control-log", os.path.join("state", "control_" + stamp + ".csv"),
        "--record",
        "--live-frame",
    ]


def parse():
    ap = argparse.ArgumentParser(description="PID 视觉循迹（v6 融合版 + 车道守卫）")
    g = ap.add_mutually_exclusive_group(required=False)
    g.add_argument("--test-turn", action="store_true", help="只做转向标定：z=+30 转 1.2 秒，看车往哪边转")
    g.add_argument("--test-strafe", action="store_true",
                   help="只做横移标定：低速向右约 0.05 m，回车后短测，不进入循迹")
    g.add_argument("--no-drive", action="store_true", help="只算不动车（看 err 符号）")
    g.add_argument("--drive", action="store_true", help="真跑（先按 Enter 确认对准）")
    g.add_argument("--replay", metavar="VIDEO",
                   help="离线回放视频（不连车），用于验证黑线停车/识别流程")

    # ---- 原有参数（默认值保持 v3，启动方式不变）----
    ap.add_argument("--kp", type=float, default=config.TRACK_PID.get("kp", 0.45), help="比例系数 °/s per 640px（默认取 config.TRACK_PID）")
    ap.add_argument("--kd", type=float, default=config.TRACK_PID.get("kd", 0.06), help="微分系数（默认取 config.TRACK_PID）")
    ap.add_argument("--x", type=float, default=0.14, help="前进速度 m/s（默认 0.14）")
    ap.add_argument("--z-max", type=float, default=40.0, help="转向限幅 °/s（默认 40）")
    ap.add_argument("--err-max", type=float, default=150.0,
                    help="偏差超过它就当丢线（640 等效像素，360p 下等于 px，默认 150）")
    ap.add_argument("--sign", type=float, default=1.0,
                    help="转向符号。本机实测 z>0=右转 → +1；换车反了给 -1")
    ap.add_argument("--duration", type=float, default=600.0,
                    help="开动后自动停车秒数（默认 600 = 10 分钟，够跑完整圈；给 0 会立刻停）")
    ap.add_argument("--hold-stop", type=int, default=15,
                    help="连续丢线多少帧进入零速保持（默认 15，不再直接退出）")
    ap.add_argument("--blind-frames", type=int, default=4,
                    help="丢线但仍看得见边线时，照上次转向盲走几帧（默认 4）")
    ap.add_argument("--warmup", type=int, default=5, help="开动前需连续几帧有效（默认 5）")
    ap.add_argument("--warmup-timeout", type=float, default=8.0,
                    help="热身最多等几秒拿不到有效中心就退出（默认 8；给 0 = 一直等，按 q 退出）")
    ap.add_argument("--countdown", type=float, default=2.0, help="开跑前倒计时秒数（默认 2）")
    ap.add_argument("--record", action="store_true", help="把原始画面录到 state\\run_clip.avi")
    ap.add_argument("--res", choices=["360p", "540p", "720p"], default="360p")
    ap.add_argument("--no-route", action="store_true",
                    help="关闭橙线路线提示（首次掉头后不进上方左 loop，沿中间直道到下方再转）")
    ap.add_argument("--no-exit-assist", action="store_true",
                    help="关闭首弯出弯辅助（默认实测左转145°后撤外边线加权和远处预览）")

    # ---- 循迹俯角（云台低头一点，看得更近；运行中可按键实时调）----
    ap.add_argument("--pitch", type=float, default=None,
                    help="循迹时云台俯角（度，负=低头）。不给则读 state\\track_pitch.json，"
                         "再没有就用 config.MISSION['track_pitch_deg']")
    ap.add_argument("--pitch-step", type=float, default=2.0, help="按键每次调的度数（默认 2）")
    ap.add_argument("--pitch-min", type=float, default=-25.0, help="最低俯角（默认 -25）")
    ap.add_argument("--pitch-max", type=float, default=0.0, help="最高俯角（默认 0 = 水平）")
    ap.add_argument("--pitch-speed", type=float, default=12.0,
                    help="俯角跟随速度上限 °/s（默认 12，太快会甩）")

    # ---- 云台跟随与启动复位（v7；默认值集中在 config.GIMBAL_FOLLOW）----
    ap.add_argument("--follow", action="store_true",
                    help="打开上一版的「激进跟随」（2.5 增益 / 60 °/s）；默认是低速锁定不摆头")
    ap.add_argument("--no-follow", action="store_true",
                    help="明确关闭 yaw 控制（连低速锁定都不要，只做俯角闭环）")
    ap.add_argument("--no-hsv-debug", action="store_true",
                    help="不打开 HSV 调试滑条（默认打开；运行中 Esc 也能关）")
    ap.add_argument("--no-hsv-autosave", action="store_true",
                    help="拖滑条后不自动写回 state/hsv.json（仍可用 s 手动存）")
    ap.add_argument("--hsv-delay", type=float, default=None,
                    help="自动保存的延迟秒数（默认 0.6，松手后多久落盘）")
    ap.add_argument("--no-reset", action="store_true",
                    help="关闭启动时的云台复位（默认每次开跑先复位到 yaw=0 / 配置俯角）")
    ap.add_argument("--forget-pitch", action="store_true",
                    help="复位/循迹俯角不用 state/track_pitch.json 的记忆值，强制用 config 默认")
    ap.add_argument("--follow-sign", type=float, default=None,
                    help="跟随方向，默认 +1；万一越跟越偏（镜头朝反方向跑）改 -1")
    ap.add_argument("--follow-gain", type=float, default=None,
                    help="跟随增益 °/s per °（默认 2.5，越大回正越快也越容易甩）")
    ap.add_argument("--follow-max-rate", type=float, default=None,
                    help="跟随角速度上限 °/s（默认 60；画面抖就降到 30~40）")
    ap.add_argument("--no-yaw-ff", action="store_true",
                    help="关掉底盘角速度前馈（默认开）。关掉后车一转弯云台就会甩到一侧")
    ap.add_argument("--yaw-ff", type=float, default=None,
                    help="前馈系数（默认 1.0；EP 云台是地面稳定的，物理上就该是 1.0）")
    ap.add_argument("--yaw-kd", type=float, default=None,
                    help="yaw 速率阻尼（默认 0.6；还摆就 0.9，抖就 0.3）")
    ap.add_argument("--yaw-hold-rate", type=float, default=None,
                    help="yaw 反馈角速度上限 °/s（默认 20）")
    ap.add_argument("--chassis-hz", type=int, default=None, choices=[10, 20, 50],
                    help="底盘 yaw 采样率（默认 50）。WiFi 吃紧掉帧就降回 20")
    ap.add_argument("--yaw-log", default=None, metavar="PATH",
                    help="把云台 yaw 现场波形记成 CSV（10Hz），用于分辨"
                         "是底盘带着走还是我们自己控抖")
    ap.add_argument("--control-log", default=None, metavar="PATH",
                    help="逐帧记录实际 err/head/路线偏置/车速/转向，便于弯道复盘")
    ap.add_argument("--live-frame", action="store_true",
                    help="每 0.5 s 把带 HUD 的画面写进 state/live.jpg（+ live.txt 摘要），"
                         "供远端实时看画面调参；不影响控制，默认关")
    ap.add_argument("--yaw-ff-latency", type=float, default=None,
                    help="指令链路延迟 s（默认 0.08，用于前馈外推；WiFi 差可加到 0.12）")

    # ---- 新增参数（来自队友，默认值集中在 config.TRACK_PID；CLI 可覆盖）----
    t = config.TRACK_PID
    ap.add_argument("--ki", type=float, default=t["ki"], help="积分系数（默认 0，P/D 稳了再开）")
    ap.add_argument("--i-limit", type=float, default=t["i_limit"], help="积分限幅（默认 5）")
    ap.add_argument("--d-tau", type=float, default=t["d_tau"], help="微分低通时间常数 s（默认 0.12）")
    ap.add_argument("--turn-slowdown", type=float, default=t["turn_slowdown"],
                    help="大转向减速系数 0~1（默认 0.65，给 0 关闭）")
    ap.add_argument("--min-speed", type=float, default=t["min_speed"],
                    help="降速下限 m/s（默认 0，不抬速；队友 0.4 高于本机基速故不采用）")
    ap.add_argument("--resume-frames", type=int, default=t["resume_frames"],
                    help="HOLD 后连续几帧有效自动续跑（默认 5）")
    ap.add_argument("--stream-resume-frames", type=int, default=5,
                    help="图传中断后连续几个有效帧才继续任务（默认 5；等待不限时）")
    ap.add_argument("--lost-timeout", type=float, default=t["lost_timeout"],
                    help="正常画面下 HOLD 超过多少秒优雅停车（默认 2.0；不用于图传中断）")
    ap.add_argument("--no-sweep", action="store_true",
                    help="关闭丢线摆头（默认开启，用底盘 z 摆动，不碰视觉/云台）")

    # ---- 车道守卫（2026-12-02 新增：印刷垫上「最宽空隙」会选中场外蓝区）----
    ap.add_argument("--center-source", choices=["guard", "tc", "reference"], default="guard",
                    help="中心来源：guard=原车道守卫（默认）；tc=旧视觉；"
                         "reference=参考文档双线取中+固定车道宽+蓝区判侧（禁用路线/出弯，直角仅用横墙触发）")
    ap.add_argument("--head-gain", type=float, default=0.35,
                    help="航向项增益：把「前方车道往哪偏」加进误差（默认 0.35，"
                         "与队友 lane_geometry 的 heading_gain 同量纲；给 0 关闭）")
    ap.add_argument("--outside-bias", type=float, default=0.0,
                    help="弯道外侧目标偏移上限（默认 0 = 关闭；它不等于减小转向幅度）")
    ap.add_argument("--two-bend-margin", type=float, default=52.0,
                    help="仅 reference 首弯的外侧余量上限 px，默认 52；第二弯由 --second-bend-margin 单独设置")
    ap.add_argument("--second-bend-margin", type=float, default=60.0,
                    help="第二弯单独余量上限 px，默认 60；首弯加余量时不得跟着改变")
    ap.add_argument("--third-bend-margin", type=float, default=36.0,
                    help="第二次右直角后普通左弯的外侧余量上限 px，默认 36；给 0 关闭")
    ap.add_argument("--return-bend-margin", type=float, default=40.0,
                    help="返程 LEFT 后小右弯的外侧余量上限 px，默认 40；给 0 关闭")
    ap.add_argument("--finish-lane-bias", type=float, default=18.0,
                    help="返程小右弯后靠终点侧的右侧余量 px，默认 18（参考返程值）；给 0 关闭")
    ap.add_argument("--no-finish-stop", action="store_true",
                    help="调试：禁用 FinishFusion 终点融合选道与终线停车，退回旧返程")
    ap.add_argument("--bend-z-max", type=float, default=20.0,
                    help="弯道转向角速度限幅 °/s（默认 20；直道仍用 --z-max，给 0 关闭）")
    ap.add_argument("--no-lateral-turns", dest="lateral_turns", action="store_false",
                    help="关闭第三/第四处横移新方案，恢复原来的云台先转直角流程")
    ap.add_argument("--lateral-speed", type=float, default=0.06,
                    help="横移速度上限 m/s（默认 0.06；只允许小范围低速调整）")
    ap.add_argument("--strafe-sign", type=int, choices=[-1, 1], default=1,
                    help="本车 2026-12-05 实测 +y 向右（与 SDK 文档相反），默认 +1；-1 向左")
    ap.add_argument("--no-pivot", action="store_true",
                    help="关闭急弯停车原地旋转（默认在橙线下方掉头后启用）")
    ap.add_argument("--pivot-anywhere", action="store_true",
                    help="原地旋转不限定橙线下方掉头后（调试用；首次掉头也可能触发）")
    ap.add_argument("--pivot-deg", type=float, default=90.0,
                    help="直角云台探视与底盘对齐目标角度（默认 90）")
    ap.add_argument("--pivot-head", type=float, default=145.0,
                    help="持续急弯检测门限 |head|（默认 145，另需近弯证据；越小越容易触发）")
    ap.add_argument("--pivot-rate", type=float, default=30.0,
                    help="原地旋转角速度上限 °/s（默认 30）")
    ap.add_argument("--curv-gain", type=float, default=0.0,
                    help="曲率项增益（前馈）。符号未实车验证，默认 0 = 关闭")
    ap.add_argument("--no-guard-mirror", action="store_true",
                    help="关闭单边镜像（只剩一条黄线时不再用宽度补另一侧）")
    ap.add_argument("--no-auto-scale", action="store_true",
                    help="关闭按画面宽度自动缩放 ref_x/gap_min/bridge_gap/max_step"
                         "（默认开启，否则 --res 720p 会按 360p 的参数跑偏）")

    # ---- 前五条黑线：停车抬头 → 识别打靶 → 回位继续循迹 ----
    ap.add_argument("--no-mission", action="store_true",
                    help="关闭黑线后的识别与打靶，退回抬头停留 2 秒的纯调试流程")
    ap.add_argument("--no-line-pause", action="store_true",
                    help="关闭全部黑线动作（默认开启：前五条黑线停车并执行当前视觉流程）")
    ap.add_argument("--no-fire", action="store_true",
                    help="全局：保留原版识别和瞄准流程，但禁止发射（默认会发射）")
    ap.add_argument("--recognize-only", nargs=2, metavar=("CLS1", "CLS2"), default=None,
                    help="现场可选：恰好 2 个类名只识别/打印 [靶]/不发射，其余照常打 3 发；"
                         "优先级高于 config.MISSION['recognize_only_classes']。"
                         "合法类名：tent bunker castle bridge armored_vehicle pillbox tank")

    # ---- 电脑端手动遥控（2026-12-02 新增；设计说明见 manual_override.py 文件头）----
    ap.add_argument("--no-manual", action="store_true",
                    help="不打开手动遥控入口（默认打开：只绑 127.0.0.1，等本机遥控台连）")
    ap.add_argument("--manual-port", type=int, default=None,
                    help="手动遥控 UDP 端口（默认取 config.MANUAL['port']=45120）；"
                         "被占用时换一个，遥控台加 --port 对齐")
    cli_args = sys.argv[1:]
    if not cli_args:
        cli_args = backup_default_args()
        print("  [备份] 无后缀启动：已自动装入本次实跑参数（速度 0.16 m/s，五条黑线识别打靶）。")
    args = ap.parse_args(cli_args)
    # 现场选项：nargs=2 已经保证个数，所以这里不再校验 len()（原来那句恒为假）。
    # 只兜住"传了空串"这种引号写错的情况；类名合法性由 mission_bridge 在
    # _normalize_recognize_only 里对照模型元数据校验（见下方 br.recognize_only）。
    if args.recognize_only is not None and not all(args.recognize_only):
        ap.error("--recognize-only 的两个类名不能为空，例：--recognize-only tank bunker")
    # 自定义其它参数时也要留下控制日志；显式 --control-log 永远优先。
    # 不再依赖备份的“无参数才装默认值”路径，避免实跑后没有路线证据。
    if args.control_log is None:
        args.control_log = os.path.join(
            config.STATE_DIR, "control_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
    # 不写模式 = 直接真跑（2026-12-01：直接执行本文件就能开，不用加任何后缀）
    if not (args.test_turn or args.test_strafe or args.no_drive
            or args.drive or args.replay):
        args.drive = True
        args.default_mode = True
    return args


def configure_armor_led(ep):
    """整机装甲灯设为紫色呼吸；灯效失败不阻断车辆控制与图传。"""
    try:
        ok = ep.led.set_led(comp="all", r=128, g=0, b=128, effect="breath")
    except Exception as e:
        print("[warn] 紫色呼吸灯设置失败：%s: %s；继续启动循迹" % (type(e).__name__, e))
        return False
    if ok is False:
        print("[warn] 紫色呼吸灯未获车辆确认；继续启动循迹")
        return False
    print("  护甲板灯：紫色呼吸（全部装甲灯）")
    return True


def open_robot(args, robot_mod, camera_mod):
    """连车 + 起图传；返回 (ep, cam)，失败返回 (None, None)。v3 原样保留。"""
    ip = config.car_ip()
    config.apply_robot_ip()
    config.patch_sdk_quirks()          # 必须先补：否则「连不上」会伪装成 TypeError

    if ip:
        print("  正在探测 %s:%d …" % (ip, config.ROBOT_DEVICE_PORT), end=" ")
        if not config.probe_robot(ip):
            print("不通")
            config.robot_offline_hint(ip)
            return None, None
        print("通")

    # SDK 原生 H.264 解码可能在异常码流上直接 access violation；在 Robot()
    # 创建 LiveView 前换成同名子进程解码器，主进程不再执行原生 decode。
    import stream_decoder
    stream_decoder.install_isolated_decoder()
    ep = robot_mod.Robot()
    try:
        ok = ep.initialize(conn_type="sta")
    except Exception as e:                       # SDK 在连不上时可能直接抛
        print("[x] initialize 抛异常：%s: %s" % (type(e).__name__, e))
        config.robot_offline_hint(ip)
        return None, None
    if not ok:
        print("[x] initialize 返回 False")
        config.robot_offline_hint(ip)
        return None, None
    if not ep.get_version():
        print("[x] 版本号为空 = 没真正连上")
        config.robot_offline_hint(ip)
        return None, None
    ep.set_robot_mode(mode=robot_mod.CHASSIS_LEAD)
    configure_armor_led(ep)
    res = {"360p": camera_mod.STREAM_360P,
           "540p": camera_mod.STREAM_540P,
           "720p": camera_mod.STREAM_720P}[args.res]
    ep.camera.start_video_stream(display=False, resolution=res)
    print("图传已启动，先等 1 秒让它出帧 …")
    time.sleep(1.0)
    return ep, ep.camera


def warmup_should_give_up(waited, timeout):
    """热身在 waited 秒后要不要放弃。timeout<=0 表示一直等（按 q 退出）。"""
    return bool(timeout > 0 and waited > timeout)


def _recovery_sweep(t_hold):
    """丢线摆头：纯底盘 z 摆动，不碰视觉与云台（队友 yaw_search 的控制级替代）。"""
    return 40.0 * math.sin(2.0 * math.pi * t_hold / 1.2)


def autoscale_vision(p, w):
    """按画面宽度把「像素量」参数同比缩放一次（首帧调用）。

    为什么必须做：state/hsv.json 是在 360p（宽 640）下调出来的，里面的
    ref_x / gap_min / bridge_gap / max_step 全是**像素值**。换 --res 720p
    （宽 1280）后如果不同步放大：参考线会落在画面左 1/4，空隙/限幅门限只剩
    一半，PID 会一路朝左打死——而你会以为是 PID 调坏了。
    这里按 w/640 等比缩放，360p 下 s=1，**原行为逐位不变**。
    """
    s = float(w) / 640.0
    if abs(s - 1.0) < 1e-3:
        return 0.0
    for k in ("ref_x", "gap_min", "bridge_gap", "max_step"):
        if k in p:
            p[k] = int(round(float(p[k]) * s))
    return s


# ---------------------------------------------------------------- 俯角记忆
PITCH_FILE = os.path.join(config.STATE_DIR, "track_pitch.json")


def load_pitch(default):
    """读上次用 k 记住的循迹俯角；没有/坏了就用 default。"""
    try:
        with open(PITCH_FILE, "r", encoding="utf-8") as f:
            v = float(json.load(f)["pitch"])
        return max(-45.0, min(0.0, v))
    except Exception:
        return float(default)


def save_pitch(v):
    """把当前俯角记住，下次启动自动用它。"""
    try:
        os.makedirs(os.path.dirname(PITCH_FILE), exist_ok=True)
        with open(PITCH_FILE, "w", encoding="utf-8") as f:
            json.dump({"pitch": round(float(v), 2)}, f, ensure_ascii=False, indent=2)
        return True
    except Exception as e:
        print("  [!] 俯角保存失败：%s" % e)
        return False


def append_recognition_log(state_dir, visit, result, max_visits=5, route=None):
    """持久保存每次黑线的识别证据；日志失败不得中断停车/回位流程。"""
    record = {
        "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "unix_time": round(time.time(), 3),
        "visit": int(visit),
        "max_visits": int(max_visits),
        "route": dict(route or {}),
        "result": result or {},
    }
    path = os.path.join(state_dir, "logs",
                        "recognition_%s.jsonl" % time.strftime("%Y%m%d"))
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "a", encoding="utf-8") as handle:
            handle.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        return path
    except Exception as e:
        print("  [识别记录][!] 日志写入失败：%r" % (e,))
        return None


def format_recognition_record(visit, result, max_visits=5):
    """每条黑线只汇总一次：第几次、识别内容、置信度和发射结果。"""
    result = result or {}
    cls = result.get("cls")
    if cls:
        cn = mission_bridge.target_detect.CLASS_CN.get(cls, (str(cls), 0))[0]
        content = "%s（%s）" % (cn, cls)
    else:
        content = "未识别到有效靶纸"
    try:
        confidence = "%.3f" % float(result.get("conf"))
    except (TypeError, ValueError):
        confidence = "--"
    fired = int(result.get("fired") or 0)
    if result.get("recognize_only"):
        fire = "仅识别，不发射（非优先类别）"
    elif cls and not result.get("fire_enabled", True):
        fire = "禁止发射（--no-fire/全局关闭）"
    elif cls and fired <= 0 and not result.get("observe_only"):
        fire = "0 发（本次打靶未完成）"
    else:
        fire = "%d 发%s" % (fired, "（配额强制补打）" if result.get("force_fire") else "")
    if result.get("quota_successful") is not None:
        fire += "；累计成功打靶 %d/3 处" % int(result["quota_successful"])
    suffix = ""
    if result.get("error"):
        suffix = "，错误：%s" % result["error"]
    elif result.get("aborted"):
        suffix = "，流程已中止"
    return ("第 %d/%d 次识别（第 %d 条黑线）：内容=%s，置信度=%s，发射=%s%s"
            % (int(visit), int(max_visits), int(visit), content,
               confidence, fire, suffix))


def main():
    args = parse()
    config.banner("S6-③ PID 循迹 v9（+ HSV 滑条调参 + 云台 yaw 前馈锁定）")
    if getattr(args, "default_mode", False):
        print("  未指定模式 → 默认真跑（等同 --drive）。"
              "只想看数不动车请加 --no-drive，转向标定请加 --test-turn。")

    # replay 模式只放视频，不连车、不 import robomaster。
    # 完整黑线打靶时整趟保持 720p：08 直接读原始帧，06 在统一取帧口缩回
    # 640x360。这样每条黑线前后不再 stop/start SDK 图传，避免恢复时阻塞。
    shared_mission_stream = bool(
        not args.replay and args.drive and not args.test_turn
        and config.MISSION.get("enabled", True) and not args.no_mission
        and not args.no_line_pause
        and getattr(config, "BLACK_LINE_PAUSE", {}).get("enabled", True))
    if shared_mission_stream:
        args.res = "720p"
        print("  图传策略：整趟保持 720p；循迹缩到 640x360，打靶读原始 720p，不重复停开图传")
    replay_cap = None
    if args.replay:
        replay_cap = cv2.VideoCapture(args.replay)
        if not replay_cap.isOpened():
            print("[x] 打不开回放视频：%s" % args.replay)
            return 4
        print("  回放模式：%s（不连车，视觉流程空跑）" % args.replay)
        ep, cam = None, None
    else:
        try:
            from robomaster import robot, camera
        except ImportError as e:
            config.sdk_missing_hint(e)
            return 4          # ★ 必须显式返回：sdk_missing_hint 没有返回值，
                              #   直接 return 它会让 sys.exit(None) → 退出码 0，
                              #   批处理/守护脚本会把"解释器选错"当成跑成功了。
        ep, cam = open_robot(args, robot, camera)
        if ep is None:
            return 4

    # 可选的实车控制日志；提前占位，异常退出时也能在 finally 关闭。
    control_fh = None
    control_writer = None
    control_log_count = 0
    # 图传读帧异常/黑帧单独记录；否则 continue 之前不会留下控制 CSV 行。
    frame_event_fh = None
    frame_event_writer = None
    frame_fault_streak = 0
    frame_fault_since = None
    # 提前占位：云台/打靶对象在 try 内部才创建，异常早退时 finally 也要能安全引用
    gf = None
    br = None
    stream_recovery = None
    odom_subscribed = False

    try:
        # ---------- ① 转向标定 ----------
        if args.test_turn:
            z = 30.0
            print(f"\n  转向标定：z=+{z:.0f} °/s 转 1.2 秒。")
            print("  请把车放在空地（别对着人/桌脚），回车开始 …")
            input()
            ep.chassis.drive_speed(x=0, y=0, z=z, timeout=0.5)
            time.sleep(1.2)
            ep.chassis.drive_speed(x=0, y=0, z=0, timeout=0.5)
            ep.chassis.stop()
            print("\n  车头是往哪边转的？")
            print("    A 逆时针 / 往左  -> 06 里 --sign 要用 -1")
            print("    B 顺时针 / 往右  -> 06 里 --sign 用 +1（本机默认值就是 +1）")
            print("  记下来，然后跑 --no-drive。")
            return 0

        if args.test_strafe:
            print("\n  横移短测：请求向右，y=%+.2f m/s，约 0.8 秒（理论行程约 0.05 m）。"
                  % (args.strafe_sign * 0.06))
            print("  请将车和云台放在安全空地，确认右侧没有障碍，回车开始 …")
            input()
            calib_cmd = ChassisCommand(ep.chassis, dry_run=False)
            for _ in range(8):
                calib_cmd.set(0.0, 0.0, y=args.strafe_sign * 0.06,
                              timeout=0.3, force=True)
                time.sleep(0.1)
            calib_cmd.stop()
            print("  短测结束。若实际不是向右，先不要整趟跑，把实际方向告诉我。")
            return 0

        p = vt.load_params(config.HSV_FILE)
        print(f"读回阈值与 ROI: {config.HSV_FILE}")
        tc = vt.TrackCenter(p)
        # 车道守卫：在 vision_track 之外复核「这一行的空隙是不是车道」
        # （印刷垫上「谁宽谁是走廊」会选中场外蓝区，见 lane_guard.py 文件头）
        # 参数集中在 config.LANE_GUARD，现场只调那一处；这里只叠加命令行开关。
        gp = dict(getattr(config, "LANE_GUARD", {}) or {})
        if args.no_guard_mirror:
            gp["mirror"] = False
        # 把守卫的蓝区判据注进视觉层：两边对「什么是车道」必须用同一套口径。
        # 否则会出现 vision 选中场外蓝区 -> 守卫否决 -> 0 行 -> HOLD -> 丢线退出。
        # 2026-12-02 实测：发夹弯出口每行只有两个候选，真车道蓝=0%、场外蓝=88%，
        # 旧的排序把场外那条排第一，车就卡在那里。
        for _k in ("blue_h_min", "blue_h_max", "blue_s_min", "blue_v_min", "blue_veto"):
            if _k in gp or _k in lane_guard.DEFAULT:
                p[_k] = gp.get(_k, lane_guard.DEFAULT[_k])
        if float(gp.get("blue_veto", 1.01)) <= 1.0:
            print("  视觉层蓝区否决：开（%.2f）—— 空隙蓝占比超过它就不再当车道"
                  % float(gp["blue_veto"]))
        # HSV 实时调试：滑条直接改 tc.p，下一帧生效（--replay / --no-drive 同样可用）
        hd = dict(getattr(config, "HSV_DEBUG", {}) or {})
        hsvdbg = hsv_debug.HsvDebug(
            p, config.HSV_FILE,
            enabled=bool(hd.get("enabled", True)) and not args.no_hsv_debug,
            autosave=bool(hd.get("autosave", True)) and not args.no_hsv_autosave,
            autosave_delay=(args.hsv_delay if args.hsv_delay is not None
                            else float(hd.get("autosave_delay", 0.6))))
        guard = lane_guard.LaneGuard(gp) if args.center_source == "guard" else None
        ref_tracker = (reference_track.ReferenceYellowTracker(p)
                       if args.center_source == "reference" else None)
        if guard is not None:
            print("  车道守卫：开（蓝区否决 %.2f + 车道宽先验 %.2f~%.2f x%s，航向增益 %.2f）"
                  % (gp.get("blue_veto", lane_guard.DEFAULT["blue_veto"]),
                     gp.get("width_lo", lane_guard.DEFAULT["width_lo"]),
                     gp.get("width_hi", lane_guard.DEFAULT["width_hi"]),
                     " + 单边镜像" if gp.get("mirror", True) else "",
                     args.head_gain))
        if ref_tracker is not None:
            print("  参考巡线：15 行双线直接取中，固定宽 340/540 px，单线由灰色路面判侧")
            print("  本模式关闭：远处航向/内外线加权、橙线路线状态机、出弯辅助")
            print("  直角仅由 RIGHT 横墙触发：停车 -> 云台探视 -> 新赛道居中 -> 底盘对齐")
            print("  返程仅在第三次右直角后检测右岔诱导，云台先 LEFT 探视确认新赛道")
        pid = TrackPID(args)
        route_hint = track_control.RouteHint(
            enabled=not args.no_route and ref_tracker is None,
            dist_min=getattr(config, "MISSION", {}).get("route_min_dist_m", 2.0))
        exit_assist = track_control.HairpinExitAssist(
            enabled=not args.no_exit_assist and ref_tracker is None)
        if exit_assist.enabled:
            print("  首弯出弯辅助：开（实测左转 145° 后外线余量反向，回正稳定后释放）")
        first_junction = (track_control.FirstJunctionGuide()
                          if ref_tracker is not None else None)
        if first_junction is not None:
            print("  首弯后交叉区保护：开（实测 175° 后保持航向，稳定到达第二弯再释放）")
        two_bend_margin = (
            track_control.TwoBendOutsideMargin(
                margin_px=args.two_bend_margin,
                right_margin_px=args.second_bend_margin,
                left_mid_cap=0.80,
                left_complete_deg=160.0,
                right_mid_cap=0.65)
            if ref_tracker is not None and args.two_bend_margin > 0.0 else None)
        if two_bend_margin is not None:
            print("  前两弯外侧余量：第一/第二弯 %.0f/%.0f px，中段最多抵消 %.0f%%/%.0f%% 内侧转向；不反向"
                  % (two_bend_margin.margin_px, two_bend_margin.right_margin_px,
                     100.0 * two_bend_margin.left_mid_cap,
                     100.0 * two_bend_margin.right_mid_cap))
        reference_right_successes = 0
        reference_return_done = False
        # Absolute measured chassis heading at the third RIGHT completion.  The
        # unique return LEFT is legal only near this heading; visual evidence by
        # itself previously accepted a different junction near +/-180 degrees.
        reference_return_left_anchor = None
        third_left_margin = (
            track_control.LaterLeftOutsideMargin(margin_px=args.third_bend_margin)
            if ref_tracker is not None and args.third_bend_margin > 0.0 else None)
        if third_left_margin is not None:
            print("  第三处普通左弯：外侧余量 %.0f px，仅第二次右直角后启用"
                  % third_left_margin.margin_px)
        return_finish_guide = (
            track_control.ReturnFinishGuide(
                margin_px=args.return_bend_margin,
                finish_bias_px=args.finish_lane_bias)
            if ref_tracker is not None
            and (args.return_bend_margin > 0.0 or args.finish_lane_bias > 0.0) else None)
        if return_finish_guide is not None:
            print("  返程小右弯：恢复参考版，外侧余量 %.0f px；出弯后由 FinishFusion 独占终点段"
                  % return_finish_guide.margin_px)
        # ---- 现场终点：右车道两边界 + 真实里程 + 黑字近端/黄色终线停车 ----
        finish_params = config.FINISH_GUIDE
        finish = (finish_fusion.FinishFusion(finish_params)
                  if return_finish_guide is not None and not args.no_finish_stop
                  and args.drive and ep is not None and finish_params["enabled"] else None)
        odometry = finish_fusion.Odometry(finish_params) if finish is not None else None
        finish_owned = False         # 终点段是否已接管目标中心/限速
        finish_result = None
        if odometry is not None:
            try:
                # SDK 的订阅返回值不代表已经收到位置帧；请求成功与数据有效分开记录。
                ep.chassis.sub_position(cs=0, freq=10, callback=odometry.position)
                odom_subscribed = True
                print("  终点里程：底盘位置订阅已请求（cs=0, 10 Hz），等待真实位置帧")
            except Exception as exc:
                print("[终点] 底盘位置订阅失败：%s；进入终点段将保护停车" % exc)
        if finish is not None:
            print("  终点融合：右车道两边界居中，NORMAL→RETURN→PREPARE→SELECT→LOCK→STOP；"
                  "黑字仅提示减速，近处横向黄线连续确认后停车并持续零速")
        route_prev_t = time.time()
        pivot = track_control.PivotTurn(
            enabled=not args.no_pivot,
            target_deg=args.pivot_deg, z_rate=args.pivot_rate,
            head_threshold=args.pivot_head)
        lateral_turn = lateral_control.LateralTurn(
            enabled=(args.lateral_turns and not args.no_pivot and ref_tracker is not None),
            strafe_sign=args.strafe_sign, strafe_speed=args.lateral_speed,
            target_deg=args.pivot_deg, z_rate=args.pivot_rate)
        if lateral_turn.enabled:
            print("  第三处：先平行黄线，到上一轮 93%% 位置后再进约 3 cm，"
                  "随后锁定平行航向强制右移；下一条路至少 6 行中线才对中。第四处不变")
        if route_hint.enabled:
            print("  橙线路线：首次掉头按实际角度出弯，不进上方左 loop，沿中间直道到下方再转")
        if pivot.enabled:
            trigger = ("横墙方向" if ref_tracker is not None else
                       ("全程急弯预览" if args.pivot_anywhere else "橙线下方掉头后的急弯预览"))
            print("  直角云台先转：开（%s触发，目标 %.0f°，视觉确认后底盘对齐；--no-pivot 可关）"
                  % (trigger, args.pivot_deg))
        print("  弯道转向限幅：%.0f °/s（直道 %.0f；给 --bend-z-max 0 关闭）；外侧偏移 %.0f px"
              % (args.bend_z_max, args.z_max, args.outside_bias))
        cmd = ChassisCommand(ep.chassis if (ep is not None and args.drive) else None,
                             dry_run=not args.drive)
        if args.control_log:
            control_path = os.path.abspath(args.control_log)
            os.makedirs(os.path.dirname(control_path), exist_ok=True)
            control_fh = open(control_path, "w", encoding="utf-8", newline="")
            control_writer = csv.DictWriter(control_fh, fieldnames=[
                "t", "phase", "valid", "rows", "err", "head", "err_ctrl",
                "outside_bias", "route_bias", "route", "route_heading",
                "pivot", "pivot_deg", "corner", "near_wall",
                "second_right", "third_right", "right_successes", "return_done",
                "return_left", "return_left_anchor", "pivot_corner", "pivot_allow",
                "prefer_right", "ground_fresh", "return_guide", "return_heading",
                "black_line", "black_count", "black_near_y", "ground_yaw",
                "gimbal_pitch", "gimbal_pitch_target", "lateral", "lateral_advance",
                "lateral_shift", "lateral_progress", "front_angle", "front_width", "front_y_ratio",
                "finish_state", "odom_x", "odom_y", "odom_s", "odom_yaw",
                "odom_yaw_unwrapped", "odom_valid", "finish_progress",
                "finish_return_confirmed", "finish_reason", "odom_fault",
                "divider_confidence", "finish_normal_center", "finish_estimated_center",
                "finish_measured_center", "finish_target", "finish_terminal_near_y",
                "finish_terminal_approach", "manual", "x", "y", "z"])
            control_writer.writeheader()
            print("  控制日志 -> %s" % control_path)
            frame_event_path = os.path.splitext(control_path)[0] + "_frames.csv"
            frame_event_fh = open(frame_event_path, "w", encoding="utf-8", newline="")
            frame_event_writer = csv.writer(frame_event_fh)
            frame_event_writer.writerow(["t", "event", "detail"])
            frame_event_fh.flush()
            print("  图传事件日志 -> %s" % frame_event_path)

        def note_frame_event(kind, detail=""):
            """把被 continue 跳过的读帧异常/黑帧落盘，防止复盘时只剩时间空档。"""
            if frame_event_writer is None:
                return
            try:
                frame_event_writer.writerow(["%.3f" % time.time(), kind, str(detail)])
                frame_event_fh.flush()
            except Exception:
                pass

        # ---------- 手动遥控入口（电脑端 src\16_manual_ctl.py 连这里）----------
        # 只在真跑时打开：--no-drive / 回放根本不写底盘，开了反而误导。
        # 绑定失败（端口被占、--no-manual）时 man 为 None，行为与改造前完全一致。
        man = None
        if args.drive and ep is not None and not args.no_manual:
            mparams = {}
            if args.manual_port is not None:
                mparams["port"] = int(args.manual_port)
            man = manual_override.ManualOverride(enabled=True, params=mparams)
            if man.enabled:
                print("  手动遥控：开 —— 另开一个窗口跑  python src\\16_manual_ctl.py")
                print("            w/s 前进后退  a/d 转向  空格 停  R 交还  E 急停"
                      "（本窗口 `c` 也能交还/解急停）")
                print("            手动期间视觉/车道守卫/HUD/云台 yaw 锁定照常跑，"
                      "只有循迹那一路的底盘写入让位")

        def drive(x, z, timeout=0.3, force=False, y=0.0):
            """本文件唯一该调用的底盘写出口（取代原来散落的 cmd.set）。

            ESTOP > 手动 > PID 循迹：手动/急停期间，循迹侧的任何写入直接作废，
            真正的值由主循环开头的仲裁块统一下发。注意这里只作废"写底盘"这一下，
            tc.update / lane_guard / PID / gimbal_follow.step() 每帧照跑 ——
            所以云台循迹既不会因为手动开车而停，也不会被手动值覆盖
            （底盘 host2byte(3,6) 与云台 host2byte(4,0) 是两条独立通道）。
            """
            if man is not None and man.state != "track":
                return
            # 参考 FinishFusion：锁道后低速驶近，停车/故障状态锁存零速。
            if finish_owned:
                if finish_result["stop"]:
                    cmd.set(0.0, 0.0, timeout=0.5, force=True)
                    return
                x = min(x, finish_result["speed"])
                z = _clip(z, -finish_params["max_yaw_rate"], finish_params["max_yaw_rate"])
            cmd.set(x, z, timeout=timeout, force=force, y=y)

        # ---------- 循迹俯角：CLI > state\track_pitch.json（可关） > config ----------
        # 复位目标与这里同一个数：默认沿用记忆值（K 键存的那份），
        # 想每轮都回到 config 里的固定值就加 --forget-pitch。
        remember = bool(getattr(config, "GIMBAL_FOLLOW", {}).get("remember_pitch", True))
        if args.forget_pitch:
            remember = False
        base_pitch = config.MISSION.get("track_pitch_deg", -20.0)
        pitch_target = (float(args.pitch) if args.pitch is not None
                        else (load_pitch(base_pitch) if remember else float(base_pitch)))
        pitch_target = _clip(pitch_target, args.pitch_min, args.pitch_max)
        if ep is not None:
            print("  循迹俯角 pitch=%.0f°　（`,` 低头 / `.` 抬头 %.0f°，`k` 记住；范围 %.0f~%.0f）"
                  % (pitch_target, args.pitch_step, args.pitch_min, args.pitch_max))

        stream_recovery = (stream_decoder.StreamRecovery(
            getattr(config, "STREAM_RECOVERY", {}))
            if cam is not None and replay_cap is None else None)
        if stream_recovery is not None and stream_recovery.enabled:
            print("  图传自恢复：连续无帧 %.1fs 后后台重建；失败间隔 %.1fs 重试，主任务不强退"
                  % (stream_recovery.restart_after_s,
                     stream_recovery.retry_interval_s))

        def report_stream_events(events):
            """后台线程只发事件；打印与 CSV 写入统一留在主线程。"""
            for event in events:
                kind = event["kind"]
                note_frame_event(kind, json.dumps(event, ensure_ascii=False))
                if kind == "restart_started":
                    print("  [图传] 已连续 %.1fs 无有效帧：后台重建 %s 视频流"
                          "（第 %d 次），底盘保持零速。"
                          % (event["elapsed"], event["resolution"], event["attempt"]))
                elif kind == "restart_done":
                    print("  [图传] 第 %d 次视频流重建完成；等待连续有效帧，"
                          "保留原路线/终点状态。" % event["attempt"])
                    if event.get("stop_error"):
                        print("  [图传] 停止旧流时：%s；新流已启动。"
                              % event["stop_error"])
                elif kind == "restart_error":
                    print("  [图传] 第 %d 次重建失败：%s；保持零速并继续等待，"
                          "稍后自动重试。" % (event["attempt"], event["error"]))

        def read_frame():
            """统一取帧口：真机走图传，回放走本地视频。"""
            if man is not None:
                # 视觉流程里 br.run_once 会独占主循环最多 20 s：在这里顺手收一下
                # 遥控指令，急停/交还不会被那段流程挡住。（只收不写：那段时间底盘
                # 本来就停在 0，交给 SDK 的 0.5 s 超时自停兜底。）
                man.poll()
            if replay_cap is not None:
                ok, fr = replay_cap.read()
                if not ok:
                    print("  [回放] 视频到尾，退出。")
                    return None
                return fr
            if stream_recovery is not None and stream_recovery.busy:
                # SDK 停开期间不得从另一个线程同时 read；20 Hz 空转让下面继续
                # 强制写零速和刷新云台，避免 stop/join 阻塞主控数秒。
                time.sleep(0.05)
                return None
            # 图传等待不能长达 3 s：gimbal.drive_speed 是持续速度指令，
            # 阻塞期间最后一条 yaw 速度会一直执行（本轮实测 3.14 s 后偏到 -100°）。
            # 0.2 s 超时让下方异常分支及时再次调用 gf.step()。
            # newest 会清掉处理不过来时积压的旧帧，避免控制盯着数帧前的赛道；
            # pipeline 只适合离线顺序取帧，不适合实时遥控/循迹。
            # 打靶共用 720p 图传时，只有 06 的循迹帧缩回调参时的 640x360；
            # 08 仍直接调用 ep.camera.read_cv2_image 读取原始 720p，瞄准则不受影响。
            fr = cam.read_cv2_image(timeout=0.2, strategy="newest")
            if (shared_mission_stream and fr is not None
                    and fr.shape[:2] != (360, 640)):
                fr = cv2.resize(fr, (640, 360), interpolation=cv2.INTER_AREA)
            return fr

        def read_frame_safe():
            """read_frame 的保护版：图传断流抛异常时返回异常对象而不是崩掉。"""
            try:
                return read_frame()
            except Exception as e:
                return e

        def stream_wait_tick():
            """无有效帧时持续刹停底盘、刷新云台，并保留 q 退出入口。"""
            cmd.set(0.0, 0.0, timeout=0.5, force=True)
            if gf is not None:
                gf.step()
            try:
                return cv2.waitKey(1) & 0xFF
            except Exception:
                return 255

        # 云台俯角/跟随由 gimbal_follow.GimbalFollow 统一接管（见下方 gf），
        # 原来那个 pitch_hold() 闭包已并入它：俯角与 yaw 由同一处闭环，且带限流与发散保护。

        # 前五条黑线：停车抬头后直接复用 08_mission 的完整识别/瞄准/发射状态机。
        # --no-mission 退回抬头停留 2 秒；--no-fire 保留原版瞄准，但禁止发射。
        mission_on = bool(config.MISSION.get("enabled", True)) and not args.no_mission
        br = mission_bridge.MissionBridge(ep) if mission_on else None
        if br is not None:
            if ep is not None:
                br.attach_camera(cam, track_res=args.res)
            br.track_pitch = pitch_target
            if args.no_fire:
                br.p["fire_classes"] = []
            if args.recognize_only is not None:
                br.p["recognize_only_classes"] = list(args.recognize_only)
            br.recognize_only = br._normalize_recognize_only(
                br.p["recognize_only_classes"])
            policy = "全部识别类别均打" if br.p.get("fire_classes") in (None, "all") \
                else "优先打桥梁/装甲车/坦克，其他识别；按实际发射补足三次"
            print("  黑线视觉流程：08 原版识别/瞄准/发射 → %s → 云台回位" % policy)
            if args.no_fire:
                print("  --no-fire：保留原版识别和瞄准，禁止发射")
            if br.recognize_only:
                print("  现场选项：%s 只识别不打靶；配额不足时仍强制补打"
                      % "/".join(sorted(br.recognize_only)))
        else:
            print("  --no-mission：黑线只停车抬头 2 秒并恢复，不识别、不发射")
        line_params = dict(getattr(config, "BLACK_LINE_PAUSE", {}) or {})
        line_detector_params = dict(line_params.pop("detector", {}) or {})
        # 只有真实车辆且真跑时才让黑线状态机进入 MISSION；其余模式保留原行为。
        line_params["mission_mode"] = bool(br is not None and args.drive and ep is not None)
        line_pause = track_control.BlackLinePause(
            enabled=(bool(line_params.get("enabled", True))
                     and not args.no_line_pause),
            params=line_params)
        fire_quota = (mission_bridge.MissionFireQuota(
            max_visits=line_pause.p["max_visits"],
            required=config.MISSION.get("min_successful_fire_visits", 3))
            if br is not None else None)
        stop_det = (stop_line.StopLineDetector(line_detector_params)
                    if line_pause.enabled else None)
        mission_cooldown_until = 0.0   # 同一条黑线越过并稳定后，再留短暂冷却
        if line_pause.enabled:
            print("  前五条黑线：开（确认后限速 %.2f，近侧边 %.0f%% 停车；--no-line-pause 可关）"
                  % (line_pause.p["approach_speed"],
                     100.0 * line_pause.p["stop_near_y"]))

        # ---------- 云台跟随 + 启动复位（只在真跑时接管；--no-drive/回放一律不碰）----------
        # gf 已在 try 之前占位为 None（供 finally 兜底），这里只在真跑时赋值
        if args.drive and ep is not None:
            gpar = {"pitch_rate": float(args.pitch_speed)}
            if args.follow_sign is not None:
                gpar["follow_sign"] = float(args.follow_sign)
            if args.follow_gain is not None:
                gpar["follow_gain"] = float(args.follow_gain)
            if args.follow_max_rate is not None:
                gpar["follow_max_rate"] = float(args.follow_max_rate)
            if args.yaw_ff is not None:
                gpar["yaw_ff"] = float(args.yaw_ff)
            if args.yaw_kd is not None:
                gpar["yaw_kd"] = float(args.yaw_kd)
            if args.yaw_hold_rate is not None:
                gpar["yaw_hold_rate"] = float(args.yaw_hold_rate)
            if args.yaw_ff_latency is not None:
                gpar["yaw_ff_latency"] = float(args.yaw_ff_latency)
            if args.chassis_hz:
                gpar["chassis_hz"] = float(args.chassis_hz)
            if args.no_yaw_ff:
                gpar["yaw_ff"] = 0.0
            gf = gimbal_follow.GimbalFollow(ep, gpar)
            # mission_bridge 已经订过 sub_angle：复用它那份数据，避免同一 subject
            # 被重复订阅把对方的回调顶掉（SDK 对同一 uid 只挂一份）。
            gf.attach(br._ang if br is not None else None)
            # 底盘角速度前馈的备用信号源：订阅不通时用"下发给底盘的 z"
            gf.attach_cmd_source(cmd)
            # 仅返程 LEFT 后 CURVE 阶段允许条件式指令兜底和大误差回正。
            gf.attach_curve_guide(return_finish_guide)
            gf.set_pitch(pitch_target)
            if args.follow:
                gf.p["follow"] = True      # 上一版的激进跟随
            if args.no_follow:
                gf.p["follow"] = False
                gf.p["yaw_hold_rate"] = 0.0   # 连低速回正也关掉：只做俯角闭环
                gf.p["yaw_ff"] = 0.0          # 前馈也一并关掉，彻底不碰 yaw
            if args.no_reset:
                gf.p["reset_on_start"] = False
            print("  云台 yaw：%s（目标 %+.0f° 车头正前；前馈 ×%.1f%s，反馈 %.1f，上限 %.0f °/s；"
                  "%s 键切换）"
                  % ("跟随" if gf.p["follow"] else "锁定", gf.yaw_target,
                     float(gf.p.get("yaw_ff", 0.0)),
                     "（已关）" if not float(gf.p.get("yaw_ff", 0.0)) else "",
                     float(gf.p["yaw_hold_gain"]), float(gf.p["yaw_hold_rate"]), "g"))
            if float(gf.p.get("yaw_ff", 0.0)) and not gf._ch.get("got"):
                gf.say("  [云台] 底盘姿态订阅暂无数据：前馈改用底盘转向指令兜底（本机订阅实测超时，正常）")
            if args.yaw_log:               # 现场探针：把 yaw 波形记下来
                gf.set_log(args.yaw_log)
            if not gf.reset():
                # 镜头没回到车头正前方就不能用这套视觉误差开跑。
                print("[x] 云台未能复位到车头正前方，本轮不启动底盘；请重新运行。")
                return 5

        # 模型服务在车辆尚未开跑时就绪检查，避免到第一条黑线才等待模型加载。
        if br is not None and args.drive and ep is not None:
            try:
                br.prepare()
            except Exception as e:
                print("[x] 靶纸识别服务未能启动：%r" % (e,))
                print("    本轮不开跑；请检查 .venv-yolo、models/target6.pt 和推理服务。")
                return 6

        # MissionBridge 在停车阶段占用主循环时，仍能响应 q、手动和急停。
        # 中止回调只改变任务流程；底盘已在进入 MISSION 前被强制写零。
        mission_control = {"quit": False}

        def mission_should_abort():
            if man is not None:
                man.poll()
                if man.state != "track":
                    return True
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                mission_control["quit"] = True
                return True
            return False

        # ---------- ② 空跑 / ③ 真跑 ----------
        phase = "WAIT" if args.drive else "RUN"
        t_begin = time.time()
        t_run = None
        prev_t = time.time()
        warm = 0
        hold = 0                       # 连续丢线帧数（沿用 v3 变量名）
        resume_ok = 0                  # HOLD 之后连续有效帧数
        t_hold = None                  # 进入 HOLD 的时刻
        z_cmd = 0.0
        first_bend_z_prev = 0.0
        speed_cmd = args.x
        pid_integrate = False           # CONFIRM 之前不积分
        vw = None
        first_shape = None
        dump_done = False
        last_sdk_check = 0.0
        sdk_fails = 0                # 连续失败 3 次（3 秒）才判 SDK 死亡，避免瞬时抖动误停
        warm_nag = -1                # 热身等待期每 10 s 提醒一次（--warmup-timeout 0 时）
        gui_rebuilt = 0              # 显示窗口被 X 关掉后的重建次数（最多 3 次）
        live_t0 = 0.0                # --live-frame 上次落盘时刻
        previous_finish_reason = None  # 终点停车原因只在变化时打印

        if args.drive:
            print(f"\n  {args.countdown:.0f} 秒倒计时（期间持续读帧）…")
        else:
            print("\n  空跑模式：只打印偏差与算出的 z，车不动。按 q 退出。\n")

        while True:
            # ---- ① 手动遥控仲裁：放在最前面，后面任何分支都不会漏掉遥控指令 ----
            # ESTOP > 手动 > 循迹。手动生效时只改"这一帧谁写底盘"，
            # 下面的 tc.update / lane_guard / 相位机 / gimbal_follow.step() 全照跑。
            y_cmd = 0.0           # 普通循迹/手动/急停都不得继承上一帧横移
            d = man.poll() if man is not None else None
            manual_now = bool(d and d["active"])
            estop_now = bool(d and d["estop"])
            if d is not None:
                if d["just_entered"]:
                    # 交出手动权时把循迹状态清干净，免带旧积分/旧丢线计数回来
                    pid.reset()
                    pid_integrate = False
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    if stop_det is not None:
                        stop_det.reset()
                    print("\n  [手动] 底盘已接管：x=%+.2f m/s z=%+.0f °/s；"
                          "视觉/云台循迹不受影响。" % (d["x"], d["z"]))
                if d["just_released"]:
                    # 刚放手不立刻触发黑线打靶（否则一交还就被流程抓走）
                    mission_cooldown_until = max(
                        mission_cooldown_until,
                        time.time() + float(man.p["mission_after_release_s"]))
                    if t_run is not None:
                        t_run += d["held_s"]     # 手动期间不消耗 --duration 额度
                if estop_now:
                    cmd.set(0.0, 0.0, timeout=0.5, force=True)   # 每帧强制 0 速
                elif manual_now:
                    cmd.set(d["x"], d["z"], timeout=0.3)

            if stream_recovery is not None:
                report_stream_events(stream_recovery.poll())
            frame = read_frame_safe()
            if frame is None and replay_cap is not None:
                note_frame_event("read_none", "回放视频结束")
                break
            frame_error = frame if isinstance(frame, Exception) else None
            frame_mean = (-1.0 if frame_error is not None or frame is None
                          else float(frame.mean()))
            if frame_error is not None or frame is None or frame_mean < 8.0:
                fault_now = time.time()
                if frame_fault_since is None:
                    frame_fault_since = fault_now
                    frame_resume_ok = 0
                    frame_pid_integrate = pid_integrate
                    pid_integrate = False
                    pid.reset()
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    if stop_det is not None:
                        stop_det.reset()
                    note_frame_event("wait_started", " chassis zero; wait for stable frames")
                    print("\n[图传] 无有效图像：底盘停车等待，不退出本轮；"
                          "连续 %d 个有效帧后自动继续（q 退出）。"
                          % max(1, args.stream_resume_frames))
                frame_fault_streak += 1
                frame_resume_ok = 0
                if frame_error is not None:
                    note_frame_event("read_error", repr(frame_error))
                    if frame_fault_streak == 1 or frame_fault_streak % 20 == 0:
                        print("  [图传] 连续第 %d 次读帧异常：%r；已等待 %.1fs"
                              % (frame_fault_streak, frame_error,
                                 fault_now - frame_fault_since))
                elif frame is None:
                    note_frame_event("read_none", "真机图传返回 None")
                    if frame_fault_streak == 1 or frame_fault_streak % 20 == 0:
                        print("  [图传] 连续第 %d 次返回 None；已等待 %.1fs"
                              % (frame_fault_streak, fault_now - frame_fault_since))
                else:
                    note_frame_event("black_frame", "mean=%.3f" % frame_mean)
                    if frame_fault_streak == 1 or frame_fault_streak % 20 == 0:
                        print("  [图传] 连续第 %d 个坏帧：均值 %.2f；已等待 %.1fs"
                              % (frame_fault_streak, frame_mean,
                                 fault_now - frame_fault_since))
                # 等待不限时，但持续故障会后台停开 SDK 视频流；不重置任务状态。
                if stream_recovery is not None:
                    report_stream_events(stream_recovery.tick(
                        cam, args.res, frame_fault_since, now=fault_now))
                # 每一轮都重写零速，绝不让最后一条运动指令续跑。
                if stream_recovery is not None:
                    report_stream_events(stream_recovery.poll())
                if stream_wait_tick() == ord("q"):
                    print("\n[手动] 图传等待期间 q 退出。")
                    break
                continue
            if frame_fault_since is not None:
                # 单个孤立好帧不足以恢复运动；中途再坏会重新累计有效帧。
                frame_resume_ok += 1
                frame_fault_streak = 0
                if frame_resume_ok < max(1, args.stream_resume_frames):
                    if stream_wait_tick() == ord("q"):
                        print("\n[手动] 图传恢复确认期间 q 退出。")
                        break
                    continue
                recovered_now = time.time()
                wait_elapsed = max(0.0, recovered_now - frame_fault_since)
                note_frame_event("recovered", "stable_frames=%d elapsed=%.3f"
                                 % (frame_resume_ok, wait_elapsed))
                print("[图传] 连续 %d 个有效帧，等待 %.1fs 后继续任务。"
                      % (frame_resume_ok, wait_elapsed))
                # 断流不消耗倒计时、热身或 RUN 时长；所有 dt 从恢复点重新开始。
                t_begin += wait_elapsed
                if t_run is not None:
                    t_run += wait_elapsed
                frame_fault_since = None
                frame_fault_streak = 0
                frame_resume_ok = 0
                route_prev_t = recovered_now
                prev_t = recovered_now
                pid.reset()
                pid_integrate = frame_pid_integrate
                hold = 0
                t_hold = None
                resume_ok = 0
                if stop_det is not None:
                    stop_det.reset()
            if first_shape is None:
                first_shape = frame.shape
                print("  画面尺寸: %dx%d" % (frame.shape[1], frame.shape[0]))
                if not args.no_auto_scale:
                    s = autoscale_vision(p, frame.shape[1])
                    if s:
                        print("  像素参数已按宽度 ×%.2f 缩放：ref_x=%d gap_min=%d "
                              "bridge_gap=%d max_step=%d"
                              % (s, int(p["ref_x"]), int(p["gap_min"]),
                                 int(p["bridge_gap"]), int(p["max_step"])))
                if args.record:
                    vw = cv2.VideoWriter(config.CLIP_RUN, cv2.VideoWriter_fourcc(*"MJPG"),
                                         20.0, (frame.shape[1], frame.shape[0]))
                    print("  录像中 -> %s" % config.CLIP_RUN)
            if vw is not None:
                vw.write(frame)

            # 不在主循环调用 get_version()/sdk_alive()：它是同步 RPC，0x4f
            # 超时已多次造成 3 秒级停顿。启动前已有连接探测；运行中由底盘
            # timeout 自停、云台姿态新鲜度和丢线停车共同兜底。

            hsvdbg.poll(now=time.time())        # 读滑条 → 改 tc.p（本帧就用新值）
            tc.update(frame)
            # ---- 车道守卫复核（蓝区否决 + 车道宽先验 + 单边镜像）----
            # 采纳时直接把守卫的中心写回 tc：这样窗口里看到的红点、HUD 的 err、
            # PID 用的误差是同一个数，不会再出现「调参窗口对、上车就偏」。
            guard_lost = False
            g = None
            if guard is not None:
                g = guard.update(frame, tc)
                tc.guard = g
                if g["valid"]:
                    tc.center = g["center"]
                    tc.held = False
                elif g["veto_all"]:
                    guard_lost = True       # 整帧候选全是场外蓝区 -> 按丢线处理
            elif ref_tracker is not None:
                # 只有成功完成返程 LEFT、出完小右弯并进入 FINISH 后，才在
                # 起点/终点分岔按完整车道中心选右路；其它赛段仍选最宽车道。
                # FinishFusion 也使用这一右车道两边界，不再关闭选择器后另猜总路宽中心。
                ref_tracker.prefer_right = bool(
                    reference_return_done and return_finish_guide is not None
                    and return_finish_guide.stage == "FINISH")
                if line_pause.controls_pitch:
                    # 黑线 LIFT/HOLD/RESTORE 底盘恒停，只等实测俯角。
                    # 靶纸/仰视画面不是车道，不能污染参考巡线的历史中心。
                    g = ref_tracker.hold_for_gimbal(tc)
                else:
                    g = ref_tracker.update(frame, tc)
                tc.guard = g
                if g["valid"]:
                    tc.center = g["center"]
                    tc.held = False
                elif g["veto_all"]:
                    guard_lost = True
            # 守卫启用时 rows 必须记录实际参与 PID 的守卫行数；旧逻辑误记
            # tc.rows_used，会出现 guard 已有效、日志却显示 rows=0 的矛盾。
            n_rows = g["n_rows"] if g is not None else len(tc.rows_used)
            n_mask_px = (int(cv2.countNonZero(tc.mask))
                         if getattr(tc, "mask", None) is not None else 0)
            valid = (tc.center is not None) and not tc.held and not guard_lost
            # 640 等效像素：360p 本身就是 640 宽，默认行为与 v3 逐位一致
            err_norm = float(tc.err) * 640.0 / float(frame.shape[1]) if tc.err is not None else None
            if valid and abs(err_norm) > args.err_max:
                # 普通循线仍按 ±err_max 否决跳变，只有三类已确认机动可放宽：
                # 1) 第三次 RIGHT 后的返程 LEFT ALIGN 实测新车道正向偏移；
                # 2) 第二/第三次 RIGHT 的真实横墙已成立，但近处中心达到 ±520 px；
                # 3) 已确认的第三处 SHIFT 横移中，横墙证据消失但车道仍有效。
                return_left_wide = track_control.return_left_wide_error_allowed(
                    reference_right_successes, reference_return_done,
                    pivot.stage, pivot.direction, g, err_norm,
                    ordinary_max=args.err_max)
                mapped_right_wide = track_control.mapped_right_wide_error_allowed(
                    reference_right_successes, reference_return_done, g, err_norm,
                    ordinary_max=args.err_max)
                third_lateral_wide = track_control.third_lateral_wide_error_allowed(
                    lateral_turn.stage, lateral_turn.corner_number, g, err_norm,
                    ordinary_max=args.err_max)
                if not (return_left_wide or mapped_right_wide or third_lateral_wide):
                    valid = False

            # 明显近处误差优先；已基本居中时保留远处弯道预览，避免直角前
            # 因 ±几像素的反向误差把 head 清零而继续直行。
            g_valid = bool(g is not None and g["valid"])
            err_ctrl = track_control.blend_error(
                err_norm,
                head_px=(g["head_px"] if g_valid else 0.0),
                curv_px=(g["curv_px"] if g_valid else 0.0),
                head_gain=args.head_gain, curv_gain=args.curv_gain)
            now_route = time.time()
            route_dt = max(0.0, now_route - route_prev_t)
            route_prev_t = now_route
            g_head = g["head_px"] if g_valid else 0.0
            # outside_bias 列同时记录几何外边线加权和旧的固定像素偏置；
            # 前者已含在 err_norm 里，这里只用于复盘，不能再重复加进控制误差。
            out_bias = float(g.get("outside_shift", 0.0)) if g_valid else 0.0
            route_bias = 0.0
            # 路线阶段和外侧余量必须看底盘，不看云台的地面角度。
            # 直角探视/回正时摄像头会相对车身转动；把 gf.ground_yaw 当车头
            # 会让 ReturnFinishGuide 在车仍停着时累计出虚假的路程角度。
            current_ground = (gf.chassis_yaw
                              if gf is not None and gf.chassis_fresh else None)
            exit_active = False
            near_err = err_norm
            if phase == "RUN" and not manual_now:
                exit_assist.step(route_dt, current_ground, g_head, valid)
                if exit_assist.just_entered:
                    # 控制误差定义在出弯边界处改变，旧 D 项不能跟过来反打一掌。
                    pid.reset()
                exit_active = exit_assist.active
            if exit_active and valid and err_ctrl is not None:
                # 掉头后内侧线已换到右侧：把旧加权还原，再把同大小余量放到左侧。
                # 远处岔道的 head 只用于状态释放，不再参与这一段的转向。
                near_err = track_control.hairpin_exit_error(err_norm, out_bias)
                err_ctrl = track_control.blend_error(near_err, head_gain=0.0)
                out_bias = -abs(out_bias)
            elif valid and not manual_now and err_ctrl is not None:
                err_ctrl, fixed_out_bias = track_control.apply_outside_bias(
                    err_ctrl, g_head, max_px=args.outside_bias)
                out_bias += fixed_out_bias
            if phase == "RUN" and valid and not manual_now and err_ctrl is not None:
                route_bias = route_hint.step(
                    z_cmd, route_dt, g_head, active=True, ground_yaw=current_ground)
                if route_hint.stage == "CROSS_WAIT":
                    # 首弯后靠蓝岛一侧压线：出弯段目标向墙侧移动，而非继续切内线。
                    route_bias += route_hint.center_offset
                if route_hint.hold_straight:
                    # 路口里的“中心”会指向右侧岔道，不能再用它转向。
                    # 最终 z 在 PID 后由实际地面朝向闭环覆盖；无角度反馈时保持 0。
                    route_bias = -err_ctrl
                err_ctrl += route_bias

            first_junction_hold = False
            if first_junction is not None and phase == "RUN" and not manual_now:
                first_junction.step(
                    route_dt, current_ground, err_norm if valid else None,
                    near_rows=n_rows, speed=speed_cmd)
                if first_junction.just_entered or first_junction.just_released:
                    # The fork deliberately changes the control law; stale D must
                    # not turn a +148 -> -70 px vision jump into a reverse command.
                    pid.reset()
                first_junction_hold = first_junction.hold_straight
                if first_junction_hold and valid and err_ctrl is not None:
                    # PID gets zero lateral error here.  The final steering law
                    # below uses measured heading plus weak bounded lane centering.
                    route_bias = -err_ctrl
                    err_ctrl = 0.0

            bend_bias = 0.0
            if two_bend_margin is not None and phase == "RUN" and not manual_now:
                # Advance measured angle during the crossing, but do not apply the
                # second-bend margin until FirstJunctionGuide has released it.
                bend_bias = two_bend_margin.step(
                    current_ground,
                    err_ctrl if valid and not first_junction_hold else None)
                if valid and not first_junction_hold and err_ctrl is not None:
                    err_ctrl += bend_bias
                else:
                    bend_bias = 0.0
            out_bias += bend_bias
            third_bias = 0.0
            if (third_left_margin is not None and reference_right_successes == 2
                    and not reference_return_done and phase == "RUN" and not manual_now
                    and pivot.stage in ("IDLE", "RECOVER")):
                third_left_margin.arm(current_ground)
                third_bias = third_left_margin.step(
                    current_ground, err_ctrl if valid else None)
                if valid and err_ctrl is not None:
                    err_ctrl += third_bias
                else:
                    third_bias = 0.0
            out_bias += third_bias
            return_bias = 0.0
            if (return_finish_guide is not None and reference_return_done
                    and (finish is None or finish.anchor is None)
                    and phase == "RUN" and not manual_now
                    and pivot.stage in ("IDLE", "RECOVER")):
                # If attitude was briefly stale at the LEFT release pulse, arm on
                # the first later fresh sample instead of leaving the guide WAITing.
                return_finish_guide.arm(current_ground)
                return_bias = return_finish_guide.step(
                    route_dt, current_ground, err_ctrl if valid else None,
                    near_rows=n_rows,
                    corner_dir=(g.get("corner_dir") if g_valid else None))
                if finish is not None and return_finish_guide.stage == "FINISH":
                    return_bias = 0.0      # 出弯后由终点融合选道独占目标中心
                if valid and err_ctrl is not None:
                    err_ctrl += return_bias
                else:
                    return_bias = 0.0
            out_bias += return_bias

            # ---- 终点判断：出弯后按实测里程限定搜索 → 右车道两边界确认子道 → 锁道 → 终线停车 ----
            finish_owned = False
            finish_result = None
            now_finish = time.monotonic()
            odom_sample = (odometry.snapshot(current_ground, now_finish)
                           if odometry is not None else None)
            finish_normal_center = tc.center
            if finish is not None:
                if (phase == "RUN" and not manual_now and not estop_now and not line_pause.active
                        and pivot.stage in ("IDLE", "RECOVER")):
                    # 外边界用左右两条线的多行中位数，避免单行抖动把搜索窗口带偏。
                    outer = tuple(
                        float(np.median([x for x, _ in points])) if len(points) >= 4 else None
                        for points in ((g or {}).get("left_pts", []),
                                       (g or {}).get("right_pts", [])))
                    mask = tc.mask_raw
                    if mask is None:
                        mask = vt.build_mask(frame, p)
                    blue = tc.blue if tc.blue is not None else vt.build_blue_mask(frame, p)
                    ref = float(p.get("ref_x", frame.shape[1] / 2))
                    finish_result = finish.step(reference_return_done,
                                                return_finish_guide.stage == "FINISH",
                                                odom_sample, mask, blue, outer, ref, now_finish,
                                                frame=frame)
                    finish_owned = finish_result["speed"] is not None or finish_result["stop"]
                    reason = finish_result["reason"]
                    if reason is not None and reason != previous_finish_reason:
                        print("[终点] %s：%s，等待/停车。" % (finish.state, reason))
                        note_frame_event("finish_stop", "%s %s" % (finish.state, reason))
                    previous_finish_reason = reason
                    if finish_owned and finish_result["target"] is not None:
                        err_ctrl = (finish_result["target"] - ref) * 640.0 / frame.shape[1]
                        valid = True       # 锁道后使用终点子道的视觉有效性

            # 独立黑线流程：只在直角 IDLE 时收集新证据；直角 SCAN/ALIGN/TURN/
            # RECOVER 全程不触发。APPROACH/CLEAR 允许限幅循迹，其余阶段恒零速。
            sd = None
            line_action = {"stop": False, "speed_limit": None,
                           "pitch_target": None, "hold_remaining": 0.0}
            line_suspended = bool(manual_now or estop_now or phase != "RUN")
            if line_pause.enabled and gf is not None and not finish_owned:
                if (not line_suspended
                        and (not line_pause.done or line_pause.stage == "CLEAR")
                        and pivot.stage == "IDLE" and not lateral_turn.active
                        and line_pause.stage in ("IDLE", "APPROACH", "CLEAR")
                        and (line_pause.stage != "IDLE"
                             or time.time() >= mission_cooldown_until)):
                    sd = stop_det.feed(frame)
                    if sd.get("hit"):
                        sd["near_y"] = ((float(sd["y"]) + float(sd["h"]) / 2.0)
                                        / float(frame.shape[0]))
                line_action = line_pause.step(
                    route_dt, sd, lane_valid=valid,
                    pitch=gf.pitch,
                    # pitch/ground_yaw 来自同一 sub_angle 样本与时间戳。
                    pitch_fresh=gf.ground_fresh,
                    current_pitch=pitch_target,
                    pivot_idle=(pivot.stage == "IDLE" and not lateral_turn.active),
                    suspended=line_suspended)
                if line_action.get("fault"):
                    # FAULT 不是到位成功：不发新俯角、不进入识别/循迹，只停车收尾。
                    drive(0.0, 0.0, timeout=0.5, force=True)
                    print("\n[黑线] 云台等待故障，结束本轮：%s" % line_action["fault"])
                    break
                if line_action["pitch_target"] is not None:
                    gf.set_pitch(line_action["pitch_target"])
                if line_pause.just_mission_started:
                    # LIFT 已用实测角度确认到 0°；此处才允许 MissionBridge 接管云台。
                    # 底盘先强制写零，识别、瞄准、发射和中止期间都不能恢复循迹速度。
                    drive(0.0, 0.0, timeout=0.5, force=True)
                    br.track_pitch = pitch_target
                    gf.pause("黑线识别打靶，MissionBridge 接管云台")
                    result = {"cls": None, "fired": 0, "error": None}
                    quota_plan = fire_quota.plan() if fire_quota is not None else None
                    force_fire = bool(quota_plan and quota_plan["force_fire"]
                                      and not args.no_fire)
                    if quota_plan is not None:
                        print("  [打靶配额] 第 %d/5 次前：已成功 %d 处，还需 %d 处，"
                              "剩余 %d 次；本次%s" %
                              (quota_plan["visit"], quota_plan["successful"],
                               quota_plan["needed"], quota_plan["remaining"],
                               "任何合法类别都要补打" if force_fire else "优先只打三类"))
                    try:
                        result = br.run_once(
                            read_frame, observe_only=(not args.drive),
                            should_abort=mission_should_abort,
                            on_quit=lambda: mission_control.__setitem__("quit", True),
                            force_fire=force_fire)
                    except Exception as e:
                        result["error"] = repr(e)
                        print("  [打靶][!] 主流程接管异常：%r" % (e,))
                        try:
                            br.restore()
                        except Exception:
                            pass
                    finally:
                        line_pause.finish_mission()
                        line_action = line_pause.step(
                            0.0, None, lane_valid=valid,
                            pitch=gf.pitch, pitch_fresh=gf.ground_fresh,
                            current_pitch=pitch_target,
                            pivot_idle=(pivot.stage == "IDLE" and not lateral_turn.active),
                            suspended=line_suspended)
                        gf.set_pitch(pitch_target)
                        gf.set_yaw(0.0)
                        gf.resume("黑线识别打靶结束，回循迹")
                        # run_once 是同步阻塞的；下一帧 route_dt 只能从回位开始计算，
                        # 否则整段识别/打靶耗时会一次性计入 RESTORE 故障预算。
                        route_prev_t = time.time()
                        prev_t = route_prev_t
                    if fire_quota is not None:
                        fire_quota.record(result)
                        result["quota_successful"] = fire_quota.successful
                        next_plan = fire_quota.plan()
                        result["quota_needed_next"] = next_plan["needed"]
                        if (line_pause.visits >= line_pause.p["max_visits"]
                                and fire_quota.successful < fire_quota.required):
                            print("  [打靶配额][!] 五次已结束，实际仅 %d/%d 处发射成功；"
                                  "识别失败或零发不能算作完成。"
                                  % (fire_quota.successful, fire_quota.required))
                    recognition_log = append_recognition_log(
                        config.STATE_DIR, line_pause.visits, result,
                        line_pause.p["max_visits"], route={
                            "right_successes": int(reference_right_successes),
                            "return_done": bool(reference_return_done),
                            "return_guide": (return_finish_guide.stage
                                              if return_finish_guide is not None else "off"),
                        })
                    print("  [识别记录] " + format_recognition_record(
                        line_pause.visits, result, line_pause.p["max_visits"]))
                    if recognition_log:
                        print("  [识别记录] 详细日志 -> %s" % recognition_log)
                    result_summary = {k: v for k, v in result.items()
                                      if k != "recognition_trace"}
                    print("  [黑线] 视觉流程结果：%s" % result_summary)
                    if mission_control["quit"]:
                        print("\n[手动] q 退出，停止后续循迹。")
                        break
                if line_pause.just_stopped:
                    pid.reset()
                    z_cmd = 0.0
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                if line_pause.just_finished or line_pause.just_aborted:
                    stop_det.reset()
                    mission_cooldown_until = (
                        time.time() + float(line_params.get("release_cooldown_s", 1.0)))
                    pid.reset()
                    pid_integrate = True
                    prev_t = time.time()
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                if line_pause.active and not line_suspended and t_run is not None:
                    # 黑线动作不占正常循迹时长；手动段仍由原 held_s 单独补偿。
                    t_run += route_dt
            if lateral_turn.active and not manual_now and not estop_now and t_run is not None:
                t_run += route_dt

            pivot_corner = None
            second_right_approach = False
            third_right_approach = False
            return_left_approach = False
            pivot_allow = args.pivot_anywhere or route_hint.stage == "ROUTE"
            if ref_tracker is not None:
                pivot_corner = track_control.reference_pivot_direction(
                    g.get("corner_dir") if g is not None else None)
                second_right_approach = track_control.second_right_candidate(
                    reference_right_successes, reference_return_done, g)
                third_right_approach = track_control.third_right_candidate(
                    reference_right_successes, reference_return_done, g)
                mapped_right_approach = second_right_approach or third_right_approach
                if (mapped_right_approach
                        and not (lateral_turn.enabled and reference_right_successes == 2)):
                    # First/second RIGHT retain the proven pivot.  The new third
                    # lateral maneuver waits for roughly half-image wall evidence.
                    pivot_corner = "RIGHT"
                return_left_heading = False
                visual_return_left = False
                if reference_right_successes >= 3:
                    if (reference_return_left_anchor is None
                            and not reference_return_done and current_ground is not None):
                        # Normally recorded on the third RIGHT release pulse.  If
                        # attitude was stale there, arm once on the next fresh sample.
                        reference_return_left_anchor = float(current_ground)
                        print("  [路线] 返程 LEFT 航向锚点：%.1f°（允许偏差 ±35°）"
                              % reference_return_left_anchor)
                    pivot_corner = None
                    return_left_heading = track_control.return_left_heading_ok(
                        current_ground, reference_return_left_anchor,
                        tolerance_deg=35.0)
                    # 旧趟正确候选为 +50 px，2026-12-05 12:01 这趟在相同
                    # 路线/航向只有连续 +26/+24、随后 +36/+34/+28/+26 px。
                    # 仅在第三 RIGHT 出口航向 ±35° 内把视觉门槛降到 20；
                    # 晚期错误路口仍用原 45 px 且被航向保护否决。
                    visual_return_left = track_control.return_left_candidate(
                        reference_right_successes, reference_return_done,
                        valid, err_norm, n_rows,
                        threshold=(20.0 if return_left_heading else 45.0))
                    return_left_approach = bool(
                        visual_return_left and return_left_heading)
                    if visual_return_left and not lateral_turn.enabled:
                        pivot_corner = "LEFT"
                pivot_allow = (not reference_return_done and not first_junction_hold
                               and not lateral_turn.active
                               and not (lateral_turn.enabled
                                        and reference_right_successes >= 2)
                               and (reference_right_successes < 3 or return_left_approach))
            # 两类已确认直角可抢占尚未停车的 APPROACH；停车/抬头/打靶/回位/
            # 越过阶段绝不取消。LEFT 仅限第三次 RIGHT 后路线+航向+视觉同时成立。
            right_preempts_black = bool(
                line_pause.stage == "APPROACH" and pivot_corner == "RIGHT"
                and valid and (n_rows <= 9 or second_right_approach
                               or third_right_approach))
            return_left_preempts_black = bool(
                line_pause.stage == "APPROACH" and return_left_approach
                and ref_tracker is not None and reference_right_successes >= 3
                and not reference_return_done)
            pivot_preempts_black = right_preempts_black or return_left_preempts_black
            pivot_allow = pivot_allow and (not line_pause.blocks_pivot
                                           or pivot_preempts_black)

            if (phase != "RUN" or manual_now or estop_now) and lateral_turn.active:
                lateral_turn.cancel()
            lateral_trigger = False
            front_line = None
            if (lateral_turn.enabled
                    and (lateral_turn.active or third_right_approach or return_left_approach)):
                # 只在横移候选/动作期间增加这次 Hough 测量，普通循迹零额外开销。
                front_mask = getattr(tc, "mask_raw", None)
                if front_mask is None:
                    front_mask = tc.mask
                front_line = lateral_control.measure_front_line(front_mask)
            if (lateral_turn.enabled and ref_tracker is not None
                    and phase == "RUN" and not manual_now and not estop_now
                    and not reference_return_done and pivot.stage == "IDLE"
                    and (not line_pause.blocks_pivot or line_pause.stage == "APPROACH")):
                if reference_right_successes == 2:
                    # 640px 等效横墙 >=240px：接近“黄线只占约半幅”再停车横移。
                    lateral_trigger = bool(third_right_approach and g is not None
                                           and float(g.get("near_wall_px", 0.0)) >= 240.0)
                elif reference_right_successes == 3:
                    # 第二处沿用已实跑验证的路口、路线次数与航向共同证据。
                    lateral_trigger = return_left_approach
            lateral_pitch_restored = bool(
                gf is None or (gf.ready and abs(gf.pitch - pitch_target) <= 2.0))
            lateral_previous_stage = lateral_turn.stage
            lateral_cmd = lateral_turn.step(
                route_dt, lateral_trigger, valid, err_norm, n_rows,
                (g.get("near_wall_px", 0.0) if g is not None else 0.0),
                current_ground, (gf.ground_fresh if gf is not None else False),
                (gf.yaw if gf is not None else None),
                corner_number=reference_right_successes + 1,
                front_line=front_line, pitch_restored=lateral_pitch_restored)
            if (ref_tracker is not None and lateral_turn.corner_number == 3
                    and lateral_previous_stage != "SHIFT"
                    and lateral_turn.stage == "SHIFT"):
                # 横移换到的是另一条车道。旧车道中心可能已在图外，若继续带着它，
                # 40% 跳变保护会把所有新观测都拒绝，整段只剩冻结误差和强制右移。
                # 只在第三处 APPROACH -> SHIFT 时重建历史；空帧会保持待接收状态，
                # 下一帧真实中心直接成为新基准，普通循迹和第四处保护均不改变。
                ref_tracker.reset()
                print("  [横移直角] 已进入新车道横移：清除旧车道中心历史，"
                      "下一帧重新采用实测中心")
            if gf is not None and not line_pause.controls_pitch:
                # 静止实测云台在 -20° 已达下限；不再向第三处发送无效的低角度目标。
                # 保持原循迹俯角，避免永远等待一个物理上到不了的 -25°。
                gf.set_pitch(pitch_target)
            if lateral_turn.just_started:
                if line_pause.cancel_approach(corner="RIGHT"):
                    stop_det.reset()
                pid.reset()
            if lateral_turn.release_pulse and not lateral_turn.failed:
                reference_right_successes += 1
                if reference_right_successes == 3:
                    # 新横移保持原车头方向，已经替代旧第三 RIGHT + 返程 LEFT
                    # 两次直角换道，不是只替代其中一半。旧趟 09:46 从第二次
                    # RIGHT 到返程 LEFT 完成实测 -88.16°；新趟 22:13 从第二次
                    # RIGHT 到横移完成实测 -82.02°，出口方向仅差 6.14°。
                    # 后续右大弯正是旧版 ReturnFinishGuide.CURVE：必须在这里
                    # 同时启用 40 px 外侧余量和出弯后的终点侧选道，不能继续
                    # 等一个已经被新横移替代的第四处路口。
                    reference_return_left_anchor = None
                    reference_return_done = True
                    if return_finish_guide is not None:
                        return_finish_guide.arm(current_ground)
                    print("  [路线] 第 3 处横移已完成原第三/第四直角换道；"
                          "保持车头方向，进入旧版返程曲线、末弯余量与终点选路")
                else:
                    # 保留旧顺序的第四处实现，供原有路线/独立状态机回归使用；
                    # 新第三处直接接回时不会再进入这个分支。
                    reference_return_done = True
                    if return_finish_guide is not None:
                        return_finish_guide.arm(current_ground)
                    print("  [路线] 第 4 处横移直角完成，进入旧版返程/终点控制")
                if ref_tracker is not None:
                    ref_tracker.reset()
                pid.reset()
                prev_t = time.time()
                hold = 0
                t_hold = None
                resume_ok = 0

            pivot_cmd = None
            if phase == "RUN" and not manual_now and not estop_now:
                pivot_previous_stage = pivot.stage
                # 2026-12-04 实跑候选只持续 0.027 s，旧 0.03 s 门槛恰好漏掉。
                # 路线次数、实测航向和视觉三项已共同确认，首帧即可停车 SCAN；
                # 普通 RIGHT 仍保留原 detect_s=0.20 s，不随此处放宽。
                detect_override = {"detect_s": 0.0} if return_left_approach else {}
                # 只有路线计数确认的第三个 RIGHT 加 32 px 外侧对中余量；
                # 第二弯、其他 RIGHT 及返程 LEFT 均保持原控制目标。
                pivot.align_bias_px = track_control.last_right_align_bias(
                    reference_right_successes, reference_return_done,
                    third_right_approach, pivot.active)
                pivot_cmd = pivot.step(
                    route_dt, g_head, valid, err_norm,
                    ground_yaw=current_ground,
                    ground_ok=(gf.ground_fresh if gf is not None else False),
                    allow=pivot_allow,
                    near_rows=n_rows,
                    gimbal_yaw=(gf.yaw if gf is not None else None),
                    corner_dir=pivot_corner,
                    confirmed_corner=(second_right_approach or third_right_approach),
                    **detect_override)
                if pivot_previous_stage == "IDLE" and pivot.stage == "SCAN":
                    corner_name = "LEFT" if pivot.direction < 0 else "RIGHT"
                    if line_pause.cancel_approach(corner=corner_name):
                        # SCAN 已取得底盘控制权；只清未停车接近，绝不清已计数黑线。
                        stop_det.reset()
                        pid.reset()
                if (ref_tracker is not None and pivot_previous_stage == "SCAN"
                        and pivot.stage == "ALIGN" and pivot.direction < 0.0
                        and reference_right_successes >= 3 and not reference_return_done):
                    # The old lane center is meaningless after the unique return LEFT
                    # has rotated the camera by 90 deg.  In the 2026-12-03 physical
                    # run its stale -457 px value remained outside the image and the
                    # tracker's 0.40*w jump guard rejected every new gray-lane center.
                    # Reset history, not the global +/-400 px safety gate: the next
                    # frame must still find a real blue-vetoed lane before moving.
                    ref_tracker.reset()
                    print("  [直角] 返程 LEFT 开始对中：清除旧赛道中心历史，重新识别当前灰色车道")
                if gf is not None:
                    if lateral_turn.active:
                        # 新方案不做侧面探视；横移/对正期间相机始终随车头。
                        gf.resume()
                        gf.set_yaw(0.0)
                    elif pivot.stage in ("SCAN", "ALIGN", "SETTLE"):
                        gf.resume()
                        gf.set_yaw(pivot.gimbal_target, rate=20.0)
                    elif pivot.stage == "TURN":
                        # FREE 模式云台零速时保持地面朝向；底盘旋转后相对 yaw
                        # 从 ±90° 回到 0，便是车头与摄像头重新同向。
                        gf.pause("直角底盘对齐，云台保持地面朝向")
                    elif pivot.stage == "RECOVER":
                        # 底盘已停：不能让底盘角速度前馈干扰云台回正；
                        # 使用未折叠的绝对角误差，避免跨界后朝机械限位回正。
                        gf.resume()
                        gf.recover_forward(rate=20.0)
                    else:
                        gf.resume()
                        gf.set_yaw(0.0)
                if pivot.release_pulse:
                    if ref_tracker is not None and not pivot.failed:
                        if pivot.direction > 0:
                            reference_right_successes += 1
                            print("  [路线] 第 %d 次 RIGHT 直角完成" % reference_right_successes)
                            if (reference_right_successes == 3
                                    and current_ground is not None):
                                reference_return_left_anchor = float(current_ground)
                                print("  [路线] 返程 LEFT 航向锚点：%.1f°（允许偏差 ±35°）"
                                      % reference_return_left_anchor)
                        else:
                            reference_return_done = True
                            if return_finish_guide is not None:
                                return_finish_guide.arm(current_ground)
                            print("  [路线] 返程 LEFT 已确认并完成，后续关闭直角触发、普通循迹对正")
                    pid.reset()
                    prev_t = time.time()
                    hold = 0
                    t_hold = None
                    resume_ok = 0
            elif pivot.stage != "IDLE":
                pivot.cancel()

            if phase == "WAIT":
                if args.countdown - (time.time() - t_begin) <= 0:
                    phase = "WARM"
                    warm = 0
                    print("  倒计时结束，热身：等连续 %d 帧有效 …" % args.warmup)
            elif phase == "WARM":
                if valid:
                    warm += 1
                    if warm >= args.warmup:
                        phase = "CONFIRM"
                        print("\n  画面稳定。**顺手做两件事**：")
                        print("    1) 看窗口里的红点是否落在两条黄带正中间，蓝线是否穿过赛道中心")
                        print("    2) 确认车头朝着赛道前进方向")
                        print("  对准后按 Enter 开跑（q 退出）…\n")
                else:
                    warm = 0
                    waited = time.time() - t_begin - args.countdown
                    if warmup_should_give_up(waited, args.warmup_timeout):
                        print("\n[x] 热身 %.0f 秒仍拿不到有效中心（%d/%d 行）。"
                              % (args.warmup_timeout, n_rows, int(tc.p["rows"])))
                        print("    画面亮度均值 %.1f，mask 非零像素 %d"
                              % (float(frame.mean()), n_mask_px))
                        print("    常见原因：车没放在垫子上 / 云台方向不对 / 房间太暗 /"
                              " 用了 --res 720p 但 hsv.json 还是 360p 的参数。")
                        print("    想边看边调：加 --warmup-timeout 0（一直等，q 退出），"
                              "或先跑 05_hsv_tuner 看 mask。")
                        break
                    if args.warmup_timeout <= 0:
                        nag = int(waited // 10)
                        if nag != warm_nag:
                            warm_nag = nag
                            print("  [等] %.0f s 还没有效行（%d/%d 行，亮度 %.1f，"
                                  "mask 非零 %d）… q 退出"
                                  % (waited, n_rows, int(tc.p["rows"]),
                                     float(frame.mean()), n_mask_px))
            elif phase == "CONFIRM":
                if not valid:
                    phase = "WARM"
                    warm = 0
                    print("  画面又丢了，退回热身 …")
            else:  # RUN
                # 手动、急停和黑线动作都不消耗正常循迹时长。黑线动作完全非阻塞，
                # 已在上游逐帧推进；这里没有 sleep，也没有识别/打靶调用。
                if (not manual_now and not estop_now and not line_pause.active
                        and t_run and time.time() - t_run > args.duration):
                    print(f"\n[定时] 已跑满 {args.duration:.0f}s，停车。")
                    break

                if lateral_cmd is not None:
                    speed_cmd, y_cmd, z_cmd = lateral_cmd
                    drive(speed_cmd, z_cmd, timeout=0.3, y=y_cmd)
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    pid_integrate = False
                    prev_t = time.time()
                elif pivot_cmd is not None:
                    # 直角机动优先：探视/底盘旋转时 x=0；只有 ALIGN 且新赛道
                    # 有效时允许小幅前后对中。任何反馈失效都输出零速。
                    speed_cmd, z_cmd = pivot_cmd
                    drive(speed_cmd, z_cmd, timeout=0.3)
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    pid_integrate = False
                    prev_t = time.time()
                elif manual_now:
                    # 手动接管：把"会自动让循环退出"的两台状态机停住 ——
                    # 丢线累计到 2 s 原本会 break，那会把手动开着的车直接踢出程序。
                    # PID 不积分；prev_t 复位，免得交还后第一次 update 的 dt 很大、D 项跳。
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    pid_integrate = False
                    prev_t = time.time()
                elif line_action["stop"] or (finish_owned and finish_result["stop"]):
                    # LIFT/HOLD/RESTORE，以及 APPROACH/CLEAR 丢线或丢黑线时：
                    # 全程零速，不进入普通循迹的盲走、摆头找线或丢线退出分支。
                    speed_cmd, z_cmd = 0.0, 0.0
                    drive(0.0, 0.0, timeout=0.5, force=True)
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    pid_integrate = False
                    prev_t = time.time()
                elif (third_right_approach and pivot.stage == "IDLE"
                      and not lateral_turn.enabled):
                    # 第三个 RIGHT 横墙的 0.20 s 确认期内，突变误差曾先让普通
                    # PID 满幅右转，等 SCAN 接管时车身已经右抖。候选仍成立就
                    # 原地零速等待；候选消失会回到普通循迹，反馈失效也不盲转。
                    speed_cmd, z_cmd = 0.0, 0.0
                    drive(0.0, 0.0, timeout=0.5, force=True)
                    hold = 0
                    t_hold = None
                    resume_ok = 0
                    pid_integrate = False
                    prev_t = time.time()
                elif not valid:
                    hold += 1
                    if hold == 1:
                        t_hold = time.time()
                        print("  [diag] 丢线帧 均值=%.1f rows=%d/%d err=%s z=%+.0f 尺寸=%s"
                              % (float(frame.mean()), n_rows, int(tc.p["rows"]),
                                 ("%+d" % tc.err) if tc.err is not None else " -",
                                 z_cmd, frame.shape))
                        if not dump_done:
                            cv2.imwrite(config.FAIL_FRAME, frame)
                            if tc.mask is not None:
                                cv2.imwrite(config.FAIL_MASK, tc.mask)
                            dump_done = True
                            print("  已存 %s（把这个发我就能定位）" % config.FAIL_FRAME)
                    resume_ok = 0
                    pid_integrate = False
                    t_held = time.time() - t_hold
                    if hold <= args.blind_frames and pivot.stage != "RECOVER":
                        # L1 记忆直行：原地转向后的恢复期禁止盲目前进。
                        speed_cmd = max(0.04, args.x * 0.6)
                        drive(speed_cmd, z_cmd, timeout=0.3)
                    elif ((hold <= args.hold_stop or t_held < 1.0)
                          or pivot.stage == "RECOVER"):
                        # L2 零速保持；RECOVER 必须等到有效车道再续跑。
                        speed_cmd, z_cmd = 0.0, 0.0
                        drive(0.0, 0.0, timeout=0.5)
                    elif not args.no_sweep and t_held < args.lost_timeout:
                        # L3 摆头：底盘 z 摆动找线，不碰云台/视觉
                        speed_cmd = 0.0
                        z_cmd = _recovery_sweep(t_held)
                        drive(0.0, z_cmd, timeout=0.3)
                    else:
                        # L4 优雅停车：不抛错、不 break 到异常分支，正常收尾
                        if hold == args.hold_stop + 1:
                            print("\n[丢线] 保持 %.1fs 仍未找回，停车收尾（不判本轮终止）。"
                                  % (time.time() - t_hold))
                        speed_cmd, z_cmd = 0.0, 0.0
                        drive(0.0, 0.0, timeout=0.5, force=True)
                    if t_held > args.lost_timeout and hold > args.hold_stop:
                        print("\n[丢线] HOLD 超过 %.1fs，退出循迹。" % args.lost_timeout)
                        break
                else:
                    if t_hold is not None:
                        # 找回后的自动续跑（队友 RunState 2s/5帧的等价实现）
                        resume_ok += 1
                        if resume_ok >= args.resume_frames:
                            print("  [恢复] 连续 %d 帧有效，自动续跑。" % resume_ok)
                            t_hold = None
                            hold = 0
                            resume_ok = 0
                            pid.reset()
                            pid_integrate = True
                    hold = 0
                    now = time.time()
                    dt = max(now - prev_t, 1e-3)
                    speed_cmd, z_cmd = pid.update(err_ctrl, dt, integrate=pid_integrate)
                    z_cmd = track_control.limit_bend_turn(
                        z_cmd, 0.0 if exit_active else g_head,
                        args.z_max, args.bend_z_max)
                    if not finish_owned and route_hint.hold_straight:
                        heading_err = route_hint.straight_error(current_ground)
                        # 朝向锁定抑制岔道诱惑，同时保留最多 ±7°/s 的横向纠偏。
                        z_cmd = track_control.junction_steer(near_err, heading_err)
                    elif not finish_owned and first_junction_hold:
                        heading_err = first_junction.straight_error(current_ground)
                        z_cmd = track_control.junction_steer(near_err, heading_err)
                    if two_bend_margin is not None and two_bend_margin.stage == "LEFT":
                        z_cmd = track_control.limit_steering_step(
                            z_cmd, first_bend_z_prev, max_step=8.0)
                    if line_action["speed_limit"] is not None:
                        # 只降低上限，不把弯道已经更低的速度重新抬高。
                        speed_cmd = min(speed_cmd,
                                        max(0.0, float(line_action["speed_limit"])))
                    prev_t = now
                    if finish_owned:
                        speed_cmd = min(speed_cmd, finish_result["speed"])
                        z_cmd = _clip(z_cmd, -finish_params["max_yaw_rate"],
                                      finish_params["max_yaw_rate"])
                    drive(speed_cmd, z_cmd, timeout=0.3)

            # 下一拍以本拍实际下发的命令为基准；停车/直角/恢复不会沿用旧值。
            first_bend_z_prev = float(z_cmd)
            if gf is not None:
                gf.step()                     # 云台跟随车头（非阻塞，内部限流 20 Hz）
            if man is not None:
                # 遥测：把视觉/云台的真实状态塞进 ack，遥控台才能证明"循迹没断"。
                # 只读一遍变量，不碰底盘、不碰云台。
                man.note(phase=phase, rows=n_rows, valid=valid,
                         err=(None if tc.err is None else round(float(tc.err), 1)),
                         hold=hold, gf=(gf.status() if gf is not None else "off"),
                         yaw=(gf.yaw if gf is not None else None),
                         pitch=(gf.pitch if gf is not None else None))
            if control_writer is not None:
                control_writer.writerow({
                    "t": "%.3f" % time.time(), "phase": phase,
                    "valid": int(valid), "rows": n_rows,
                    "err": "" if err_norm is None else "%.2f" % err_norm,
                    "head": "%.2f" % (g["head_px"] if g_valid else 0.0),
                    "err_ctrl": "" if err_ctrl is None else "%.2f" % err_ctrl,
                    "outside_bias": "%.2f" % out_bias,
                    "route_bias": "%.2f" % route_bias,
                    "route": (first_junction.status if first_junction_hold
                              else route_hint.status),
                    "route_heading": ("%.2f" % (first_junction.heading
                                                if first_junction_hold
                                                else route_hint.heading)),
                    "pivot": pivot.status,
                    "pivot_deg": "%.2f" % pivot.progress,
                    "corner": (g.get("corner_dir") or "")
                               if ref_tracker is not None and g is not None else "",
                    "near_wall": ("%.1f" % g.get("near_wall_px", 0.0)
                                   if g is not None else "0.0"),
                    "second_right": int(second_right_approach),
                    "third_right": int(third_right_approach),
                    "right_successes": int(reference_right_successes),
                    "return_done": int(reference_return_done),
                    "return_left": int(return_left_approach),
                    "return_left_anchor": ("" if reference_return_left_anchor is None
                                            else "%.2f" % reference_return_left_anchor),
                    "pivot_corner": pivot_corner or "",
                    "pivot_allow": int(pivot_allow),
                    "prefer_right": int(bool(ref_tracker is not None
                                               and ref_tracker.prefer_right)),
                    "ground_fresh": int(gf is not None and gf.ground_fresh),
                    "return_guide": (return_finish_guide.status
                                      if return_finish_guide is not None else "off"),
                    "return_heading": ("%.2f" % return_finish_guide.heading
                                        if return_finish_guide is not None else "0.00"),
                    "finish_state": finish.state if finish is not None else "off",
                    "odom_x": (odom_sample or {}).get("x"),
                    "odom_y": (odom_sample or {}).get("y"),
                    "odom_s": (odom_sample or {}).get("s"),
                    "odom_yaw": (odom_sample or {}).get("yaw"),
                    "odom_yaw_unwrapped": (odom_sample or {}).get("yaw_unwrapped"),
                    "odom_valid": (odom_sample or {}).get("valid"),
                    "finish_progress": finish.distance if finish is not None else None,
                    "finish_return_confirmed": (finish.return_confirmed
                                               if finish is not None else None),
                    "finish_reason": (finish_result or {}).get("reason"),
                    "odom_fault": (odom_sample or {}).get("fault"),
                    "divider_confidence": ((finish_result or {}).get("visual") or {}
                                           ).get("divider_confidence"),
                    "finish_normal_center": finish_normal_center,
                    "finish_estimated_center": (finish_result or {}).get("estimated"),
                    "finish_measured_center": ((finish_result or {}).get("visual") or {}
                                               ).get("finish_center"),
                    "finish_target": (finish_result or {}).get("target"),
                    "finish_terminal_near_y": (finish_result or {}).get("terminal_near_y"),
                    "finish_terminal_approach": int(bool(
                        (finish_result or {}).get("terminal_approach"))),
                    "black_line": line_pause.status,
                    "black_count": line_pause.visits,
                    "black_near_y": ("" if line_pause.near_y is None
                                      else "%.3f" % line_pause.near_y),
                    # 与路线计算同源，记录底盘实测角度；云台角度在 yaw.csv。
                    "ground_yaw": ("" if current_ground is None
                                    else "%.2f" % current_ground),
                    "gimbal_pitch": ("" if gf is None or not gf.ready
                                      else "%.2f" % gf.pitch),
                    "gimbal_pitch_target": ("" if gf is None
                                             else "%.2f" % gf.pitch_target),
                    "lateral": lateral_turn.status,
                    "lateral_advance": "%.3f" % lateral_turn.advance_m,
                    "lateral_shift": "%.3f" % lateral_turn.shift_m,
                    "lateral_progress": "%.2f" % lateral_turn.progress,
                    "front_angle": ("" if not front_line or front_line.get("angle_deg") is None
                                     else "%.2f" % front_line["angle_deg"]),
                    "front_width": ("0.0" if not front_line
                                     else "%.1f" % front_line.get("width_px", 0.0)),
                    "front_y_ratio": ("" if not front_line
                                      or front_line.get("center_y_ratio") is None
                                      else "%.3f" % front_line["center_y_ratio"]),
                    "manual": int(manual_now),
                    "x": "%.4f" % (0.0 if estop_now else
                                    (d["x"] if manual_now else speed_cmd)),
                    "y": "%.4f" % (0.0 if estop_now or manual_now else y_cmd),
                    "z": "%.3f" % cmd.last_z})
                control_log_count += 1
                if control_log_count % 15 == 0:
                    control_fh.flush()
            view = vt.draw_debug(frame, tc)
            # ---- 终点段可视化：分隔线采样点、左右外边界、普通中心/终点目标 ----
            if finish is not None and finish.state != "NORMAL" and odom_sample is not None:
                visual = (finish_result or {}).get("visual") or {}
                y = int(view.shape[0] * .72)
                for fx, row in visual.get("divider_points", ()):
                    cv2.circle(view, (int(fx), int(row)), 3, (220, 0, 220), -1)
                for name in ("left_boundary", "right_boundary"):
                    if name in visual:
                        cv2.circle(view, (int(visual[name]), y), 5, (0, 255, 255), -1)
                for fx, color in ((finish_normal_center, (255, 255, 255)),   # 白=普通循迹中心
                                  ((finish_result or {}).get("target"), (0, 255, 0))):  # 绿=终点目标
                    if fx is not None:
                        cv2.circle(view, (int(fx), y), 6, color, -1)
                near = (finish_result or {}).get("terminal_near_y")
                lane_src = {"right_lane_pair": "PAIR",
                            "locked_boundary_reconstruction": "BOUND"}.get(
                                visual.get("source"), "--")
                label = "Finish %s  s=%.2fm  odom=%s  lane=%s  near=%s" % (
                    finish.state, odom_sample["s"],
                    "OK" if odom_sample["valid"] else "STALE", lane_src,
                    "--" if near is None else "%.3f" % near)
                cv2.putText(view, label, (10, view.shape[0] - 36),
                            cv2.FONT_HERSHEY_SIMPLEX, .48, (240, 240, 240), 1, cv2.LINE_AA)
                terminal_state = ("APPROACH" if (finish_result or {}).get("terminal_approach")
                                  else str((finish_result or {}).get("terminal") or "--"))
                pos = "normal=%s measured=%s target=%s terminal=%s" % (
                    finish_normal_center, visual.get("finish_center"),
                    (finish_result or {}).get("target"), terminal_state)
                cv2.putText(view, pos[:115], (10, view.shape[0] - 18),
                            cv2.FONT_HERSHEY_SIMPLEX, .40, (240, 240, 240), 1, cv2.LINE_AA)
            # 接近/抬头/回位逐帧推进；MISSION 阶段由 Bridge 停车执行识别打靶。
            tag = {"WAIT": "倒计时", "WARM": "热身", "CONFIRM": "对准-按Enter",
                   "RUN": "循迹"}.get(phase, phase)
            if estop_now:
                tag = "急停"
            elif manual_now:
                tag = "手动"
            elif lateral_cmd is not None:
                tag = "横移直角-" + lateral_turn.status
            elif pivot_cmd is not None:
                tag = "原地右转" if pivot.direction > 0 else "原地左转"
            elif line_pause.active:
                tag = {"APPROACH": "黑线接近", "LIFT": "黑线-抬头",
                       "HOLD": "黑线-停留", "MISSION": "黑线-识别打靶",
                       "RESTORE": "黑线-恢复俯角",
                       "CLEAR": "黑线-低速越过"}.get(line_pause.stage, "黑线")
            elif phase == "RUN" and not valid:
                tag += " HOLD" if t_hold is not None else " LOST"
            # HUD 显示"真正下发的值"：手动态换成遥控台给的值，一眼能看出谁在开车
            disp_v = d["x"] if manual_now else speed_cmd
            disp_z = d["z"] if manual_now else z_cmd
            if estop_now:
                color = (0, 0, 255)
            elif (manual_now or lateral_cmd is not None
                  or pivot_cmd is not None or line_pause.active):
                color = (0, 165, 255)
            else:
                color = (0, 255, 0) if (args.drive and phase == "RUN") else (0, 200, 255)
            cv2.putText(view, "%s  err=%s  z=%+.0f deg/s  rows=%d/%d  hold=%d  v=%.2f" %
                        (tag, ("%+d" % tc.err) if tc.err is not None else " -",
                         disp_z, n_rows, int(tc.p["rows"]), hold, disp_v),
                        (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            ytxt = 46
            if lateral_turn.active:
                angle_txt = ("--" if not front_line or front_line.get("angle_deg") is None
                             else "%+.1f" % front_line["angle_deg"])
                cv2.putText(view, "LAT=%s y=%+.2f line=%sdeg shift=%.2fm turn=%.0fdeg" %
                            (lateral_turn.status, y_cmd, angle_txt, lateral_turn.shift_m,
                             lateral_turn.progress), (8, ytxt),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.43, (0, 165, 255), 1)
                if front_line and front_line.get("line"):
                    x1, y1, x2, y2 = front_line["line"]
                    line_color = ((0, 255, 0) if front_line.get("angle_deg") is not None
                                  and abs(front_line["angle_deg"]) <= 3.0 else (0, 165, 255))
                    cv2.line(view, (x1, y1), (x2, y2), line_color, 2)
                ytxt += 20
            if sd is not None and sd.get("hit"):
                cv2.rectangle(view, (int(sd["x"]), int(sd["y"] - sd["h"] / 2.0)),
                              (int(sd["x"] + sd["w"]), int(sd["y"] + sd["h"] / 2.0)),
                              (0, 0, 255), 2)
                stop_y = int(float(line_pause.p["stop_near_y"]) * view.shape[0])
                cv2.line(view, (0, stop_y), (view.shape[1] - 1, stop_y),
                         (255, 0, 255), 1)
            if line_pause.enabled:
                near_txt = ("--" if line_pause.near_y is None
                            else "%.2f" % line_pause.near_y)
                cv2.putText(view, "BLACK=%s %d/%d near=%s hold=%.1f" %
                            (line_pause.status, line_pause.visits,
                             int(line_pause.p["max_visits"]), near_txt,
                             line_action["hold_remaining"]),
                            (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                            (0, 0, 255), 1)
                ytxt += 20
            if g is not None and g["valid"]:
                cv2.putText(view, "GUARD w=%.0f head=%+.0f rows=%d%s route=%s" %
                            (g["lane_w"] or 0.0, g["head_px"], g["n_rows"],
                             ("  mirror=%d" % g["n_mirror"]) if g["n_mirror"] else "",
                             route_hint.status),
                            (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 120), 1)
                ytxt += 20
            elif guard is not None:
                cv2.putText(view, "GUARD: %s" %
                            ("blue-only -> HOLD" if guard_lost else "no lane -> hold"),
                            (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 120, 255), 1)
                ytxt += 20
            if abs(out_bias) > 0.1 or pivot.stage != "IDLE":
                ground_txt = ("--" if gf is None or gf.ground_yaw is None
                              else "%+.0f" % gf.ground_yaw)
                cv2.putText(view, "OUT=%+.0f  PIVOT=%s %.0f/%.0f deg  gyaw=%s" %
                            (out_bias, pivot.status, pivot.progress,
                             pivot.target_deg, ground_txt),
                            (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                            (0, 180, 255), 1)
                ytxt += 20
            hsvdbg.preview(tc.mask)                        # 刷 mask 预览（不读滑条）
            if man is not None:
                mh = man.hud()
                if mh:
                    cv2.putText(view, mh, (8, view.shape[0] - 28),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (0, 0, 255) if estop_now else (0, 165, 255), 1)
            if ep is not None:
                if gf is not None:
                    cv2.putText(view, "pitch=%.0f yaw=%+.0f ch=%+.0f/s ff=%+.0f %s  (,/. k g)"
                                % (pitch_target, gf.yaw, gf.chassis_rate,
                                   gf.last_ff, gf.status()),
                                (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 255), 1)
                else:
                    cv2.putText(view, "pitch=%.0f deg  (,/. 调  k 记住)" % pitch_target,
                                (8, ytxt), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 255), 1)
            cv2.putText(view, "HSV:%s" % hsvdbg.status(), (8, view.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)

            # ---- 现场实时帧：落盘给远端看（--live-frame，默认关）----
            # 只写带 HUD 的画面和一行摘要，不参与任何控制；0.5 s 一次，
            # JPEG 编码约 5 ms，摊到 15 帧上可以忽略。
            if args.live_frame:
                t_live = time.time()
                if t_live - live_t0 >= 0.5:
                    live_t0 = t_live
                    try:
                        cv2.imwrite(os.path.join(config.STATE_DIR, "live.jpg"), view)
                        with open(os.path.join(config.STATE_DIR, "live.txt"),
                                  "w", encoding="utf-8") as f:
                            f.write("t=%.1f phase=%s valid=%d rows=%d err=%s "
                                    "z=%+.0f hold=%d ey=%s ch=%s ff=%s\n"
                                    % ((t_live - t_run) if t_run is not None else 0.0,
                                       phase, int(valid), n_rows,
                                       ("%+d" % tc.err) if tc.err is not None else "-",
                                       z_cmd, hold,
                                       ("%+.1f" % gf.yaw) if gf is not None else "-",
                                       ("%+.1f" % gf.chassis_rate) if gf is not None else "-",
                                       ("%+.1f" % gf.last_ff) if gf is not None else "-"))
                    except Exception as e:
                        print("  [live] 写实时帧失败：%r" % (e,))
                        args.live_frame = False
            try:
                cv2.imshow("pid track (q=quit)", view)
                key = cv2.waitKey(1) & 0xFF
            except Exception as e:
                # 有人把显示窗口点 X 关掉了：重建一次继续跑，不把整轮踢掉
                gui_rebuilt += 1
                print("  [窗口] 显示窗口被关掉了（%s），重建重开 %d/3 …"
                      % (type(e).__name__, gui_rebuilt))
                if gui_rebuilt > 3:
                    print("[x] 显示窗口反复被关闭，退出（已停车）。")
                    break
                try:
                    cv2.namedWindow("pid track (q=quit)", cv2.WINDOW_AUTOSIZE)
                except Exception:
                    pass
                continue
            if hsvdbg.handle_key(key):
                key = 255                  # 已被 HSV 界面吃掉，别让下面的分支重复处理
            if key == ord("q"):
                print("\n[手动] q 退出。")
                break
            # ---- 俯角实时微调（只有真机才有效）----
            if ep is not None and key != 255:
                if (line_pause.controls_pitch
                        and key in (ord(","), ord("<"), ord("."), ord(">"))):
                    print("  [黑线] 抬头/停留/恢复期间暂不改俯角；完成后仍回到动作前的 %.0f°"
                          % pitch_target)
                elif key in (ord(","), ord("<")):
                    pitch_target = _clip(pitch_target - args.pitch_step,
                                         args.pitch_min, args.pitch_max)
                    if br is not None:
                        br.track_pitch = pitch_target
                    if gf is not None:
                        gf.set_pitch(pitch_target)
                    print("  [俯角] 低头 → %.0f°" % pitch_target)
                elif key in (ord("."), ord(">")):
                    pitch_target = _clip(pitch_target + args.pitch_step,
                                         args.pitch_min, args.pitch_max)
                    if br is not None:
                        br.track_pitch = pitch_target
                    if gf is not None:
                        gf.set_pitch(pitch_target)
                    print("  [俯角] 抬头 → %.0f°" % pitch_target)
                elif key == ord("k"):
                    if save_pitch(pitch_target):
                        print("  [俯角] 已记住 %.0f° → %s" % (pitch_target, PITCH_FILE))
                elif key == ord("g") and gf is not None:
                    if gf.status() == "paused":
                        gf.resume("手动")
                        print("  [云台] 跟随 → 开")
                    else:
                        gf.pause("手动")
                        print("  [云台] 跟随 → 关（镜头不再跟着车头转）")
                elif key == ord("c") and man is not None:
                    # 与遥控台的 R 等价：交还循迹 + 解除急停锁存（本窗口也能救场）
                    man.release("本窗口 C 键")
            if phase == "CONFIRM" and (key in (13, 10) or key == ord(" ")):
                phase = "RUN"
                t_run = time.time()
                hold = 0
                prev_t = time.time()
                pid.reset()
                pid_integrate = True
                print("  开跑。x=%.2f m/s，Kp=%.2f，Ki=%.3f，Kd=%.3f，限幅 ±%.0f °/s\n"
                      % (args.x, args.kp, args.ki, args.kd, args.z_max))

        hsvdbg.close_all()                 # 关掉滑条窗口，不留悬浮窗
        if man is not None:
            man.release("程序退出")        # 先交还，日志口径与遥控台一致
            man.close()                    # 关掉 UDP 入口，避免下次启动端口被占
        if gf is not None:
            gf.close()                     # 云台停住 + 取消自己的订阅
        if br is not None:
            br.close()                     # 推理服务 + MissionBridge 的姿态订阅
        cmd.stop()
        if replay_cap is not None:
            replay_cap.release()
        if vw is not None:
            vw.release()
            print("录像已保存 -> %s" % config.CLIP_RUN)
        return 0
    finally:
        if odom_subscribed and ep is not None:
            try:
                ep.chassis.unsub_position()
            except Exception:
                pass
        if control_fh is not None:
            try:
                control_fh.close()
            except Exception:
                pass
        if frame_event_fh is not None:
            try:
                frame_event_fh.close()
            except Exception:
                pass
        # ★ 异常路径也必须让云台停住：gimbal.drive_speed 是异步的、且没有 timeout
        #   参数（SDK gimbal.py:208-222），不显式发 (0,0) 的话，最后一条非零 yaw
        #   速度会一直执行到 SDK 连接断开为止（底盘有 timeout 兜底，云台没有）。
        #   正常收尾时上面已经 gf.close() 过，再发一次 (0,0) 无副作用。
        if gf is not None:
            try:
                gf.stop()
            except Exception:
                pass
        if br is not None:
            try:
                br.close()
            except Exception:
                pass
        if stream_recovery is not None:
            try:
                stream_recovery.close()
            except Exception:
                pass
        if ep is not None:
            try:
                ep.camera.stop_video_stream()
            except Exception:
                pass
            try:
                ep.close()
            except Exception:
                pass
        cv2.destroyAllWindows()
        print("已停车并关闭连接。")


if __name__ == "__main__":
    sys.exit(main())
