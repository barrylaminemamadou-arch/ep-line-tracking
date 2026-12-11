# -*- coding: utf-8 -*-
"""Vision-gated mecanum lateral turn; no robot SDK calls live here.

Third corner: level with the observed transverse line, approach the previous
physical stopping point, advance a further command-estimated 3 cm, then hold
that ground heading and strafe right until the next lane has a six-row center.
Fourth corner deliberately keeps its previously verified vision-gated sequence.
Only command-integrated travel is available, never encoder-measured distance.
"""
import math


# 21:20 实车的上一轮停车位置为 92.9%；本轮先平行，再到这里并额外前进 3 cm。
THIRD_APPROACH_RATIO = 0.93
THIRD_EXTRA_ADVANCE_M = 0.03


def _wrap_deg(value):
    return (float(value) + 180.0) % 360.0 - 180.0


def _clip(value, low, high):
    return max(float(low), min(float(high), float(value)))


def measure_front_line(mask):
    """Return the strongest near-horizontal yellow-line geometry in image degrees.

    Positive angle means the line falls towards image right.  On the ground plane
    this calls for positive (right) chassis yaw to face the line perpendicularly.
    The horizontal close is local to this measurement and never changes tracking.
    ``center_y_ratio`` measures approach distance in the image; line width alone
    is not a distance measurement (it changes during a lateral move).
    """
    import cv2
    import numpy as np

    invalid = {"valid": False, "angle_deg": None, "width_px": 0.0,
               "center_y_ratio": None, "line": None}
    if mask is None or getattr(mask, "ndim", 0) != 2:
        return invalid
    h, w = mask.shape[:2]
    if w < 160 or h < 120:
        return invalid
    scale = float(w) / 640.0
    kernel = cv2.getStructuringElement(
        cv2.MORPH_RECT, (max(3, int(round(17 * scale)) | 1), 3))
    measure_mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    lines = cv2.HoughLinesP(
        measure_mask, 1, np.pi / 360.0,
        threshold=max(20, int(round(25 * scale))),
        minLineLength=max(40, int(round(60 * scale))),
        maxLineGap=max(12, int(round(35 * scale))))
    if lines is None:
        return invalid
    candidates = []
    for raw in np.asarray(lines).reshape(-1, 4):
        x1, y1, x2, y2 = [float(value) for value in raw]
        dx, dy = x2 - x1, y2 - y1
        if abs(dx) < 120.0 * scale or abs(dy) > 0.60 * abs(dx):
            continue
        cy = (y1 + y2) * 0.5
        # 线段端点本来就在图内；保留贴近底边的横线，只排除最底行噪声。
        if not 0.20 * h <= cy <= 0.995 * h:
            continue
        candidates.append({
            "valid": True,
            "angle_deg": math.degrees(math.atan2(dy, dx)),
            "width_px": abs(dx) / scale,
            "center_y_ratio": cy / float(h),
            "line": [int(round(value)) for value in (x1, y1, x2, y2)],
        })
    if not candidates:
        return invalid
    return max(candidates, key=lambda item: item["width_px"])


class LateralTurn(object):
    """Level, approach and strafe; only the fourth corner then turns right."""

    def __init__(self, enabled=True, strafe_sign=1.0, strafe_speed=0.06,
                 target_deg=90.0, z_rate=30.0, say=print):
        self.enabled = bool(enabled)
        # 2026-12-05 实车短测：本车 +y 向右，与 SDK 文档相反，以物理标定为准。
        self.strafe_sign = 1.0 if float(strafe_sign) >= 0.0 else -1.0
        self.strafe_speed = _clip(strafe_speed, 0.02, 0.10)
        self.target_deg = _clip(target_deg, 45.0, 100.0)
        self.z_rate = _clip(z_rate, 12.0, 40.0)
        self.say = say
        self.reset()

    def reset(self):
        self.stage = "IDLE"
        self.elapsed = 0.0
        self.total_elapsed = 0.0
        self.quiet = 0.0
        self.ground_lost = 0.0
        self.front_lost = 0.0
        self.heading_anchor = None
        self.turn_anchor = None
        self.progress = 0.0
        self.advance_m = 0.0
        self.extra_advance_m = 0.0
        self.approach_latched = False
        self.shift_m = 0.0
        self.failed = False
        self.release_pulse = False
        self.just_started = False
        self.corner_number = 0

    @property
    def active(self):
        return self.stage != "IDLE"

    @property
    def status(self):
        return self.stage.lower()

    def cancel(self):
        self.reset()

    def _fail(self, message):
        self.failed = True
        self.stage = "RECOVER"
        self.elapsed = 0.0
        self.quiet = 0.0
        self.say(message)
        self.say("  [横移直角] 已锁存零速；请手动接管或重启，不自动盲走")

    def _heading_hold(self, ground_yaw):
        if self.heading_anchor is None or ground_yaw is None:
            return 0.0
        error = _wrap_deg(self.heading_anchor - float(ground_yaw))
        return _clip(1.2 * error, -12.0, 12.0)

    def _line_observation(self, front_line, ground_yaw, ground_ok):
        valid = bool(ground_ok and ground_yaw is not None
                     and front_line and front_line.get("valid")
                     and front_line.get("angle_deg") is not None
                     and front_line.get("center_y_ratio") is not None)
        if not valid:
            return False, None
        # 丢线后只保持最后一次由有效黄线约束过的地面朝向。
        self.heading_anchor = float(ground_yaw)
        return True, float(front_line["angle_deg"])

    def _parallel_now(self, line_valid, angle, ground_yaw):
        if line_valid:
            return abs(float(angle)) <= 3.0
        if self.heading_anchor is None or ground_yaw is None:
            return False
        return abs(_wrap_deg(float(ground_yaw) - self.heading_anchor)) <= 3.0

    @staticmethod
    def _level_z(angle):
        # 图像线向右下倾（正角）时车头向右补；向左下倾则向左补。
        z = _clip(angle, -12.0, 12.0)
        if abs(angle) > 3.0 and abs(z) < 5.0:
            z = math.copysign(5.0, z)
        return z

    def _start_shift(self, ground_yaw):
        self.stage = "SHIFT"
        self.elapsed = 0.0
        self.quiet = 0.0
        self.front_lost = 0.0
        if ground_yaw is not None:
            self.heading_anchor = float(ground_yaw)

    def step(self, dt, trigger, valid, err, near_rows, near_wall,
             ground_yaw, ground_ok, gimbal_yaw, corner_number=0, front_line=None,
             pitch_restored=True):
        """Return (x,y,z), or None when ordinary tracking owns the chassis."""
        self.release_pulse = False
        self.just_started = False
        if not self.enabled:
            return None
        dt = _clip(dt, 0.0, 0.2)

        if self.stage == "IDLE":
            if not trigger:
                return None
            if not valid or err is None or not ground_ok or ground_yaw is None:
                return None
            self.elapsed = self.total_elapsed = 0.0
            self.quiet = self.ground_lost = 0.0
            self.heading_anchor = float(ground_yaw)
            self.advance_m = self.extra_advance_m = self.shift_m = 0.0
            self.approach_latched = False
            self.progress = 0.0
            self.failed = False
            self.corner_number = int(corner_number)
            self.stage = "PREPARE"
            self.just_started = True
            if self.corner_number == 3:
                self.say("  [横移直角] 第 3 处：先原地平行黄线，再靠近上一轮位置，"
                         "额外前进 3 cm 后强制右移对中")
            else:
                self.say("  [横移直角] 第 %d 处：沿用已验证的平行后横移入口"
                         % self.corner_number)
            return 0.0, 0.0, 0.0

        self.elapsed += dt
        self.total_elapsed += dt
        if self.stage == "RECOVER":
            if self.failed:
                return 0.0, 0.0, 0.0
            recovered = bool(valid and int(near_rows) >= 5 and gimbal_yaw is not None
                             and abs(float(gimbal_yaw)) <= 8.0)
            self.quiet = self.quiet + dt if recovered else 0.0
            if self.quiet >= 0.35:
                self.stage = "IDLE"
                self.quiet = 0.0
                return None
            if self.elapsed > 5.0:
                self._fail("  [横移直角] 对正后的车道/云台确认超时")
            return 0.0, 0.0, 0.0

        if ground_ok and ground_yaw is not None:
            self.ground_lost = 0.0
        else:
            self.ground_lost += dt
        if self.ground_lost >= 0.5 or self.total_elapsed > 34.0:
            self._fail("  [横移直角] 姿态反馈失效或总超时，零速等待")
            return 0.0, 0.0, 0.0

        if self.stage == "PREPARE":
            if self.elapsed > 5.0:
                self._fail("  [横移直角] 前方黄线平行对正超时，禁止前进/横移")
                return 0.0, 0.0, 0.0
            line_valid, angle = self._line_observation(front_line, ground_yaw, ground_ok)
            z = self._level_z(angle) if line_valid else self._heading_hold(ground_yaw)
            level = bool(line_valid and abs(angle) <= 3.0)
            self.quiet = self.quiet + dt if level else 0.0
            if self.quiet >= 0.40:
                self.heading_anchor = float(ground_yaw)
                if self.corner_number == 3:
                    self.stage = "APPROACH"
                    self.elapsed = 0.0
                    self.quiet = 0.0
                    self.advance_m = self.extra_advance_m = 0.0
                    self.approach_latched = False
                    self.say("  [横移直角] 车头已平行黄线（倾角 %+.1f°，稳定 0.40s）；"
                             "开始靠近上一轮 93%% 位置" % angle)
                else:
                    self._start_shift(ground_yaw)
                    self.say("  [横移直角] 车头已平行（倾角 %+.1f°，稳定 0.40s），"
                             "开始右移；横移中持续平行闭环" % angle)
            return 0.0, 0.0, z

        if self.stage == "APPROACH":
            # 仅第三处进入此阶段；额外 3 cm 计入独立的 0.33 m 总预算。
            if self.elapsed > 5.0 or self.advance_m > 0.33:
                self._fail("  [横移直角] 靠近前方黄线超时/超过安全行程，保持停车")
                return 0.0, 0.0, 0.0
            line_valid, angle = self._line_observation(front_line, ground_yaw, ground_ok)
            parallel = self._parallel_now(line_valid, angle, ground_yaw)

            if not self.approach_latched:
                if not line_valid:
                    # 未到上一轮位置前仍需看见黄线，绝不盲目前进。
                    return 0.0, 0.0, self._heading_hold(ground_yaw)
                ratio = float(front_line["center_y_ratio"])
                if ratio >= THIRD_APPROACH_RATIO and parallel:
                    self.approach_latched = True
                    self.extra_advance_m = 0.0
                    self.heading_anchor = float(ground_yaw)
                    self.say("  [横移直角] 已到上一轮位置（%.1f%%），保持平行，"
                             "再前进约 3 cm" % (100.0 * ratio))
                    return 0.0, 0.0, 0.0
                z = self._level_z(angle)
                x = 0.05 if parallel else 0.0
                self.advance_m += x * dt
                return x, 0.0, z

            # 到位后的短距离前进只允许 3 cm：横线贴底消失时用地面航向保持平行。
            z = (_clip(0.8 * angle, -6.0, 6.0) if line_valid
                 else self._heading_hold(ground_yaw))
            x = 0.05 if parallel else 0.0
            self.advance_m += x * dt
            self.extra_advance_m += x * dt
            if self.extra_advance_m >= THIRD_EXTRA_ADVANCE_M and parallel:
                self._start_shift(ground_yaw)
                self.say("  [横移直角] 额外前进估计 %.3f m 完成；锁定平行航向，"
                         "强制右移，等待下一条路的六行中线" % self.extra_advance_m)
                return 0.0, 0.0, 0.0
            return x, 0.0, z

        if self.stage == "SHIFT":
            if self.elapsed > 14.0 or self.shift_m > 0.85:
                self._fail("  [横移直角] 横移对中失败/超过安全行程，保持停车")
                return 0.0, 0.0, 0.0

            if self.corner_number == 3:
                # 额外前进结束时的地面航向就是“与原横线平行”的锚点。
                # 右移后 measure_front_line 可能选中新车道的斜边；那条线不能再
                # 改写航向锚点或否决对中，否则实车会在 24 px 附近转到超时。
                line_seen = bool(ground_ok and ground_yaw is not None
                                 and front_line and front_line.get("valid")
                                 and front_line.get("angle_deg") is not None
                                 and front_line.get("center_y_ratio") is not None)
                self.front_lost = 0.0 if line_seen else self.front_lost + dt
                z = self._heading_hold(ground_yaw)
                parallel = self._parallel_now(False, None, ground_yaw)
                center_tol = 30.0  # 640 px 等效；覆盖本轮 24~30 px 边界抖动。
            else:
                # 第四处完整保留原来的横线倾角闭环、丢线保护和 24 px 对中阈值。
                line_valid, angle = self._line_observation(front_line, ground_yaw, ground_ok)
                self.front_lost = 0.0 if line_valid else self.front_lost + dt
                if self.front_lost >= 0.75:
                    self._fail("  [横移直角] 横移中持续丢失黄线，禁止失去平行约束继续移动")
                    return 0.0, 0.0, 0.0
                z = _clip(0.8 * angle, -6.0, 6.0) if line_valid else self._heading_hold(ground_yaw)
                parallel = self._parallel_now(line_valid, angle, ground_yaw)
                center_tol = 24.0

            fine_lane = bool(valid and err is not None and int(near_rows) >= 6)
            centered = bool(fine_lane and parallel and abs(float(err)) <= center_tol
                            and self.shift_m >= 0.12
                            and (self.corner_number == 3 or line_valid))
            self.quiet = self.quiet + dt if centered else 0.0
            if self.quiet >= 0.35:
                self.stage = "SETTLE"
                self.elapsed = 0.0
                self.quiet = 0.0
                self.say("  [横移直角] 下一条路六行中线确认且保持平行：err=%+.0f，"
                         "横移估计 %.2f m，停车稳定" % (float(err), self.shift_m))
                return 0.0, 0.0, 0.0

            y = 0.0
            if self.corner_number == 3:
                if fine_lane:
                    error = float(err)
                    if error > center_tol:
                        y = self.strafe_sign * min(self.strafe_speed,
                                                   max(0.03, 0.0015 * abs(error)))
                    elif error < -center_tol:
                        y = -self.strafe_sign * min(self.strafe_speed,
                                                    max(0.025, 0.0015 * abs(error)))
                else:
                    # 用户指定第三处强硬横移：稀疏/无效车道不阻断起步；
                    # 但绝不以稀疏信息判定成功，六行中线出现后再按误差修正。
                    y = self.strafe_sign * self.strafe_speed
                self.shift_m += abs(y) * dt
            else:
                # 第四处完整保留原运动门槛：有效车道、至少三行、黄线仍在画面。
                usable = bool(valid and err is not None and int(near_rows) >= 3)
                if usable and line_valid:
                    error = float(err)
                    if error > center_tol:
                        y = self.strafe_sign * min(self.strafe_speed,
                                                   max(0.03, 0.0015 * abs(error)))
                    elif error < -center_tol:
                        y = -self.strafe_sign * min(self.strafe_speed,
                                                    max(0.025, 0.0015 * abs(error)))
                    self.shift_m += abs(y) * dt
            return 0.0, y, z

        if self.stage == "SETTLE":
            if self.elapsed > 5.0:
                self._fail("  [横移直角] 对中后云台原俯角恢复超时，禁止底盘旋转")
                return 0.0, 0.0, 0.0
            if self.elapsed >= 0.25 and (self.corner_number != 3 or pitch_restored):
                self.elapsed = 0.0
                self.quiet = 0.0
                self.progress = 0.0
                if self.corner_number == 3:
                    self.stage = "RECOVER"
                    self.release_pulse = True
                    self.say("  [横移直角] 第 3 处横移已对准前方车道；"
                             "保持车头方向，直接恢复循迹")
                else:
                    self.stage = "TURN"
                    self.turn_anchor = float(ground_yaw)
                    self.say("  [横移直角] 横移已对准且云台恢复原俯角；"
                             "车头向右对正，云台保持随车头")
            return 0.0, 0.0, 0.0

        if self.stage == "TURN":
            if self.elapsed > 7.0:
                self._fail("  [横移直角] 底盘对正超时，保持停车")
                return 0.0, 0.0, 0.0
            self.progress = _wrap_deg(float(ground_yaw) - float(self.turn_anchor))
            if self.progress < -20.0:
                self._fail("  [横移直角] 实测转角方向异常，停止对正")
                return 0.0, 0.0, 0.0
            remaining = self.target_deg - self.progress
            if remaining <= 3.0:
                self.stage = "RECOVER"
                self.elapsed = 0.0
                self.quiet = 0.0
                self.release_pulse = True
                self.say("  [横移直角] 第 %d 处车头已转 %.1f°，确认新车道后恢复循迹"
                         % (self.corner_number, self.progress))
                return 0.0, 0.0, 0.0
            return 0.0, 0.0, min(self.z_rate, max(12.0, 1.5 * remaining))

        self._fail("  [横移直角] 未知状态，保持停车")
        return 0.0, 0.0, 0.0
