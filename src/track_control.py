# -*- coding: utf-8 -*-
"""Pure track-control helpers: near-lane priority and map-specific route hint."""

import math


def blend_error(err_norm, head_px=0.0, curv_px=0.0, head_gain=0.0,
                curv_gain=0.0, near_deadband=8.0, corner_head=120.0):
    """Combine lateral/heading error without cancelling a genuine sharp bend.

    A moderate far-branch hint yields to a substantial opposing near error. But
    near-center noise must not cancel preview, and |head| >= corner_head is a
    real sharp bend: the 2026-12-02 control log showed reverse steering at
    |head|=140~165 when this term was discarded, cutting into the bend.
    """
    if err_norm is None:
        return None
    err = float(err_norm)
    head = float(head_px or 0.0)
    head_term = float(head_gain) * head
    if (err * head_term < 0.0 and abs(err) > float(near_deadband)
            and abs(head) < float(corner_head)):
        head_term = 0.0
    return err + head_term + float(curv_gain) * float(curv_px or 0.0)


class RouteHint(object):
    """Follow the user's orange route, never the early upper-left blue loop.

    START detects the first hairpin.  CROSS holds the measured approach heading
    through the first junction, with weak lateral centering supplied by the main
    loop.  CENTER_WAIT keeps that protection until the branch clears.  CENTER is
    ordinary tracking down the middle straight, with no early left-loop bias.
    Only after the lower hairpin does ROUTE enable later map-specific maneuvers.
    """

    def __init__(self, enabled=True, hairpin_deg=160.0,
                 center_turn_deg=150.0, head_threshold=60.0,
                 arm_quiet_s=0.35, arm_z=12.0, arm_head_max=25.0,
                 cross_min_s=0.35, cross_quiet_s=0.20, cross_timeout_s=1.80,
                 post_hairpin_px=0.0, dist_min=2.0, say=print):
        self.enabled = bool(enabled)
        self.hairpin_deg = float(hairpin_deg)
        self.center_turn_deg = float(center_turn_deg)
        self.head_threshold = float(head_threshold)
        self.arm_quiet_s = float(arm_quiet_s)
        self.arm_z = float(arm_z)
        self.arm_head_max = float(arm_head_max)
        self.cross_min_s = float(cross_min_s)
        self.cross_quiet_s = float(cross_quiet_s)
        self.cross_timeout_s = float(cross_timeout_s)
        self.post_hairpin_px = float(post_hairpin_px)
        self.dist_min = float(dist_min)
        self.say = say
        self.reset()

    def reset(self):
        self.heading = 0.0
        self.stage = "START"
        self.anchor = 0.0
        self.elapsed = 0.0
        self.quiet = 0.0
        self.armed = False
        self.straight_anchor = None
        self._ground_last = None  # measured ground heading; command integration is fallback only

    @property
    def hold_straight(self):
        """Hold world heading across the first junction until its branch clears."""
        return self.stage in ("CROSS", "CENTER_WAIT")

    def straight_error(self, ground_yaw):
        """Signed heading correction in degrees; positive means steer right."""
        if not self.hold_straight or self.straight_anchor is None or ground_yaw is None:
            return None
        return _wrap_deg(self.straight_anchor - float(ground_yaw))

    @property
    def center_offset(self):
        """Optional post-hairpin offset; zero for the annotated orange route."""
        return self.post_hairpin_px if self.stage == "CROSS_WAIT" else 0.0

    def _wait_or_arm(self, z, head, dt):
        if self.armed:
            return True
        quiet_now = abs(z) <= self.arm_z and abs(head) <= self.arm_head_max
        self.quiet = self.quiet + dt if quiet_now else 0.0
        if self.quiet < self.arm_quiet_s:
            return False
        self.armed = True
        self.elapsed = 0.0
        return True

    def _enter_center_wait(self, ground_yaw=None):
        self.stage = "CENTER_WAIT"
        self.elapsed = 0.0
        self.quiet = 0.0
        self.armed = False
        self.straight_anchor = None if ground_yaw is None else float(ground_yaw)

    def step(self, z_cmd, dt, head_px, active=True, ground_yaw=None, dist=None):
        if not self.enabled or not active:
            return 0.0
        dt = max(0.0, min(float(dt), 0.2))
        z = float(z_cmd)
        head = float(head_px or 0.0)
        if ground_yaw is not None:
            ground = float(ground_yaw)
            if self._ground_last is not None:
                self.heading += _wrap_deg(ground - self._ground_last)
            # Once measured attitude is available, stale-sample periods hold the
            # last measured heading rather than adding unverified command travel.
            self._ground_last = ground
        elif self._ground_last is None:
            self.heading += z * dt

        if self.stage == "START":
            # 里程门限：车没真正跑到发夹弯之前，绝不按转角宣布"掉头完成"。
            # 否则低速原地打转（首弯被顶住时为 0.05 m/s）也会攒够 160°，
            # 路线状态机误判后锁死航向，直接走进蓝线。
            if self.dist_min > 0.0 and (dist is None or float(dist) < self.dist_min):
                return 0.0
            if self.heading <= -self.hairpin_deg:
                self.stage = "CROSS_WAIT"
                self.elapsed = 0.0
                self.quiet = 0.0
                self.armed = False
                self.say("  [路线] 首次掉头角度已达 %.0f°：按橙线继续中间直道，不进上方左 loop"
                         % self.hairpin_deg)
            return 0.0

        if self.stage == "CROSS_WAIT":
            was_armed = self.armed
            if not self._wait_or_arm(z, head, dt):
                return 0.0
            if not was_armed:
                self.say("  [路线] 橙线首路口提示已武装")
            if head >= self.head_threshold:
                self.stage = "CROSS"
                self.elapsed = 0.0
                self.quiet = 0.0
                self.straight_anchor = (None if ground_yaw is None else float(ground_yaw))
                self.say("  [路线] 首路口到达：保持橙线直道，禁止进入蓝线左 loop")
            return 0.0

        if self.stage == "CROSS":
            self.elapsed += dt
            quiet_now = self.elapsed >= self.cross_min_s and abs(head) <= self.arm_head_max
            self.quiet = self.quiet + dt if quiet_now else 0.0
            if self.quiet >= self.cross_quiet_s or self.elapsed >= self.cross_timeout_s:
                self._enter_center_wait(ground_yaw)
                self.say("  [路线] 首路口保护段结束；等岔道消失且车身稳定")
            return 0.0

        if self.stage == "CENTER_WAIT":
            if not self._wait_or_arm(z, head, dt):
                return 0.0
            self.stage = "CENTER"
            self.anchor = self.heading
            self.elapsed = 0.0
            self.say("  [路线] 中间直道已稳定：普通循迹直行，绝不施加提前左 loop 偏置")
            return 0.0

        if self.stage == "CENTER":
            self.elapsed += dt
            if self.heading - self.anchor <= -self.center_turn_deg:
                self.stage = "ROUTE"
                self.say("  [路线] 橙线下方大转弯已完成，后续恢复普通循迹")
            return 0.0

        # ROUTE: no route bias; later right-angle handling may be enabled here.
        return 0.0

    @property
    def status(self):
        if not self.enabled:
            return "off"
        if self.stage == "CENTER_WAIT":
            return "center-wait"
        if self.stage == "CROSS_WAIT":
            return "cross-armed" if self.armed else "cross-wait"
        return self.stage.lower()


class HairpinExitAssist(object):
    """Suppress stale bend preview while the first left hairpin is unwinding.

    After a U-turn the inside boundary has moved to the other side of the car,
    but image-only curvature can still classify the exit as the old left bend.
    The usual outside-line weight then pushes the target back toward that inside
    boundary.  Measured chassis travel, not a commanded-z estimate, identifies
    the exit: reverse the margin toward the real outside and suppress far preview
    until the car is straight.  The margin is preserved, not simply disabled.
    """

    def __init__(self, enabled=True, trigger_deg=145.0, release_deg=170.0,
                 release_head=35.0, settle_s=0.60, say=print):
        self.enabled = bool(enabled)
        self.trigger_deg = abs(float(trigger_deg))
        self.release_deg = abs(float(release_deg))
        self.release_head = abs(float(release_head))
        self.settle_s = max(0.0, float(settle_s))
        self.say = say
        self.reset()

    def reset(self):
        self.stage = "WATCH"
        self.heading = 0.0
        self.elapsed = 0.0
        self.quiet = 0.0
        self.just_entered = False
        self._ground_last = None

    @property
    def active(self):
        return self.enabled and self.stage == "EXIT"

    @property
    def status(self):
        return self.stage.lower()

    def step(self, dt, ground_yaw, head_px, valid):
        self.just_entered = False
        if not self.enabled or self.stage == "DONE":
            return
        dt = max(0.0, min(float(dt), 0.2))
        if ground_yaw is not None:
            ground = float(ground_yaw)
            if self._ground_last is not None:
                self.heading += _wrap_deg(ground - self._ground_last)
            self._ground_last = ground

        if self.stage == "WATCH":
            if self.heading <= -self.trigger_deg:
                self.stage = "EXIT"
                self.elapsed = 0.0
                self.quiet = 0.0
                self.just_entered = True
                self.say("  [出弯] 首次掉头已转 %.0f°：外线余量转向左侧，屏蔽远处预览"
                         % abs(self.heading))
            return

        self.elapsed += dt
        quiet_now = (valid and self.heading <= -self.release_deg
                     and abs(float(head_px or 0.0)) <= self.release_head)
        self.quiet = self.quiet + dt if quiet_now else 0.0
        if self.elapsed >= 1.0 and self.quiet >= self.settle_s:
            self.stage = "DONE"
            self.say("  [出弯] 车身已回正并稳定：恢复普通循迹")


def hairpin_exit_error(err_norm, outside_shift):
    """Keep a left/outside margin after the first left U-turn.

    ``err_norm`` already contains ``outside_shift``.  First recover the
    geometric error, then always apply the same-sized margin to the left.  Thus
    a stale right-side shift is reversed, while an already-left shift retains
    its magnitude instead of being doubled.
    """
    if err_norm is None:
        return None
    shift = float(outside_shift or 0.0)
    return float(err_norm) - shift - abs(shift)


class FirstJunctionGuide(object):
    """Hold the measured approach heading through the first post-hairpin fork.

    The successful recovery32 run stayed near 180 degrees with zero error before
    the second bend.  The next run instead jumped from +148 to -70 px at the same
    fork and followed the wrong lane.  This map-specific guard releases only with
    fresh valid rows, a stable measured heading, and sufficient forward travel.
    Travel is deliberately estimated from the commanded speed, not presented as
    an encoder measurement; angle evidence comes from the chassis subscription.
    """

    def __init__(self, trigger_deg=175.0, min_travel_m=1.15,
                 max_travel_m=1.65, release_s=0.35, say=print):
        self.trigger_deg = abs(float(trigger_deg))
        self.min_travel_m = max(0.0, float(min_travel_m))
        self.max_travel_m = max(self.min_travel_m, float(max_travel_m))
        self.release_s = max(0.0, float(release_s))
        self.say = say
        self.reset()

    def reset(self):
        self.stage = "WAIT"
        self.heading = 0.0
        self.anchor_ground = None
        self.travel_m = 0.0
        self.release_quiet = 0.0
        self.just_entered = False
        self.just_released = False
        self._ground_last = None

    @property
    def hold_straight(self):
        return self.stage == "CROSS"

    @property
    def status(self):
        return "first-cross" if self.hold_straight else self.stage.lower()

    def straight_error(self, ground_yaw):
        if not self.hold_straight or self.anchor_ground is None or ground_yaw is None:
            return None
        return _wrap_deg(self.anchor_ground - float(ground_yaw))

    def step(self, dt, ground_yaw, err_norm, near_rows=15, speed=0.0):
        self.just_entered = False
        self.just_released = False
        if self.stage == "DONE":
            return
        dt = max(0.0, min(float(dt), 0.2))
        if ground_yaw is not None:
            ground = float(ground_yaw)
            if self._ground_last is not None:
                self.heading += _wrap_deg(ground - self._ground_last)
            self._ground_last = ground

        if self.stage == "WAIT":
            if ground_yaw is not None and self.heading <= -self.trigger_deg:
                self.stage = "CROSS"
                self.anchor_ground = float(ground_yaw)
                self.travel_m = 0.0
                self.release_quiet = 0.0
                self.just_entered = True
                self.say("  [首路口] 首次掉头已完成：保持当前航向，拒绝交叉区误差跳变")
            return

        # Invalid images cannot accrue release distance or release the guard.
        if err_norm is None:
            self.release_quiet = 0.0
            return
        self.travel_m += max(0.0, float(speed)) * dt
        heading_error = self.straight_error(ground_yaw)
        second_bend = (self.travel_m >= self.min_travel_m
                       and float(err_norm) >= 15.0)
        clear_exit = (self.travel_m >= self.max_travel_m
                      and abs(float(err_norm)) <= 150.0)
        quiet_now = (near_rows >= 12 and heading_error is not None
                     and abs(heading_error) <= 18.0
                     and (second_bend or clear_exit))
        self.release_quiet = self.release_quiet + dt if quiet_now else 0.0
        if self.release_quiet >= self.release_s:
            self.stage = "DONE"
            self.just_released = True
            self.say("  [首路口] 交叉区已通过：恢复第二弯普通循迹与外侧余量")


class TwoBendOutsideMargin(object):
    """Small outside margin for only the first left U-bend and following right bend.

    The route is identified by measured chassis heading, never by commanded z or
    elapsed time.  A positive image error steers right, so the left bend may only
    receive a positive correction and the right bend a negative one.  The guard
    can reduce an inward correction by at most half; it can neither reverse the
    steering sign nor add steering when the car is already correcting outward.
    """

    def __init__(self, margin_px=14.0, right_margin_px=None, left_mid_cap=0.50,
                 left_complete_deg=175.0, right_mid_cap=0.50):
        self.margin_px = max(0.0, float(margin_px))
        self.right_margin_px = (self.margin_px if right_margin_px is None
                                else max(0.0, float(right_margin_px)))
        # Historical callers retain half-error caps on both bends.  The live
        # route can strengthen each mid bend independently, never the sign.
        self.left_mid_cap = max(0.50, min(0.95, float(left_mid_cap)))
        self.right_mid_cap = max(0.50, min(0.95, float(right_mid_cap)))
        # A physical U-bend can finish a few degrees before the nominal 175 deg.
        # Keep the strict historical default, but let the measured live route
        # switch to RIGHT before the first-bend margin leaks into the next one.
        self.left_complete_deg = max(120.0, min(175.0, float(left_complete_deg)))
        self.reset()

    def reset(self):
        self.stage = "LEFT"
        self.heading = 0.0
        self.anchor = None
        self._ground_last = None

    @staticmethod
    def _ramp(value, start, end):
        if value <= start:
            return 0.0
        if value >= end:
            return 1.0
        return (value - start) / (end - start)

    def step(self, ground_yaw, err_norm):
        """Return a bounded 640-equivalent-pixel correction for the two bends."""
        if ground_yaw is None:
            # Missing/stale feedback never creates a margin or integrates travel.
            return 0.0
        ground = float(ground_yaw)
        if self._ground_last is not None:
            self.heading += _wrap_deg(ground - self._ground_last)
        self._ground_last = ground

        # Heading-state transitions must not depend on visual validity.  The
        # first-cross controller deliberately supplies err=None at 175 degrees;
        # returning before this transition would leave the following right bend
        # in the expired LEFT law, with no right/outside margin at all.
        if self.stage == "LEFT" and -self.heading >= self.left_complete_deg:
            self.anchor = self.heading
            self.stage = "RIGHT"
            return 0.0
        if (self.stage == "DONE" or err_norm is None
                or (self.margin_px <= 0.0 and self.right_margin_px <= 0.0)):
            return 0.0
        err = float(err_norm)
        if self.stage == "LEFT":
            turn = -self.heading
            # 与后续普通弯一致：入弯即渐增余量，避免旧 15° 门限内先压线。
            strength = (self._ramp(turn, 0.0, 15.0)
                        * (1.0 - self._ramp(turn, 150.0, 175.0)))
            requested = self.margin_px * strength
        else:
            turn = self.heading - float(self.anchor)
            if turn >= 90.0:
                # No margin may leak into either of the later right-angle moves.
                self.stage = "DONE"
                return 0.0
            # The margin14 run still touched the inside after the old 55~75 deg
            # fade had reached zero.  Keep this bend's margin until near its exit.
            strength = (self._ramp(turn, 15.0, 30.0)
                        * (1.0 - self._ramp(turn, 70.0, 88.0)))
            requested = -self.right_margin_px * strength

        if err * requested >= 0.0:
            return 0.0
        correction_cap = 0.50
        if self.stage == "LEFT":
            # The 52 px run stayed saturated at 50% from entry through 82 deg and
            # still brushed the inside near 90 deg.  Strengthen only the mid bend;
            # entry and fade retain their old shape and sign reversal stays banned.
            correction_cap += ((self.left_mid_cap - 0.50)
                               * self._ramp(turn, 35.0, 75.0))
        else:
            # Both 2026-12-05 runs were still limited to 50% in the middle of
            # the second RIGHT bend.  Strengthen only 15~35 deg and later;
            # entry, exit and the no-steering-reversal guard stay unchanged.
            correction_cap += ((self.right_mid_cap - 0.50)
                               * self._ramp(turn, 15.0, 35.0))
        bounded = min(abs(requested), correction_cap * abs(err))
        return math.copysign(bounded, requested)


class LaterLeftOutsideMargin(object):
    """Outside margin for the ordinary left bend after the second RIGHT pivot."""

    def __init__(self, margin_px=18.0):
        self.margin_px = max(0.0, float(margin_px))
        self.anchor = None
        self.done = False

    def arm(self, ground_yaw):
        if self.anchor is None and not self.done and ground_yaw is not None:
            self.anchor = float(ground_yaw)

    def step(self, ground_yaw, err_norm):
        if self.anchor is None or self.done or ground_yaw is None or err_norm is None:
            return 0.0
        turn = -_wrap_deg(float(ground_yaw) - self.anchor)
        if turn >= 90.0:
            self.done = True
            return 0.0
        # 入弯一形成就渐增余量；旧逻辑到 15° 才开始，实车已先压到内侧线。
        strength = (TwoBendOutsideMargin._ramp(turn, 0.0, 15.0)
                    * (1.0 - TwoBendOutsideMargin._ramp(turn, 70.0, 88.0)))
        requested = self.margin_px * strength
        err = float(err_norm)
        if err * requested >= 0.0:
            return 0.0
        bounded = min(abs(requested), 0.5 * abs(err))
        return math.copysign(bounded, requested)


def return_left_candidate(right_successes, return_done, valid, err_norm,
                          near_rows, threshold=45.0):
    """Visual evidence for the unique return LEFT; heading is checked separately."""
    return bool(right_successes >= 3 and not return_done and valid
                and err_norm is not None and float(err_norm) >= float(threshold)
                and near_rows <= 9)


def return_left_heading_ok(ground_yaw, heading_anchor, tolerance_deg=35.0):
    """Allow return LEFT only near the third-RIGHT exit chassis heading.

    In the 2026-12-03 return_left_history_reset run the correct short candidate
    appeared at ground=100.6 deg, close to the third-RIGHT anchor near 101 deg.
    The later false candidate appeared at ground=-175.9 deg.  Wrapped angle
    comparison handles either sign at the +/-180 degree boundary.  Missing/stale
    attitude or a missing anchor fails closed; it never inherits visual consent.
    """
    if ground_yaw is None or heading_anchor is None:
        return False
    return abs(_wrap_deg(float(ground_yaw) - float(heading_anchor))) <= abs(float(tolerance_deg))


def mapped_right_wide_error_allowed(right_successes, return_done, g, err_norm,
                                    ordinary_max=400.0):
    """Permit a large lane-center excursion at a confirmed mapped RIGHT wall.

    This is not a corner trigger.  The reference detector must already have a
    >=160 px transverse wall, RIGHT single-edge evidence and at least two real
    rows; the main loop still applies the normal 0.20 s PivotTurn detector.
    Only the mapped second/third RIGHT may use the 520 px ceiling.  Ordinary
    tracking, the first/finished routes, LEFT walls and held images keep the
    ordinary jump guard unchanged.
    """
    if err_norm is None:
        return False
    ordinary = abs(float(ordinary_max))
    err = abs(float(err_norm))
    return bool(right_successes in (1, 2) and not return_done
                and g and g.get("valid") and g.get("corner_dir") == "RIGHT"
                and int(g.get("n_rows", 0)) >= 2
                and float(g.get("near_wall_px", 0.0)) >= 160.0
                and ordinary < err <= max(ordinary, 520.0))


def third_lateral_wide_error_allowed(stage, corner_number, g, err_norm,
                                     ordinary_max=400.0):
    """Allow a bounded center excursion only during confirmed third-corner SHIFT.

    Route/wall evidence has already been consumed before SHIFT starts.  In the
    21:20 physical run the wall evidence then vanished and err stayed near +470;
    the ordinary 400 px jump guard stopped y after only 0.076 m command travel.
    This helper cannot trigger a maneuver: it only preserves a real reference
    observation for the existing, bounded strafe controller.  At least one real
    row and the 520 px ceiling remain mandatory; centering still needs six rows.
    """
    if err_norm is None:
        return False
    ordinary = abs(float(ordinary_max))
    err = abs(float(err_norm))
    return bool(stage == "SHIFT" and int(corner_number) == 3
                and g and g.get("valid") and int(g.get("n_rows", 0)) >= 1
                and ordinary < err <= max(ordinary, 520.0))


def return_left_wide_error_allowed(right_successes, return_done, stage, direction,
                                   g, err_norm, ordinary_max=400.0):
    """Permit the measured positive return-LEFT ALIGN excursion only.

    The 2026-12-03 margin44_rerun physical log had 15 real lane rows and
    err=+423..+443 px after the route-confirmed LEFT gimbal scan.  The ordinary
    +/-400 px jump gate made every frame invalid, so ALIGN never moved and timed
    out.  Route count, heading and visual consent have already been checked before
    SCAN; this helper is not a trigger.  Only a real, multi-row, positive error is
    accepted up to 520 px.  Negative excursions (the older wrong-junction case),
    RIGHT turns, ordinary tracking and invalid/held images keep the old limit.
    """
    if err_norm is None:
        return False
    ordinary = abs(float(ordinary_max))
    err = float(err_norm)
    return bool(right_successes >= 3 and not return_done
                and stage == "ALIGN" and float(direction) < 0.0
                and g and g.get("valid") and int(g.get("n_rows", 0)) >= 3
                and ordinary < err <= max(ordinary, 520.0))


class ReturnFinishGuide(object):
    """Restore the 2026-12-03 physically verified return/finish controller.

    The later turn caps, tighter branch target and finish re-arm/lock rules are
    deliberately absent here.  They changed a previously working finish segment.
    Route sequencing, gimbal safety and stream recovery live outside this class.
    """

    def __init__(self, margin_px=40.0, finish_bias_px=18.0,
                 branch_min_px=45.0, branch_max_px=60.0, say=print):
        self.margin_px = max(0.0, float(margin_px))
        self.finish_bias_px = max(0.0, float(finish_bias_px))
        self.branch_min_px = max(0.0, float(branch_min_px))
        self.branch_max_px = max(self.branch_min_px, float(branch_max_px))
        self.say = say
        self.reset()

    def reset(self):
        self.stage = "WAIT"
        self.heading = 0.0
        self._ground_last = None
        self.finish_heading = None
        self.branch_hold = False
        self.branch_done = False
        self.branch_heading = None
        self.branch_turn_limit = 12.0
        self.release_quiet = 0.0

    @property
    def status(self):
        return "branch" if self.branch_hold else self.stage.lower()

    def cap_curve_turn(self, z_cmd):
        """Compatibility hook for GimbalFollow; the proven old guide did not cap z."""
        return float(z_cmd)

    def cap_finish_turn(self, z_cmd):
        return float(z_cmd)

    def arm(self, ground_yaw):
        if self.stage == "WAIT" and ground_yaw is not None:
            self.stage = "CURVE"
            self.heading = 0.0
            self._ground_last = float(ground_yaw)
            self.say("  [返程] 小右弯外侧余量已启用，出弯后选择终点车道")

    def step(self, dt, ground_yaw, err_norm, near_rows=15, corner_dir=None):
        """Return a correction to add to err; the branch correction is bounded."""
        if self.stage == "WAIT":
            return 0.0
        if ground_yaw is not None:
            ground = float(ground_yaw)
            if self._ground_last is not None:
                self.heading += _wrap_deg(ground - self._ground_last)
            self._ground_last = ground
        if err_norm is None:
            return 0.0
        dt = max(0.0, min(float(dt), 0.2))
        err = float(err_norm)
        turn = self.heading

        if self.stage == "CURVE":
            if turn >= 170.0:
                self.stage = "EXIT"
            else:
                strength = (TwoBendOutsideMargin._ramp(turn, 0.0, 15.0)
                            * (1.0 - TwoBendOutsideMargin._ramp(turn, 150.0, 170.0)))
                requested = -self.margin_px * strength
                if err * requested >= 0.0:
                    return 0.0
                bounded = min(abs(requested), 0.5 * abs(err))
                return math.copysign(bounded, requested)

        if self.stage == "EXIT":
            if turn < 175.0 or abs(err) > 35.0:
                return 0.0
            self.stage = "FINISH"
            self.finish_heading = turn
            self.branch_hold = False
            self.release_quiet = 0.0
            self.say("  [返程] 小右弯已出弯：保持终点方向，拒绝回起点的左岔")

        # Only a measured turn back toward START may re-arm branch selection.
        if (self.branch_done and not self.branch_hold
                and self.finish_heading is not None
                and turn <= float(self.finish_heading) - 8.0):
            self.branch_done = False
            self.branch_heading = None
            self.release_quiet = 0.0
            self.say("  [终点] 实测车头已回到起点方向：允许重新执行一次限角选道")

        if (not self.branch_done and not self.branch_hold
                and (corner_dir == "LEFT" or near_rows <= 9 or err <= -45.0)):
            self.branch_hold = True
            self.branch_heading = turn
            self.release_quiet = 0.0
            self.say("  [终点] 检测到起点侧左岔：限幅向右选道，不跟随左偏")

        if self.branch_hold:
            quiet_now = (near_rows >= 12 and 0.0 <= err <= 60.0
                         and turn >= float(self.finish_heading) - 8.0)
            self.release_quiet = self.release_quiet + dt if quiet_now else 0.0
            turn_done = (self.branch_heading is not None
                         and turn >= self.branch_heading + self.branch_turn_limit)
            if self.release_quiet >= 0.35 or turn_done:
                self.branch_hold = False
                self.branch_done = True
                self.release_quiet = 0.0
                self.say("  [终点] 本次选道已完成：恢复按真实车道居中，保留小幅右侧余量")
            else:
                desired = max(self.branch_min_px,
                              min(self.branch_max_px, err + self.finish_bias_px))
                return desired - err

        return self.finish_bias_px


def outside_line_center(start, end, head_px, max_weight=0.60,
                        start_head=25.0, full_head=70.0, max_shift_frac=0.12):
    """Weight the real outside boundary more heavily as preview curvature grows.

    For a left turn (head < 0), the right boundary is outside; for a right turn
    the left boundary is outside.  At 0.60 outside weight the target moves 10%
    of lane width away from the inside line.  Straight tracking remains exactly
    centered.  Return (weighted_center, shift_from_geometric_center).

    2026-12-02 实测：weight=0.80 时目标被推到车道宽的 30%（142 px / 487 px），
    车头直接指向外侧线 —— 左弯里目标点离右线只剩几十像素，右线很快跑出画面，
    随后压上外侧线（用户截图）。加权过冲的代价远大于收益，所以这里再加一道硬限幅：
    目标点最多离开几何中心 ``max_shift_frac`` 个车道宽（默认 0.12）。
    权重只决定「多快贴到这个上限」，不再能决定「贴到外线上」。
    """
    left = float(start)
    right = float(end)
    center = 0.5 * (left + right)
    head = float(head_px or 0.0)
    lo = float(start_head)
    hi = max(lo + 1e-6, float(full_head))
    weight_cap = max(0.5, min(1.0, float(max_weight)))
    if abs(head) <= lo or weight_cap <= 0.5 or right <= left:
        return center, 0.0
    strength = max(0.0, min(1.0, (abs(head) - lo) / (hi - lo)))
    outside = 0.5 + (weight_cap - 0.5) * strength
    if head < 0.0:
        mid = (1.0 - outside) * left + outside * right
    else:
        mid = outside * left + (1.0 - outside) * right
    frac = float(max_shift_frac)
    if frac > 0.0:
        cap = frac * (right - left)
        shift = mid - center
        if abs(shift) > cap:
            mid = center + math.copysign(cap, shift)
    return mid, mid - center


def outside_bias(head_px, max_px=80.0, start_head=15.0, full_head=75.0):
    """Target the outside early: full margin at 75 px of far-lane displacement.

    err is lane_center - camera_reference. Adding a positive bias therefore
    settles the car to the right of geometric lane center, away from the inside
    of a left turn. The stronger ramp starts before the bend apex; the separate
    apply_outside_bias guard still prevents a sudden reverse command.
    """
    head = float(head_px or 0.0)
    a = abs(head)
    lo = float(start_head)
    hi = max(lo + 1e-6, float(full_head))
    if a <= lo or max_px == 0.0:
        return 0.0
    strength = min(1.0, (a - lo) / (hi - lo))
    sign = 1.0 if head > 0.0 else -1.0
    return -sign * float(max_px) * strength


def apply_outside_bias(err_ctrl, head_px, max_px=80.0):
    """Build an outside margin early, then release it at the bend apex.

    Keeping the full margin through a sharp bend can cancel too much of the
    required steering. Fade from 55 to 95 px of far-lane displacement and fully
    release it at the apex; the sign guard still prevents opposite steering.
    """
    if err_ctrl is None:
        return None, 0.0
    err = float(err_ctrl)
    head = abs(float(head_px or 0.0))
    bias = outside_bias(head_px, max_px=max_px)
    if head > 55.0:
        release = min(1.0, (head - 55.0) / 40.0)
        bias *= 1.0 - release
    total = err + bias
    if err * total < 0.0:
        # Keep 25% of the original turn direction; the outside shift must not
        # become a sudden opposite steering command at the bend apex.
        bias = -0.75 * err
        total = 0.25 * err
    return total, bias


def limit_bend_turn(z_cmd, head_px, straight_max, bend_max,
                    start_head=30.0, full_head=70.0, counter_bend_max=7.0):
    """Widen a bend and bound the opposite outward-correction separately.

    A positive z turns right and a negative z turns left on this car.  Left and
    right bends use the same limits, while straights retain the full correction
    budget.  ``bend_max <= 0`` disables the extra limit.  Once the bend limiter
    is active, steering opposite to preview curvature is capped at
    ``counter_bend_max``: outside-line weighting may pull away from the inside,
    but must not fling the car onto the outside boundary.
    """
    z = float(z_cmd)
    straight = abs(float(straight_max))
    bend = abs(float(bend_max))
    if bend <= 0.0 or bend >= straight:
        return max(-straight, min(straight, z))
    signed_head = float(head_px or 0.0)
    head = abs(signed_head)
    lo = float(start_head)
    hi = max(lo + 1e-6, float(full_head))
    blend = max(0.0, min(1.0, (head - lo) / (hi - lo)))
    limit = straight + (bend - straight) * blend
    limited = max(-limit, min(limit, z))
    if blend > 0.0 and z * signed_head < 0.0 and counter_bend_max >= 0.0:
        counter = min(limit, abs(float(counter_bend_max)))
        limited = max(-counter, min(counter, limited))
    return limited


def limit_steering_step(z_cmd, previous_z, max_step=8.0):
    """Limit one control update without weakening later recovery branches."""
    z = float(z_cmd)
    previous = float(previous_z)
    step = abs(float(max_step))
    if step <= 0.0:
        return z
    return max(previous - step, min(previous + step, z))


def junction_center_error(err_norm, limit=35.0):
    """Use bounded near-lane centering at a junction, without preview steering."""
    if err_norm is None:
        return None
    cap = abs(float(limit))
    return max(-cap, min(cap, float(err_norm)))


def junction_steer(err_norm, heading_error, visual_gain=0.35,
                   heading_gain=1.0, visual_limit=20.0, z_limit=14.0):
    """Combine world-heading hold with deliberately weak lateral centering.

    Pure pixel following enters the right branch; pure heading hold misses
    necessary position corrections and reaches a boundary.  Cap the visual part
    independently so even a large branch-induced error contributes at most
    ``visual_gain * visual_limit`` (default 7 °/s).
    """
    if heading_error is None:
        return 0.0
    near = junction_center_error(err_norm, limit=visual_limit)
    visual_z = 0.0 if near is None else float(visual_gain) * near
    heading_z = float(heading_gain) * float(heading_error)
    cap = abs(float(z_limit))
    return max(-cap, min(cap, heading_z + visual_z))


def _wrap_deg(value):
    """Wrap an angle to (-180, 180] without importing robot modules."""
    a = math.fmod(float(value), 360.0)
    if a > 180.0:
        a -= 360.0
    elif a <= -180.0:
        a += 360.0
    return a


def reference_pivot_direction(direction):
    """Filter raw wall directions for the reference route.

    RIGHT walls may start mapped right pivots. Raw LEFT walls stay blocked;
    only return_left_candidate may request the unique post-third-pivot left scan.
    """
    return "RIGHT" if direction == "RIGHT" else None


def second_right_candidate(right_successes, return_done, g):
    """Accept the mapped second RIGHT from its validated transverse wall.

    The 2026-12-03 first_cross_hold run showed RIGHT wall evidence for about
    0.25 s with 12--15 valid rows, then flickered LEFT before the generic
    near_rows<=9 gate opened.  Only this route-confirmed count may relax that
    row gate.  ``corner_dir`` still requires the >=160 px wall, both_cnt<=4 and
    single-edge direction; a raw LEFT is never converted into a RIGHT request.
    PivotTurn additionally requires 0.20 s of accumulated evidence and stops
    the chassis before moving the gimbal.
    """
    return bool(right_successes == 1 and not return_done and g
                and g.get("valid") and g.get("corner_dir") == "RIGHT")


def third_right_candidate(right_successes, return_done, g):
    """Accept the mapped third RIGHT only after a real transverse wall.

    The 2026-12-03 second34 run proved that an 80 px near-field segment can be
    a diagonal bend edge well before the corner: the gimbal then saw only the
    blue outer region and ALIGN timed out with no valid lane.  ``corner_dir``
    already requires a >=160 px wall, both_cnt <= 4 and left-edge dominance;
    retain that geometric evidence here.  Only the near-row relaxation remains
    specific to this route-confirmed third RIGHT, so a short valid-row dip does
    not erase an otherwise continuous wall observation.
    """
    return bool(right_successes == 2 and not return_done and g
                and g.get("valid") and g.get("corner_dir") == "RIGHT")


def last_right_align_bias(right_successes, return_done, candidate, active,
                          margin_px=32.0):
    """Give only the route-confirmed third RIGHT extra outside ALIGN room."""
    if (right_successes == 2 and not return_done and (candidate or active)):
        return max(0.0, float(margin_px))
    return 0.0


class PivotTurn(object):
    """Gimbal-first right-angle maneuver with vision confirmation.

    A sharp-heading candidate only rotates the gimbal initially. The chassis then
    makes small forward/back corrections until the rotated camera is centered on
    the new lane. Only after that visual confirmation may the chassis rotate to
    match the gimbal. Any lost feedback or timeout produces a zero-speed abort.
    """

    def __init__(self, enabled=True, target_deg=90.0, z_rate=30.0,
                 head_threshold=145.0, detect_s=0.20, err_max=110.0,
                 settle_s=0.25, timeout_s=5.0, align_timeout_s=6.0,
                 return_align_timeout_s=10.0, say=print):
        self.enabled = bool(enabled)
        self.target_deg = max(30.0, min(100.0, float(target_deg)))
        self.z_rate = max(10.0, min(45.0, float(z_rate)))
        self.head_threshold = float(head_threshold)
        self.detect_s = float(detect_s)
        self.err_max = float(err_max)
        self.settle_s = float(settle_s)
        self.timeout_s = float(timeout_s)
        self.align_timeout_s = max(0.1, float(align_timeout_s))
        self.return_align_timeout_s = max(self.align_timeout_s,
                                          float(return_align_timeout_s))
        self.say = say
        self.reset()

    def reset(self):
        self.stage = "IDLE"
        self.direction = 0.0
        self.progress = 0.0
        self.detect_time = 0.0
        self.elapsed = 0.0
        self.ground_lost = 0.0
        self.scan_quiet = 0.0
        self.align_quiet = 0.0
        self.recover_quiet = 0.0
        self.release_pulse = False
        self.failed = False
        # The route-confirmed return LEFT is latched for the whole maneuver.
        # Its per-frame visual candidate disappears once the new lane is fully
        # visible (near_rows > 9), so corner_dir alone cannot identify ALIGN.
        self.return_left_mode = False

    def cancel(self):
        self.reset()

    @property
    def active(self):
        return self.stage in ("SCAN", "ALIGN", "SETTLE", "TURN")

    @property
    def status(self):
        return self.stage.lower()

    @property
    def gimbal_target(self):
        return self.direction * self.target_deg

    def _release(self, message, failed=True):
        self.failed = bool(failed)
        self.stage = "RECOVER"
        self.recover_quiet = 0.0
        self.release_pulse = True
        self.say(message)
        if self.failed:
            self.say("  [直角] 安全停车已锁定：请手动接管或重启，不自动恢复普通循迹")

    def _feedback_bad(self, dt, ground_ok, gimbal_yaw):
        if ground_ok and gimbal_yaw is not None:
            self.ground_lost = 0.0
            return False
        self.ground_lost += dt
        return self.ground_lost > 0.5

    def step(self, dt, head_px, valid, err, ground_yaw, ground_ok, allow,
             near_rows=9, gimbal_yaw=0.0, corner_dir=None,
             confirmed_corner=False, detect_s=None):
        """Return (x,z) for the maneuver, otherwise None.

        ALIGN moves along the old chassis x axis only. With the camera rotated
        right, positive image error requires backward motion; with it rotated
        left, positive image error requires forward motion. ``corner_dir`` is
        an optional explicit wall detector used by reference_track; the legacy
        heading-based trigger remains unchanged when it is omitted.
        ``confirmed_corner`` is reserved for sequence-gated mapped RIGHT walls.
        ``detect_s`` is a per-candidate confirmation override: the main loop may
        shorten only its route-count + heading + vision confirmed return LEFT.
        Neither option weakens the generic trigger or any alignment safety gate.
        """
        self.release_pulse = False
        if not self.enabled:
            return None
        dt = max(0.0, min(float(dt), 0.2))
        head = float(head_px or 0.0)

        if self.stage == "RECOVER":
            # A failed scan/alignment is a latched safe stop, not a brief pause.
            # The main loop recenters the gimbal, but only manual cancel/restart
            # may release this state; the same wall must not trigger another run.
            if self.failed:
                return 0.0, 0.0
            aligned = gimbal_yaw is not None and abs(float(gimbal_yaw)) <= 8.0
            if valid and abs(head) < 60.0 and aligned:
                self.recover_quiet += dt
            else:
                self.recover_quiet = 0.0
            if self.recover_quiet >= 0.35:
                self.stage = "IDLE"
                self.detect_time = 0.0
                self.progress = 0.0
                return None
            # A successful turn may resume only after the camera faces forward.
            return 0.0, 0.0

        if self.stage == "IDLE":
            if not allow:
                self.detect_time = 0.0
                return None
            near_bend = abs(err) >= 25.0 or near_rows <= 4 if err is not None else False
            legacy_sharp = (valid and err is not None and abs(err) <= self.err_max
                            and abs(head) >= self.head_threshold and near_bend)
            early_right = bool(confirmed_corner and corner_dir == "RIGHT")
            explicit = (valid and corner_dir in ("LEFT", "RIGHT")
                        and (near_rows <= 9 or early_right))
            if legacy_sharp or explicit:
                self.detect_time += dt
            else:
                # Short visual dropouts decay evidence instead of resetting it.
                self.detect_time = max(0.0, self.detect_time - dt)
            required_detect = (self.detect_s if detect_s is None
                               else max(0.0, float(detect_s)))
            if self.detect_time < required_detect:
                return None
            if not ground_ok or gimbal_yaw is None:
                return None
            self.direction = (1.0 if corner_dir == "RIGHT" else -1.0) if explicit \
                else (1.0 if head > 0.0 else -1.0)
            # Only the main loop's route + heading + vision confirmed return LEFT
            # supplies detect_s=0.03.  Latch that identity before later frames
            # legitimately clear corner_dir when the whole new lane is visible.
            self.return_left_mode = bool(self.direction < 0.0
                                         and corner_dir == "LEFT"
                                         and detect_s is not None)
            self.stage = "SCAN"
            self.elapsed = 0.0
            self.progress = 0.0
            self.ground_lost = 0.0
            self.scan_quiet = 0.0
            self.align_quiet = 0.0
            self.say("  [直角] 候选%s急弯：底盘停车，云台先转 %.0f° 探视新赛道"
                     % ("右" if self.direction > 0 else "左", self.target_deg))
            return 0.0, 0.0

        if self.stage == "SCAN":
            self.elapsed += dt
            # The chassis is stationary throughout the scan.  The measured and
            # simulated 90 deg slew needs over 6 s; retain a bounded 8 s budget.
            if self._feedback_bad(dt, ground_ok, gimbal_yaw) or self.elapsed > 8.0:
                self._release("  [直角] 云台探视失败/超时：底盘未转，取消机动")
                return 0.0, 0.0
            error = _wrap_deg(self.gimbal_target - float(gimbal_yaw))
            self.scan_quiet = self.scan_quiet + dt if abs(error) <= 4.0 else 0.0
            if self.scan_quiet >= 0.20:
                self.stage = "ALIGN"
                self.elapsed = 0.0
                self.align_quiet = 0.0
                self.say("  [直角] 云台已到位：仅用小幅前后移动对准新赛道中线")
            return 0.0, 0.0

        if self.stage == "ALIGN":
            self.elapsed += dt
            # 2026-12-02 return-left physical log: +0.06 m/s reduced the error
            # steadily from +399 to +113 px in 6 s; the old common timeout fired
            # about 2 s before centering.  Only the unique return-left scan gets
            # the measured 10 s budget; all RIGHT pivots retain the proven 6 s.
            align_timeout = (self.return_align_timeout_s if self.direction < 0.0
                             else self.align_timeout_s)
            if self._feedback_bad(dt, ground_ok, gimbal_yaw) or self.elapsed > align_timeout:
                self._release("  [直角] 新赛道对准失败/超时：保持停车，不转底盘")
                return 0.0, 0.0
            # return_left_wide_run2 实车以 +0.06 m/s 前进约 9.3 s 到 err=0，
            # 车头几乎碰到前方横线。early_settle 轮又证明：不能只靠当帧
            # corner_dir，否则车道完整后仍退回普通对中并追到 err=8。使用进入
            # 机动时锁存的 return_left_mode；在 err=+120 px 就进入零速确认，
            # 留足车头余量，转底盘后再由普通循迹消除剩余横向误差。
            # 返程 LEFT 保留独立提前停车窗；普通 RIGHT 默认零偏置。
            # 主程序只给第三次 RIGHT 设置 align_bias_px。右云台看到的新赛道
            # 内侧在旧车身后方：正目标误差令 ALIGN 向后多退一点，避免车身
            # 原地旋转时内侧轮扫线。不能把这个余量套到返程 LEFT。
            return_left = self.return_left_mode
            align_err = err
            if (not return_left and self.direction > 0.0 and err is not None):
                align_err = float(err) + max(0.0, getattr(self, "align_bias_px", 0.0))
            if return_left:
                centered = (valid and err is not None and near_rows >= 3
                            and abs(head) <= 60.0 and -12.0 <= float(err) <= 120.0)
            else:
                centered = (valid and align_err is not None and abs(head) <= 60.0
                            and abs(float(align_err)) <= 12.0)
            self.align_quiet = self.align_quiet + dt if centered else 0.0
            if self.align_quiet >= 0.35:
                self.stage = "SETTLE"
                self.elapsed = 0.0
                self.ground_lost = 0.0
                self.say("  [直角] 新中线确认完成：停车稳定后，底盘与云台对齐")
                if return_left:
                    self.say("  [直角] 返程 LEFT 在 err=%+.0f px 提前收住前进，保留车头余量"
                             % float(err))
                return 0.0, 0.0
            x = 0.0
            if valid and align_err is not None and abs(head) <= 80.0:
                if return_left and float(align_err) > 120.0:
                    # 接近提前停车窗时减速，避免仍以最高对中速度冲入窗口。
                    x = max(0.0, min(0.06, 0.0015 * (float(align_err) - 100.0)))
                elif not return_left or float(align_err) < -12.0:
                    if abs(align_err) >= 8.0:
                        x = -self.direction * max(-0.06, min(0.06, 0.002 * float(align_err)))
            return x, 0.0

        if self.stage == "SETTLE":
            self.elapsed += dt
            if self._feedback_bad(dt, ground_ok, gimbal_yaw):
                self._release("  [直角] 角度反馈失效，取消底盘对齐")
                return 0.0, 0.0
            if self.elapsed >= self.settle_s:
                self.stage = "TURN"
                self.elapsed = 0.0
                self.say("  [直角] 云台保持朝向，底盘开始原地对齐")
            return 0.0, 0.0

        # TURN: camera stays ground-stable; relative yaw should approach zero.
        self.elapsed += dt
        if self._feedback_bad(dt, ground_ok, gimbal_yaw) or self.elapsed > self.timeout_s:
            self._release("  [直角] 底盘对齐中止：角度反馈丢失或超时，保持停车")
            return 0.0, 0.0
        if not ground_ok or gimbal_yaw is None:
            # 短暂的旧样本也不能驱动旋转，先零速等待新反馈。
            return 0.0, 0.0
        relative = float(gimbal_yaw)
        self.progress = max(0.0, min(self.target_deg,
                                     self.direction * (self.gimbal_target - relative)))
        if abs(relative) <= 3.0 or self.progress >= self.target_deg:
            self._release("  [直角] 底盘已与云台对齐（相对角 %.1f°），恢复新赛道循迹"
                          % relative, failed=False)
            return 0.0, 0.0
        remaining = self.target_deg - self.progress
        rate = min(self.z_rate, max(12.0, 1.5 * remaining))
        return 0.0, self.direction * rate


class BlackLinePause(object):
    """Non-blocking, five-visit stop/lift/hold/restore/clear state machine.

    No robot, inference or firing API is imported here.  APPROACH and CLEAR permit
    ordinary PID tracking with a speed cap; every other active stage stops the
    chassis.  Pitch timing uses measured feedback, never elapsed time alone.
    Manual/estop suspension freezes all timers and cannot release the maneuver.
    """

    DEFAULT = {
        "max_visits": 5,
        "approach_speed": 0.08,
        "depart_speed": 0.08,
        "stop_near_y": 0.82,
        "stop_near_y_tilted": 0.66,
        "tilted_stop_deg": 3.0,
        "pitch_deg": 0.0,
        "hold_s": 2.0,
        # False 保留纯抬头停留流程；主程序启用识别打靶时设为 True。
        "mission_mode": False,
        "pitch_tol_deg": 1.0,
        "pitch_settle_s": 0.20,
        # LIFT/HOLD 合计及 RESTORE 各自最多等这么久；超时进入 FAULT，不冒充到位。
        "pitch_timeout_s": 8.0,
        "approach_abort_s": 0.8,
        "clear_frames": 5,
    }

    def __init__(self, enabled=True, params=None, say=print):
        self.enabled = bool(enabled)
        self.p = dict(self.DEFAULT)
        self.p.update(params or {})
        self.say = say
        self.stage = "IDLE"
        self.visits = 0
        self.near_y = None
        self.restore_pitch = None
        self.hold_elapsed = 0.0
        self._settle = 0.0
        self._pitch_wait = 0.0
        self._missing = 0.0
        self._clear = 0
        self.fault = None
        self.fault_stage = None
        self.just_started = False
        self.just_stopped = False
        self.just_finished = False
        self.just_aborted = False
        self.just_mission_started = False
        self.just_faulted = False

    @property
    def active(self):
        return self.enabled and self.stage != "IDLE"

    @property
    def blocks_pivot(self):
        # CLEAR still belongs to the old line: a wall beside it must not start a
        # new gimbal scan until the car has left the line and regained the lane.
        return self.active

    @property
    def controls_pitch(self):
        return self.stage in ("LIFT", "HOLD", "MISSION", "RESTORE")

    @property
    def done(self):
        return self.visits >= int(self.p["max_visits"])

    @property
    def status(self):
        return self.stage.lower()

    def cancel_approach(self, corner="RIGHT"):
        """Cancel only an uncommitted approach when a confirmed corner owns the chassis.

        LIFT/HOLD/MISSION/RESTORE/CLEAR are deliberately not cancellable here:
        once the car has stopped for a real line, that action must finish normally.
        Main admits LEFT only for the unique route/heading-confirmed return turn.
        """
        if self.stage != "APPROACH":
            return False
        self.stage = "IDLE"
        self._missing = 0.0
        self._clear = 0
        self.near_y = None
        corner = "LEFT" if str(corner).upper() == "LEFT" else "RIGHT"
        self.say("  [黑线] 已确认 %s 直角优先：取消未停车的黑线接近，不计数" % corner)
        return True

    def _result(self, stop=False, speed_limit=None, pitch_target=None):
        remaining = (max(0.0, float(self.p["hold_s"]) - self.hold_elapsed)
                     if self.stage == "HOLD" else 0.0)
        return {
            "stop": bool(stop),
            "speed_limit": speed_limit,
            "pitch_target": pitch_target,
            "stage": self.stage,
            "visits": self.visits,
            "near_y": self.near_y,
            "hold_remaining": remaining,
            "fault": self.fault,
            "fault_stage": self.fault_stage,
        }

    def _pitch_ok(self, pitch, fresh, target):
        if not fresh or pitch is None or not math.isfinite(float(pitch)):
            self._settle = 0.0
            return False
        return abs(float(pitch) - float(target)) <= float(self.p["pitch_tol_deg"])

    def _pitch_timeout(self, pitch, pitch_fresh):
        """锁存云台反馈故障；到位仍只能由 _pitch_ok 的实测角度确认。"""
        self.fault_stage = self.stage
        target = (float(self.restore_pitch) if self.stage == "RESTORE"
                  else float(self.p["pitch_deg"]))
        stage_name = {"LIFT": "抬头", "HOLD": "0° 停留",
                      "RESTORE": "恢复原俯角"}.get(self.stage, self.stage)
        if not pitch_fresh or pitch is None or not math.isfinite(float(pitch)):
            feedback = "姿态反馈不新鲜"
        else:
            feedback = "实测 %.1f°，目标 %.1f°" % (float(pitch), target)
        self.fault = ("等待云台%s超过 %.1fs：%s" %
                      (stage_name, self._pitch_wait, feedback))
        self.stage = "FAULT"
        self.just_faulted = True
        self.say("  [黑线][故障] %s；保持底盘停车，退出本轮" % self.fault)

    def step(self, dt, det=None, lane_valid=False, pitch=None,
             pitch_fresh=False, current_pitch=-20.0, pivot_idle=True,
             suspended=False):
        """Advance one camera frame and return chassis/pitch arbitration hints."""
        self.just_started = False
        self.just_stopped = False
        self.just_finished = False
        self.just_aborted = False
        self.just_mission_started = False
        self.just_faulted = False
        raw_dt = max(0.0, float(dt))
        dt = min(raw_dt, 0.2)
        det = det or {}
        if det.get("near_y") is not None:
            self.near_y = float(det["near_y"])

        if not self.enabled:
            return self._result()
        if suspended:
            # 手动/ESTOP 冻结所有计时，包括云台等待故障计时。
            return self._result(stop=self.controls_pitch or self.stage == "FAULT")
        if self.stage == "FAULT":
            return self._result(stop=True)
        if self.stage in ("LIFT", "HOLD", "RESTORE"):
            # 故障计时用未截断的真实 dt；正常控制积分仍最多消费 0.2 s。
            # LIFT/HOLD 共用一个预算，避免角度抖动、反复退出 HOLD 而无限续时。
            self._pitch_wait += raw_dt
            if self._pitch_wait + 1e-9 >= float(self.p["pitch_timeout_s"]):
                self._pitch_timeout(pitch, pitch_fresh)
                return self._result(stop=True)

        if self.stage == "IDLE":
            if (self.done or not pivot_idle or not lane_valid
                    or not det.get("confirmed")):
                return self._result()
            self.stage = "APPROACH"
            self._missing = 0.0
            self._clear = 0
            self.just_started = True
            self.say("  [黑线] 连续确认横向黑线：限速靠近；%s"
                     % ("停车抬头后识别打靶" if self.p.get("mission_mode", False)
                        else "只停车抬头，不识别、不发射"))

        if self.stage == "APPROACH":
            if not pivot_idle:
                # A pre-existing corner owns the chassis.  This branch is only a
                # defensive race guard; main prevents new triggers in APPROACH.
                return self._result()
            if not lane_valid:
                self._missing = 0.0
                return self._result(stop=True)
            if not det.get("hit"):
                self._missing += dt
                if self._missing >= float(self.p["approach_abort_s"]):
                    self.stage = "IDLE"
                    self.just_aborted = True
                    self.say("  [黑线] 接近中黑线已消失：本次未停车、不计数，恢复正常循迹")
                return self._result(stop=True)
            self._missing = 0.0
            stop_near_y = float(self.p["stop_near_y"])
            tilt = det.get("tilt")
            if tilt is not None and abs(float(tilt)) >= float(self.p["tilted_stop_deg"]):
                # A diagonal approach needs earlier braking: the latest real line
                # was still below 0.68 when the car reached the inside of the bend.
                stop_near_y = min(stop_near_y,
                                  float(self.p["stop_near_y_tilted"]))
            if self.near_y is not None and self.near_y >= stop_near_y:
                self.visits += 1
                self.stage = "LIFT"
                self.restore_pitch = float(current_pitch)
                self._settle = 0.0
                self._pitch_wait = 0.0
                self.hold_elapsed = 0.0
                self.just_stopped = True
                self.say("  [黑线] 第 %d/%d 条到达停车位置（近侧边 %.0f%%，阈值 %.0f%%）：底盘停车，云台到 %.0f°"
                         % (self.visits, int(self.p["max_visits"]),
                            100.0 * self.near_y, 100.0 * stop_near_y,
                            float(self.p["pitch_deg"])))
                return self._result(stop=True, pitch_target=float(self.p["pitch_deg"]))
            return self._result(speed_limit=float(self.p["approach_speed"]))

        if self.stage == "MISSION":
            # 主程序在这里同步执行识别/瞄准/发射；底盘始终保持零速。
            return self._result(stop=True, pitch_target=float(self.p["pitch_deg"]))

        if self.stage in ("LIFT", "HOLD"):
            target = float(self.p["pitch_deg"])
            if self.stage == "HOLD":
                if not self._pitch_ok(pitch, pitch_fresh, target):
                    # 连续停留重新计时，但不清零抬头/停留合计故障预算。
                    self.stage = "LIFT"
                    self.hold_elapsed = 0.0
                    return self._result(stop=True, pitch_target=target)
                self.hold_elapsed += dt
                # Ten 0.2 s increments can be represented as 1.9999999999999998.
                # Compare with a tiny epsilon so the measured two-second hold is
                # not accidentally extended by one camera frame.
                if self.hold_elapsed + 1e-9 >= float(self.p["hold_s"]):
                    self.stage = "RESTORE"
                    self._settle = 0.0
                    self._pitch_wait = 0.0
                    self.say("  [黑线] 0° 停留 %.1fs 完成：恢复本次动作前的 %.1f°"
                             % (float(self.p["hold_s"]), self.restore_pitch))
                    return self._result(stop=True, pitch_target=self.restore_pitch)
                return self._result(stop=True, pitch_target=target)

            if self._pitch_ok(pitch, pitch_fresh, target):
                self._settle += dt
            if self._settle >= float(self.p["pitch_settle_s"]):
                self._settle = 0.0
                self.hold_elapsed = 0.0
                if self.p.get("mission_mode", False):
                    self.stage = "MISSION"
                    self._pitch_wait = 0.0
                    self.just_mission_started = True
                    self.say("  [黑线] 云台实测已到 0°：开始识别靶纸，再按配置决定是否发射")
                else:
                    self.stage = "HOLD"
                    self.say("  [黑线] 云台实测已到 0°：开始停留 %.1fs"
                             % float(self.p["hold_s"]))
            return self._result(stop=True, pitch_target=target)

        if self.stage == "RESTORE":
            target = float(self.restore_pitch)
            if self._pitch_ok(pitch, pitch_fresh, target):
                self._settle += dt
            if self._settle >= float(self.p["pitch_settle_s"]):
                self.stage = "CLEAR"
                self._clear = 0
                self._settle = 0.0
                self._pitch_wait = 0.0
                self.say("  [黑线] 原循迹俯角已恢复：低速越过当前黑线，暂不允许新直角")
            return self._result(stop=True, pitch_target=target)

        # CLEAR deliberately moves again; waiting stationary for the line to
        # disappear would deadlock because the same line remains ahead of the car.
        if not lane_valid:
            self._clear = 0
            return self._result(stop=True)
        self._clear = 0 if det.get("hit") else self._clear + 1
        if self._clear >= int(self.p["clear_frames"]):
            self.stage = "IDLE"
            self.just_finished = True
            self.near_y = None
            self.say("  [黑线] 已越过当前黑线且车道稳定：第 %d 条动作完成"
                     % self.visits)
            return self._result(stop=True)
        return self._result(speed_limit=float(self.p["depart_speed"]))

    def finish_mission(self):
        """识别/打靶已结束，进入实测俯角回位阶段；只消费一次 MISSION。"""
        if self.stage != "MISSION":
            return False
        self.stage = "RESTORE"
        self._settle = 0.0
        self._pitch_wait = 0.0
        self.hold_elapsed = 0.0
        self.just_mission_started = False
        self.say("  [黑线] 识别/打靶流程结束：恢复本次动作前的 %.1f°"
                 % self.restore_pitch)
        return True
