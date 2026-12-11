# -*- coding: utf-8 -*-
"""用实际底盘里程限定搜索范围，用黄线识别和锁定终点车道。"""

import math
import threading
import time

import numpy as np


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class Odometry:
    def __init__(self, params):
        self.p = params
        self.lock = threading.Lock()
        self.last = None               # 最近一个可信位置，不被孤立毛刺覆盖
        self.suspect = None            # 待下一帧确认的跳变候选
        self.s = 0.0
        self.yaw = self.yaw_unwrapped = None
        self.broken = False

    def position(self, sample, now=None):
        now = time.monotonic() if now is None else now
        x, y = map(float, sample[:2])
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        with self.lock:
            if self.last is not None:
                px, py, t = self.last
                dt = now - t
                if dt <= 0:
                    return
                ds = math.hypot(x - px, y - py)
                delayed = dt > self.p['odom_timeout_s']
                too_fast = ds > self.p['odom_max_mps'] * dt + .02
                if delayed or too_fast:
                    if ds > .04:
                        # SDK 偶发一帧位置毛刺后又回到原连续轨迹。旧逻辑仅凭这一帧
                        # 就永久 broken，车会在终点前误停。先保留可信位置，不累计
                        # 跳点；下一帧回到连续轨迹则丢弃候选。若下一帧仍与跳变
                        # 候选连续，才确认坐标真实迁移/缺口并锁存故障。
                        if self.suspect is not None:
                            sx, sy, stamp = self.suspect
                            suspect_dt = now - stamp
                            suspect_ds = math.hypot(x - sx, y - sy)
                            if (suspect_dt > 0 and suspect_ds <=
                                    self.p['odom_max_mps'] * suspect_dt + .02):
                                self.broken = True
                        self.suspect = x, y, now
                        return
                else:
                    self.s += ds
                self.suspect = None
            self.last = x, y, now

    def snapshot(self, yaw, now):
        with self.lock:
            yaw_fresh = yaw is not None and math.isfinite(float(yaw))
            if yaw_fresh:
                yaw = float(yaw)
                self.yaw_unwrapped = yaw if self.yaw is None else self.yaw_unwrapped + wrap(yaw - self.yaw)
                self.yaw = yaw
            x, y, stamp = self.last or (None, None, None)
            position_fresh = stamp is not None and 0 <= now - stamp <= self.p['odom_timeout_s']
            return dict(x=x, y=y, s=self.s, yaw=self.yaw, yaw_unwrapped=self.yaw_unwrapped,
                        stamp=stamp, valid=position_fresh and not self.broken,
                        fault=('position_jump' if self.broken else 'position_stale' if not position_fresh else None))


def _runs(line):
    edges = np.flatnonzero(np.diff(np.r_[0, line != 0, 0]))
    return [(int(a) + int(b) - 1) / 2 for a, b in zip(edges[::2], edges[1::2]) if b - a >= 2]


def lanes(mask, blue, left, right, p):
    """只搜索正常外边界附近的三线组合，按多行一致性确认。"""
    h, w = mask.shape
    rows = []
    if left is None or right is None:
        return None
    width = right - left
    if width < .12 * w:
        return None
    for y in np.linspace(h * p['roi'][0], h * p['roi'][1], 11).astype(int):
        xs = _runs(mask[y])
        if len(xs) < 3:
            continue
        a = min(xs, key=lambda x: abs(x - left))
        c = min(xs, key=lambda x: abs(x - right))
        if abs(a - left) > .24 * width or abs(c - right) > .24 * width or c - a < .60 * width:
            continue
        mids = [x for x in xs if a + .28 * (c - a) <= x <= c - .28 * (c - a)]
        if len(mids) != 1 or np.mean(blue[y, int(a):int(c)] != 0) > .18:
            continue
        b = mids[0]
        rows.append((y, a, b, c, (b - a) / (c - a)))
    if len(rows) < p['min_rows'] or rows[-1][0] - rows[0][0] < h * p['min_length']:
        return None
    ratios = [row[4] for row in rows]
    if np.ptp(ratios) > .18 or np.ptp([row[2] for row in rows]) > .27 * width:
        return None
    a, b, c = np.median(np.asarray(rows)[len(rows)//2:, 1:4], axis=0)
    return dict(divider_detected=True, divider_confidence=len(rows)/11.0, divider_x=b,
                left_boundary=a, right_boundary=c, finish_center=(b+c)/2,
                finish_lane_width=c-b, valid_rows=len(rows), divider_points=[(r[2], r[0]) for r in rows])


class FinishFusion:
    def __init__(self, p):
        self.p = p
        self.state = 'NORMAL'
        self.anchor = None
        self.target = self.width = None
        self.visible_at = None
        self.last_lane = None
        self.confirm = self.lock_frames = self.stop_frames = 0
        self.terminal_text_frames = 0
        self.return_confirmed = False
        self.distance = 0.0
        self.stop_reason = None
        self.terminal_start = None
        self.terminal_near_y = None

    def step(self, route_return, straight, odom, mask, blue, bounds, ref, now, frame=None):
        """实测右车道两边界负责居中，真实里程约束选道与最后接近。

        主程序在 FINISH 阶段已让 ReferenceYellowTracker.prefer_right=True，
        因而 bounds 是右侧完整车道，而不是包含起点/终点两条岔路的总外框。
        不再要求现场并不存在的“11 行稳定三条平行线”。
        """
        result = dict(target=None, speed=None, stop=False, visual=None, estimated=None,
                      boundaries=None, reason=None, terminal=None,
                      terminal_near_y=self.terminal_near_y, terminal_approach=False)
        if self.state in ('STOP', 'FAIL_SAFE'):
            result['stop'] = True
            result['reason'] = self.stop_reason
            return result
        if self.state == 'NORMAL':
            if not route_return:
                return result
            self.state = 'RETURN'
        if self.anchor is None:
            if not straight:
                return result
            if not odom['valid'] or odom['s'] < self.p['min_lap_m']:
                return self.fail(result, odom.get('fault') or 'return_pose_not_confirmed')
            self.anchor = odom.copy()
            self.return_confirmed = True
            self.visible_at = now
        self.distance = odom['s'] - self.anchor['s']
        faults = []
        if not odom['valid']:
            faults.append(odom.get('fault') or 'odom_invalid')
        if self.distance > self.p['search_end_m']:
            faults.append('search_distance_exceeded')
        if faults:
            return self.fail(result, '+'.join(faults))
        dx, dy = odom['x'] - self.anchor['x'], odom['y'] - self.anchor['y']
        # 路程与相对位移都需可信，走弯、原地反复挪车不能单靠积分激活选道。
        displacement = math.hypot(dx, dy)
        if self.state == 'RETURN':
            if min(displacement, self.distance) < self.p['prepare_m']:
                return result
            self.state = 'PREPARE'

        h, w = mask.shape
        left, right = bounds
        current_road = bool(left is not None and right is not None
                            and right-left >= .12*w)
        road = (left+right)/2 if current_road else None
        if current_road:
            # 这里的中心就是已选右车道的实测两边界中心；不再叠加旧总路宽偏置。
            result['visual'] = dict(
                divider_detected=False, divider_confidence=0.0,
                left_boundary=left, right_boundary=right,
                finish_center=road, finish_lane_width=right-left,
                divider_points=[], source='right_lane_pair')
            result['boundaries'] = (left, right)
        result['speed'] = self.p['max_speed']
        goal = None

        if self.state == 'PREPARE':
            if current_road:
                goal = road
            consistent = bool(current_road and (
                self.last_lane is None or abs(road-self.last_lane) < .12*w))
            self.confirm = self.confirm + 1 if consistent else 0
            self.last_lane = road if current_road else None
            if self.confirm >= self.p['confirm_frames']:
                self.state = 'SELECT'
                if self.target is None:
                    self.target = goal
                self.width = right-left

        if self.state in ('SELECT', 'LOCK'):
            # SELECT 接受右侧选择器的新车道；LOCK 后拒绝突然跳到另一条路。
            if current_road and (self.target is None or abs(road-self.target) < .38*w):
                goal = road
                self.last_lane = road
                self.width = (right-left if self.width is None else
                              .85*self.width + .15*(right-left))
            elif self.state == 'LOCK':
                goal = self._locked_center(mask, blue)
                if goal is not None:
                    self.last_lane = goal
                    result['visual'] = dict(
                        divider_detected=False, divider_confidence=0.0,
                        finish_center=goal, finish_lane_width=self.width,
                        divider_points=[], source='locked_boundary_reconstruction')
            if self.state == 'SELECT' and current_road and goal is not None:
                clearance = max(self.p['clearance_px'] * w / 640, self.width * .22)
                inside = left + clearance < ref < right - clearance
                self.lock_frames = self.lock_frames + 1 if inside else 0
                if self.lock_frames >= self.p['lock_frames']:
                    self.state = 'LOCK'
            elif self.state == 'SELECT':
                self.lock_frames = 0

        if goal is None:
            result['stop'] = True
            result['reason'] = 'waiting_for_lane'
            if now - self.visible_at > self.p['vision_timeout_s']:
                return self.fail(result, 'finish_lane_lost')
            return result
        self.visible_at = now
        if self.target is None:
            self.target = goal
        step = self.p['center_step_px'] * w / 640
        self.target += float(np.clip(goal-self.target, -step, step))
        result['target'] = self.target

        if self.state == 'LOCK':
            result['speed'] = self.p['stop_speed']
            terminal = (self._terminal(mask, frame)
                        if self.distance >= self.p['stop_min_m'] else None)
            result['terminal'] = terminal
            result['terminal_near_y'] = self.terminal_near_y
            # 黄色终线与黑色提示字使用独立帧计数：黑字确认帧绝不能变成
            # 黄线确认帧。黄线一出现就从 1 开始，连续 stop_frames 帧才停车。
            self.stop_frames = (self.stop_frames + 1
                                if terminal == 'yellow_line' else 0)
            if terminal != 'terminal_text':
                self.terminal_text_frames = 0
            if self.terminal_start is not None:
                # 黑字只负责低速接近；取消固定里程停车，继续巡线到近端横黄线。
                # 车道丢失、里程异常和搜索距离超限仍由 step 前段保护停车。
                result['speed'] = self.p.get('terminal_speed', self.p['stop_speed'])
                result['terminal_approach'] = True
            elif terminal == 'terminal_text':
                self.terminal_text_frames += 1
                if self.terminal_text_frames >= self.p['stop_frames']:
                    self.terminal_start = self.distance
                    result['speed'] = self.p.get('terminal_speed', self.p['stop_speed'])
                    result['terminal_approach'] = True
            if self.stop_frames >= self.p['stop_frames']:
                self.state = 'STOP'
                self.stop_reason = result['reason'] = 'terminal_line'
                result['stop'] = True
        return result

    def _locked_center(self, mask, blue):
        """按最近实测中心补边界；输出目标仍在 step 内独立平滑。"""
        h, w = mask.shape
        centers = []
        base = self.last_lane if self.last_lane is not None else self.target
        for y in np.linspace(h*.58, h*.78, 7).astype(int):
            xs = _runs(mask[y])
            matches = []
            for sign in (-1, 1):
                edge = base + sign*self.width/2
                if xs:
                    x = min(xs, key=lambda v: abs(v-edge))
                    if abs(x-edge) < self.width*.25:
                        matches.append(x-sign*self.width/2)
            if matches and np.ptp(matches) < self.width*.30:
                x = float(np.mean(matches))
                lo, hi = int(x-self.width*.35), int(x+self.width*.35)
                if 0 <= lo < hi <= w and np.mean(blue[y, lo:hi] != 0) < .18:
                    centers.append(x)
        if len(centers) >= 4 and np.ptp(centers) < self.width*.35:
            return float(np.median(centers))
        return None

    def _terminal(self, mask, frame=None):
        """黄色横线沿用参考判据；现场黑色终点字走独立的近端确认。"""
        h, w = mask.shape
        lo, hi = int(self.target-self.width*.35), int(self.target+self.width*.35)
        if 0 <= lo < hi <= w:
            rows = mask[int(h*self.p['stop_y']):int(h*.96), lo:hi] != 0
            if int(np.count_nonzero(rows.mean(axis=1) > .75)) >= 3:
                return 'yellow_line'
        if frame is not None and self._terminal_text(frame):
            return 'terminal_text'
        return None

    def _terminal_text(self, frame):
        """只看锁定车道中央的黑字近端，排除本车底部和零星机器人暗块。

        扫描最底端固定在 96%：再往下会看到本车黑色车体。命中还必须具有
        足够暗像素、足够有效行，并由外层连续多帧与里程共同确认。
        """
        import cv2
        if self.target is None or self.width is None:
            self.terminal_near_y = None
            return False
        h, w = frame.shape[:2]
        lo = max(0, int(self.target-self.width*.28))
        hi = min(w, int(self.target+self.width*.28))
        y0 = int(h*self.p['terminal_y0'])
        y1 = int(h*self.p['terminal_y1'])
        if not (0 <= lo < hi <= w and 0 <= y0 < y1 <= h):
            self.terminal_near_y = None
            return False
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        dark = ((hsv[:, :, 2] < self.p['terminal_v_max']) &
                (hsv[:, :, 1] < self.p['terminal_s_max'])).astype(np.uint8)
        roi = dark[y0:y1, lo:hi]
        counts = roi.sum(axis=1)
        min_count = max(4, (hi-lo)*self.p['terminal_row_ratio'])
        good = np.flatnonzero(counts >= min_count)
        self.terminal_near_y = ((y0+int(good[-1])+1)/h) if len(good) else None
        return bool(self.terminal_near_y is not None
                    and self.terminal_near_y >= self.p['terminal_trigger_y']
                    and len(good) >= self.p['terminal_min_rows']
                    and int(roi.sum()) >= self.p['terminal_min_dark_px'])

    def fail(self, result, reason):
        self.state = 'FAIL_SAFE'
        self.stop_reason = result['reason'] = reason
        result['stop'] = True
        return result
