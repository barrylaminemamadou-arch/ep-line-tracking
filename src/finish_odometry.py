# -*- coding: utf-8 -*-
"""底盘真实位置里程；取自参考 backup.01，仅保留本场地适用的部分。"""

import math
import threading
import time


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class Odometry:
    """累计 SDK 位置反馈的相邻欧氏距离，异常缺口不静默接续。"""

    def __init__(self, params):
        self.p = params
        self.lock = threading.Lock()
        self.last = None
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
                px, py, stamp = self.last
                dt = now - stamp
                if dt <= 0:
                    return
                ds = math.hypot(x - px, y - py)
                if (dt > self.p["odom_timeout_s"]
                        or ds > self.p["odom_max_mps"] * dt + .02):
                    if ds > .04:
                        self.broken = True
                else:
                    self.s += ds
            self.last = x, y, now

    def snapshot(self, yaw, now):
        with self.lock:
            yaw_fresh = yaw is not None and math.isfinite(float(yaw))
            if yaw_fresh:
                yaw = float(yaw)
                self.yaw_unwrapped = (yaw if self.yaw is None else
                                      self.yaw_unwrapped + wrap(yaw - self.yaw))
                self.yaw = yaw
            x, y, stamp = self.last or (None, None, None)
            position_fresh = (stamp is not None and
                              0 <= now - stamp <= self.p["odom_timeout_s"])
            return dict(
                x=x, y=y, s=self.s, yaw=self.yaw,
                yaw_unwrapped=self.yaw_unwrapped, stamp=stamp,
                valid=position_fresh and not self.broken,
                fault=("position_jump" if self.broken else
                       "position_stale" if not position_fresh else None))
