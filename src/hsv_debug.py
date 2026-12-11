# -*- coding: utf-8 -*-
"""HSV 二值化实时调试界面（06_pid_track.py 用）。

要解决的问题
------------
调阈值时以前得"改文件 → 重跑"，或者另开 `05_hsv_tuner.py` 那套（它有自己的取帧/显示，
和正在跑的循迹不是同一个进程、同一份参数）。这里把 6 个滑条直接挂到**正在跑的那个
`TrackCenter` 的参数字典上**：拖一下，下一帧就按新值算，不用重启、不用改文件。

设计要点
--------
- `p` 是 `TrackCenter.p` 的**同一个 dict 对象**，就地改键值。`vision_track.TrackCenter.update`
  每帧都从 `self.p` 重新读参数，所以下一帧自动生效（没有任何缓存层要刷新）。
- 只写 6 个 HSV 键（`h_min/h_max/s_min/s_max/v_min/v_max`），
  `state/hsv.json` 里其它键（`area_min`/`band_*`/`rows`/`ref_x`...）原样保留。
  注意**不能**整份 `p` 存回去：`06_pid_track.py` 在 720p 下会把 `ref_x/gap_min/bridge_gap/max_step`
  按画面宽度自动缩放，存回去就把缩放后的值写进文件了。
- 拖完滑条**自动存**（默认 0.6 s 无操作后落盘），下次启动直接生效；
  `s` 立刻存、`r` 从文件恢复、`h` 隐藏/显示、`Esc` 关闭（关掉后与没这个功能时完全一致）。
- 每帧只做 6 次 `getTrackbarPos`（微秒级）+ 一张 mask 的 `imshow`，不碰循迹主循环的节奏。
- 不自己调 `cv2.waitKey`：键盘由主循环统一分发（一个进程只能有一处 waitKey，否则会抢键）。

窗口
----
- `HSV 调试 (s存 r恢复 h隐藏 Esc关)`：6 个滑条
- `mask 预览`：当前二值掩膜（就是 `tc.mask`，和循迹用的是同一张）
"""

import json
import os

import cv2

WIN = "HSV 调试 (s存 r恢复 h隐藏 Esc关)"
MASK_WIN = "mask 预览"

# (滑条名, hsv.json 键, 上限)  —— OpenCV 的 8 位 HSV：H 0~179，S/V 0~255
SLIDERS = (
    ("H_lo", "h_min", 179),
    ("H_hi", "h_max", 179),
    ("S_lo", "s_min", 255),
    ("S_hi", "s_max", 255),
    ("V_lo", "v_min", 255),
    ("V_hi", "v_max", 255),
)
HSV_KEYS = tuple(k for _, k, _ in SLIDERS)


def _alive(win):
    """窗口还在不在。点 X 关掉窗口后，再拿它去调 getTrackbarPos/imshow 会抛异常，
    而 OpenCV 的 imshow 还会「自动重建」——用户明明关了，它自己又冒出来。
    所有 GUI 调用前先过这里。"""
    try:
        return float(cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE)) > 0.0
    except Exception:
        return False


class HsvDebug(object):
    """6 个滑条 + mask 预览 + 存取键。就地改 `p`，下一帧生效。"""

    def __init__(self, p, path, enabled=True, autosave=True, autosave_delay=0.6,
                 say=print):
        self.p = p
        self.path = path
        self.enabled = bool(enabled)
        self.autosave = bool(autosave)
        self.autosave_delay = float(autosave_delay)
        self.say = say
        self.visible = False
        self._dirty = False
        self._mask_closed_said = False
        self._last_change = 0.0
        self._n_saved = 0
        self._snapshot = None          # 打开时的值，`Esc` 关闭不做改动
        if self.enabled:
            self._open()

    # ------------------------------------------------------------------ 窗口
    def _open(self):
        try:
            self._snapshot = {k: int(round(float(self.p.get(k, 0)))) for k in HSV_KEYS}
            cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
            for name, key, hi in SLIDERS:
                v = int(round(float(self.p.get(key, 0))))
                v = max(0, min(hi, v))
                cv2.createTrackbar(name, WIN, v, hi, lambda _v: None)
            cv2.namedWindow(MASK_WIN, cv2.WINDOW_NORMAL)
            self.visible = True
            self.say("  [HSV] 调试界面已开：拖滑条即时生效（自动存 %s）；"
                     "`s` 存 / `r` 恢复 / `h` 隐藏 / `Esc` 关闭" % self.path)
        except Exception as e:                      # 没有 GUI 就安静降级
            self.enabled = False
            self.visible = False
            self.say("  [HSV] 调试界面打开失败（%r），本次不启用" % (e,))

    def _read(self):
        out = {}
        for name, key, hi in SLIDERS:
            try:
                out[key] = int(cv2.getTrackbarPos(name, WIN))
            except Exception:
                return None
        return out

    def _write_sliders(self):
        for name, key, hi in SLIDERS:
            try:
                cv2.setTrackbarPos(name, WIN, max(0, min(hi, int(round(float(self.p.get(key, 0)))))))
            except Exception:
                pass

    # ------------------------------------------------------------------ 每帧
    def poll(self, mask=None, now=None):
        """读滑条 → 就地改 `p` → （到点）自动存 → 刷 mask 预览。返回是否变了。"""
        if not self.enabled:
            return False
        if not _alive(WIN):
            # 用户点 X 把滑条窗关掉了：先把当前值存一次，再彻底放手（不重建、不报错）
            if self._dirty and self.autosave:
                self.save(quiet=True)
            self.enabled = False
            self.visible = False
            self._dirty = False
            self.say("  [HSV] 滑条窗被关掉了（点 X）：阈值保持当前值，后续不再读滑条")
            return False
        import time as _t
        now = _t.time() if now is None else now
        vals = self._read()
        changed = False
        if vals:
            for key, v in vals.items():
                cur = int(round(float(self.p.get(key, v))))
                if v != cur:
                    self.p[key] = v
                    changed = True
            if changed:
                self._dirty = True
                self._last_change = now
                # 低端 > 高端时给一次提示（不拦，肉眼一看 mask 全黑就知道）
                for lo_k, hi_k in (("h_min", "h_max"), ("s_min", "s_max"), ("v_min", "v_max")):
                    if int(self.p[lo_k]) > int(self.p[hi_k]):
                        self.say("  [HSV] 注意：%s(%d) > %s(%d)，掩膜会是全黑"
                                 % (lo_k, int(self.p[lo_k]), hi_k, int(self.p[hi_k])))
            if self._dirty and self.autosave and (now - self._last_change) >= self.autosave_delay:
                self.save(quiet=True)
        if mask is not None:
            self.preview(mask)
        return changed

    def preview(self, mask):
        """只刷 mask 预览，不读滑条（主循环每帧只读一次滑条，省一半 GUI 调用）。"""
        if not self.enabled or not self.visible or mask is None:
            return
        if not _alive(MASK_WIN):
            if not self._mask_closed_said:
                self._mask_closed_said = True
                self.say("  [HSV] mask 预览窗被关掉了：不再刷新预览（滑条照常生效，`h` 可唤回）")
            return
        try:
            cv2.imshow(MASK_WIN, mask)
        except Exception:
            self.visible = False

    # ------------------------------------------------------------------ 存取
    def save(self, quiet=False):
        """只把 6 个 HSV 键写回文件，其它键原样保留（格式与现有文件一致）。"""
        data = {}
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception:
            data = {}
        for k in HSV_KEYS:
            data[k] = int(round(float(self.p.get(k, data.get(k, 0)))))
        try:
            os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
            with open(self.path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.say("  [HSV] 保存失败：%r" % (e,))
            return False
        self._dirty = False
        self._n_saved += 1
        if quiet:      # 自动保存：打一行紧凑的，方便在日志里确认「拖了就生效」
            self.say("  [HSV] 已存 H %d~%d S %d~%d V %d~%d"
                     % (data["h_min"], data["h_max"], data["s_min"],
                        data["s_max"], data["v_min"], data["v_max"]))
        else:
            self.say("  [HSV] 已写入 %s ：H %d~%d  S %d~%d  V %d~%d"
                     % (self.path, data["h_min"], data["h_max"], data["s_min"],
                        data["s_max"], data["v_min"], data["v_max"]))
        return True

    def restore(self):
        """从文件恢复（6 个 HSV 键），并把滑条同步过去。"""
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception as e:
            self.say("  [HSV] 恢复失败，读不到 %s：%r" % (self.path, e))
            return False
        got = {k: int(round(float(data[k]))) for k in HSV_KEYS if k in data}
        if not got:
            self.say("  [HSV] 文件里没有 HSV 键，未恢复")
            return False
        self.p.update(got)
        self._write_sliders()
        self._dirty = False
        self.say("  [HSV] 已从文件恢复：H %d~%d  S %d~%d  V %d~%d"
                 % (got.get("h_min", 0), got.get("h_max", 0), got.get("s_min", 0),
                    got.get("s_max", 0), got.get("v_min", 0), got.get("v_max", 0)))
        return True

    # ------------------------------------------------------------------ 键盘
    def handle_key(self, key):
        """接主循环分发的按键。返回 True 表示这个键被本模块吃掉了。"""
        if not self.enabled or key is None or key == 255:
            return False
        if key == ord("s"):
            self.save()
            return True
        if key == ord("r"):
            self.restore()
            return True
        if key == ord("h"):
            self.set_visible(not self.visible)
            return True
        if key == 27:                                  # Esc
            self.close()
            return True
        return False

    def set_visible(self, on):
        self.visible = bool(on) and self.enabled
        if self.visible:
            self._mask_closed_said = False
        for w in (WIN, MASK_WIN):
            try:
                if self.visible:
                    cv2.namedWindow(w, cv2.WINDOW_NORMAL)
                else:
                    cv2.destroyWindow(w)
            except Exception:
                pass
        self.say("  [HSV] 调试界面 → %s%s"
                 % ("显示" if self.visible else "隐藏",
                    "（滑条仍在生效；`h` 唤回）" if not self.visible else ""))

    def close(self):
        """关闭调试窗口：之后行为与没有这个功能时完全一致（参数保留当前值）。"""
        if not self.enabled:
            return
        self.enabled = False
        self.visible = False
        for w in (WIN, MASK_WIN):
            try:
                cv2.destroyWindow(w)
            except Exception:
                pass
        self.say("  [HSV] 调试界面已关闭，继续用当前值跑（已自动存 %d 次）" % self._n_saved)

    def close_all(self):
        """进程退出时收尾：不留悬浮窗口。"""
        self.enabled = False
        self.visible = False
        for w in (WIN, MASK_WIN):
            try:
                cv2.destroyWindow(w)
            except Exception:
                pass

    # ------------------------------------------------------------------ 状态
    def status(self):
        if not self.enabled:
            return "off"
        return "on" if self.visible else "hidden"
