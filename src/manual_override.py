# -*- coding: utf-8 -*-
"""手动遥控仲裁层（06_pid_track.py 专用）—— 电脑端接管底盘，但云台/视觉一行不跳过。

为什么必须做成"唯一写入口之前的闸门"，而不是再开一个进程去发 drive_speed
---------------------------------------------------------------------------
`ep.chassis.drive_speed(x, y, z)` 是**覆盖式**的速度设定值（SDK 源码
`_ref/sdk/x/robomaster/chassis.py:395-415`：直接构造 `ProtoChassisSpeedMode`
写 x/y/z，没有队列、没有优先级）。所以：

    循迹主循环 30 Hz 一直在写 drive_speed
    → 另一个进程写进去的手动值最多活 33 ms，就被下一帧 PID 覆盖

这就是"手动被循迹覆盖/打断"的根因；而"先停掉循迹再手动"又不是需求要的
（云台循迹会跟着一起停）。项目里本来就有唯一写入口 `ChassisCommand`
（`06_pid_track.py:136-168`，所有底盘指令都走它），本层就挂在那唯一的出口上：

    ESTOP  >  手动  >  PID 循迹

手动生效时只是把喂给 `drive_speed` 的 (x, z) 换成遥控台的值；
`tc.update()` / `lane_guard` / HUD / `gimbal_follow.step()` **每一帧照常执行**，
所以"云台循迹照常运行"是结构上的保证，不是靠约定。

云台为什么不会被手动开车带偏（两条独立链路）
--------------------------------------------
- 协议层：底盘 = `host2byte(3, 6)`（chassis.py:331），云台 = `host2byte(4, 0)`
  （gimbal.py:166），`gimbal.drive_speed` 还是 async 的（gimbal.py:214）。
  两条消息互不覆盖，底盘指令不可能写进云台的角度回路。
- 代码层：只有 `gimbal_follow.GimbalFollow` 会写云台；本层从不 import/调用任何
  gimbal 接口，遥控台也**故意不做云台按键**（要调俯角仍在 06 窗口按 `,`/`.`）。

怎么收指令（PC 本机环回 UDP，不新增任何车上协议）
--------------------------------------------------
默认 `127.0.0.1:45120`，JSON 一行一个包，非阻塞 `recvfrom`：

- **只绑 127.0.0.1**：同一热点下的手机/别的电脑就算知道端口也打不进来，
  不存在"隔空开走车"的风险。改 config.MANUAL["host"] 才对外，慎用。
- **不开线程**：主循环每帧 `poll()` 一次，读空立即返回（和 gimbal_follow
  "非阻塞步进"同一思路），不会拖慢 30 Hz 的视觉循环，也不引入锁。
- **心跳看门狗**：遥控台 20 Hz 发心跳，超过 `hold_timeout`（默认 0.6 s）没包
  就自动交还循迹 —— 遥控台崩了 / 笔记本休眠 / WiFi 掉，车不会一直手动跑。

状态机（急停锁存，手动不锁存）
------------------------------
    track --set--> manual --release / 0.6s 无心跳--> track
      |                |
      +----estop------>estop --release--> track

- `manual` 不是锁存态：没有心跳就退回 `track`（`fail_action="track"`），
  想掉线就停住不交还，把 fail_action 改成 "stop"。
- `estop` 是锁存态：远端掉线也保持，必须遥控台按 `R` 或 06 窗口按 `C` 才解除。
  急停期间 PID / 丢线状态机 / 打靶触发全部冻结，底盘持续 0 速。

对外接口
--------
    man = ManualOverride(enabled=True)          # 只绑一次端口
    d = man.poll()                              # 每帧一次：收包 + 仲裁 + 斜坡
    if d["estop"]:   ...                        # 急停：底盘 0 速（锁存）
    elif d["active"]: ...                       # 手动：用 d["x"], d["z"]
    else:            ...                        # 循迹：按原来的 PID 走
    man.note(phase="RUN", err=12, ...)          # 每帧回填遥测（随 ack 给遥控台）
    man.release("窗口 C 键")                    # 06 窗口里 C = 交还/解急停
    man.close()

离线自检（不连车、不 import robomaster）：
    D:\\Anaconda\\envs\\ep\\python.exe src\\manual_override.py --selftest
"""
import argparse
import json
import math
import socket
import time

try:
    import config
except Exception:                       # 单独拷出去跑也不至于挂
    config = None

# 默认值；config.MANUAL 覆盖它，构造函数的 params 再覆盖。
# 06 的命令行 --manual-port 只改端口，其余参数集中在这个 dict 里。
DEFAULT = {
    "enabled": True,
    "host": "127.0.0.1",        # 只监听本机环回：别的设备打不进来
    "port": 45120,
    # ---- 遥控台的增量档位（按一下加一档）----
    "x_step": 0.05,             # m/s 每按一下
    "z_step": 8.0,              # °/s 每按一下
    "x_max": 0.35,              # m/s 手动上限（场地里 0.12 循迹就够，留点余量）
    "z_max": 45.0,              # °/s 手动上限（循迹限幅本来是 40）
    # ---- 斜坡：不许一个包让底盘从 0 跳到满速 ----
    "x_accel": 0.8,             # m/s²  0→0.3 m/s 约 0.38 s
    "z_accel": 300.0,           # °/s²
    # ---- 安全 ----
    "hold_timeout": 0.6,        # 遥控台无心跳多久判掉线（s）
    "fail_action": "track",     # 掉线后：track=交还循迹 / stop=原地停住等重连
    # 急停没有开关：进 estop 后 _watchdog 直接 return（不看心跳、不自动解除），
    # 必须人手 R（遥控台）或 C（本窗口）。原来这里有个 estop_latch 键，
    # 但从没被读到过 —— 写 False 也不会有任何效果，所以删掉免得误导。

    "mission_after_release_s": 1.5,   # 交还后多久内不触发黑线打靶（防刚放手就被流程抓走）
    "remote_hz": 20.0,          # 遥控台心跳频率（两边共用，只用于显示/自检）
}

# 遥控台的按键 → (轴, 方向) 的约定（按键解析在 16_manual_ctl.py / 18_manual_gui.py，
# 本模块只负责收包，所以这里不维护按键表）：
#   z>0 = 右转（与 06 的 --sign 1 实测一致），所以 a（左转）= z 负、d（右转）= z 正。


# ---------------------------------------------------------------- 小工具
def _clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _approach(cur, tgt, step):
    """朝目标走一步，不越过。"""
    if abs(tgt - cur) <= step:
        return tgt
    return cur + (step if tgt > cur else -step)


def _finite(v):
    try:
        return math.isfinite(float(v))
    except Exception:
        return False


def _san(v):
    """把遥测值收敛成 JSON 安全的基本类型（float 保留 3 位）。"""
    if isinstance(v, bool) or v is None or isinstance(v, str):
        return v
    if isinstance(v, int):
        return v
    if isinstance(v, float):
        return round(v, 3) if math.isfinite(v) else None
    try:
        return round(float(v), 3)
    except Exception:
        return str(v)


# ---------------------------------------------------------------- 仲裁层
class ManualOverride(object):
    """底盘写入口的优先级闸门 + 本机 UDP 指令接收器。全同步，无线程无锁。"""

    def __init__(self, enabled=True, params=None, say=print):
        p = dict(DEFAULT)
        if config is not None:
            p.update(getattr(config, "MANUAL", {}) or {})
        p.update(params or {})
        self.p = p
        self.say = say or (lambda *a: None)
        self.enabled = bool(enabled) and bool(p.get("enabled", True))

        self.state = "track"        # track / manual / estop
        self.tx = self.tz = 0.0     # 遥控台要的目标值
        self.x = self.z = 0.0       # 斜坡后真正下发的值
        self.tel = {}               # 循迹侧回填的遥测（随 ack 回给遥控台）

        self._sock = None
        self._peer = None
        self._last_rx = 0.0
        self._last_ramp = 0.0
        self._t_enter = 0.0
        self._held = 0.0            # 本次手动持续了多久（交还时给主循环补计时）
        self._just_entered = False
        self._just_released = False
        self._rx_n = 0
        self._tx_n = 0
        self._bad = 0
        self._stop_logged = False
        self._open()

    # ------------------------------------------------------------------ 端口
    def _open(self):
        if not self.enabled:
            return
        host, port = str(self.p["host"]), int(self.p["port"])
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind((host, port))
            s.setblocking(False)
        except Exception as e:
            self.say("  [手动] udp %s:%d 绑定失败（%r）→ 本次不接管底盘。"
                     % (host, port, e))
            self.say("         多半是 06 已经在跑 / 端口被占；换端口用 --manual-port")
            try:
                s.close()
            except Exception:
                pass
            self.enabled = False
            return
        self._sock = s
        self.say("  [手动] 遥控台入口 udp %s:%d（仅本机；桌面端 src\\16_manual_ctl.py）"
                 % (host, port))

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None

    # ------------------------------------------------------------------ 主循环
    def poll(self, now=None):
        """每帧调一次：收包 → 仲裁 → 看门狗 → 斜坡。返回快照 dict（键恒定）。"""
        now = time.time() if now is None else now
        self._just_entered = False
        self._just_released = False
        if not self.enabled:
            return self._snapshot(now)

        self._drain(now)
        self._watchdog(now)
        self._ramp(now)
        return self._snapshot(now)

    def _snapshot(self, now):
        st = "off" if not self.enabled else self.state
        manual = st == "manual"
        return {
            "state": st,
            "active": manual,
            "estop": st == "estop",
            "x": self.x if manual else 0.0,
            "z": self.z if manual else 0.0,
            # tx/tz 是"遥控台上的目标值"：非手动态本来就被 release/estop 清零，
            # 直接回原值，遥控台才能把它当权威值来显示与继续步进。
            "tx": self.tx,
            "tz": self.tz,
            "just_entered": self._just_entered,
            "just_released": self._just_released,
            "held_s": self._held,
            "link": (now - self._last_rx) if self._last_rx else None,
            "rx": self._rx_n,
        }

    # ------------------------------------------------------------------ 收包
    def _drain(self, now):
        while True:
            try:
                data, addr = self._sock.recvfrom(2048)
            except BlockingIOError:
                break
            except OSError:                 # Windows: 对端没了会抛 WSAECONNRESET
                break
            except Exception:
                break
            self._peer = addr
            self._last_rx = now
            self._rx_n += 1
            try:
                msg = json.loads(data.decode("utf-8", "replace"))
                if not isinstance(msg, dict):
                    raise ValueError("not an object")
            except Exception:
                self._bad += 1
                continue
            self._handle(msg, now)
            self._reply(msg, addr, now)

    def _handle(self, msg, now):
        t = str(msg.get("t") or msg.get("type") or "").lower()
        if t in ("hello", "ping"):
            return
        if t == "set":
            if self.state == "estop":
                if not self._stop_logged:
                    self._stop_logged = True
                    self.say("  [急停] 锁存中，忽略运动指令（遥控台 R / 本窗口 C 解除）")
                return
            x = msg.get("x", self.tx)
            z = msg.get("z", self.tz)
            if not _finite(x) or not _finite(z):
                self.say("  [手动] 收到非法速度 x=%r z=%r，已忽略" % (x, z))
                return
            self.tx = _clip(float(x), -float(self.p["x_max"]), float(self.p["x_max"]))
            self.tz = _clip(float(z), -float(self.p["z_max"]), float(self.p["z_max"]))
            if self.state != "manual":
                self._enter_manual(now)
            return
        if t == "estop":
            self._enter_estop(now)
            return
        if t in ("release", "clear", "quit"):
            self.release("遥控台 %s" % t, now)
            return
        self._bad += 1

    def _reply(self, msg, addr, now):
        if self._sock is None:
            return
        d = {
            "t": "ack",
            "seq": msg.get("seq"),
            "state": "off" if not self.enabled else self.state,
            "x": round(self.x, 3), "z": round(self.z, 2),
            "tx": round(self.tx, 3), "tz": round(self.tz, 2),
            # 服务端的有效上限，遥控台据此做同样的钳位与显示（config.MANUAL
            # 改过 x_max/z_max 时，桌面端不用跟着改代码）
            "lim": [float(self.p["x_max"]), float(self.p["z_max"])],
            "tel": self.tel,
            "now": round(now, 3),
        }
        try:
            self._sock.sendto(json.dumps(d, ensure_ascii=False).encode("utf-8"), addr)
            self._tx_n += 1
        except Exception:
            pass

    # ------------------------------------------------------------------ 状态迁移
    def _enter_manual(self, now):
        self.state = "manual"
        self._just_entered = True
        self._t_enter = now
        self._held = 0.0
        self.x = self.z = 0.0       # 不继承循迹此刻的速度，从 0 爬起来
        self._last_ramp = now
        self._stop_logged = False
        self.say("  [手动] 接管底盘：x/z 由遥控台给，视觉/车道守卫/HUD/云台 yaw 锁定全部照常；"
                 "PID 输出被屏蔽。")
        self.say("         交还循迹：遥控台按 R（或本窗口 C）；急停：遥控台 E。")

    def _enter_estop(self, now):
        if self.state == "manual":
            self._held = now - self._t_enter
        self.state = "estop"
        self.tx = self.tz = 0.0
        self.x = self.z = 0.0
        self._stop_logged = False
        self.say("  [急停] 底盘 (0,0) 并锁存：PID / 丢线状态机 / 打靶全部冻结，"
                 "云台姿态保持。解除：遥控台 R 或本窗口 C。")

    def release(self, why="", now=None):
        """交还循迹（同时也解除急停锁存）。重复调用无副作用。"""
        now = time.time() if now is None else now
        if self.state == "track":
            return False
        if self.state == "manual":
            self._held = now - self._t_enter
        was = self.state
        self.state = "track"
        self.tx = self.tz = self.x = self.z = 0.0
        self._just_released = True
        self.say("  [手动] 已交还循迹（%s，%s 持续 %.1fs）。PID 复位，云台/视觉未中断。"
                 % (why, "手动" if was == "manual" else "急停", self._held))
        return True

    def _watchdog(self, now):
        if self.state != "manual":
            return
        if now - self._last_rx <= float(self.p["hold_timeout"]):
            return
        if str(self.p.get("fail_action", "track")) == "stop":
            if not self._stop_logged:
                self._stop_logged = True
                self.tx = self.tz = 0.0
                self.x = self.z = 0.0
                self.say("  [手动] 遥控台 %.1fs 无心跳 → 原地停住等重连（fail_action=stop）"
                         % (now - self._last_rx))
            self.tx = self.tz = 0.0
            return
        self.release("遥控台 %.1fs 无心跳" % (now - self._last_rx), now)

    def _ramp(self, now):
        if self.state != "manual":
            self.x = self.z = 0.0
            return
        dt = (now - self._last_ramp) if self._last_ramp else 0.0
        self._last_ramp = now
        dt = _clip(dt, 0.0, 0.2)
        self.x = _approach(self.x, self.tx, float(self.p["x_accel"]) * dt)
        self.z = _approach(self.z, self.tz, float(self.p["z_accel"]) * dt)

    # ------------------------------------------------------------------ 遥测
    def note(self, **kw):
        """每个控制帧把循迹侧的状态写进来；ack 会原样带回遥控台，用来核对
        「视觉/云台确实没断」。只收基本类型，None 表示该模块没开。"""
        tel = self.tel
        for k, v in kw.items():
            tel[k] = _san(v)

    # ------------------------------------------------------------------ 显示
    def hud(self):
        """06 窗口右下角那一行。没接过遥控台就返回空串，不占版面。"""
        if not self.enabled:
            return ""
        if self.state == "estop":
            return "ESTOP 已锁  0速  R/C 解除"
        if self.state == "manual":
            return "MANUAL x=%+.2f m/s z=%+.0f deg/s  R 交还  E 急停" % (self.x, self.z)
        if self._peer is not None:
            age = (time.time() - self._last_rx) * 1000.0
            return "遥控台空闲 udp:%d  %s" % (
                int(self.p["port"]), "在线" if age < 1000 else "已离线")
        return ""


# ================================================================== 离线自检
def _selftest(port=45129):
    """不需要车、不需要 robomaster：真 socket 打一遍协议 + 仲裁 + 看门狗。"""
    port = int(port)
    n_ok = [0, 0]

    def chk(name, cond, extra=""):
        if cond:
            n_ok[0] += 1
            print("  [OK]   %s %s" % (name, extra))
        else:
            n_ok[1] += 1
            print("  [FAIL] %s %s" % (name, extra))

    man = ManualOverride(enabled=True,
                         params={"port": port, "hold_timeout": 0.5,
                                 "fail_action": "track"},
                         say=lambda *a: None)
    if man._sock is None:
        print("[FAIL] 绑不上 udp 127.0.0.1:%d（端口被占用？换 --port）" % port)
        return 1

    cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cli.bind(("127.0.0.1", 0))
    cli.setblocking(False)
    dst = ("127.0.0.1", port)
    seq = [0]

    def send(t, **kw):
        seq[0] += 1
        d = {"t": t, "seq": seq[0]}
        d.update(kw)
        cli.sendto(json.dumps(d).encode("utf-8"), dst)
        return seq[0]

    def await_ack(timeout=0.5, want_seq=None):
        t0 = time.time()
        last = None
        while time.time() - t0 < timeout:
            man.poll()
            try:
                data, _ = cli.recvfrom(4096)
            except Exception:
                time.sleep(0.005)
                continue
            last = json.loads(data.decode("utf-8"))
            if want_seq is None or last.get("seq") == want_seq:
                return last
        return last

    def tick(sec, hb=True):
        """按 30 Hz 跑一段时间，返回 (最后一帧快照, 期间是否出现过迁移)。
        hb=True 时按遥控台的真实节奏每 50 ms 发一次心跳 —— 没有心跳时
        看门狗会在 hold_timeout 后交还，那正是 ④ 要单独测的东西。"""
        seen = {"entered": False, "released": False}
        last = None
        t0 = time.time()
        next_hb = t0
        while time.time() - t0 < sec:
            now = time.time()
            if hb and now >= next_hb:
                send("hello")
                next_hb = now + 0.05
            last = man.poll()
            seen["entered"] = seen["entered"] or last["just_entered"]
            seen["released"] = seen["released"] or last["just_released"]
            time.sleep(1.0 / 30.0)
        return last, seen

    print("\n  手动遥控仲裁层自检（真 socket / 假底盘，%d ms 一帧）" % 33)
    print("  " + "-" * 62)

    # ① 握手：未接管时必须是 track
    a = await_ack(want_seq=send("hello"))
    chk("hello → ack", a is not None and a.get("t") == "ack", "state=%s" % (a or {}).get("state"))
    chk("初始状态 track", (a or {}).get("state") == "track")

    # ② 越界钳位：x=9 / z=999 必须被压到 x_max / z_max
    a = await_ack(want_seq=send("set", x=9.0, z=999.0))
    chk("set 越界钳位", (a or {}).get("tx") == man.p["x_max"]
        and (a or {}).get("tz") == man.p["z_max"],
        "tx=%.2f tz=%.1f" % ((a or {}).get("tx", 0), (a or {}).get("tz", 0)))
    chk("set 触发接管", (a or {}).get("state") == "manual")

    # ③ 斜坡：0.4 s 之内不许一步到位，但必须往目标爬
    last, seen = tick(0.4)
    chk("斜坡不跳变也不停车", 0.0 < last["x"] < float(man.p["x_max"]),
        "x=%.3f (0.4s)" % last["x"])
    chk("急停前没误迁移", not seen["released"])

    # ④ 心跳看门狗：停止心跳超过 hold_timeout（0.5 s）→ 自动交还
    last, seen = tick(0.75, hb=False)
    chk("无心跳自动交还", last["state"] == "track" and seen["released"],
        "state=%s held=%.2fs" % (last["state"], last["held_s"]))
    chk("交还后归零", last["x"] == 0.0 and last["z"] == 0.0)

    # ⑤ 急停：立刻 0 速 + 锁存
    a = await_ack(want_seq=send("estop"))
    chk("estop 立刻 0 速", (a or {}).get("state") == "estop"
        and (a or {}).get("x") == 0.0 and (a or {}).get("z") == 0.0)
    last, _ = tick(0.75)
    chk("急停锁存（掉线不解除）", last["state"] == "estop")
    a = await_ack(want_seq=send("set", x=0.3, z=0.0))
    chk("锁存中拒绝运动指令", (a or {}).get("state") == "estop"
        and (a or {}).get("tx") == 0.0)

    # ⑥ 解除 → 回到 track
    a = await_ack(want_seq=send("release"))
    chk("release 解除急停", (a or {}).get("state") == "track")

    # ⑦ 遥测回填：note() 的内容必须原样出现在 ack.tel 里
    man.note(phase="RUN", valid=True, err=12, rows=9, hold=0, yaw=0.4, pitch=-19.8)
    a = await_ack(want_seq=send("hello"))
    tel = (a or {}).get("tel") or {}
    chk("遥测回填", tel.get("phase") == "RUN" and tel.get("err") == 12
        and tel.get("pitch") == -19.8, "tel=%s" % json.dumps(tel, ensure_ascii=False))

    # ⑧ 脏数据不能把接收端搞挂
    cli.sendto(b"\xff\xfe{not json", dst)
    cli.sendto(json.dumps({"t": "set", "x": "nan", "z": 1}).encode(), dst)
    cli.sendto(json.dumps({"t": "什么鬼"}).encode(), dst)
    last, _ = tick(0.15)
    chk("脏包/NaN 被忽略且存活", last["state"] == "track" and man._bad >= 2,
        "bad=%d" % man._bad)

    cli.close()
    man.close()
    print("  " + "-" * 62)
    print("  通过 %d 项，失败 %d 项" % (n_ok[0], n_ok[1]))
    return 0 if n_ok[1] == 0 else 1


def main():
    ap = argparse.ArgumentParser(description="手动遥控仲裁层（06 的底盘写入口闸门）")
    ap.add_argument("--selftest", action="store_true", help="离线自检（不连车，真 socket）")
    ap.add_argument("--port", type=int, default=45129, help="自检用的端口（默认 45129）")
    args = ap.parse_args()
    if args.selftest:
        return _selftest(args.port)
    ap.print_help()
    print("\n这个文件是库（被 06_pid_track.py import），不用单独跑。")
    print("要验证它：--selftest；要遥控车：先跑 06，再跑 src\\16_manual_ctl.py")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
