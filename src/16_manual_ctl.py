# -*- coding: utf-8 -*-
"""电脑端手动遥控台（16）—— 开车的手，云台不动。

和谁配套
--------
在 PC 上先跑 `06_pid_track.py`（它才是连着车的那个进程），再开一个窗口跑本脚本：

    D:\\Anaconda\\envs\\ep\\python.exe src\\06_pid_track.py
    D:\\Anaconda\\envs\\ep\\python.exe src\\16_manual_ctl.py

本脚本**不连车、不碰 SDK、不发底盘指令**，只往 `127.0.0.1:45120` 丢 UDP JSON，
由 06 里的 `manual_override.ManualOverride` 在底盘唯一写入口 `ChassisCommand`
之前仲裁。所以云台/视觉那套（`gimbal_follow`、`vision_track`、`lane_guard`）
一行都没被绕过 —— 这就是"手动开车时云台循迹照常跑"的实现方式。

链路为什么是环回 UDP 而不是 WiFi 直连小车
------------------------------------------
项目里唯一的通信方式是 robomaster SDK 的 STA 链路（PC → 192.168.43.143，
`config.apply_robot_ip()` / `state/car_ip.txt`），而 SDK 的 `drive_speed` 是
**覆盖式**的（`_ref/sdk/x/robomaster/chassis.py:395-415`，无队列无优先级）：
两个进程同时写，谁慢谁被覆盖。所以手动控制**不能**另开一条到车的通道，
必须挂在 06 唯一的写入口上。环回 UDP 只是"电脑内部两个窗口说话"，
既不新增车上协议，也不占 WiFi。

按键（Windows 控制台，无需任何第三方库）
----------------------------------------
    w / s     前进 / 后退一档（每按一下加一档，松开保持）
    a / d     左转 / 右转一档
    空格      速度归零（仍在手动，不交还循迹）
    + / -     调步长；t 选 x 档，y 选 z 档
    R         交还循迹（解除手动/急停）
    E         急停（锁存，必须 R 才解除）
    Q / Esc   交还并退出

只想看链路通不通（不发送任何运动指令）：

    python src\\16_manual_ctl.py --probe
"""
import argparse
import json
import os
import socket
import sys
import time

try:
    import msvcrt
except Exception:
    msvcrt = None

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 45120
WIDTH = 66


# ------------------------------------------------------------------ 控制台
def _enable_vt():
    """让老 conhost 也认 ANSI（VSCode/Windows Terminal 本来就认）。"""
    if os.name != "nt":
        return False
    try:
        import ctypes
        k = ctypes.windll.kernel32
        h = k.GetStdHandle(-11)
        mode = ctypes.c_uint32()
        if not k.GetConsoleMode(h, ctypes.byref(mode)):
            return False
        return bool(k.SetConsoleMode(h, mode.value | 0x0004))
    except Exception:
        return False


class Screen(object):
    """不闪的定宽刷新：光标归位 + 行尾清空，而不是整屏 cls。"""

    def __init__(self, ansi=True):
        self.ansi = bool(ansi) and _enable_vt()
        self.started = False

    def start(self):
        if self.ansi:
            sys.stdout.write("\x1b[?25l")      # 藏光标
            sys.stdout.flush()
        self.started = True

    def draw(self, lines):
        pad = [u"%-*s" % (WIDTH, ln) if len(ln) <= WIDTH else ln[:WIDTH]
               for ln in lines]
        if self.ansi:
            buf = ["\x1b[H"]
            for ln in pad:
                buf.append(ln + "\x1b[K\n")
            buf.append("\x1b[J")
            sys.stdout.write("".join(buf))
        else:
            if self.started:
                sys.stdout.write("\n")
            sys.stdout.write("\n".join(pad) + "\n")
        sys.stdout.flush()

    def close(self):
        if self.ansi:
            sys.stdout.write("\x1b[?25h\x1b[0m\n")
            sys.stdout.flush()


# ------------------------------------------------------------------ 客户端
class Remote(object):
    """一个 UDP 套接字 + 一份本地目标值。同步，无线程。"""

    def __init__(self, host=DEFAULT_HOST, port=DEFAULT_PORT, hz=20.0):
        self.dst = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.period = 1.0 / max(1.0, float(hz))

        self.seq = 0
        self.armed = False            # True = 心跳里带 set（即"我要开着"）
        self.tx = self.tz = 0.0       # 目标值（服务端 ack 是权威）
        self.x_step = 0.05
        self.z_step = 8.0
        self.x_max = 0.35
        self.z_max = 45.0
        self.step_axis = "x"          # +/- 调哪一档

        self.ack = None
        self.last_ack = 0.0
        self.rtt = None
        self.n_tx = 0
        self.n_rx = 0
        self.bad = 0
        self.trust_seq = 0            # 只信任这个 seq 之后的 ack 里的 state
        self._sent = {}               # seq -> 发送时刻（算 RTT）
        self._next = 0.0

    # ---- 收发
    def _send(self, t, **kw):
        self.seq += 1
        d = {"t": t, "seq": self.seq}
        d.update(kw)
        try:
            self.sock.sendto(json.dumps(d, ensure_ascii=False).encode("utf-8"), self.dst)
            self.n_tx += 1
            self._sent[self.seq] = time.time()
            if len(self._sent) > 64:
                for k in sorted(self._sent)[:32]:
                    self._sent.pop(k, None)
        except Exception:
            pass
        return self.seq

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except Exception:
                break
            try:
                a = json.loads(data.decode("utf-8", "replace"))
                if not isinstance(a, dict) or a.get("t") != "ack":
                    raise ValueError("not ack")
            except Exception:
                self.bad += 1
                continue
            self.n_rx += 1
            self.ack = a
            self.last_ack = time.time()
            t0 = self._sent.pop(a.get("seq"), None)
            if t0:
                self.rtt = (self.last_ack - t0) * 1000.0
            lim = a.get("lim")
            if isinstance(lim, list) and len(lim) == 2:
                self.x_max, self.z_max = float(lim[0]), float(lim[1])
            # 服务端是权威：它说 track 就说明手动已被交还（看门狗 / 别处按了 R）
            if a.get("seq") is not None and a["seq"] >= self.trust_seq:
                if a.get("state") == "manual":
                    self.armed = True
                    self.tx = float(a.get("tx") or 0.0)
                    self.tz = float(a.get("tz") or 0.0)
                else:
                    self.armed = False
                    self.tx = self.tz = 0.0

    def beat(self, now):
        if now < self._next:
            return
        self._next = now + self.period
        if self.armed:
            self._send("set", x=self.tx, z=self.tz)
        else:
            self._send("hello")

    def link_ms(self):
        if not self.last_ack:
            return None
        return (time.time() - self.last_ack) * 1000.0

    def online(self):
        ms = self.link_ms()
        return ms is not None and ms < 800.0

    # ---- 指令
    def _clamp(self):
        self.tx = max(-self.x_max, min(self.x_max, self.tx))
        self.tz = max(-self.z_max, min(self.z_max, self.tz))

    def _push(self):
        self._clamp()
        self.armed = True
        seq = self._send("set", x=self.tx, z=self.tz)
        self.trust_seq = seq

    def nudge(self, axis, sign):
        if axis == "x":
            self.tx += sign * self.x_step
        else:
            self.tz += sign * self.z_step
        self._push()

    def stop_move(self):
        self.tx = self.tz = 0.0
        self._push()

    def release(self):
        self.armed = False
        self.tx = self.tz = 0.0
        self.trust_seq = self._send("release")

    def estop(self):
        self.armed = False
        self.tx = self.tz = 0.0
        self.trust_seq = self._send("estop")

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


# ------------------------------------------------------------------ 画面
def _state_text(ack, online):
    if not online:
        return u"离线", u"06 没在跑 / 端口不对"
    st = (ack or {}).get("state")
    return {"track": u"循迹中", "manual": u"手动", "estop": u"急停锁存",
            "off": u"未启用"}.get(st, str(st)), ""


def render(rem):
    ack = rem.ack or {}
    online = rem.online()
    st_txt, hint = _state_text(rem.ack, online)
    tel = ack.get("tel") or {}

    link = u"%.0f ms" % rem.link_ms() if rem.link_ms() is not None else u"-"
    rtt = u"%.0f" % rem.rtt if rem.rtt is not None else u"-"

    L = [u"┌" + u"─" * (WIDTH - 2) + u"┐",
         u"│ EP 手动遥控台  →  %s:%d" % (rem.dst[0], rem.dst[1]),
         u"├" + u"─" * (WIDTH - 2) + u"┤",
         u"│ 链路   %s   ack %s   RTT %s ms   收/发 %d/%d"
         % (u"在线" if online else u"离线", link, rtt, rem.n_rx, rem.n_tx)]
    if hint:
        L.append(u"│ ✗ %s" % hint)
        L.append(u"│   另一个窗口先跑： python src\\06_pid_track.py")
    L.append(u"│ 底盘   %s" % st_txt)
    if ack.get("state") == "estop":
        L.append(u"│ ⚠ 急停已锁存：底盘持续 0 速，按 R 解除")
    else:
        L.append(u"│ 下发   x=%+.3f m/s   z=%+.1f deg/s"
                 % (ack.get("x") or 0.0, ack.get("z") or 0.0))
        L.append(u"│ 目标   x=%+.3f m/s   z=%+.1f deg/s   (上限 ±%.2f / ±%.0f)"
                 % (rem.tx, rem.tz, rem.x_max, rem.z_max))
    L.append(u"├" + u"─" * (WIDTH - 2) + u"┤")
    # 这三行就是"云台循迹没断"的证据：手动期间它们必须一直在动
    L.append(u"│ 视觉   phase=%-6s rows=%-3s valid=%-3s err=%-5s hold=%s"
             % (tel.get("phase") or u"-", tel.get("rows", u"-"),
                1 if tel.get("valid") else 0, tel.get("err", u"-"),
                tel.get("hold", u"-")))
    yaw = tel.get("yaw")
    pitch = tel.get("pitch")
    L.append(u"│ 云台   yaw=%s pitch=%s %s"
             % ((u"%+.1f°" % yaw) if isinstance(yaw, (int, float)) else u"-",
                (u"%+.1f°" % pitch) if isinstance(pitch, (int, float)) else u"-",
                tel.get("gf") or u""))
    L.append(u"├" + u"─" * (WIDTH - 2) + u"┤")
    L.append(u"│ w/s 前进后退   a/d 左转右转   空格 停   R 交还   E 急停")
    step = (u"x±%.2f m/s" % rem.x_step) if rem.step_axis == "x" else (u"z±%.0f °/s" % rem.z_step)
    L.append(u"│ t/y 选档位   +/- 步长(%s)   Q 退出" % step)
    L.append(u"└" + u"─" * (WIDTH - 2) + u"┘")
    return L


def banner(rem):
    return [u"",
            u"  EP 手动遥控台（16）  目标 %s:%d" % (rem.dst[0], rem.dst[1]),
            u"  正在握手……（服务端 = 06_pid_track.py 里的 ManualOverride）",
            u""]


# ------------------------------------------------------------------ 键盘
def _keys_from_console():
    """非阻塞取一次按键；没有就返回空列表。"""
    if msvcrt is None:
        return []
    out = []
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):        # 方向键/功能键的前导字节
            ch2 = msvcrt.getwch()
            ch = {"H": "w", "P": "s", "K": "a", "M": "d"}.get(ch2, "")
        out.append(ch)
    return out


def _keys_from_stdin():
    """非 Windows：按行读命令，一行一个（w/s/a/d/stop/release/estop/quit）。"""
    import select
    if not select.select([sys.stdin], [], [], 0)[0]:
        return []
    line = sys.stdin.readline()
    if not line:
        return ["q"]
    return [line.strip().lower()]


def _apply(rem, ch):
    if ch in ("w", "s", "a", "d"):
        axis, sign = {"w": ("x", +1), "s": ("x", -1),
                      "a": ("z", -1), "d": ("z", +1)}[ch]
        rem.nudge(axis, sign)
        return True
    if ch in (" ", "stop", "0"):
        rem.stop_move()
        return True
    if ch in ("r", "release", "c"):
        rem.release()
        return True
    if ch in ("e", "estop"):
        rem.estop()
        return True
    if ch in ("+", "="):
        if rem.step_axis == "x":
            rem.x_step = min(0.15, round(rem.x_step + 0.01, 3))
        else:
            rem.z_step = min(30.0, rem.z_step + 2.0)
        return True
    if ch in ("-", "_"):
        if rem.step_axis == "x":
            rem.x_step = max(0.01, round(rem.x_step - 0.01, 3))
        else:
            rem.z_step = max(1.0, rem.z_step - 2.0)
        return True
    if ch == "t":
        rem.step_axis = "x"
        return True
    if ch == "y":
        rem.step_axis = "z"
        return True
    if ch in ("q", "\x1b"):
        return False
    return True


# ------------------------------------------------------------------ 主程序
def run(host, port, hz, ansi):
    rem = Remote(host, port, hz)
    scr = Screen(ansi)
    scr.start()
    scr.draw(banner(rem))
    time.sleep(0.35)

    keys = _keys_from_console if msvcrt is not None else _keys_from_stdin
    if msvcrt is None:
        print("  （非 Windows 控制台：改为逐行输入命令，见 --help）")

    next_draw = 0.0
    alive = True
    try:
        while alive:
            now = time.time()
            rem.poll()
            rem.beat(now)
            for ch in keys():
                if not ch:
                    continue
                if not _apply(rem, ch):
                    alive = False
                    break
            if now >= next_draw:
                next_draw = now + 0.1
                scr.draw(render(rem))
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        was_manual = (rem.ack or {}).get("state") == "manual"
        if was_manual or rem.armed:
            rem.release()
            time.sleep(0.05)
        rem.close()
        scr.close()
        print(u"  退出：%s" % (u"已发 release，底盘交还循迹"
                              if (was_manual or rem.armed) else u"未接管过底盘"))
    return 0


def probe(host, port, sec=2.0):
    """只握手、不运动：确认 06 的仲裁层在听，顺便看服务端参数。"""
    rem = Remote(host, port, 20.0)
    print(u"  探测 %s:%d（%.0f 秒，只发 hello，不会让车动）……" % (host, port, sec))
    t0 = time.time()
    while time.time() - t0 < sec:
        rem.beat(time.time())
        rem.poll()
        time.sleep(0.02)
    if not rem.n_rx:
        print(u"  ✗ 没有任何 ack。可能：①06 没在跑；②06 带 --no-manual；")
        print(u"    ③端口被占用；④host/port 不匹配。")
        print(u"    查占用： netstat -ano | findstr 45120")
        rem.close()
        return 1
    a = rem.ack or {}
    print(u"  ✓ 收到 %d 个 ack，RTT %.1f ms，state=%s，上限 ±%.2f m/s / ±%.0f °/s"
          % (rem.n_rx, rem.rtt or 0.0, a.get("state"), rem.x_max, rem.z_max))
    tel = a.get("tel") or {}
    print(u"    遥测：phase=%s rows=%s valid=%s err=%s yaw=%s pitch=%s"
          % (tel.get("phase"), tel.get("rows"), tel.get("valid"),
             tel.get("err"), tel.get("yaw"), tel.get("pitch")))
    if a.get("state") == "off":
        print(u"  ! 服务端把手动关了（--no-manual 或端口绑定失败），指令不生效。")
    rem.close()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="EP 电脑端手动遥控台（配合 06_pid_track.py 的 ManualOverride）")
    ap.add_argument("--host", default=DEFAULT_HOST, help="默认 127.0.0.1（只走本机环回）")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="默认 45120")
    ap.add_argument("--hz", type=float, default=20.0, help="心跳频率，默认 20")
    ap.add_argument("--probe", action="store_true", help="只握手不运动，验证链路")
    ap.add_argument("--no-ansi", action="store_true", help="不用 ANSI 刷新（重定向日志时用）")
    args = ap.parse_args(argv)
    if args.probe:
        return probe(args.host, args.port)
    return run(args.host, args.port, args.hz, not args.no_ansi)


if __name__ == "__main__":
    raise SystemExit(main())
