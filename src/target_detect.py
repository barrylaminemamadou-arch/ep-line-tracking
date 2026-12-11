# -*- coding: utf-8 -*-
"""
靶纸识别客户端 —— py3.8 侧（车上控制进程 import 这个）。

为什么不直接 import ultralytics：torch 2.7+ 不支持 python3.8，而车上控制必须用
D:\\Anaconda\\envs\\ep\\python.exe（3.8.20，robomaster 只发 cp38 wheel）。
所以推理放在 .venv-yolo 的独立进程里（training/infer_server.py），这里只做
"把帧发过去、把结果收回来"，本机环回，一帧 1~3 ms 的传输开销可以忽略。

对外三件东西：
    cli  = TargetClient()            # 连接/重连/拉起服务都自己管
    dets = cli.detect(frame)         # 列表，失败时是 []
    vote = VoteWindow()              # 多帧投票，压单帧抖动
    name, conf = vote.feed(dets)

打印格式（考核要求"在 PC 终端正确打印识别内容"，这就是那行字）：
    [靶] 坦克(tank)  conf=0.87  权重5  中心=(642,355)  框=(410,120,880,600)
"""
import json
import os
import socket
import struct
import subprocess
import sys
import time

import cv2
import numpy as np

import config

CLASS_CN = {
    "tent": ("帐篷", 1),
    "bunker": ("地堡", 2),
    "castle": ("地堡", 2),   # 2026-12-04 新五类模型的地堡类名
    "bridge": ("桥梁", 3),
    "armored_vehicle": ("装甲车", 4),
    "pillbox": ("碉堡", 2),   # 不在考核范围，权重按地堡记，只用于打印
    "tank": ("坦克", 5),
}


def imread_unicode(path, flags=None):
    """
    cv2.imread 在 Windows 上打不开带中文的路径（本项目的图片目录就叫
    visual/YOLO六类靶纸/），会静默返回 None。这里用 fromfile + imdecode 绕过。
    """
    flags = cv2.IMREAD_COLOR if flags is None else flags
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except OSError:
        return None
    if data.size == 0:
        return None
    return cv2.imdecode(data, flags)


def imwrite_unicode(path, img):
    """cv2.imwrite 同理，中文路径写不进去，用 imencode + tofile。"""
    ext = os.path.splitext(str(path))[1] or ".jpg"
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        return False
    buf.tofile(str(path))
    return True


def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("推理服务关闭了连接")
        buf += chunk
    return buf


class TargetClient(object):
    """一个长连接，跨帧复用；断了自动重连一次。"""

    def __init__(self, host=None, port=None, timeout=None, autostart=True, verbose=True):
        self.host = host or config.INFER_HOST
        self.port = port or config.INFER_PORT
        self.timeout = timeout or config.INFER_TIMEOUT
        self.autostart = autostart
        self.verbose = verbose
        self.sock = None
        self.proc = None
        self.last_ms = 0.0
        self.fail_count = 0

    # ---------------------------------------------------------------- 连接
    def _log(self, msg):
        if self.verbose:
            print(msg)

    def _connect(self):
        s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(self.timeout)
        self.sock = s

    def _port_open(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=0.3)
            s.close()
            return True
        except OSError:
            return False

    def _start_server(self, wait_s=120.0):
        if not os.path.exists(config.INFER_PY):
            raise RuntimeError("找不到训练环境：%s" % config.INFER_PY)
        if not os.path.exists(config.MODEL_PT):
            raise RuntimeError("找不到模型：%s（先跑 training/train.py）" % config.MODEL_PT)

        self._log("[INFER] 推理服务没在跑，正在拉起：%s" % config.INFER_SERVER)
        self.proc = subprocess.Popen(
            [config.INFER_PY, config.INFER_SERVER,
             "--model", config.MODEL_PT,
             "--imgsz", str(config.INFER_IMGSZ),
             "--port", str(self.port)],
            cwd=config.ROOT,
        )
        t0 = time.time()
        while time.time() - t0 < wait_s:
            if self.proc.poll() is not None:
                raise RuntimeError("推理服务启动即退出（exit %s），看它的报错" % self.proc.returncode)
            if self._port_open():
                self._log("[INFER] 服务就绪，用时 %.1f s（首次启动含 CUDA 初始化）" % (time.time() - t0))
                return
            time.sleep(0.5)
        raise RuntimeError("等 %.0f s 推理服务还没起来" % wait_s)

    def ensure(self):
        if self.sock is not None:
            return
        if not self._port_open():
            if not self.autostart:
                raise RuntimeError("推理服务未启动（%s:%d）" % (self.host, self.port))
            self._start_server()
        self._connect()
        self._log("[INFER] 已连上 %s:%d" % (self.host, self.port))

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def shutdown(self):
        """连带把自动拉起的服务进程一起关掉（脚本退出时调用）。"""
        self.close()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None

    # ---------------------------------------------------------------- 推理
    def detect(self, frame, conf=0.5, iou=0.45):
        """发一帧，返回 dets 列表。任何异常都吞掉并记 fail_count —— 识别失败不该让车停死。"""
        if frame is None:
            return []
        try:
            self.ensure()
        except Exception as e:
            self.fail_count += 1
            if self.fail_count in (1, 10, 100):
                self._log("[INFER][!] %s" % e)
            return []

        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            return []
        jpg = buf.tobytes()
        head = json.dumps({
            "w": int(frame.shape[1]), "h": int(frame.shape[0]),
            "conf": float(conf), "iou": float(iou), "ts": time.time(),
        }).encode("utf-8")

        try:
            self.sock.sendall(struct.pack(">I", len(head)) + head +
                              struct.pack(">I", len(jpg)) + jpg)
            n = struct.unpack(">I", recv_exact(self.sock, 4))[0]
            resp = json.loads(recv_exact(self.sock, n).decode("utf-8"))
        except (OSError, socket.timeout, ConnectionError, struct.error) as e:
            self.fail_count += 1
            self._log("[INFER][!] 通信失败（%r），重连" % (e,))
            self.close()
            return []

        self.last_ms = float(resp.get("ms", 0.0))
        if not resp.get("ok"):
            self.fail_count += 1
            self._log("[INFER][!] 服务端报错：%s" % resp.get("err"))
            return []
        return resp.get("dets") or []


def best_det(dets, geom_only=True):
    """取置信度最高、且过了几何闸门的那一个。dets 已按 conf 降序。"""
    for d in dets:
        if geom_only and not d.get("geom_ok"):
            continue
        return d
    return None


def format_det(d, index=None):
    """终端那一行字。考核看的就是这行。"""
    name = d.get("cls", "?")
    cn, weight = CLASS_CN.get(name, (name, d.get("weight", 0)))
    x1, y1, x2, y2 = d.get("xyxy", [0, 0, 0, 0])
    cx, cy = d.get("center", [0, 0])
    tag = "".join(["[靶", str(index), "] "]) if index is not None else "[靶] "
    return ("%s%s(%s)  conf=%.2f  权重%d  中心=(%d,%d)  框=(%d,%d,%d,%d)"
            % (tag, cn, name, d.get("conf", 0), weight, cx, cy, x1, y1, x2, y2))


class VoteWindow(object):
    """
    多帧投票：车停稳后连拍 N 帧，同一个类名至少 min_votes 票才算认出来。
    单帧误检在连续 10 帧里凑不齐 6 票，所以这层同时干了"压误报"的活。
    """

    def __init__(self, window=10, min_votes=6):
        self.window = window
        self.min_votes = min_votes
        self.hist = []

    def reset(self):
        self.hist = []

    def feed(self, dets):
        """返回 (cls, 平均conf, 票数) 或 (None, 0.0, 0)；未达票数时 cls 为 None。"""
        d = best_det(dets)
        self.hist.append(d["cls"] if d else None)
        if len(self.hist) > self.window:
            self.hist.pop(0)

        counts = {}
        for c in self.hist:
            if c:
                counts[c] = counts.get(c, 0) + 1
        if not counts:
            return None, 0.0, 0
        cls, votes = max(counts.items(), key=lambda kv: kv[1])
        if votes < self.min_votes:
            return None, 0.0, votes

        confs = [x["conf"] for x in [d] if d and d["cls"] == cls]
        return cls, (sum(confs) / len(confs) if confs else 0.0), votes

    @property
    def votes(self):
        counts = {}
        for c in self.hist:
            if c:
                counts[c] = counts.get(c, 0) + 1
        return counts


def smoke_test():
    """不连车，只用一张本地图片验证"服务能起、能回 JSON、打印格式对"。"""
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True)
    a = ap.parse_args()

    frame = imread_unicode(a.image)
    if frame is None:
        print("[FATAL] 读不了图片：%s" % a.image)
        return 2

    cli = TargetClient()
    t0 = time.time()
    dets = cli.detect(frame)
    print("[SMOKE] 往返 %.1f ms（含服务端 %0.1f ms）" % ((time.time() - t0) * 1000, cli.last_ms))
    if not dets:
        print("[SMOKE] 没有检出任何目标")
    for i, d in enumerate(dets, 1):
        print(format_det(d, i) + ("" if d.get("geom_ok") else "  ← 几何闸门拒绝：%s" % d.get("geom_reason")))
    vote = VoteWindow()
    for _ in range(10):
        print("[SMOKE] 投票 -> %r" % (vote.feed(cli.detect(frame)),))
    cli.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(smoke_test())
