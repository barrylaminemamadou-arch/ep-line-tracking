# -*- coding: utf-8 -*-
"""把 SDK 的原生 H.264 解码隔离到子进程。

libmedia_codec 在损坏/异常码流上可能直接 access violation，Python 的
try/except 无法接住。这里保持 SDK H264Decoder.decode() 的接口不变，但让
真正的解码发生在独立 worker 中；worker 退出时返回空帧并重建，由 06 原有的
无帧停车等待逻辑接管，不让整趟循迹随原生解码器一起退出。
"""
import atexit
import os
import pickle
import queue
import struct
import subprocess
import sys
import threading
import time
import types


_HEADER = struct.Struct("!I")
_MAX_MESSAGE = 64 * 1024 * 1024
_DECODE_TIMEOUT_S = 1.0


def _read_exact(stream, size):
    chunks = []
    remaining = int(size)
    while remaining:
        chunk = stream.read(remaining)
        if not chunk:
            raise EOFError("decoder pipe closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


class IsolatedH264Decoder(object):
    """与 libmedia_codec.H264Decoder 相同的 decode(data) 外观。"""

    def __init__(self, worker_path=None):
        self._worker_path = worker_path or os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "stream_decoder_worker.py")
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        state_dir = os.path.join(root, "state")
        os.makedirs(state_dir, exist_ok=True)
        self._log_path = os.path.join(state_dir, "decoder_worker.log")
        self._log_fh = open(self._log_path, "ab", buffering=0)
        self._proc = None
        self._reader = None
        self._responses = None
        self._lock = threading.Lock()
        self._closed = False
        self.restarts = 0
        self._start()
        atexit.register(self.close)

    def _log(self, text):
        line = ("[%s] %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), text)).encode(
            "utf-8", errors="replace")
        try:
            self._log_fh.write(line)
        except Exception:
            pass

    def _start(self):
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self._proc = subprocess.Popen(
            [sys.executable, "-X", "faulthandler", "-u", self._worker_path],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=self._log_fh, bufsize=0, creationflags=flags)
        self._responses = queue.Queue(maxsize=2)

        def read_responses(proc, responses):
            try:
                while True:
                    size = _HEADER.unpack(_read_exact(proc.stdout, _HEADER.size))[0]
                    if not 0 < size <= _MAX_MESSAGE:
                        raise ValueError("invalid decoder response size: %d" % size)
                    responses.put(pickle.loads(_read_exact(proc.stdout, size)))
            except Exception as exc:
                try:
                    responses.put_nowait(("error", repr(exc)))
                except queue.Full:
                    pass

        self._reader = threading.Thread(
            target=read_responses, args=(self._proc, self._responses),
            name="isolated-h264-reader", daemon=True)
        self._reader.start()

    def _stop_worker(self):
        proc = self._proc
        self._proc = None
        if proc is None:
            return
        for stream in (proc.stdin, proc.stdout):
            try:
                stream.close()
            except Exception:
                pass
        try:
            proc.terminate()
            proc.wait(timeout=1.0)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=1.0)
            except Exception:
                pass

    def _restart(self, reason):
        self._stop_worker()
        self.restarts += 1
        message = "H.264 worker rebuilt (#%d): %s" % (self.restarts, reason)
        self._log(message + "\n")
        print("  [图传] 解码子进程已隔离重建；主控继续等待有效帧。", flush=True)
        self._start()

    def decode(self, data):
        if not data or self._closed:
            return []
        payload = bytes(data)
        if len(payload) > _MAX_MESSAGE:
            return []
        with self._lock:
            for attempt in range(2):
                proc = self._proc
                try:
                    if proc is None or proc.poll() is not None:
                        raise BrokenPipeError("decoder worker is not running")
                    proc.stdin.write(_HEADER.pack(len(payload)))
                    proc.stdin.write(payload)
                    proc.stdin.flush()
                    status, value = self._responses.get(timeout=_DECODE_TIMEOUT_S)
                    if status != "ok":
                        raise RuntimeError(value)
                    return value
                except (EOFError, BrokenPipeError, OSError, RuntimeError,
                        queue.Empty, ValueError, pickle.PickleError) as exc:
                    self._restart(repr(exc))
            return []

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._stop_worker()
        try:
            self._log_fh.close()
        except Exception:
            pass


class StreamRecovery(object):
    """持续无帧时在后台停开 SDK 图传；主循环始终可零速并刷新云台。

    只重建 IsolatedH264Decoder 不能修复已经卡住的 StreamConnection。这里只在
    同一段故障持续超过门限时启动一个后台线程，主循环不得同时读相机；恢复后
    仍由 06 的连续有效帧闸门决定是否继续运动。失败不强退，按间隔继续重试。
    """

    def __init__(self, params=None):
        p = dict(params or {})
        self.enabled = bool(p.get("enabled", True))
        self.restart_after_s = max(0.5, float(p.get("restart_after_s", 2.0)))
        self.retry_interval_s = max(0.5, float(p.get("retry_interval_s", 6.0)))
        self._events = queue.Queue()
        self._thread = None
        self._last_started = None
        self._closed = False
        self.attempts = 0

    @property
    def busy(self):
        thread = self._thread
        return bool(thread is not None and thread.is_alive())

    def poll(self):
        """取出后台已完成事件；只由主线程消费和打印。"""
        events = []
        while True:
            try:
                events.append(self._events.get_nowait())
            except queue.Empty:
                return events

    def tick(self, cam, resolution, fault_since, now=None):
        """无效帧分支调用；返回本次需要落盘/打印的恢复事件。"""
        events = self.poll()
        if not self.enabled or self._closed or fault_since is None:
            return events
        now = time.time() if now is None else float(now)
        thread = self._thread
        if thread is not None and not thread.is_alive():
            thread.join(0)
            self._thread = None
        if self.busy or now - float(fault_since) < self.restart_after_s:
            return events
        if (self._last_started is not None
                and now - self._last_started < self.retry_interval_s):
            return events

        self.attempts += 1
        attempt = self.attempts
        self._last_started = now
        started = {
            "kind": "restart_started", "attempt": attempt,
            "elapsed": round(max(0.0, now - float(fault_since)), 3),
            "resolution": str(resolution),
        }
        events.append(started)
        self._thread = threading.Thread(
            target=self._restart_stream,
            args=(cam, str(resolution), attempt),
            name="sdk-video-stream-recovery", daemon=True)
        self._thread.start()
        return events

    def _restart_stream(self, cam, resolution, attempt):
        stop_error = None
        try:
            cam.stop_video_stream()
        except Exception as exc:
            # 已断开的连接也允许停失败；仍要尝试 start，让 SDK 重新连接。
            stop_error = repr(exc)
        try:
            result = cam.start_video_stream(display=False, resolution=resolution)
            if result is False:
                raise RuntimeError("start_video_stream returned False")
        except Exception as exc:
            self._events.put({
                "kind": "restart_error", "attempt": attempt,
                "resolution": resolution, "error": repr(exc),
                "stop_error": stop_error,
            })
            return
        self._events.put({
            "kind": "restart_done", "attempt": attempt,
            "resolution": resolution, "stop_error": stop_error,
        })

    def close(self):
        """退出前等待正在执行的 SDK 停开，避免它与最终清理并发。"""
        self._closed = True
        thread = self._thread
        if (thread is not None and thread.is_alive()
                and thread is not threading.current_thread()):
            thread.join(timeout=6.0)
        return not self.busy


def install_isolated_decoder():
    """在 Robot() 创建 LiveView 前调用；只改当前进程，不改已安装的 SDK。"""
    from robomaster import media
    if getattr(media, "_ep_isolated_h264", False):
        return False
    native = media.libmedia_codec
    media.libmedia_codec = types.SimpleNamespace(
        H264Decoder=IsolatedH264Decoder,
        OpusDecoder=native.OpusDecoder)
    media._ep_isolated_h264 = True
    print("  图传解码：独立子进程隔离（异常时重建，主控停车等帧）", flush=True)
    return True
