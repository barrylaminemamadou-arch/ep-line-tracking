# -*- coding: utf-8 -*-
"""
打靶桥接 —— 供 06_pid_track.py 在「黑线停车后」调用。

设计原则
--------
1) 不重复实现 08_mission.py 里的算法：find_ring_center / pick_target /
   drive_to_angle / laser_comp / target_detect 全部复用，只做编排。
2) 08_mission.py 以数字开头，普通 import 不了，用 importlib 按路径加载（与
   12_laser_probe.py 的 _load_mission 同一招）。
3) 所有外部调用都有 try/except 和降级：车没连、推理服务没起、云台姿态没订阅到，
   都只打印告警、不抛异常、不影响循迹主流程。
4) 「是否打这个靶」由两个配置与五次任务配额共同决定：
     - config.MISSION["fire_classes"]：优先发射名单（桥梁、装甲车、坦克）；
     - config.MISSION["recognize_only_classes"]：保留的现场类别过滤选项；
     - config.MISSION["min_successful_fire_visits"]：按实际 fired>0 的处数补足。
   剩余次数不足以完成配额时，force_fire 可越过类别过滤；fire_classes=[]
   （--no-fire）始终优先，绝不因补打而重新打开发射。

对外接口
--------
    br = MissionBridge(ep)
    br.attach_camera(cam)        # 订阅云台姿态（可选，失败只告警）
    br.set_track_pitch(-15.0)    # 循迹俯角（打完回这个角）
    br.run_once(frame_provider)  # 执行一次「抬头→识别→(打3发)→回位」
                                 # frame_provider() -> frame 或 None
    br.restore()                 # 只回位，不打靶
"""
import importlib.util
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config            # noqa: E402
import target_detect     # noqa: E402

_HERE = os.path.dirname(os.path.abspath(__file__))
_MISSION_PY = os.path.join(_HERE, "08_mission.py")


def _load_mission():
    """用 importlib 加载数字开头的 08_mission.py，返回其 module 或 None。"""
    try:
        spec = importlib.util.spec_from_file_location("_mission08", _MISSION_PY)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    except Exception as e:
        print("  [打靶][!] 加载 08_mission.py 失败：%r" % (e,))
        return None


class MissionFireQuota(object):
    """Plan exactly from completed visits; only actual shots satisfy the quota."""

    def __init__(self, max_visits=5, required=3):
        self.max_visits = max(1, int(max_visits))
        self.required = max(0, min(self.max_visits, int(required)))
        self.results = []

    @property
    def successful(self):
        return sum(1 for result in self.results if int(result.get("fired", 0) or 0) > 0)

    def plan(self):
        visit = len(self.results) + 1
        remaining = max(0, self.max_visits - visit + 1)
        needed = max(0, self.required - self.successful)
        return {
            "visit": visit,
            "remaining": remaining,
            "needed": needed,
            "successful": self.successful,
            # At the last possible visit every recognized class must be attempted.
            "force_fire": bool(remaining > 0 and remaining <= needed),
        }

    def record(self, result):
        if len(self.results) >= self.max_visits:
            raise ValueError("打靶配额收到了超过五次的识别结果")
        self.results.append(dict(result or {}))
        return self.plan()


class MissionBridge(object):
    """一次「停车 → 识别 → 视情况打靶 → 复位」的编排器。"""

    def __init__(self, ep=None, p=None):
        self.ep = ep
        self.p = dict(config.MISSION) if p is None else dict(p)
        self._m = None                      # 08_mission 模块（懒加载）
        self._ang = {"pitch": 0.0, "yaw": 0.0, "got": False, "t": 0.0}
        self._subscribed = False
        self._client = None
        self.vote = None
        self.track_pitch = float(self.p["track_pitch_deg"])
        self.aim_pitch = float(self.p["aim_pitch_deg"])
        # 现场可选的"只识别不打靶"两类（独立于 fire_classes）
        self.recognize_only = self._normalize_recognize_only(
            self.p.get("recognize_only_classes", []))

    # ------------------------------------------------------------ 现场选项校验
    @staticmethod
    def _normalize_recognize_only(value):
        """校验并归一化 recognize_only_classes：空=不启用，非空必须恰好 2 个合法类名。"""
        if value is None:
            return frozenset()
        if isinstance(value, str):
            value = [v.strip() for v in value.replace(",", " ").split() if v.strip()]
        try:
            seq = list(value)
        except TypeError:
            raise ValueError("recognize_only_classes 必须是类名列表，收到 %r" % (value,))
        if not seq:
            return frozenset()
        if len(seq) != 2:
            raise ValueError(
                "recognize_only_classes 必须恰好填 2 个类名（现场选两个只识别不打靶），"
                "当前填了 %d 个：%r" % (len(seq), seq))
        valid = set(target_detect.CLASS_CN)
        bad = [c for c in seq if c not in valid]
        if bad:
            raise ValueError(
                "recognize_only_classes 含未知类名 %r；合法类名：%s"
                % (bad, ", ".join(sorted(valid))))
        if len(set(seq)) != 2:
            raise ValueError("recognize_only_classes 的两个类名不能重复：%r" % (seq,))
        return frozenset(seq)

    # ------------------------------------------------------------ 姿态订阅与图传
    def attach_camera(self, cam=None, track_res="360p"):
        """订阅云台角度，并记录当前图传；同分辨率切换绝不重启 SDK。"""
        self.cam = cam if cam is not None else (self.ep.camera if self.ep is not None else None)
        self.track_res = str(track_res)
        # models/target6.meta.json 明确要求停车识别使用 720p；循迹仍保持原分辨率。
        self.mission_res = "720p"
        # 06 在打开图传后才调用这里，因此当前分辨率就是 track_res。
        self._stream_res = self.track_res
        if self.ep is None:
            return False
        try:
            def _on_angle(a):
                try:
                    self._ang["pitch"] = float(a[0])
                    self._ang["yaw"] = float(a[1])
                    # sub_angle 的第 4 项是相对上电时刻的地面 yaw；直角原地
                    # 转向用它测实际转过多少度，而不是盲积分底盘命令。
                    self._ang["ground_yaw"] = float(a[3])
                    self._ang["got"] = True
                    # 时间戳：gimbal_follow 靠它判断"这是不是一个新样本"，
                    # 免得拿 100 ms 前的旧角度重复下发（v9 修摆头的关键之一）。
                    self._ang["t"] = time.time()
                except Exception:
                    pass

            self.ep.gimbal.sub_angle(freq=20, callback=_on_angle)
            self._subscribed = True
            print("  [打靶] 已订阅云台姿态（freq=20Hz）")
            return True
        except Exception as e:
            print("  [打靶][!] sub_angle 失败，云台复位将退回开环：%r" % (e,))
            return False

    def _set_stream(self, res):
        """必要时切换图传；同分辨率直接复用，避免无意义的 SDK 停开。"""
        cam = getattr(self, "cam", None)
        if self.ep is None or cam is None:
            return
        target = str(res)
        if getattr(self, "_stream_res", None) == target:
            print("  [打靶] 图传保持 %s，无需重启" % target)
            return
        from robomaster import camera
        value = {"360p": camera.STREAM_360P,
                 "540p": camera.STREAM_540P,
                 "720p": camera.STREAM_720P}[target]
        print("  [打靶] 图传停止，准备切换到 %s" % target)
        cam.stop_video_stream()
        print("  [打靶] 图传已停止，重新启动 %s" % target)
        cam.start_video_stream(display=False, resolution=value)
        self._stream_res = target
        print("  [打靶] 图传已切换到 %s" % target)
        time.sleep(1.0)

    def _module(self):
        if self._m is None:
            self._m = _load_mission()
        return self._m

    # ------------------------------------------------------------ 云台角度
    def _drive_to(self, pitch_deg, yaw_deg=0.0, timeout=None):
        """用速度指令把云台开到目标角，绝不走动作队列（recenter/moveto）。"""
        if self.ep is None:
            return None
        m = self._module()
        if m is not None and self._subscribed and self._ang["got"]:
            # 复用 08 的成熟实现（它读写自己的 _ANG，先把我们的实测值同步过去）
            m._ANG.update(self._ang)
            out = m.drive_to_angle(self.ep, w=yaw_deg, p_=pitch_deg,
                                   timeout=timeout,
                                   speed=self.p["gimbal_speed"])
            self._ang.update(m._ANG)
            return out
        # 降级：没订阅到角度就开环打一段速度，不保证到位（只用于无 sub_angle 的机型）
        print("  [打靶][!] 无姿态反馈，pitch 开环调整 %.2fs"
              % (self.p["gimbal_open_ms"] * 0.001))
        try:
            self.ep.gimbal.drive_speed(pitch_speed=self.p["gimbal_speed"], yaw_speed=0)
            time.sleep(self.p["gimbal_open_ms"] / 1000.0)
            self.ep.gimbal.drive_speed(0, 0)
        except Exception:
            pass
        return None

    # ------------------------------------------------------------ 识别服务与资源
    def _ensure_client(self):
        if self._client is None:
            # 识别服务异常必须可见；不能在黑线处静默空等六秒后假装没有靶子。
            self._client = target_detect.TargetClient(autostart=True, verbose=True)
            self.vote = target_detect.VoteWindow(
                window=int(self.p["vote_window"]),
                min_votes=int(self.p["vote_min"]))
        return self._client

    def prepare(self):
        """发车前检查推理服务；关闭空闲连接，到靶时由 08 重新连接。"""
        client = self._ensure_client()
        client.ensure()
        print("  [识别] 靶纸模型服务已就绪：%s:%d"
              % (client.host, client.port))
        # infer_server 对空闲 socket 的读取超时是 10 s。起跑检查到第一靶通常
        # 远超 10 s，保留旧 socket 会让第一帧推理必然撞上 10053 后才重连。
        client.close()
        return True

    def close(self):
        """释放推理服务、云台订阅和 08 自有窗口；可重复调用。"""
        win = getattr(self._m, "_WIN", None) if self._m is not None else None
        if win and win.get("ready"):
            # 整趟退出时才销毁 08 的原生窗口；绝不能 destroyAllWindows 误关 06。
            try:
                import cv2
                cv2.destroyWindow(win["name"])
            except Exception:
                pass
            win["ready"] = False
        if self._client is not None:
            self._client.shutdown()
            self._client = None
        if self._subscribed and self.ep is not None:
            try:
                self.ep.gimbal.unsub_angle()
            except Exception:
                pass
            self._subscribed = False

    # ------------------------------------------------------------ 识别
    def recognize(self, frame_provider, want=None, should_abort=None):
        """采集若干帧投票，返回 (cls_name, conf, det) 或 (None, 0, None)。"""
        cli = self._ensure_client()
        self.vote.reset()
        last_det = None
        deadline = time.time() + float(self.p["recognize_timeout"])
        while time.time() < deadline:
            if should_abort is not None and should_abort():
                print("  [识别] 收到退出/手动/急停请求，中止识别")
                break
            f = frame_provider()
            if f is None:
                time.sleep(0.03)
                continue
            dets = cli.detect(f)
            if dets:
                # 挑选置信度最高的一个作为代表（识别阶段只要"是什么"）
                last_det = max(dets, key=lambda d: d.get("conf", 0.0))
                name, conf, votes = self.vote.feed(dets)
                if name:
                    print("  %s" % target_detect.format_det(last_det))
                    print("  [识别] 多帧投票确认：%s，票数=%d" % (name, votes))
                    return name, conf, last_det
            time.sleep(0.02)
        return None, 0.0, last_det

    # ------------------------------------------------------------ 打靶
    def _should_fire(self, cls_name):
        if cls_name is None:
            return False
        if cls_name in self.recognize_only:
            return False
        allowed = self.p.get("fire_classes")
        if allowed is None or allowed == "all":
            return True
        return cls_name in allowed

    # ------------------------------------------------------------ 一次完整流程
    def run_once(self, frame_provider, want_cls=None, observe_only=False,
                 should_abort=None, on_quit=None, force_fire=False):
        """Run recognition/aiming unchanged; quota only changes the fire decision."""
        out = {"cls": None, "conf": 0.0, "fired": 0,
               "error": None, "aborted": False, "force_fire": bool(force_fire)}
        if observe_only:
            cls, conf, det = self.recognize(
                frame_provider, want=want_cls, should_abort=should_abort)
            out["cls"], out["conf"], out["observe_only"] = cls, conf, True
            out["aborted"] = bool(should_abort is not None and should_abort())
            print("  [黑线] 观察模式：只识别不动云台、不发射（--no-drive）")
            return out
        if self.ep is None:
            print("  [打靶] 空跑模式：跳过抬头/识别/发射（车未连接）")
            return out
        try:
            m = self._module()
            if m is None:
                raise RuntimeError("08_mission.py 未加载")
            self._set_stream(getattr(self, "mission_res", "720p"))
            print("  [打靶] 云台抬头到 pitch=%.0f°（枪管平行地面）" % self.aim_pitch)
            self._drive_to(self.aim_pitch)

            # 瞄准、靶心定位、锁定闸门、发射和探针全部由原版 08 负责。
            args = m.build_parser().parse_args([])
            args.no_drive = False
            args.track = False
            args.auto_start = True
            args.max_targets = 1
            args.show = bool(self.p.get("mission_show", True))
            allowed = self.p.get("fire_classes")
            base_fire = allowed is None or allowed == "all" or bool(allowed)
            args.fire = bool(base_fire)
            args.mission_timeout = min(
                args.mission_timeout,
                args.settle + args.recognize_timeout
                + args.engage_timeout * (args.retry + 1) + 5.0)
            args.frame_timeout = float(self.p.get("frame_timeout_s", 4.0))
            out["fire_enabled"] = bool(base_fire)

            def fire_policy(cls):
                # --no-fire/base_fire has highest priority.  Quota may broaden the
                # preferred class list, never enable physically disabled firing.
                enabled = bool(base_fire and (force_fire or self._should_fire(cls)))
                out["recognize_only"] = bool(base_fire and not enabled)
                cn = target_detect.CLASS_CN.get(cls, (cls, 0))[0]
                if enabled and force_fire:
                    print("  [打靶] 目标 %s(%s)：剩余次数不足，按三靶配额强制补打，每靶 %d 发"
                          % (cn, cls, args.shots))
                elif enabled:
                    print("  [打靶] 目标 %s(%s)，交给原版对准发射流程，每靶 %d 发"
                          % (cn, cls, args.shots))
                elif not base_fire:
                    print("  [靶] 识别到 %s(%s)，--no-fire/全局禁止发射优先，只识别"
                          % (cn, cls))
                else:
                    print("  [靶] 识别到 %s(%s)，非优先三类，只识别不发射" % (cn, cls))
                return enabled

            result = m.run(
                args,
                ep=self.ep,
                client=self._ensure_client(),
                angle_shared=self._ang,
                should_abort=should_abort,
                fire_policy=fire_policy,
                on_quit=on_quit,
                return_result=True)
            if not isinstance(result, dict):
                raise RuntimeError("原版打靶流程未返回结果：%r" % (result,))
            out.update(result)
        except Exception as e:
            out["error"] = repr(e)
            print("  [打靶][!] 流程异常：%r" % (e,))
        finally:
            # 无论识别失败、发射异常还是人工中止，都先恢复云台和原循迹图传。
            try:
                self.restore()
            except Exception as e:
                out["error"] = repr(e)
                print("  [打靶][!] 云台回位异常：%r" % (e,))
            self._set_stream(getattr(self, "track_res", "360p"))
        return out

    def restore(self):
        """云台回到循迹俯角（默认 -15°），并停住。"""
        if self.ep is None:
            return
        print("  [打靶] 云台回位 pitch=%.0f°" % self.track_pitch)
        self._drive_to(self.track_pitch)
        try:
            self.ep.gimbal.drive_speed(0, 0)
        except Exception:
            pass
