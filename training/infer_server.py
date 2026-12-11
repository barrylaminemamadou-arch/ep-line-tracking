# -*- coding: utf-8 -*-
"""
靶纸推理服务 —— 跑在训练环境（py3.10 + .venv-yolo），常驻后台。

为什么是独立进程：车上控制必须用 D:\\Anaconda\\envs\\ep\\python.exe（3.8.20，
robomaster 只发 cp38 wheel），而 torch 2.7+ 不支持 3.8。于是把"推理"和"控制"
拆成两个进程，帧走本机 TCP 环回，互不干扰。

协议（客户端 src/target_detect.py 实现，别改这里不改那里）：
  请求 = [4B 大端 JSON 长度][JSON 头 utf-8][JPEG 字节]
        头: {"w":1280,"h":720,"conf":0.5,"iou":0.45,"ts":1720000000.0}
  响应 = [4B 大端 JSON 长度][JSON]
        体: {"ok":true,"ms":23.4,"dets":[{...}],"err":null}
        单个 det: {"cls_id":5,"cls":"tank","name":"tank","weight":5,
                   "conf":0.87,"xyxy":[x1,y1,x2,y2],"center":[cx,cy],
                   "geom_ok":true,"geom_reason":""}

启动：
    D:\\ep_car\\.venv-yolo\\Scripts\\python.exe D:\\ep_car\\training\\infer_server.py
    ... --model D:\\ep_car\\models\\target6.pt
    ... --image 某张图.jpg        # 单图自检，跑完就退出
    ... --bench                   # 拿 val 集测吞吐，跑完就退出

就绪标志：stdout 打出 READY（run_infer.ps1 靠它判断能不能起控制进程）。
"""
import argparse
import json
import socket
import struct
import sys
import threading
import time
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

ROOT = Path(__file__).resolve().parents[1]

# 类别名与权重（PDF：帐篷1 地堡2 桥梁3 装甲车4 坦克5；碉堡不在考核范围，按地堡的权重算）
OUTPUT_NAMES = {
    "tent": ("帐篷", 1),
    "bunker": ("地堡", 2),
    "castle": ("地堡", 2),   # 2026-12-04 新五类模型的地堡类名
    "bridge": ("桥梁", 3),
    "armored_vehicle": ("装甲车", 4),
    "pillbox": ("碉堡", 2),
    "tank": ("坦克", 5),
}
# 2026-11-30 决策（修订）：一开始把 pillbox 并进 bunker，实测后改成六类照原样输出，
# 不合并。这里保留空字典，合并只作为可选项（meta.json 里填了才生效）。
DEFAULT_ALIAS = {}


def load_meta(model_path: Path):
    """类名顺序与别名以 models/target6.meta.json 为准，没有就用内置默认值。"""
    meta_path = model_path.with_suffix(".meta.json")
    alias = dict(DEFAULT_ALIAS)
    names = None
    if meta_path.exists():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            names = meta.get("names")
            alias.update(meta.get("alias") or {})
        except Exception as e:  # 元数据坏了不该拖垮推理
            print(f"[WARN] 读 {meta_path} 失败：{e}")
    return names, alias


class TargetDetector:
    def __init__(self, model_path: str, imgsz: int, device: str):
        import torch
        from ultralytics import YOLO

        self.torch = torch
        self.imgsz = imgsz
        if device == "auto":
            device = "0" if torch.cuda.is_available() else "cpu"
        self.device = device
        self.half = device != "cpu" and torch.cuda.is_available()

        self.model = YOLO(str(model_path))
        self.names_ds, self.alias = load_meta(Path(model_path))
        if self.names_ds is None:
            self.names_ds = {i: n for i, n in enumerate(self.model.names.values())}
        else:
            self.names_ds = {int(k): v for k, v in self.names_ds.items()}

        # 预热：第一次推理要建 kernel/分配显存，别把这几百 ms 算进第一帧
        import numpy as np

        dummy = np.zeros((imgsz, imgsz, 3), dtype=np.uint8)
        t0 = time.time()
        # ultralytics 8.4 起 half= 已废弃，统一用 quantize=16（FP16）/ None（FP32）
        self.model.predict(dummy, imgsz=imgsz, device=device,
                           quantize=16 if self.half else None, verbose=False)
        print(f"[WARM] 预热 {(time.time() - t0) * 1000:.0f} ms  device={device}  "
              f"fp16={self.half}  imgsz={imgsz}")

    def out_name(self, ds_name: str) -> str:
        return self.alias.get(ds_name, ds_name)

    def detect(self, bgr, conf: float, iou: float):
        h, w = bgr.shape[:2]
        res = self.model.predict(
            bgr, imgsz=self.imgsz, conf=conf, iou=iou,
            device=self.device, quantize=16 if self.half else None, verbose=False,
        )[0]

        dets = []
        boxes = res.boxes
        if boxes is not None and len(boxes):
            xyxy = boxes.xyxy.cpu().numpy()
            scores = boxes.conf.cpu().numpy()
            clss = boxes.cls.cpu().numpy().astype(int)
            for (x1, y1, x2, y2), s, c in zip(xyxy, scores, clss):
                ds_name = self.names_ds.get(int(c), str(c))
                name = self.out_name(ds_name)
                label, weight = OUTPUT_NAMES.get(name, (name, 0))
                ok, reason = geom_check(bgr, (x1, y1, x2, y2), w, h)
                dets.append({
                    "cls_id": int(c),
                    "cls": name,                      # 五类口径，可直接打印
                    "ds_cls": ds_name,                # 六类原始名，排障用
                    "label_cn": label,
                    "weight": weight,
                    "conf": float(s),
                    "xyxy": [float(x1), float(y1), float(x2), float(y2)],
                    "center": [float((x1 + x2) / 2), float((y1 + y2) / 2)],
                    "geom_ok": bool(ok),
                    "geom_reason": reason,
                })
        dets.sort(key=lambda d: d["conf"], reverse=True)
        return dets


def geom_check(bgr, box, w: int, h: int):
    """
    几何+颜色闸门，专门压"把靶纸以外的花纹/显示器/纸箱当成靶"的误报。
    三条都过才算 True；不过只是打标记，检测结果仍然返回，由调用方决定用不用。
    """
    import cv2
    import numpy as np

    x1, y1, x2, y2 = [int(round(v)) for v in box]
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w - 1, x2), min(h - 1, y2)
    bw, bh = x2 - x1, y2 - y1
    if bw < 8 or bh < 8:
        return False, "框太小"

    # 1) 靶纸是竖长方形 A4，考核挂在靶架上，宽高比 0.6~1.4
    ar = bw / float(bh)
    if not (0.6 <= ar <= 1.4):
        return False, f"宽高比 {ar:.2f} 不像靶纸"
    # 2) 过滤远景小靶/误报。2026-12-04 第一处真实地堡在 720p 下
    # 宽约 190 px（15%），缩到 640 后仅 95 px，旧 15% 闸门把识别正确的靶
    # 全部挡在投票之前。12% 仍保留最小像素、宽高比和蓝环占比三道约束。
    if bw < 0.12 * w:
        return False, f"框宽仅 {bw / w:.0%} 画面，太远"
    # 3) 靶纸必有蓝色同心圆环：框内蓝色像素占比
    crop = bgr[y1:y2, x1:x2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (100, 60, 60), (130, 255, 255))
    frac = float(np.count_nonzero(blue)) / float(blue.size)
    if frac < 0.10:
        return False, f"蓝环占比仅 {frac:.1%}"
    return True, ""


# ── 协议层 ────────────────────────────────────────────────────────────
def recv_exact(sock, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("对端已关闭")
        buf += chunk
    return buf


def handle_client(conn, det: TargetDetector):
    import cv2
    import numpy as np

    conn.settimeout(10.0)
    with conn:
        while True:
            try:
                head_len = struct.unpack(">I", recv_exact(conn, 4))[0]
                if not (0 < head_len < 65536):
                    raise ConnectionError(f"头长度异常 {head_len}")
                head = json.loads(recv_exact(conn, head_len).decode("utf-8"))
                jpg_len = struct.unpack(">I", recv_exact(conn, 4))[0]
                if not (0 < jpg_len < 32 * 1024 * 1024):
                    raise ConnectionError(f"帧长度异常 {jpg_len}")
                jpg = recv_exact(conn, jpg_len)
            except (ConnectionError, socket.timeout, struct.error):
                return

            t0 = time.time()
            try:
                frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    raise ValueError("JPEG 解码失败")
                dets = det.detect(frame, float(head.get("conf", 0.5)), float(head.get("iou", 0.45)))
                resp = {"ok": True, "ms": (time.time() - t0) * 1000.0, "dets": dets, "err": None}
            except Exception as e:
                resp = {"ok": False, "ms": (time.time() - t0) * 1000.0, "dets": [], "err": repr(e)}

            payload = json.dumps(resp, ensure_ascii=False).encode("utf-8")
            try:
                conn.sendall(struct.pack(">I", len(payload)) + payload)
            except OSError:
                return


def serve(args, det: TargetDetector):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(4)
    print(f"READY  listening {args.host}:{args.port}  model={args.model}")
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=handle_client, args=(conn, det), daemon=True).start()


def _imread(path):
    """cv2.imread 在 Windows 上打不开中文路径（数据集目录带中文），用 fromfile+imdecode。"""
    import cv2
    import numpy as np

    data = np.fromfile(str(path), dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def run_single(args, det: TargetDetector):
    frame = _imread(args.image)
    if frame is None:
        print(f"[FATAL] 读不了图片：{args.image}")
        return 2
    t0 = time.time()
    dets = det.detect(frame, args.conf, args.iou)
    print(json.dumps({"ms": (time.time() - t0) * 1000, "dets": dets}, ensure_ascii=False, indent=2))
    return 0


def run_bench(args, det: TargetDetector, n: int = 60):
    import cv2

    from ultralytics.data.utils import check_det_dataset

    d = check_det_dataset(str(ROOT / "training" / "dataset6.yaml"))
    imgs = sorted(Path(d["val"]).glob("*.jpg"))[:n]
    if not imgs:
        print("[FATAL] val 集没找到图片")
        return 2
    frames = [_imread(p) for p in imgs]
    frames = [f for f in frames if f is not None]
    det.detect(frames[0], args.conf, args.iou)  # 丢掉第一帧的建表开销
    t0 = time.time()
    hit = 0
    for f in frames:
        if any(x["geom_ok"] for x in det.detect(f, args.conf, args.iou)):
            hit += 1
    dt = time.time() - t0
    print(f"[BENCH] {len(frames)} 帧  {dt:.2f}s  {len(frames) / dt:.1f} fps  "
          f"{dt / len(frames) * 1000:.1f} ms/帧  几何通过 {hit}/{len(frames)}")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="靶纸推理服务")
    p.add_argument("--model", default=str(ROOT / "models" / "target6.pt"))
    p.add_argument("--imgsz", type=int, default=800)
    p.add_argument("--conf", type=float, default=0.5)
    p.add_argument("--iou", type=float, default=0.45)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=45679)
    p.add_argument("--device", default="auto")
    p.add_argument("--image", default=None, help="单图自检")
    p.add_argument("--bench", action="store_true", help="用 val 集测吞吐")
    args = p.parse_args()

    if not Path(args.model).exists():
        print(f"[FATAL] 模型不存在：{args.model}")
        return 2

    det = TargetDetector(args.model, args.imgsz, args.device)
    if args.image:
        return run_single(args, det)
    if args.bench:
        return run_bench(args, det)
    serve(args, det)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
