# RoboMaster EP 视觉循迹与打靶系统

> 一套跑在 RoboMaster EP 上的自主赛道方案：黄边线视觉循迹 → 黑线停车 → 靶纸识别 → 云台瞄准 → 红外发射 → 继续行驶。
> 代码以「为什么这么改」为主线组织，每个模块开头的注释都记录了实车翻车的原因和对应的修法。

---

## 这东西解决什么问题

不是"跑通一次"的 demo，而是把实地调试中反复出现的失效逐个定位后的版本。几个典型问题：

| 现象 | 根因 | 本仓库的解法 |
| --- | --- | --- |
| 调参窗口里线很准，接上 PID 就乱摆 | 调参脚本和循迹脚本各写了一套求中心 | `vision_track.py` 作为唯一实现，两边共用同一份参数 |
| 底盘蛇行时云台左右摆头 | EP 云台 FREE 模式做"地面稳定"，底盘转 θ 云台相对漂 −θ，漂移速度峰值 ±30°/s，而云台反馈上限只有 20°/s，物理上追不上 | `gimbal_follow.py` 加 yaw 角速度**前馈**，再用反馈只做残差修正 |
| 把场外蓝色区域当成车道 | 场外蓝区宽 314–1198 px，真车道宽 376–582 px，宽度区间重叠，"谁宽谁是走廊"必然误判 | `lane_guard.py` 独立复核这一行的空隙是否满足车道的横向结构 |
| 整趟循迹偶发进程直接退出 | SDK 原生 H.264 解码遇到坏码流触发 access violation，Python 的 `try/except` 接不住 | `stream_decoder.py` 把解码放进子进程，worker 死了返回空帧并重建 |
| 车上装不了 PyTorch | robomaster 只发 cp38 wheel，而 torch 2.7+ 已不支持 Python 3.8 | 推理拆到独立进程 `training/infer_server.py`（py3.10 + ultralytics），车上只走环回 socket，单帧 1–3 ms |
| 激光打点和画面中心不一致 | 发射器装在云台上但**不在摄像头光轴上** | `laser_comp.py` 标定偏移并补偿，`laser_spot.py` 检测发射瞬间的光斑做校验 |
| 到终点冲过头 / 提前停 | 早期把"黑色终点字样"当作停车条件 | `finish_fusion.py` 用底盘实测里程限定搜索窗，黑字只触发最后低速接近，**停车只由近处横向黄线独立连续确认** |

---

## 流程

```mermaid
flowchart LR
    A[01 扫码组网<br/>抓车 IP] --> B[06 视觉循迹<br/>PD + 云台前馈]
    B --> C{黑线停车<br/>stop_line}
    C --> D[08 打靶状态机<br/>识别→瞄准→红外]
    D --> E[里程 + 黄线<br/>终点选道]
    E --> F[横移过角<br/>lateral_turn]
    F --> B
```

---

## 目录结构

```
.
├── run_track.py                 一键启动入口（把实跑参数写死在里面）
├── src/
│   ├── config.py                全局配置：路径、终点判据、PID、阈值集中一处
│   ├── vision_track.py          赛道视觉共享管线（二值化 + 行扫描求中心）
│   ├── lane_guard.py            车道守卫：复核"空格"是不是真车道
│   ├── reference_track.py       直接双黄边线跟踪（70% 当前帧 + 30% 历史）
│   ├── track_control.py         误差融合 / 近车道优先 / 赛道专属路线提示
│   ├── 06_pid_track.py          主循迹进程（PD + 云台 yaw 前馈）
│   ├── gimbal_follow.py         云台跟随与启动复位
│   ├── manual_override.py       手动遥控仲裁层（唯一写入口的闸门）
│   ├── 16_manual_ctl.py         电脑端手动遥控台
│   ├── stop_line.py             黑线停车检测（纯 OpenCV，独立阈值）
│   ├── finish_odometry.py       底盘真实位置里程
│   ├── finish_fusion.py         终点选道融合（里程限窗 + 黄线锁道）
│   ├── lateral_turn.py          麦轮视觉门控横移过角
│   ├── laser_comp.py            红外落点补偿
│   ├── laser_spot.py            发射瞬间光斑检测
│   ├── stream_decoder.py        H.264 解码隔离子进程（外层）
│   ├── stream_decoder_worker.py 解码 worker（内层，进程隔离）
│   ├── target_detect.py         靶纸识别客户端（车上 py3.8 侧）
│   ├── 08_mission.py            打靶段状态机（停车→识别→瞄准→红外→继续）
│   ├── mission_bridge.py        打靶桥接，供 06 在黑线停车后调用
│   ├── hsv_debug.py             HSV 滑条直接挂在运行中的 TrackCenter 上
│   ├── 01_qr_connect.py         EP 组网扫码入网并抓出车的 IP
│   └── test_finish_fusion.py    终点选道离线验收（unittest，不连车）
├── training/
│   └── infer_server.py          YOLO 推理服务（独立 py3.10 进程，常驻）
├── models/                      target6.pt + 类名/阈值元数据
└── assets/                      二维码等运行时资源（实际的凭据文件已 gitignore）
```

---

## 运行环境

| 用途 | 解释器 | 依赖 |
| --- | --- | --- |
| 车上控制（`src/`） | Python **3.8** | `robomaster`、`opencv-python`、`numpy`、`libmedia_codec` |
| 靶纸推理（`training/`） | Python **3.10** | `ultralytics`、`torch ≥ 2.7`、`opencv-python` |

两个环境不能合并：`robomaster` 只提供 cp38 wheel，而 torch 2.7+ 已经不支持 3.8。所以推理是独立进程，通过本机环回 socket 传帧。

---

## 快速开始

```bash
git clone https://github.com/barrylaminemamadou-arch/ep-line-tracking.git
cd ep-line-tracking
```

**1. 准备本地私有凭据**（不进仓库）

```bash
mkdir -p state
# state/hotspot.json
# {"ssid": "你的手机热点名", "password": "你的热点密码"}
```

`src/config.py` 会优先读环境变量 `EP_HOTSPOT_SSID` / `EP_HOTSPOT_PASSWORD`，其次读 `state/hotspot.json`。
两者都没有时值为空字符串——**仓库里不含任何热点凭据**。

**2. 扫码组网，拿到车的 IP**

```bash
python src/01_qr_connect.py --wait     # 生成二维码 → 按车上扫码键 → 打印并写入 state/car_ip.txt
```

**3. 跑循迹**

```bash
python src/06_pid_track.py             # 或 python run_track.py 走固定实跑参数
```

**4. 起推理服务（另开窗口，py3.10 环境）**

```bash
python training/infer_server.py --model models/target6.pt
```

**5. 打靶段（先空跑不带发射）**

```bash
python src/08_mission.py --no-fire
```

> 脚本注释里的 `D:\Anaconda\envs\ep\python.exe`、`D:\ep_car\...` 是开发机上的示例路径，按自己的环境替换。

---

## 调参

`src/hsv_debug.py` 把 6 个滑条直接挂到**正在运行的那个 `TrackCenter` 的参数字典**上：拖动即刻生效，不用改文件、不用重启。这是本仓库"所见即所用"原则的落点——调试界面里的中心线就是 PID 正在用的中心线。

---

## 测试

```bash
python src/test_finish_fusion.py       # 合成车道 + 黑字 + 已知位置，离线验收终点选道
```

测试不连接小车，可直接在 PC 上跑，用于防止改动 `finish_fusion.py` 时回归。

---

## 注意

- `state/`、`src/state/` 存放实跑录制、控制日志、标定结果和热点凭据，已在 `.gitignore` 中排除。**不要用 `git add -f` 强行加入。**
- `assets/qrcode*` 是车辆联网的加密凭据，同样已排除。
- 首次上电或换场地后，请重新标定 HSV 阈值与激光落点，旧标定在新光照下会明显退化。

---

## 训练数据

靶纸检测模型（`models/target6.pt`）的五类训练数据集，以压缩包形式发布在 Release 附件：

**[dataset-v1 · ep-line-tracking-dataset-v1.zip](https://github.com/barrylaminemamadou-arch/ep-line-tracking/releases/download/dataset-v1/ep-line-tracking-dataset-v1.zip)**（约 416 MB）

SHA256：`afed78b130c388a14064c2ba6baa551386d751f298b7e116db7d73c38db18712`

| 内容 | 说明 |
| --- | --- |
| `照片1_五类标注_20261204/` | 587 张原始采集图（1280×720）+ Labelme JSON + YOLO txt 标注 |
| `five_class_robust_20261204/` | 鲁棒增强集 1808 张（train 1451 / val 119 / stress 238），含 `__background` / `__light` 等合成变体 |
| `training/` | 训练与评测脚本（ultralytics，Python 3.10） |

类别：`0 armored_vehicle` · `1 bridge` · `2 castle` · `3 tank` · `4 tent`（标注范围为整张方形靶纸）

> 图片中拍到的人像区域已做马赛克处理；不含 `.npy` 预处理缓存（约 4 GB，可用 `prepare_robust5.py` 重新生成）。

---

## 许可

[MIT](LICENSE)
