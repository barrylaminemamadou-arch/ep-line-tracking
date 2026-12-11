# -*- coding: utf-8 -*-
"""
项目公共配置 —— 所有脚本都 `import config`，路径/热点/门槛只在这里改一次。

为什么要有这个文件：原来的脚本把 car_ip.txt、qrcode.png 都存在脚本旁边，
脚本一挪位置就全乱。现在统一放在项目根的 state/ 和 assets/ 下。
"""
import os
import sys

# ---------------------------------------------------------------- 目录
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.join(ROOT, "src")
DOCS_DIR = os.path.join(ROOT, "docs")
STATE_DIR = os.path.join(ROOT, "state")
ASSETS_DIR = os.path.join(ROOT, "assets")
REF_DIR = os.path.join(ROOT, "_ref")

CAR_IP_FILE = os.path.join(STATE_DIR, "car_ip.txt")

# ---------------------------------------------------------------- 终点判断（finish_fusion.py）
# 2026-12-08 实车复盘：现场是 Y 形分叉，随后只有右车道的两条边界；参考包要求的
# 稳定三线组合从未成立。出弯后由 ReferenceYellowTracker.prefer_right 选右车道，
# FinishFusion 用该车道实测两边界居中，真实里程限定搜索窗口并约束最后接近。
# 黑色“终点”字样只触发最后低速接近，不作为停车条件；最终停车只由车道中央
# 近处横向黄线独立连续确认触发。黑字与黄线分别计数，避免黑字确认帧继承给黄线。
# 黄线检测范围与门限沿用现场已有判据；停车位置仍需实车验收。
FINISH_GUIDE = {
    "enabled": True, "min_lap_m": 2.0,
    "prepare_m": .12, "search_end_m": 2.8,
    "roi": (.43, .76), "min_length": .12, "min_rows": 6,
    "min_confidence": .55, "confirm_frames": 4, "lock_frames": 4,
    "clearance_px": 35, "center_step_px": 5,
    # LOCK 直道由 0.05 提到 0.08，减少近 40 s 的爬行；黑字确认后的最后
    # 接近仍用 terminal_speed=0.05，不把停车精度一起牺牲掉。
    "max_speed": .12, "max_yaw_rate": 24.0, "stop_speed": .08,
    "terminal_speed": .05,
    "odom_timeout_s": .6, "odom_max_mps": .8, "vision_timeout_s": 1.8,
    "stop_min_m": .55, "stop_y": .80, "stop_frames": 4,
    "terminal_v_max": 90, "terminal_s_max": 90,
    "terminal_y0": .45, "terminal_y1": .96,
    "terminal_trigger_y": .82, "terminal_row_ratio": .025,
    "terminal_min_rows": 8, "terminal_min_dark_px": 200,
}

QRCODE_FILE = os.path.join(ASSETS_DIR, "qrcode.png")
QRCODE_STRING_FILE = os.path.join(ASSETS_DIR, "qrcode_string.txt")
HSV_FILE = os.path.join(STATE_DIR, "hsv.json")        # 05 调出来的阈值 + 几何参数
CLIP_RUN = os.path.join(STATE_DIR, "run_clip.avi")     # 06 录的完整一趟，供事后复盘
FAIL_FRAME = os.path.join(STATE_DIR, "fail_frame.png")  # 06 丢线那一帧的原图
FAIL_MASK = os.path.join(STATE_DIR, "fail_mask.png")    # 06 丢线那一帧的 mask
CLIP_FILE = os.path.join(STATE_DIR, "track_clip.avi")   # 05 录的短片段，供回放复现

# 红外落点补偿（10_laser_calib.py 标定，08_mission.py 使用）：
LASER_FILE = os.path.join(STATE_DIR, "laser.json")

# ---------------------------------------------------------------- 循迹 PID 新增参数（06_pid_track.py）
# 2026-12-01 从队友 track_pid.json 融合进来的控制参数，集中放在这里，
# 不引入它的视觉配置（HSV/ROI 仍以 state/hsv.json 为唯一来源）。
#
# 取舍说明：
#   ki=0        —— v3 只有 P/D，积分先关；队友 0.015 需实车再开（用 --ki 覆盖）
#   i_limit=5   —— 沿用队友，配合条件积分抗饱和
#   d_tau=0.12  —— 沿用队友，微分低通，抑制 720p 下的抖动放大
#   turn_slowdown=0.65 —— 沿用队友：大转向自动降速
#   min_speed=0 —— 队友 0.4 m/s 高于本机基速 0.12，直接采用会反向加速，故改 0
#   resume_frames=5 / lost_timeout=2.0 —— 队友的 2 s / 5 帧自动续跑窗口
TRACK_PID = {
    "kp": 0.45,                  # °/s per 640px 等效像素。0.50 → 0.45：err=89px 才到 40°/s
    "kd": 0.06,                  # 微分阻尼（原来是 0，等于纯 P）。
                                 # 实测 err 有 ≈1.6s 周期的极限环（过零 109 次/86s），
                                 # 而转向只在 1% 的帧顶满 40°/s —— 不是增益过高的饱和振荡，
                                 # 是缺阻尼。derivative 单位是 px/s，err 0.3s 变 150px
                                 # → 500px/s × 0.06 = 30°/s，量级合适。
    "ki": 0.0,
    "i_limit": 5.0,
    "d_tau": 0.12,
    "turn_slowdown": 0.65,
    "min_speed": 0.0,
    "resume_frames": 5,
    "lost_timeout": 2.0,
}

# 图传持续无有效帧时的自恢复。短于 2 秒的 SDK Empty 仍按原逻辑等待，避免
# 不必要的停开；超过门限后在后台重建视频连接，主循环持续写底盘零速并刷新
# 云台。失败不结束整趟任务，间隔 6 秒重试；任何恢复都仍需连续有效帧确认。
STREAM_RECOVERY = {
    "enabled": True,
    "restart_after_s": 2.0,
    "retry_interval_s": 6.0,
}

# ---------------------------------------------------------------- 视觉打靶流程（黑线停车 → 识别 → 打靶）
# 2026-12-01 新增：06_pid_track.py 在循迹中识别到地上横向黑线后停车，
# 抬头（pitch=0，枪管平行地面）→ 视觉识别五类靶 → 按优先名单和任务配额决定是否发射
# → 每处打 shots_per_visit 发 → 回 track_pitch 继续循迹。
#
# 取舍说明：
#   base_speed 权威值 = 我方 0.12 m/s（队友 json 0.60 / 笔记 0.7 / 早期 2.4 是历史残留）
#   pitch=0 是枪管水平基准（用户确认）；track_pitch=-15 是循迹俯视角
#   fire_classes 是优先发射名单：默认只主动打桥梁、装甲车、坦克。
#                   其他类别仍完整识别、瞄准和打印；剩余机会不足时自动补打。
#                   设成 [] 仍表示全局禁止发射，等价于 --no-fire，优先级最高。
#   min_successful_fire_visits=3：按实际 fired>0 的黑线次数计数，失败不占配额。
#   recognize_only_classes 保留旧现场选项；配额不足时允许越过该类别过滤补打。
MISSION = {
    "enabled": True,             # 所有模式默认开启（--no-mission 可关）
    "base_speed": 0.14,          # 权威基速（与 06 的 --x 默认值一致）
                                 # 2026-12-02：0.12 → 0.14。实测均速只有 0.078 m/s，
                                 # 因为弯道限幅会把 x 压到 0.04~0.07；提高基速主要补直道。
    # ---- 橙线路线的里程门限 ----
    # 首次掉头只按「累计转角 ≤ -160°」判定，没有任何位置信息。2026-12-02 实测：
    # 车在首弯被外侧加权顶住、以 0.05 m/s 蠕行 18 s 转够 160°，路线状态机当场
    # 把它当成"发夹弯已完成"，于是锁航向走进蓝线。加一道里程门限：没跑够距离
    # 之前，转多少度都不算掉头完成。
    "route_min_dist_m": 2.0,     # 首次掉头判定前至少要走的里程（m）
    # ---- 黑线检测（stop_line.py，独立于循迹 HSV）----
    "line_v_max": 90,            # 黑：V 上限
    "line_s_max": 90,            # 黑：S 上限（排除蓝底 S≈176）
    "line_y0": 0.45,             # 只在画面下半部找
    "line_close_kx": 21,         # 横向闭运算核（连起被轮胎印打断的线）
    "line_close_ky": 3,
    "line_min_w_ratio": 0.20,    # 线宽至少占画面宽 20%
    "line_max_h_ratio": 0.10,    # 线高不超过画面高 10%
    "line_min_aspect": 6.0,      # 宽高比 ≥6（排除方块汉字）
    "line_min_coverage": 0.55,   # 带内黑像素占比
    "line_confirm": 3,           # 连续 3 帧命中才停车
    "stop_hold_s": 0.4,          # 停车后等车稳住这么久
    # ---- 云台 ----
    # 循迹俯角：负=低头。低头多一点，近处路面进 ROI，边线更完整（原来 -15 偏平）。
    # 现场想微调不用改这里：跑起来按 `,`/`.` 调，按 `k` 记住（存 state\track_pitch.json，
    # 下次启动优先用它；命令行 --pitch 优先级最高）。
    "track_pitch_deg": -20.0,    # 循迹俯角（默认，可被 json / --pitch 覆盖）
    "aim_pitch_deg": 0.0,        # 打靶时抬头到水平（用户确认）
    "gimbal_speed": 25.0,        # °/s
    "gimbal_open_ms": 600,       # 无姿态反馈时的开环调整时长
    # ---- 识别 ----
    "vote_window": 10,
    "vote_min": 6,
    "recognize_timeout": 6.0,
    "frame_timeout_s": 4.0,      # 打靶取帧短暂 Empty 可恢复；连续无帧超时则结束本靶
    "fire_classes": ["bridge", "armored_vehicle", "tank"],  # 优先只打这三类
    # 五次识别中至少三次实际发射；按已发射次数补打，失败/只识别不占用配额。
    "min_successful_fire_visits": 3,
    # 兼容旧的“现场指定两类”选项；补打额度不足时，强制打靶优先于这个类别过滤。
    "recognize_only_classes": [],
    # ---- 打靶 ----
    # 每靶发数、瞄准增益/容差、发射间隔和激光补偿只以 08_mission.py 的
    # build_parser() 默认值为准；这里不再保留第二套同名参数，以免调到不生效的值。
}

# ---------------------------------------------------------------- 前五条黑线：停车抬头 → 识别打靶 → 恢复原俯角
# 默认由 MissionBridge 直接调用 08_mission.py 的完整识别、瞄准和红外发射状态机。
# --no-mission 时退回独立的“抬头停留 2 秒”流程；--no-fire 仍识别和瞄准，但不发射。
# 黑线接近、停车位置、越过防重复计数与直角互斥仍由这个独立状态机负责。
# stop_near_y 是黑线近侧边 / 图像高度。2026-12-03 23:47 复盘：
# 起点“起”字的候选近侧边为 0.919~0.961；真实直线黑线仍在 0.82 停车。
# 第二条真实黑线在首弯内斜向接近，到 0.678 仍未达到旧阈值，因此倾斜候选提前停。
BLACK_LINE_PAUSE = {
    "enabled": True,
    "max_visits": 5,           # 真正停车才计数；第六条起不再执行动作
    "approach_speed": 0.08,    # 远处确认后的前进上限 m/s；不会抬高更低的弯道速度
    "depart_speed": 0.08,      # 恢复俯角后低速越过当前黑线，避免同一条重复计数
    "stop_near_y": 0.82,       # 正向横向黑线：近侧边到画面高度 82% 停车
    "stop_near_y_tilted": 0.66,# 斜向黑线提前刹车；本轮真实候选已到 0.678
    "tilted_stop_deg": 3.0,    # 实测第二条真实线为 3.7~11.3°，起点字另行排除
    "pitch_deg": 0.0,          # 停车后抬头到水平，不做识别、不发射
    "hold_s": 2.0,             # 实际到 0° 并稳定后，连续停留这么久
    "pitch_tol_deg": 1.0,
    "pitch_settle_s": 0.20,    # 到位稳定 0.2s 才开始 HOLD / 完成恢复
    "pitch_timeout_s": 8.0,    # 抬头/回位等实测姿态的最长秒数；超时停车退出，不冒充到位
    "approach_abort_s": 0.8,   # 接近阶段丢线先零速；有效车道上黑线消失这么久才取消
    "clear_frames": 5,         # 越过当前线后，黑线消失且车道有效连续 5 帧才开放下次
    "release_cooldown_s": 1.0,
    "detector": {
        "line_v_max": 90,
        "line_s_max": 90,
        # 原检测无结果时才补算：2026-12-04 真实第三条呈暗蓝绿，需更低 V、放宽 S。
        "line_color_v_max": 80,
        "line_color_s_max": 180,
        "line_color_min_w_ratio": 0.40,   # 排除机器人底座/靶纸下沿的 31~33% 假象
        "line_color_min_aspect": 15.0,
        "line_color_min_coverage": 0.30,
        "line_y0": 0.50,       # 靶纸黑色十字横线在 0.45~0.50；真实地面线从更低处确认
        "line_close_kx": 51,   # 连接黑线上的小片反光/断裂
        "line_close_ky": 3,
        "line_min_w_ratio": 0.18,
        # 贴边的短黑段多是场外设备/另一台车；真实贴边横线靠近时已超过 30%。
        "line_border_min_w_ratio": 0.30,
        # 非旋转旧接口仍限制外接框高度；旋转模式另看真实厚度，避免误伤斜线。
        "line_max_h_ratio": 0.15,
        # 实测真实/合成斜线厚 11~26 px；近距靶纸与起点文字约 45~50 px。
        "line_max_thickness_ratio": 0.10,
        "line_min_aspect": 5.0,
        "line_min_coverage": 0.20, # 旋转最小外接矩形内的轮廓填充率
        "line_confirm": 3,
        "line_rotated": True,
        "line_max_tilt_deg": 35.0,
        "line_max_near_y": 0.88,   # 起点文字从 0.919 起才命中；真实线应在 0.82 停稳
    },
}

# ---------------------------------------------------------------- 车道守卫（lane_guard.py）
# 为什么需要它：视觉得到的「空隙」候选里，场外的蓝色垫面和弯道内侧的蓝区，
# 宽度与真车道重叠（实拍实测：真车道 376~582 px、场外蓝区 314~1198 px），
# 只按「谁宽谁是走廊」会选中 1186 px 的蓝区把车带出场。
# 这里按「蓝色占比否决 + 车道宽先验 + 跨帧锁路 + 单边镜像」四步兜住。
# 原 vision_track 规则一行未改，出问题用 --center-source tc 一键回退。
LANE_GUARD = {
    "blue_veto": 0.35,        # 空隙里蓝像素占比超过它就否决（场外蓝区实测 91%~99%）
    "blue_clean": 0.10,       # 低于它才算「干净车道」，可用来学车道宽
    "width_lo": 0.55,         # 车道宽的物理下限（相对先验）
    "width_hi": 1.90,         # 车道宽的物理上限（相对先验）
    "fit_resid": 0.15,        # 宽度模型 RANSAC 的相对内点门限
    "model_ema": 0.35,        # 本帧宽度模型与历史模型的融合率
    "model_max_frames": 120,  # 多少帧没拟合出模型才丢弃（弯道单边时靠它撑住）
                              # 2026-12-02 实测：原来 25 帧(≈0.8s) 太短。发夹弯内侧压线时
                              # 整帧没有"两侧夹住"的候选，先验一过期单边镜像就没了依据
                              # -> 守卫 0 行 -> HOLD 2s -> 丢线退出，进弯后无法自救。
                              # 注意：06 用的是 config 这一份，改 lane_guard.DEFAULT 不生效。
    "lock_span": 1.20,        # 候选中心离锁路基准超过 1.2 个车道宽就否决（防跳到邻道）
    "mirror": True,           # 只剩一条黄线时，用宽度先验把另一侧补出来
    "outside_line_weight": 0.70,  # 弯中外边线最高权重；左转看右线，右转看左线
                                  # 0.80 回退到 0.70：2026-12-02 首弯实测 weight=0.80
                                  # 把目标推到车道宽 29%（142 px/487 px），车头顶着外侧线开，
                                  # 右线出画→压线→路线判断也跟着错。真正的护栏是下面的
                                  # outside_max_shift_frac，权重只负责"多快到护栏"。
    "outside_line_start": 45.0,   # |head| 超过它才从双线居中转向外侧目标
                                  # 20 → 45：head 是无平滑的原始值，直道上就能抖到 ±75，
                                  # 用 20 当死区等于全程都在加权。
    "outside_line_full": 100.0,   # |head| 到此达到最高外边线权重（真弯才满幅）
    "outside_max_shift_frac": 0.12,  # 目标点离几何中心的最大比例（车道宽）——
                                     # 硬限幅，防止加权把车直接顶到外侧线上
    "ema_alpha": 0.45,        # 最终中心的 EMA
    "max_step": 80,           # 中心每帧最大变化（640 等效像素）
    "min_rows": 2,            # 少于这么多行参与就判无效
}

# ---------------------------------------------------------------- HSV 实时调试界面（hsv_debug.py）
# 直接挂在正在跑的 TrackCenter.p 上：拖滑条下一帧生效，默认自动存回 state/hsv.json。
# 没有任何额外开销（每帧 6 次 getTrackbarPos + 一张 mask 的 imshow）。
HSV_DEBUG = {
    "enabled": True,        # 默认开；--no-hsv-debug 关，运行中 `Esc` 也能关
    "autosave": True,       # 拖完自动存（下次启动直接生效）
    "autosave_delay": 0.6,  # 松手后多久落盘 s
}

# ---------------------------------------------------------------- 云台跟随与复位（gimbal_follow.py）
# 为什么要它：EP 云台在 FREE 模式上是「地面稳定」的——底盘转了，云台靠电机反向补偿
# 保持原来的朝向，画面里的赛道就横向滑走。`sub_angle` 给的 `yaw_angle` 是「相对底盘
# 的 yaw」，把它闭环拉回 `yaw_target=0`，云台就始终看向车头正前方（车怎么转，镜头就
# 看向哪）。启动时再做一次复位，保证每轮开跑都是已知的初始姿态（不带上一轮残留）。
#
# 硬约束：只用 gimbal.drive_speed；recenter / moveto 会占住 SDK 唯一的 action 槽，
# 之后所有指令都会被拒。跟随是每帧调用的非阻塞步进，不做 sleep，不拖慢主循环。
GIMBAL_FOLLOW = {
    # ---- yaw：默认「低速锁定在车头正前方」，不做激进的跟随摆动 ----
    # 目标始终是 yaw=0（车头正前）。默认只做「慢慢回正 + 死区 + 反向迟滞」：
    # 偏差小就不动，回正速度压到 20°/s 以内，越过之后要等误差重新涨起来才反向，
    # 所以不会出现左右来回摆头。
    "follow": False,           # ★ 旧的「激进跟随」默认关闭；需要时 --follow 打开
    "follow_gain": 2.5,        # °/s per °（只在 follow=True 时用；偏差 10° → 25°/s）
    "follow_max_rate": 60.0,   # 跟随角速度上限 °/s（只在 follow=True 时用）
    "follow_deadband": 1.0,    # 死区 °（只在 follow=True 时用）
    "follow_sign": 1.0,        # 方向；越跟越偏就改 -1（或命令行 --follow-sign -1）
    "follow_hz": 20.0,         # 指令下发频率 Hz（非阻塞，按时间限流）
    "divergence_deg": 120.0,   # 偏差超它就自动停 yaw 控制（符号接反时保命）
    # ---- yaw 锁定参数（默认生效）----
    "yaw_hold_gain": 1.2,      # °/s per °；偏差 5° → 6°/s，很慢
    "yaw_hold_rate": 20.0,     # 回正角速度上限 °/s（摆头就降到 12）
    "yaw_hold_deadband": 1.5,  # 死区 °：|偏差| ≤ 它完全不动
    "yaw_hold_hyst": 1.0,      # 反向迟滞 °：要越过 deadband+hyst 才允许反向纠正
    "yaw_hold_reverse_ms": 400.0,  # 两次反向之间的最短间隔 ms（防抖动锯齿）
    # ---- yaw trim（前馈开启时的低速反馈，v8 之后默认走这条路）----
    # 原来这三项只写在 gimbal_follow.py 的 .get() 默认值里，现场调不到，也无法
    # 从 config 一处审计。现在收上来，改这里就生效（gimbal_follow.DEFAULT 同值）。
    "yaw_trim_deadband": 0.8,   # 死区 °；实际取 max(它, yaw_hold_deadband)
    "yaw_trim_gain": 0.4,       # °/s per °；偏差 5° → 2°/s，只做慢补
    "yaw_trim_rate": 8.0,       # trim 阶段角速度上限 °/s（��馈托底，不需要更快）
    # 仅返程 LEFT 后小右弯启用；其他弯道的反馈与前馈完全不变。
    "curve_ff_cmd_min": 15.0,    # 底盘命令达到该值才允许补偿遥测滞后 °/s
    "curve_ff_cmd_ratio": 0.50,  # 实测低于命令一半且方向不冲突才用命令兜底
    "curve_yaw_boost_deg": 10.0, # 偏差超过它就临时用 yaw_hold_gain/rate 回正
    "curve_yaw_release_deg": 6.0,# 回到该误差内恢复 trim，避免边界反复切换
    "pitch_rate": 12.0,        # 俯角跟随速度上限 °/s
    # ---- 底盘角速度前馈（v9，治"车一开就摆头"的关键）----
    # EP 云台 FREE 模式是「地面稳定」的：底盘左转 θ，云台电机反向补偿，
    # 相对底盘的 yaw 就漂 −θ。底盘蛇行/转弯时这个漂移能到 30~60 °/s，
    # 而纯反馈的上限只有 20 °/s —— 物理上追不上，必然摆头。
    # 前馈就是持续命令 +ω_chassis 把它顶回去，物理上精确抵消。
    "yaw_ff": 1.0,             # 前馈系数（物理上 1.0；--no-yaw-ff 或 --yaw-ff 0 关闭）
    "yaw_ff_max": 60.0,        # 前馈角速度上限 °/s（底盘极快时不至于甩飞）
    "yaw_ff_latency": 0.08,    # 指令链路延迟 s（WiFi+SDK 约 80 ms，用于外推）
    "yaw_ff_predict": False,   # 用角加速度外推这 80 ms。★ 2026-12-02 实测默认关闭：
                               # drate 是对"已低通过的角速度"再差分，dt≈13 ms 会把
                               # 量化噪声放大 50~100 倍（实测 |drate| 1372°/s²，
                               # 外推项贡献 109.8°/s，比真实角速度大 3 倍）。
                               # 真车对照 Δrel/Δch：外推开 +0.82 / 关 -0.04（0 才是
                               # "相机跟着车头转"）。要重开必须先修 _on_chassis 的
                               # drate 估计（拉长窗口 + 限幅），否则只会过冲。
    # 前馈自保护：前馈把误差越推越大且持续超限时，自动折半、再关闭。
    # 判据是 ff*e_y<0（前馈方向与回正方向相反），正在抗扰的前馈不会被误伤。
    "yaw_ff_guard_deg": 9.0,   # 触发降级的误差门限 °（误差 ~1 s 时间常数的均值）
    "yaw_ff_guard_hold": 1.5,  # 连续超限多久才降一档 s
    "yaw_kd": 0.6,             # 速率阻尼 °/(°/s)：按实测 dyaw/dt 提前刹车，防冲过头
    "yaw_cmd_min": 0.6,        # 指令量化下限 °/s：小于它当 0，别让电机一直蹭
    "yaw_sample_timeout": 0.30,  # 姿态样本超时 s：超了就不发指令（避免用旧角度乱补）
    "chassis_hz": 50,            # 底盘姿态订阅频率 Hz（★ 必须落在 SDK 认的
                                 # 1/5/10/20/50 上；写 float 会让订阅直接被拒，
                                 #  见 gimbal_follow.attach_chassis 的说明）
    # 差分角速度的低通：回调来的 yaw 直接差分噪声很大，先一阶滤波再进前馈。
    # 调大=更平滑但更滞后；调小=更灵敏但会把噪声灌进前馈。
    "chassis_rate_window": 0.10,   # 角速度差分的时间窗 s。★ 不能用"相邻两样本差分"：
                                   # WiFi 会突发投递（1.5s 收 87~93 帧 > 50Hz 订阅），
                                   # 相邻 dt 掉到 1~3ms 会把角速度放大成假尖峰，
                                   # 实测"角速度积分"比"yaw 累加"虚高 42%。
                                   # 取 window 秒前的真实样本做端点差分才稳。
    "chassis_rate_alpha": 0.8,     # 角速度一阶低通系数（0~1）
    "chassis_drate_alpha": 0.3,    # 角加速度一阶低通系数（0~1，外推用）
    # ---- 启动复位（绝对目标，不是相对归零）----
    "reset_on_start": True,    # 每次启动先复位一次
    "reset_pitch": None,       # None = 用 MISSION['track_pitch_deg']（当前 -20°）
    "reset_yaw": 0.0,          # 0 = 对着车头正前方
    "reset_tol": 1.0,          # 到位容差 °
    "reset_rate": 15.0,        # 复位时的回正角速度上限 °/s（低速，避免冲过头再回摆）
    "reset_timeout": 25.0,     # 15°/s 从 ±270° 限位附近回正约需 20 秒；未回正禁止起跑
    "reset_wait_data": 0.8,    # 等姿态数据的最长时间 s
    "remember_pitch": True,    # True=沿用 state/track_pitch.json 的记忆俯角（K 键存的那份）
}

# ---------------------------------------------------------------- 电脑端手动遥控（manual_override.py / 16_manual_ctl.py）
# 要解决的事：手动开车时，云台的循迹/跟随必须照常跑。
# 为什么不能"再开一个程序连车发 drive_speed"：SDK 的 drive_speed 是覆盖式设定值
# （_ref/sdk/x/robomaster/chassis.py:395-415，无队列无优先级），两个进程同时写，
# 30 Hz 的循迹会在 33 ms 内把手动值冲掉。所以手动控制做成 06 里"底盘唯一写入口
# 之前的闸门"，遥控台只和 06 在本机回环上说话（不新增车上协议、不占 WiFi）。
# 优先级：急停 > 手动 > PID 循迹；手动/急停期间视觉、车道守卫、HUD、云台 yaw 锁定
# 全部照常执行，只是循迹那一路的底盘写入被作废。
MANUAL = {
    "enabled": True,           # 默认开启（--no-manual 关掉）
    "host": "127.0.0.1",       # ★ 只绑本机回环：同热点下的其他设备打不进来
    "port": 45120,             # 遥控台连这个端口（06 被占用时用 --manual-port 改）
    # ---- 遥控台按一下加一档 ----
    "x_step": 0.05,            # m/s 每按一下
    "z_step": 8.0,             # °/s 每按一下
    "x_max": 0.35,             # m/s 手动上限（循迹只跑 0.12，留余量但不给满速）
    "z_max": 45.0,             # °/s 手动上限（比循迹的 40 略大，好掉头）
    # ---- 斜坡：不允许一个包把底盘从 0 拽到满速 ----
    "x_accel": 0.8,            # m/s²（0→0.35 约 0.44 s）
    "z_accel": 300.0,          # °/s²
    # ---- 安全 ----
    "hold_timeout": 0.6,       # 遥控台多久没心跳就交还循迹 s（遥控台 20 Hz 发心跳）
    "fail_action": "track",    # 掉线后 track=交还循迹 / stop=原地停住等重连
    # 急停恒为锁存：进 estop 后遥控台掉线也不会自动解除，必须人手按 R（或本窗口 C）。
    # 这是写死在 manual_override._watchdog 里的（estop 态直接 return），没有开关。
    "mission_after_release_s": 1.5,  # 交还后多久内不触发黑线打靶（防刚放手就被流程抓走）
    "remote_hz": 20.0,         # 遥控台心跳频率（两边共用）
}

# ---------------------------------------------------------------- 靶纸识别（S6-④）
# 推理必须跑在独立进程里：torch 2.7+ 不支持 python3.8，而车上控制只能用 3.8
# （robomaster 在 PyPI 只有 cp38 wheel）。两个进程都在本机，帧走 TCP 环回。
MODELS_DIR = os.path.join(ROOT, "models")
TRAIN_DIR = os.path.join(ROOT, "training")
MODEL_PT = os.path.join(MODELS_DIR, "target6.pt")          # ultralytics 导出的 best.pt
MODEL_META = os.path.join(MODELS_DIR, "target6.meta.json")  # 类名顺序 / 别名 / 阈值
INFER_SERVER = os.path.join(TRAIN_DIR, "infer_server.py")
INFER_PY = os.environ.get(
    "EP_CAR_YOLO_PYTHON", r"D:\ep_car\.venv-yolo\Scripts\python.exe")
INFER_HOST = "127.0.0.1"
INFER_PORT = 45679
INFER_TIMEOUT = 1.0     # 单帧等待上限：超时就当这帧没识别到，别让车傻等
INFER_IMGSZ = 800       # 必须与训练 imgsz 一致，否则小目标（中心圆图）掉精度

# ---------------------------------------------------------------- 手机热点（组网 STA 用）
# ---- 本地凭据（不随仓库公开）----
# 热点账号/密码属于个人信息，真实值放在 state/hotspot.json，该目录已 gitignore。
# 换机器或换热点时只改那个 json，不要写回这里，也不要用 git add -f 强行加入。
_hotspot = {}
try:
    import json as _json
    with open(os.path.join(STATE_DIR, "hotspot.json"), encoding="utf-8") as _hf:
        _hotspot = _json.load(_hf)
except Exception:
    _hotspot = {}
HOTSPOT_SSID = os.environ.get("EP_HOTSPOT_SSID") or _hotspot.get("ssid", "")
HOTSPOT_PASSWORD = os.environ.get("EP_HOTSPOT_PASSWORD") or _hotspot.get("password", "")

# ---------------------------------------------------------------- 车型常量（与 SDK 源码一致）
HELPER_PORT = 45678          # conn.py 里写死的扫码回包端口，不能改
ROBOT_DEVICE_PORT = 20020    # config.ROBOT_DEVICE_PORT
FIRMWARE_MIN = (1, 1, 500)   # 官方要求固件 >= 01.01.0500

PY_OK = ((3, 6), (3, 7), (3, 8))


def ensure_dirs():
    for d in (STATE_DIR, ASSETS_DIR):
        os.makedirs(d, exist_ok=True)


def banner(tag=""):
    """每个脚本开头打一遍：一眼就能看出用的是不是 3.8 那个解释器。"""
    ensure_dirs()
    v = sys.version_info
    print("=" * 68)
    if tag:
        print(tag)
    print("  解释器 : %s" % sys.executable)
    print("  Python : %d.%d.%d %s"
          % (v.major, v.minor, v.micro, "64bit" if sys.maxsize > 2 ** 32 else "32bit"))
    if (v.major, v.minor) not in PY_OK:
        print("  [!] 这个解释器不是 3.6/3.7/3.8。robomaster 在 PyPI 上只有 cp36/cp37/cp38 的")
        print("      wheel，也没有源码包，所以这个解释器里永远 import 不到 robomaster。")
        print("      改用：D:\\Anaconda\\envs\\ep\\python.exe")
    print("=" * 68)


def car_ip():
    """读 state/car_ip.txt，返回 IP 字符串或 None。"""
    if not os.path.isfile(CAR_IP_FILE):
        return None
    for line in open(CAR_IP_FILE, encoding="utf-8"):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if "=" in line:
            line = line.split("=", 1)[1].strip()
        if line:
            return line
    return None


def save_car_ip(ip):
    ensure_dirs()
    with open(CAR_IP_FILE, "w", encoding="utf-8") as f:
        f.write("# 最近一次连通成功的 EP 小车 IP（脚本自动写入，可手动改）\n")
        f.write("ip=%s\n" % ip)


def apply_robot_ip():
    """把已知的车的 IP 塞进 ROBOT_IP_STR，跳过只等 3 秒的 UDP 广播发现。"""
    ip = car_ip()
    if ip:
        from robomaster import config as rm_config
        rm_config.ROBOT_IP_STR = ip
        print("  复用 state/car_ip.txt 里的车 IP：%s" % ip)
    else:
        print("  [!] state/car_ip.txt 不存在，将退回广播发现（3 秒，手机热点常失败）")
    return ip


def patch_sdk_quirks():
    """
    补 robomaster 0.1.1.68 自己的一个 bug。

    client.py:60-71 里写的是
        self._conn = conn.Connection(..., protocol=config.DEFAULT_CONN_PROTO)
    但同一版本装出来的 config.py 只有 DEFAULT_PROTO_TYPE，没有 DEFAULT_CONN_PROTO。
    这行只在「连接失败」兜底时才走到（connect is None），所以平时连得上就看不见；
    一旦车没连上，它会先报
        ERROR client.py:70 ... module 'robomaster.config' has no attribute 'DEFAULT_CONN_PROTO'
    然后 _conn 变 None，robot.py 的 ip property 再去访问 _conn.target_addr，
    最后变成完全看不懂的
        TypeError: exceptions must derive from BaseException
    补一个属性就能让真正的「连不上」浮出水面。
    """
    try:
        from robomaster import config as rm_config
    except Exception:
        return False
    if not hasattr(rm_config, "DEFAULT_CONN_PROTO"):
        rm_config.DEFAULT_CONN_PROTO = getattr(rm_config, "DEFAULT_PROTO_TYPE", "udp")
        print("  [i] 已补 robomaster.config.DEFAULT_CONN_PROTO=%s（SDK 自身 bug）"
              % rm_config.DEFAULT_CONN_PROTO)
        return True
    return False


def probe_robot(ip, port=None, timeout=1.0):
    """
    判断车在不在线。

    重要教训（2026-11-30 实测）：EP 的控制端口 20020 **只开 UDP**，TCP 连过去是
    「积极拒绝」(WinError 10061)，而这台车 ping 得通、广播也正常。所以**不能只用
    TCP 连接来判断**，否则车明明好好的也会被判成不在线。

    顺序：
      1) 先试 TCP（最多 1 秒，万一这台车开了 TCP 就直接过）
      2) TCP 不通就退回官方广播发现 conn.scan_robot_ip()，看它报的 IP 是不是同一个
    """
    import socket
    port = port or ROBOT_DEVICE_PORT
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(min(timeout, 1.0))
    try:
        s.connect((ip, port))
        return True
    except Exception:
        pass
    finally:
        try:
            s.close()
        except Exception:
            pass

    try:
        from robomaster import conn as rm_conn
        import logging
        # 车不在线时 scan_robot_ip 会往 stderr 打一行 "ERROR conn.py:107 ... timed out"，
        # 那行是正常的超时提示，不是故障。这里临时把它压掉，免得误导。
        lg = logging.getLogger("sdk")
        old_level = lg.level
        lg.setLevel(logging.CRITICAL)
        try:
            found = rm_conn.scan_robot_ip()
        finally:
            lg.setLevel(old_level)
        if found:
            return found == ip
    except Exception:
        pass
    return False


def robot_offline_hint(ip=None):
    """车连不上时打印这一屏，别让用户去猜 SDK 的异常。

    注意：这里全部用「绝对路径」，不要写 src\\02_connect_check.py。
    用户很可能已经 cd 到 D:\\ep_car\\src 里了，再拼一层 src\\ 就成了
    src\\src\\02_connect_check.py，报 [Errno 2] No such file or directory。
    """
    py = os.path.join(sys.prefix, "python.exe") if os.path.exists(
        os.path.join(sys.prefix, "python.exe")) else sys.executable
    check = os.path.join(SRC_DIR, "02_connect_check.py")
    qr = os.path.join(SRC_DIR, "01_qr_connect.py")
    print("")
    print("[x] 车没连上（不是脚本坏了）。按顺序查这 5 条：")
    print("    1. 手机热点还开着吗？电脑现在连的是不是它？")
    print("       命令： ipconfig | findstr /i \"IPv4\"   -> 应看到 192.168.43.x")
    print("    2. 车通电了吗？智能中控上的模式开关是不是拨在「组网模式」？")
    print("    3. 车的 IP 变了吗？（手机热点 DHCP 会重新分配）")
    print("       命令： \"%s\" \"%s\" --find-only" % (py, check))
    print("    4. 车上的 WiFi 指示灯是青绿色常亮吗？白色呼吸=还没连上热点。")
    print("    5. 都正常还是不行：把车和热点都重启，再跑下面这条重新扫码。")
    print("       命令： \"%s\" \"%s\"" % (py, qr))
    if ip:
        print("    （上次成功的 IP：%s；现在这个地址不通）" % ip)


def sdk_alive(robot_obj):
    """控制会话是否还活着（队友 sdk_health.py 的轻量版，不依赖 SDK 私有字段）。

    只看公开 API：版本号非空即认为控制链路还在。失败时 06 会停车退出，
    避免「SDK 已死但底盘还在发指令」的僵死状态。
    """
    try:
        return bool(robot_obj.get_version())
    except Exception:
        return False


def sdk_missing_hint(e):
    """import robomaster 失败时，把「解释器选错」这个唯一主因说清楚，别丢一堆 traceback。"""
    print("")
    print("[X] import robomaster 失败：%s: %s" % (type(e).__name__, e))
    print("    唯一主因是解释器选错 —— 看上面「解释器」那一行，它必须是：")
    print("        D:\\Anaconda\\envs\\ep\\python.exe   (Python 3.8.20)")
    print("    原因：robomaster 在 PyPI 上只发布了 cp36/cp37/cp38 的 wheel，没有源码包，")
    print("          所以 3.9 / 3.10 / 3.13 无论怎么 pip install 都装不上。")
    print("    改这样跑（写绝对路径最稳，在哪个目录执行都行）：")
    print("        D:\\Anaconda\\envs\\ep\\python.exe \"<这个脚本的完整路径>\"")
    print("    注意：不要停在 src 目录里还带 src\\ 前缀 —— 那会拼成 src\\src\\xxx.py，")
    print("          报 can't open file ... [Errno 2] No such file or directory。")
    print("    VSCode 里：Ctrl+Shift+P -> Python: Select Interpreter -> 选 ep (3.8.20)")
