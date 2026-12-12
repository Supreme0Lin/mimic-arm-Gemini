"""
SO-101 实时双手 6 轴直控遥操作上位机 (Stage 5 Dual-Hand 6-DOF Direct Joint NPU 版)

核心设计（融合三段流水线 + 连续夹爪 + 双手 6 轴 1 对 1 独立直控，彻底消除单目深度漂移）：
- 左手（画面左框，NPU Core 0）：专职控制大臂与肘部
  * 左右移动     -> J1（底座旋转）
  * 上抬 / 下沉  -> J2（肩部大臂俯仰）
  * 手掌上扬/下压 -> J3（肘部小臂俯仰）
  * 放下左手即刻原地锁死 J1/J2/J3，零漂移！
- 右手（画面右框，NPU Core 1）：专职控制手腕与夹爪
  * 手掌上扬/下压 -> J4（腕部俯仰）
  * 手腕旋转     -> J5（腕部滚转）
  * 拇指食指开合 -> J6（夹爪连续模拟开合 -2.6° ~ 84.0°，手背朝镜头自动防误夹）
- 寻手检测（NPU Core 2）：SSD 2016 锚框 + NMS 同时检出左右手，双核并行跑关键点。
- 三段流水线：独立 CameraGrabber 采集 + NPU 视觉推理 + 独立 encoder_loop JPEG 推流。
- 直接关节空间控制：启动/重连/外部移位直接同步真实关节角，任意姿态接管 100% 零跳变。
"""

import argparse
import collections
from concurrent.futures import ThreadPoolExecutor
import json
import math
import subprocess
import threading
import time

import cv2
import numpy as np
import websocket
from flask import Flask, Response
from rknnlite.api import RKNNLite

# ---- 硬件与 RKNN 模型路径 ----
DEV_NODE = "/dev/video11"
DET_MODEL_PATH = "/home/firefly/so101_vision/models/hand_detector_rk3588.rknn"
LM_MODEL_PATH = "/home/firefly/so101_vision/models/hand_landmarks_rk3588.rknn"
WIDTH, HEIGHT, TARGET_FPS = 640, 480, 30
STREAM_JPEG_QUALITY = 70

# ---- SO-101 折叠零位真实安全限位 ----
JOINT_LIMITS = [
    (-111.5, 117.5),  # J1_Base
    (3.5, 207.0),     # J2_Shoulder
    (-162.0, -4.0),   # J3_Elbow
    (-176.5, 20.5),   # J4_WristPitch
    (-90.0, 90.0),    # J5_WristRoll
    (-3.0, 121.0),    # J6_Gripper
]
HOME_JOINTS = [0.0, 65.0, -75.0, -15.0, 0.0, 60.0]

# ============================================================================
# ★ 一键方向与灵敏度标定区（任意轴方向反了，只需把对应 SIGN 在 1.0 和 -1.0 之间互换！）
# ============================================================================
# 左手 -> J1(左右), J2(上下), J3(手掌俯仰)
J1_SIGN, J1_GAIN = 1.0, 180.0     # 左手左/右移 -> 底座旋转 (deg / 画面宽)
J2_SIGN, J2_GAIN = -1.0, 180.0    # 左手上/下移 -> 大臂抬起/下降 (deg / 画面高)
J3_SIGN, J3_GAIN = 1.0, 1.2       # 左手手掌上扬/下压 -> 肘部 J3 俯仰倍率

# 右手 -> J4(手掌俯仰), J5(手腕滚转), J6(夹爪连续开合)
J4_SIGN, J4_GAIN = 1.0, 1.2       # 右手手掌上扬/下压 -> 腕部 J4 俯仰倍率
J5_SIGN, J5_GAIN = 1.0, 1.5       # 右手腕部滚转 -> 腕部 J5 滚转倍率

# 夹爪连续模拟量标定（看 HUD 上的 "seen lo~hi" 微调 PINCH_LO / PINCH_HI）
GRIP_CLOSE_DEG = -2.6             # 捏合最小闭合角
GRIP_OPEN_DEG = 84.0              # 最大开合度的 70%
PINCH_LO = 0.25                   # 捏合读数 -> -2.6°
PINCH_HI = 1.00                   # 最大张开读数 -> 84.0°

# 死区（度）：[J1, J2, J3, J4, J5]
JOINT_DEADBAND = [1.0, 1.5, 2.0, 2.0, 3.0]

# ---- 左右手激活区（镜像画面：左半区=左手，右半区=右手） ----
LEFT_BOX = (0.04, 0.12, 0.48, 0.88)
RIGHT_BOX = (0.52, 0.12, 0.96, 0.88)

# ---- 检测与手心/手背防误触参数 ----
DET_LOGIT_MIN = 0.20              # 寻手阈值 (0.20 ≈ 置信度 0.55)
LM_SCORE_MIN = 0.45               # 关键点阈值（略放宽以改善侧手/微倾斜识别）
PALM_CROSS_SIGN = 1.0             # 手心/手背判定符号：若 HUD 显示与实际相反改为 -1.0
GRIP_FREEZE_ON_BACK = True        # True: 右手手背朝向摄像头时自动冻结夹爪防误夹

# ---- One Euro 滤波参数 (min_cutoff[Hz], beta) ----
L_XY_FILTER = (1.5, 8.0)          # 左手 dx/dy（归一化坐标 0~1）
ANG_FILTER = (1.2, 0.08)          # 手掌俯仰/滚转角（度）
GRIP_FILTER = (1.5, 4.0)          # 夹爪 pinch 比值

# ---- 25Hz 临界阻尼平滑参数 ----
CONTROL_HZ = 25.0
CONTROL_DT = 1.0 / CONTROL_HZ
SERVO_DURATION_MS = 100
OMEGA = 12.0                      # 越大越跟手，越小越稳
VMAX = [70.0, 60.0, 60.0, 80.0, 100.0, 150.0]
AMAX = [300.0, 250.0, 250.0, 350.0, 500.0, 900.0]

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def angle_diff_deg(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def generate_palm_anchors():
    anchors = []
    for grid, count in ((24, 2), (12, 6)):
        for y in range(grid):
            cy = (y + 0.5) / grid
            for x in range(grid):
                cx = (x + 0.5) / grid
                for _ in range(count):
                    anchors.append((cx, cy))
    return np.array(anchors, dtype=np.float32)


def box_iou(a, b):
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / max(area_a + area_b - inter, 1e-6)


class DualNpuHandTracker:
    """RK3588S 三核 NPU 双手并行追踪器：Core 2 寻手，Core 0/1 并行追踪左/右手"""

    def __init__(self, det_path, lm_path):
        self.anchors = generate_palm_anchors()

        self.det = RKNNLite()
        assert self.det.load_rknn(det_path) == 0, f"加载检测模型失败: {det_path}"
        assert self.det.init_runtime(core_mask=RKNNLite.NPU_CORE_2) == 0, "Detector NPU Core 2 初始化失败"

        self.lm_left = RKNNLite()
        assert self.lm_left.load_rknn(lm_path) == 0, f"加载左手关键点模型失败: {lm_path}"
        assert self.lm_left.init_runtime(core_mask=RKNNLite.NPU_CORE_0) == 0, "Left NPU Core 0 初始化失败"

        self.lm_right = RKNNLite()
        assert self.lm_right.load_rknn(lm_path) == 0, f"加载右手关键点模型失败: {lm_path}"
        assert self.lm_right.init_runtime(core_mask=RKNNLite.NPU_CORE_1) == 0, "Right NPU Core 1 初始化失败"

        self.pool = ThreadPoolExecutor(max_workers=2)
        self.roi_left = None
        self.roi_right = None
        self.frame_idx = 0

    def _detect_palms(self, rgb):
        h, w = rgb.shape[:2]
        scale = 192.0 / max(h, w)
        nh, nw = int(round(h * scale)), int(round(w * scale))
        resized = cv2.resize(rgb, (nw, nh))
        pad_x, pad_y = (192 - nw) // 2, (192 - nh) // 2
        canvas = np.zeros((192, 192, 3), dtype=np.uint8)
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized

        inp = np.expand_dims(canvas.astype(np.float32) / 255.0, axis=0)
        outs = self.det.inference(inputs=[inp])
        boxes, logits = outs[0][0], outs[1][0, :, 0]

        cand_ids = np.where(logits > DET_LOGIT_MIN)[0]
        if cand_ids.size == 0:
            return []

        order = cand_ids[np.argsort(logits[cand_ids])[::-1]][:24]
        candidates = []
        for idx in order:
            ax, ay = self.anchors[idx]
            cx = ax * 192.0 + float(boxes[idx, 0])
            cy = ay * 192.0 + float(boxes[idx, 1])
            bw, bh = float(boxes[idx, 2]), float(boxes[idx, 3])
            cx_img = (cx - pad_x) / scale
            cy_img = (cy - pad_y) / scale
            side = max(bw, bh) / scale * 2.6
            cy_img -= side * 0.15
            half = side * 0.5
            roi = (cx_img - half, cy_img - half, cx_img + half, cy_img + half)
            if all(box_iou(roi, kept[0]) < 0.30 for kept in candidates):
                candidates.append((roi, cx_img / w))
                if len(candidates) == 2:
                    break
        return candidates

    @staticmethod
    def _run_landmarks(model, rgb, roi):
        if roi is None:
            return None, None, None
        h, w = rgb.shape[:2]
        x1, y1, x2, y2 = roi
        side = max(x2 - x1, 32.0)

        src_pts = np.float32([[x1, y1], [x2, y1], [x1, y2]])
        dst_pts = np.float32([[0, 0], [224, 0], [0, 224]])
        M = cv2.getAffineTransform(src_pts, dst_pts)
        crop = cv2.warpAffine(rgb, M, (224, 224), borderValue=(0, 0, 0))

        inp = np.expand_dims(crop.astype(np.float32) / 255.0, axis=0)
        outs = model.inference(inputs=[inp])
        raw_lm = outs[0][0].reshape(21, 3)
        score = float(outs[1].reshape(-1)[0])
        raw_world = outs[3][0].reshape(21, 3)

        if score < LM_SCORE_MIN:
            return None, None, None

        lms = np.empty((21, 3), dtype=np.float32)
        lms[:, 0] = (x1 + (raw_lm[:, 0] / 224.0) * side) / w
        lms[:, 1] = (y1 + (raw_lm[:, 1] / 224.0) * side) / h
        lms[:, 2] = (raw_lm[:, 2] / 224.0) * (side / w)

        xs, ys = lms[:, 0] * w, lms[:, 1] * h
        min_x, max_x = float(np.min(xs)), float(np.max(xs))
        min_y, max_y = float(np.min(ys)), float(np.max(ys))
        cx, cy = 0.5 * (min_x + max_x), 0.5 * (min_y + max_y)
        next_half = max(max(max_x - min_x, max_y - min_y) * 1.85 * 0.5, 40.0)
        next_roi = (cx - next_half, cy - next_half, cx + next_half, cy + next_half)
        return lms, raw_world, next_roi

    def process(self, rgb):
        t0 = time.perf_counter()
        self.frame_idx += 1

        need_detect = (
            (self.roi_left is None and self.roi_right is None)
            or ((self.roi_left is None or self.roi_right is None) and self.frame_idx % 4 == 0)
        )
        if need_detect:
            for roi, cx_norm in self._detect_palms(rgb):
                if cx_norm < 0.50 and self.roi_left is None:
                    self.roi_left = roi
                elif cx_norm >= 0.50 and self.roi_right is None:
                    self.roi_right = roi

        fut_l = self.pool.submit(self._run_landmarks, self.lm_left, rgb, self.roi_left)
        fut_r = self.pool.submit(self._run_landmarks, self.lm_right, rgb, self.roi_right)
        lms_l, world_l, next_roi_l = fut_l.result()
        lms_r, world_r, next_roi_r = fut_r.result()

        if lms_l is not None and float(np.mean(lms_l[[0, 5, 9, 17], 0])) > 0.56:
            lms_l, world_l, next_roi_l = None, None, None
        if lms_r is not None and float(np.mean(lms_r[[0, 5, 9, 17], 0])) < 0.44:
            lms_r, world_r, next_roi_r = None, None, None

        self.roi_left = next_roi_l
        self.roi_right = next_roi_r

        left_res = (lms_l, world_l) if lms_l is not None else None
        right_res = (lms_r, world_r) if lms_r is not None else None
        return left_res, right_res, (time.perf_counter() - t0) * 1000.0


class OneEuroFilter:
    def __init__(self, min_cutoff=1.0, beta=0.05, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x_prev = self.t_prev = None
        self.dx_prev = 0.0

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / max(dt, 1e-6))

    def reset(self):
        self.x_prev = self.t_prev = None
        self.dx_prev = 0.0

    def __call__(self, x, t):
        if self.t_prev is None:
            self.x_prev, self.t_prev = x, t
            return x
        dt = max(t - self.t_prev, 1e-4)
        self.t_prev = t
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev
        self.dx_prev = dx_hat
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1.0 - a) * self.x_prev
        self.x_prev = x_hat
        return x_hat


class ClutchStateMachine:
    def __init__(self, arm_sec=0.8, hold_timeout=0.35, idle_timeout=2.0):
        self.arm_sec, self.hold_timeout, self.idle_timeout = arm_sec, hold_timeout, idle_timeout
        self.state = "IDLE"
        self.arm_start_t = None
        self.last_seen_t = 0.0
        self.arm_progress = 0.0

    def reset(self):
        self.state = "IDLE"
        self.arm_start_t = None
        self.arm_progress = 0.0

    def update(self, hand_present, in_safe_box, now):
        if hand_present:
            self.last_seen_t = now
            if self.state == "IDLE" and in_safe_box:
                self.state, self.arm_start_t, self.arm_progress = "ARMING", now, 0.0
            elif self.state == "ARMING":
                if not in_safe_box:
                    self.state, self.arm_start_t, self.arm_progress = "IDLE", None, 0.0
                else:
                    self.arm_progress = min((now - self.arm_start_t) / self.arm_sec, 1.0)
                    if self.arm_progress >= 1.0:
                        self.state = "TRACKING"
            elif self.state == "HOLD":
                self.state = "TRACKING"
        else:
            lost_dt = now - self.last_seen_t
            if self.state == "ARMING":
                self.state, self.arm_progress = "IDLE", 0.0
            elif self.state == "TRACKING" and lost_dt > self.hold_timeout:
                self.state = "HOLD"
            elif self.state == "HOLD" and lost_dt > self.idle_timeout:
                self.state = "IDLE"
        return self.state


app = Flask(__name__)
latest_jpeg = None
latest_jpeg_seq = 0
jpeg_lock = threading.Lock()

frame_cond = threading.Condition()
latest_frame = None
latest_frame_seq = 0

ctrl_lock = threading.Lock()
ctrl_shared = {
    "tracking": False,
    "target_joints": list(HOME_JOINTS),
    "cur_joints": list(HOME_JOINTS),
    "ws_connected": False,
    "state_synced": False,
    "ctrl_need_resync": False,
    "vis_need_resync": False,
    "fw_angles": list(HOME_JOINTS),
    "fw_estop": False,
    "fw_stall_count": 0,
}


class Esp32WsClient:
    def __init__(self, url):
        self.url, self.ws, self.connected, self.last_try = url, None, False, 0.0

    def _on_disconnect(self):
        self.connected = False
        with ctrl_lock:
            ctrl_shared["ws_connected"] = False
            ctrl_shared["state_synced"] = False
            ctrl_shared["tracking"] = False

    def ensure_connected(self):
        if not self.url or self.connected:
            return self.connected
        now = time.monotonic()
        if now - self.last_try < 2.0:
            return False
        self.last_try = now
        try:
            self.ws = websocket.create_connection(self.url, timeout=2.0)
            self.connected = True
            self.ws.send('{"cmd":"get_state"}')
            print(f"[WS] 已连接 ESP32-S3: {self.url}")
            threading.Thread(target=self._recv_loop, args=(self.ws,), daemon=True).start()
            return True
        except Exception as e:
            print(f"[WS] 连接失败 ({self.url}): {e}")
            return False

    def _recv_loop(self, ws_obj):
        while self.connected and ws_obj is self.ws:
            try:
                raw = ws_obj.recv()
            except websocket.WebSocketTimeoutException:
                continue
            except Exception:
                self._on_disconnect()
                break
            if not raw:
                continue
            try:
                msg = json.loads(raw)
            except Exception:
                continue
            if msg.get("type") == "state":
                angles = msg.get("angles")
                estop = bool(msg.get("estop", False))
                stall_cnt = int(msg.get("stall_count", 0))
                with ctrl_lock:
                    prev_estop = ctrl_shared["fw_estop"]
                    prev_synced = ctrl_shared["state_synced"]
                    ctrl_shared["fw_estop"] = estop
                    ctrl_shared["fw_stall_count"] = stall_cnt
                    if isinstance(angles, list) and len(angles) == 6:
                        ctrl_shared["fw_angles"] = [float(a) for a in angles]
                        if not prev_synced or (prev_estop and not estop):
                            ctrl_shared["state_synced"] = True
                            ctrl_shared["ctrl_need_resync"] = True
                            ctrl_shared["vis_need_resync"] = True

    def send_joints(self, angles, duration_ms=100):
        if not self.ensure_connected():
            return
        try:
            self.ws.send(json.dumps({
                "cmd": "set_joints",
                "angles": [round(a, 1) for a in angles],
                "duration_ms": duration_ms,
            }))
        except Exception as e:
            print(f"[WS] 发送断开，稍后重连: {e}")
            self._on_disconnect()
            try:
                self.ws.close()
            except Exception:
                pass


def control_loop(ws_url):
    client = Esp32WsClient(ws_url)
    cur, vel = list(HOME_JOINTS), [0.0] * 6
    dry_run = not bool(ws_url)
    while True:
        t_start = time.monotonic()
        if not dry_run:
            client.ensure_connected()
        with ctrl_lock:
            synced = True if dry_run else ctrl_shared["state_synced"]
            estop = ctrl_shared["fw_estop"]
            if ctrl_shared["ctrl_need_resync"]:
                cur = list(ctrl_shared["fw_angles"])
                vel = [0.0] * 6
                ctrl_shared["cur_joints"] = list(cur)
                ctrl_shared["target_joints"] = list(cur)
                ctrl_shared["ctrl_need_resync"] = False
            tracking = ctrl_shared["tracking"]
            target = list(ctrl_shared["target_joints"])
        if synced and not estop and tracking:
            for i in range(6):
                acc = OMEGA ** 2 * (target[i] - cur[i]) - 2.0 * OMEGA * vel[i]
                acc = clamp(acc, -AMAX[i], AMAX[i])
                vel[i] = clamp(vel[i] + acc * CONTROL_DT, -VMAX[i], VMAX[i])
                cur[i] = clamp(cur[i] + vel[i] * CONTROL_DT, *JOINT_LIMITS[i])
            if not dry_run:
                client.send_joints(cur, duration_ms=SERVO_DURATION_MS)
        else:
            vel = [0.0] * 6
        with ctrl_lock:
            ctrl_shared["cur_joints"] = list(cur)
            ctrl_shared["ws_connected"] = client.connected
        time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - t_start)))


def publish_frame(frame):
    global latest_frame, latest_frame_seq
    with frame_cond:
        latest_frame = frame
        latest_frame_seq += 1
        frame_cond.notify_all()


def encoder_loop():
    global latest_jpeg, latest_jpeg_seq
    last = 0
    while True:
        with frame_cond:
            while latest_frame_seq == last:
                frame_cond.wait(1.0)
            frame = latest_frame
            last = latest_frame_seq
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), STREAM_JPEG_QUALITY])
        if ok:
            with jpeg_lock:
                latest_jpeg = buf.tobytes()
                latest_jpeg_seq += 1


def init_camera():
    subprocess.run(["v4l2-ctl", "-d", DEV_NODE, "--set-ctrl=exposure_auto_priority=0"], check=False)
    cap = cv2.VideoCapture(DEV_NODE, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, TARGET_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


class CameraGrabber:
    """独立线程持续取帧，只保留最新一帧，采集与 NPU 推理完全重叠"""

    def __init__(self):
        self.cap = init_camera()
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.cam_fps = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        n, t0 = 0, time.perf_counter()
        while True:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.005)
                continue
            with self.cond:
                self.frame = f
                self.seq += 1
                self.cond.notify_all()
            n += 1
            now = time.perf_counter()
            if now - t0 >= 1.0:
                self.cam_fps = n / (now - t0)
                n, t0 = 0, now

    def read_new(self, last_seq, timeout=0.2):
        with self.cond:
            if self.seq == last_seq:
                self.cond.wait(timeout)
            if self.seq == last_seq or self.frame is None:
                return None, last_seq
            return self.frame, self.seq


def extract_features_np(lms, world, w, h):
    palm = (0, 5, 9, 17)
    cx = float(np.mean(lms[list(palm), 0]))
    cy = float(np.mean(lms[list(palm), 1]))
    roll = math.degrees(math.atan2((lms[17, 1] - lms[5, 1]) * h, (lms[17, 0] - lms[5, 0]) * w))
    pinch = float(np.linalg.norm(world[4] - world[8])) / max(float(np.linalg.norm(world[0] - world[9])), 1e-4)
    # 手掌俯仰：手指朝上时为 0，向镜头压低/向后仰起连续变化
    pitch = math.degrees(math.atan2(float(world[0, 2] - world[9, 2]), float(world[0, 1] - world[9, 1])))
    return cx, cy, roll, pinch, pitch


def is_palm_facing(lms, w, h):
    """右手(镜像画面)：手心朝向摄像头返回 True，手背返回 False"""
    ax, ay = (lms[5, 0] - lms[0, 0]) * w, (lms[5, 1] - lms[0, 1]) * h
    bx, by = (lms[17, 0] - lms[0, 0]) * w, (lms[17, 1] - lms[0, 1]) * h
    return (ax * by - ay * bx) * PALM_CROSS_SIGN > 0.0


def draw_hand(frame, lms, w, h, line_color):
    pts = [(int(lms[i, 0] * w), int(lms[i, 1] * h)) for i in range(21)]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], line_color, 2)
    for idx, pt in enumerate(pts):
        cv2.circle(frame, pt, 4, (0, 0, 255) if idx in (4, 8) else (255, 255, 255), -1)


def vision_loop(ws_url):
    grabber = CameraGrabber()
    last_seq = -1
    loop_ms_s, infer_s = 0.0, 0.0
    tracker = DualNpuHandTracker(DET_MODEL_PATH, LM_MODEL_PATH)
    dry_run = not bool(ws_url)

    # 左手滤波: dx(J1), dy(J2), d_pitch(J3); 右手滤波: d_pitch(J4), d_roll(J5), pinch(J6)
    flt_l = [OneEuroFilter(*L_XY_FILTER), OneEuroFilter(*L_XY_FILTER), OneEuroFilter(*ANG_FILTER)]
    flt_r = [OneEuroFilter(*ANG_FILTER), OneEuroFilter(*ANG_FILTER)]
    flt_grip = OneEuroFilter(*GRIP_FILTER)

    clutch_l = ClutchStateMachine(arm_sec=0.8)
    clutch_r = ClutchStateMachine(arm_sec=0.8)

    # 直接在 6 轴关节空间保存目标角，任意初始姿态接管零跳变
    cmd_joints = list(HOME_JOINTS)
    anchor_l, start_j_l = None, None
    anchor_r, start_j_r = None, None
    pinch_seen = collections.deque(maxlen=150)
    dp_l_disp, dp_r_disp, dr_r_disp = 0.0, 0.0, 0.0

    prev_t = time.perf_counter()
    fps_smooth = 0.0
    print(f"[INFO] Stage 5 双手 6 轴直控 NPU 版已启动 | WS={ws_url or 'DRY-RUN(纯画面预览)'}")

    while True:
        frame, last_seq = grabber.read_new(last_seq)
        if frame is None:
            continue
        t_loop0 = time.perf_counter()
        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        now = time.monotonic()

        left_res, right_res, infer_ms = tracker.process(rgb)

        dt = time.perf_counter() - prev_t
        prev_t = time.perf_counter()
        if dt > 0:
            fps_smooth = 0.9 * fps_smooth + 0.1 * (1.0 / dt)

        with ctrl_lock:
            if ctrl_shared["vis_need_resync"]:
                cmd_joints = list(ctrl_shared["fw_angles"])
                cmd_joints[5] = clamp(cmd_joints[5], GRIP_CLOSE_DEG, GRIP_OPEN_DEG)
                clutch_l.reset()
                clutch_r.reset()
                anchor_l = anchor_r = None
                flt_grip.reset()
                for f in flt_l + flt_r:
                    f.reset()
                ctrl_shared["vis_need_resync"] = False
            synced = True if dry_run else ctrl_shared["state_synced"]
            estop = ctrl_shared["fw_estop"]
            stall_cnt = ctrl_shared["fw_stall_count"]
            ws_ok = ctrl_shared["ws_connected"]
            live_fw_ang = list(ctrl_shared["fw_angles"])
            live_cur_ang = list(ctrl_shared["cur_joints"])

        feats_l = extract_features_np(left_res[0], left_res[1], w, h) if left_res else None
        feats_r = extract_features_np(right_res[0], right_res[1], w, h) if right_res else None
        palm_r = is_palm_facing(right_res[0], w, h) if right_res else None

        if feats_r is not None:
            pinch_seen.append(feats_r[3])

        in_l = bool(feats_l and LEFT_BOX[0] <= feats_l[0] <= LEFT_BOX[2] and LEFT_BOX[1] <= feats_l[1] <= LEFT_BOX[3])
        in_r = bool(feats_r and RIGHT_BOX[0] <= feats_r[0] <= RIGHT_BOX[2] and RIGHT_BOX[1] <= feats_r[1] <= RIGHT_BOX[3])

        if left_res:
            draw_hand(frame, left_res[0], w, h, (255, 200, 0))   # 左手：天蓝色
        if right_res:
            draw_hand(frame, right_res[0], w, h, (0, 230, 120))  # 右手：翠绿色

        if estop or not synced:
            clutch_l.reset()
            clutch_r.reset()
            st_l = st_r = "ESTOP" if estop else "WAIT_SYNC"
            with ctrl_lock:
                ctrl_shared["tracking"] = False
        else:
            prev_l, prev_r = clutch_l.state, clutch_r.state
            st_l = clutch_l.update(feats_l is not None, in_l, now)
            st_r = clutch_r.update(feats_r is not None, in_r, now)

            was_any = (prev_l == "TRACKING" or prev_r == "TRACKING")
            is_any = (st_l == "TRACKING" or st_r == "TRACKING")
            if is_any and not was_any and not dry_run:
                if max(abs(a - b) for a, b in zip(live_fw_ang, live_cur_ang)) > 5.0:
                    cmd_joints = list(live_fw_ang)
                    cmd_joints[5] = clamp(cmd_joints[5], GRIP_CLOSE_DEG, GRIP_OPEN_DEG)
                    with ctrl_lock:
                        ctrl_shared["ctrl_need_resync"] = True

            # ---- 左手直控: J1(左右), J2(上下), J3(左手掌俯仰) ----
            if st_l == "TRACKING" and feats_l is not None:
                if prev_l != "TRACKING":
                    anchor_l = feats_l
                    start_j_l = cmd_joints[0:3]
                    for f in flt_l:
                        f.reset()
                dx_l = flt_l[0](feats_l[0] - anchor_l[0], now)
                dy_l = flt_l[1](feats_l[1] - anchor_l[1], now)
                dp_l = flt_l[2](angle_diff_deg(feats_l[4], anchor_l[4]), now)
                dp_l_disp = dp_l

                raw_l = [
                    start_j_l[0] + dx_l * J1_GAIN * J1_SIGN,
                    start_j_l[1] + dy_l * J2_GAIN * J2_SIGN,
                    start_j_l[2] + dp_l * J3_GAIN * J3_SIGN,
                ]
                for i in range(3):
                    held = clamp(cmd_joints[i], raw_l[i] - JOINT_DEADBAND[i], raw_l[i] + JOINT_DEADBAND[i])
                    cmd_joints[i] = clamp(held, *JOINT_LIMITS[i])

            # ---- 右手直控: J4(右手掌俯仰), J5(手腕滚转), J6(连续夹爪) ----
            if st_r == "TRACKING" and feats_r is not None:
                if prev_r != "TRACKING":
                    anchor_r = feats_r
                    start_j_r = cmd_joints[3:5]
                    flt_grip.reset()
                    for f in flt_r:
                        f.reset()
                dp_r = flt_r[0](angle_diff_deg(feats_r[4], anchor_r[4]), now)
                dr_r = flt_r[1](angle_diff_deg(feats_r[2], anchor_r[2]), now)
                dp_r_disp, dr_r_disp = dp_r, dr_r

                raw_r = [
                    start_j_r[0] + dp_r * J4_GAIN * J4_SIGN,
                    start_j_r[1] + dr_r * J5_GAIN * J5_SIGN,
                ]
                for k, idx in enumerate((3, 4)):
                    held = clamp(cmd_joints[idx], raw_r[k] - JOINT_DEADBAND[idx], raw_r[k] + JOINT_DEADBAND[idx])
                    cmd_joints[idx] = clamp(held, *JOINT_LIMITS[idx])

                if not (GRIP_FREEZE_ON_BACK and palm_r is False):
                    pinch_f = flt_grip(feats_r[3], now)
                    t_grip = clamp((pinch_f - PINCH_LO) / max(PINCH_HI - PINCH_LO, 1e-3), 0.0, 1.0)
                    cmd_joints[5] = GRIP_CLOSE_DEG + (GRIP_OPEN_DEG - GRIP_CLOSE_DEG) * t_grip

            if is_any:
                with ctrl_lock:
                    ctrl_shared["target_joints"] = list(cmd_joints)
                    ctrl_shared["tracking"] = True
            else:
                with ctrl_lock:
                    ctrl_shared["tracking"] = False

        with ctrl_lock:
            joints = list(ctrl_shared["cur_joints"])

        # ---- 绘制左右分区安全框与 HUD ----
        col_l = (0, 0, 255) if estop else ((255, 220, 0) if st_l == "TRACKING" else (140, 140, 140))
        col_r = (0, 0, 255) if estop else ((0, 255, 100) if st_r == "TRACKING" else (140, 140, 140))
        cv2.rectangle(frame, (int(LEFT_BOX[0]*w), int(LEFT_BOX[1]*h)), (int(LEFT_BOX[2]*w), int(LEFT_BOX[3]*h)), col_l, 2)
        cv2.rectangle(frame, (int(RIGHT_BOX[0]*w), int(RIGHT_BOX[1]*h)), (int(RIGHT_BOX[2]*w), int(RIGHT_BOX[3]*h)), col_r, 2)
        cv2.line(frame, (w // 2, 52), (w // 2, h - 34), (90, 90, 90), 1)

        ws_tag = "WS:OK" if ws_ok else ("DRY" if dry_run else "WS:OFF")
        infer_s = 0.9 * infer_s + 0.1 * infer_ms
        cv2.putText(frame, f"DUAL-6DOF {fps_smooth:.1f}FPS | {ws_tag} | STALL:{stall_cnt}",
                    (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2)
        cv2.putText(frame, f"cam {grabber.cam_fps:.0f}fps | loop {loop_ms_s:.0f}ms | npu {infer_s:.0f}ms",
                    (12, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 255, 200), 1)

        lx, ly = int(LEFT_BOX[0]*w) + 6, int(LEFT_BOX[1]*h)
        cv2.putText(frame, f"L-ARM(J1/J2/J3): {st_l}", (lx, ly + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col_l, 2)
        cv2.putText(frame, f"L-Pitch dP3:{dp_l_disp:+.0f}deg", (lx, ly + 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col_l, 1)

        rx, ry = int(RIGHT_BOX[0]*w) + 6, int(RIGHT_BOX[1]*h)
        pinch_str = f"{feats_r[3]:.2f}" if feats_r else "--"
        seen_str = f"{min(pinch_seen):.2f}~{max(pinch_seen):.2f}" if pinch_seen else "--"
        face_str = "--" if palm_r is None else ("PALM" if palm_r else "BACK")
        face_col = col_r if palm_r in (None, True) else (0, 165, 255)
        cv2.putText(frame, f"R-END(J4/J5/J6): {st_r}", (rx, ry + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col_r, 2)
        cv2.putText(frame, f"GRIP {cmd_joints[5]:+.0f}deg  pinch {pinch_str}", (rx, ry + 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col_r, 1)
        cv2.putText(frame, f"seen {seen_str}  dP4:{dp_r_disp:+.0f} dR5:{dr_r_disp:+.0f}", (rx, ry + 64), cv2.FONT_HERSHEY_SIMPLEX, 0.43, col_r, 1)
        cv2.putText(frame, f"FACE: {face_str}", (rx, ry + 84), cv2.FONT_HERSHEY_SIMPLEX, 0.45, face_col, 1)

        if estop:
            cv2.putText(frame, "ESTOP LATCHED! Clear E-STOP on web/CLI",
                        (12, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 0, 255), 2)

        cv2.putText(frame, " ".join(f"J{i+1}:{a:+.0f}" for i, a in enumerate(joints)),
                    (12, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (255, 255, 255), 2)

        publish_frame(frame)
        loop_ms_s = 0.9 * loop_ms_s + 0.1 * (time.perf_counter() - t_loop0) * 1000.0


def gen_frames():
    last = -1
    while True:
        with jpeg_lock:
            fb, seq = latest_jpeg, latest_jpeg_seq
        if fb is not None and seq != last:
            last = seq
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + fb + b"\r\n"
        else:
            time.sleep(0.005)


@app.route("/")
def index():
    return '<h3>RK3588S Stage 5: Dual-Hand 6-DOF Direct NPU Teleop</h3><img src="/video_feed" />'


@app.route("/video_feed")
def video_feed():
    return Response(gen_frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ws", default="", help="ESP32-S3 WebSocket 地址（不填则纯网页预览）")
    args = parser.parse_args()
    threading.Thread(target=encoder_loop, daemon=True).start()
    threading.Thread(target=control_loop, args=(args.ws,), daemon=True).start()
    threading.Thread(target=vision_loop, args=(args.ws,), daemon=True).start()
    app.run(host="0.0.0.0", port=5000, threaded=True)
