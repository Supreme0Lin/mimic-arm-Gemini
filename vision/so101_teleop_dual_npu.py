"""
SO-101 实时双手视觉遥操作上位机 (Stage 5 Dual-Hand RK3588S NPU 并行版)

双手物理分工解耦（镜像画面：左半区=左手，右半区=右手）：
- 左手（左框，NPU Core 0）：专职控制机械臂大臂定位
  * 上下移动 -> 抬起 / 下降 (Z)
  * 左右移动 -> 底座左右旋转 (J1)
  * 前后移动 -> 前伸 / 后缩 (R)
  * 放下左手即刻原地锁死臂身位置，零漂移！
- 右手（右框，NPU Core 1）：专职控制末端手腕与夹爪
  * 手掌上扬/下压 -> 腕部俯仰 (J4)
  * 手腕旋转     -> 腕部滚转 (J5)
  * 拇指食指捏合 -> 夹爪最小闭合 (-2.6°) / 最大 70% 张开 (84.0°) (J6)
- 寻手检测（NPU Core 2）：SSD 2016 锚框 + NMS 同时检出左右手，双核并行跑关键点稳跑 25~30 FPS。
- 完整继承 v5 安全特性：25Hz 临界阻尼平滑、首帧 get_state 同步、FK 初始化、断线/网页移位重同步与急停 HUD。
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

# ---- SO-101 机械参数与折叠零位安全限位 ----
L2, L3 = 116.0, 108.0
JOINT_LIMITS = [
    (-111.5, 117.5),  # J1_Base
    (3.5, 207.0),     # J2_Shoulder
    (-162.0, -4.0),   # J3_Elbow
    (-176.5, 20.5),   # J4_WristPitch
    (-90.0, 90.0),    # J5_WristRoll
    (-3.0, 121.0),    # J6_Gripper
]
HOME_JOINTS = [0.0, 65.0, -75.0, -15.0, 0.0, 60.0]

# ---- 夹爪标定参数 ----
GRIP_OPEN_DEG = 84.0    # 最大开合度的 70% (-2.6 + 123.6 * 0.70 ≈ 84.0°)
GRIP_CLOSE_DEG = -2.6   # 最小闭合角度
PINCH_CLOSE = 0.40
PINCH_OPEN = 0.70

# ---- 左右手激活区（镜像画面：左半区=左手，右半区=右手） ----
LEFT_BOX = (0.04, 0.12, 0.48, 0.88)
RIGHT_BOX = (0.52, 0.12, 0.96, 0.88)

# ---- 手感与增益参数 ----
J1_GAIN = 180.0         # 左手左右 -> 底座旋转灵敏度
Z_GAIN = 180.0          # 左手上下 -> 机械臂升降灵敏度
DEPTH_GAIN = 260.0      # 左手前后 -> 机械臂伸缩灵敏度
PITCH_GAIN = 1.0        # 右手俯仰灵敏度
PITCH_SIGN = -1.0       # 抬头/低头方向反了改为 1.0
DEADBAND = [1.0, 5.0, 3.0, 4.0, 5.0]  # [J1, R, Z, J5, Pitch]
POSE_LIMITS = [(-75.0, 75.0), (60.0, 195.0), (25.0, 195.0), (-85.0, 85.0), (-50.0, 50.0)]

# ---- 25Hz 临界阻尼平滑参数 ----
CONTROL_HZ = 25.0
CONTROL_DT = 1.0 / CONTROL_HZ
SERVO_DURATION_MS = 100
OMEGA = 8.0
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
        """在 192x192 letterbox 图上用 NPU 检测最多两只手，返回 [(roi, cx_norm), ...]"""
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

        # 筛选置信度 > 0.55 的候选框 (logit > 0.20)
        cand_ids = np.where(logits > 0.20)[0]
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

        if score < 0.50:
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
        """返回 (left_hand, right_hand, infer_ms)，每只手为 (lms, world) 或 None"""
        t0 = time.perf_counter()
        self.frame_idx += 1

        # 两只手都没找到时每帧检测；只有一只手时每 4 帧检测一次寻另一只手，保证已追踪手满帧率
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

        # 双核 NPU 并行跑左右手关键点
        fut_l = self.pool.submit(self._run_landmarks, self.lm_left, rgb, self.roi_left)
        fut_r = self.pool.submit(self._run_landmarks, self.lm_right, rgb, self.roi_right)
        lms_l, world_l, next_roi_l = fut_l.result()
        lms_r, world_r, next_roi_r = fut_r.result()

        # 防止同一只手越过中线被双侧重复追踪
        if lms_l is not None and float(np.mean(lms_l[[0, 5, 9, 17], 0])) > 0.56:
            lms_l, world_l, next_roi_l = None, None, None
        if lms_r is not None and float(np.mean(lms_r[[0, 5, 9, 17], 0])) < 0.44:
            lms_r, world_r, next_roi_r = None, None, None

        self.roi_left = next_roi_l
        self.roi_right = next_roi_r

        left_res = (lms_l, world_l) if lms_l is not None else None
        right_res = (lms_r, world_r) if lms_r is not None else None
        return left_res, right_res, (time.perf_counter() - t0) * 1000.0


def fk_from_joints(angles):
    j1, j2, j3, j4, j5 = angles[0], angles[1], angles[2], angles[3], angles[4]
    phi2_deg = 180.0 - j2
    phi3_deg = phi2_deg - (180.0 + j3)
    phi2, phi3 = math.radians(phi2_deg), math.radians(phi3_deg)
    r = L2 * math.cos(phi2) + L3 * math.cos(phi3)
    z = L2 * math.sin(phi2) + L3 * math.sin(phi3)
    pitch = (j4 + phi3_deg) * PITCH_SIGN
    return [clamp(v, lo, hi) for v, (lo, hi) in zip([j1, r, z, j5, pitch], POSE_LIMITS)]


def solve_ik(pose, grip_deg):
    j1, r, z, j5, pitch = pose
    d = clamp(math.hypot(r, z), abs(L2 - L3) + 18.0, L2 + L3 - 12.0)
    cos_gamma = clamp((L2 * L2 + L3 * L3 - d * d) / (2.0 * L2 * L3), -1.0, 1.0)
    j3 = -math.degrees(math.acos(cos_gamma))
    alpha = math.atan2(z, r)
    cos_beta = clamp((L2 * L2 + d * d - L3 * L3) / (2.0 * L2 * d), -1.0, 1.0)
    phi2 = alpha + math.acos(cos_beta)
    j2 = 180.0 - math.degrees(phi2)
    phi3_deg = math.degrees(phi2) - (180.0 + j3)
    j4 = -phi3_deg + PITCH_SIGN * pitch
    return [clamp(ang, lo, hi) for ang, (lo, hi) in zip([j1, j2, j3, j4, j5, grip_deg], JOINT_LIMITS)]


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
jpeg_lock = threading.Lock()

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


def init_camera():
    subprocess.run(["v4l2-ctl", "-d", DEV_NODE, "--set-ctrl=exposure_auto_priority=0"], check=False)
    cap = cv2.VideoCapture(DEV_NODE, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, TARGET_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def extract_features_np(lms, world, w, h):
    palm = (0, 5, 9, 17)
    cx = float(np.mean(lms[list(palm), 0]))
    cy = float(np.mean(lms[list(palm), 1]))
    segs = ((0, 5), (0, 9), (0, 17), (5, 17))
    px = sum(math.hypot((lms[a, 0] - lms[b, 0]) * w, (lms[a, 1] - lms[b, 1]) * h) for a, b in segs)
    m = sum(math.hypot(float(world[a, 0] - world[b, 0]), float(world[a, 1] - world[b, 1])) for a, b in segs)
    cz = 1333.0 * m / max(px, 1.0)
    roll = math.degrees(math.atan2((lms[17, 1] - lms[5, 1]) * h, (lms[17, 0] - lms[5, 0]) * w))
    pinch = float(np.linalg.norm(world[4] - world[8])) / max(float(np.linalg.norm(world[0] - world[9])), 1e-4)
    pitch = math.degrees(math.atan2(float(world[0, 2] - world[9, 2]), float(world[0, 1] - world[9, 1])))
    return cx, cy, cz, roll, pinch, pitch


def draw_hand(frame, lms, w, h, line_color):
    pts = [(int(lms[i, 0] * w), int(lms[i, 1] * h)) for i in range(21)]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], line_color, 2)
    for idx, pt in enumerate(pts):
        cv2.circle(frame, pt, 4, (0, 0, 255) if idx in (4, 8) else (255, 255, 255), -1)


def vision_loop(ws_url):
    global latest_jpeg
    cap = init_camera()
    tracker = DualNpuHandTracker(DET_MODEL_PATH, LM_MODEL_PATH)
    dry_run = not bool(ws_url)

    # 左手滤波器: dx, dy, dz; 右手滤波器: roll, pitch
    flt_l = [OneEuroFilter(1.0, 0.06), OneEuroFilter(1.0, 0.06), OneEuroFilter(0.5, 0.03)]
    flt_r = [OneEuroFilter(1.0, 0.01), OneEuroFilter(0.8, 0.01)]

    clutch_l = ClutchStateMachine(arm_sec=0.8)
    clutch_r = ClutchStateMachine(arm_sec=0.8)
    pose = fk_from_joints(HOME_JOINTS)  # [J1, R, Z, J5, pitch]
    anchor_l, start_pose_l = None, None
    anchor_r, start_pose_r = None, None
    closed = False
    pinch_hist = collections.deque(maxlen=3)

    prev_t = time.perf_counter()
    fps_smooth = 0.0
    print(f"[INFO] Stage 5 双手并行 NPU 遥操作已启动 | WS={ws_url or 'DRY-RUN(纯画面预览)'}")

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.005)
            continue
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
                fw_ang = list(ctrl_shared["fw_angles"])
                pose = fk_from_joints(fw_ang)
                closed = fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                clutch_l.reset()
                clutch_r.reset()
                anchor_l = anchor_r = None
                pinch_hist.clear()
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

        in_l = bool(feats_l and LEFT_BOX[0] <= feats_l[0] <= LEFT_BOX[2] and LEFT_BOX[1] <= feats_l[1] <= LEFT_BOX[3])
        in_r = bool(feats_r and RIGHT_BOX[0] <= feats_r[0] <= RIGHT_BOX[2] and RIGHT_BOX[1] <= feats_r[1] <= RIGHT_BOX[3])

        if left_res:
            draw_hand(frame, left_res[0], w, h, (255, 200, 0))   # 左手：天蓝色骨架
        if right_res:
            draw_hand(frame, right_res[0], w, h, (0, 230, 120))  # 右手：翠绿色骨架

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

            # 若之前双方都未接管，且机械臂被外部移动超过 5°，接管瞬间先重同步
            was_any = (prev_l == "TRACKING" or prev_r == "TRACKING")
            is_any = (st_l == "TRACKING" or st_r == "TRACKING")
            if is_any and not was_any and not dry_run:
                if max(abs(a - b) for a, b in zip(live_fw_ang, live_cur_ang)) > 5.0:
                    pose = fk_from_joints(live_fw_ang)
                    closed = live_fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                    with ctrl_lock:
                        ctrl_shared["ctrl_need_resync"] = True

            # ---- 左手更新大臂定位: J1 (pose[0]), R (pose[1]), Z (pose[2]) ----
            if st_l == "TRACKING" and feats_l is not None:
                if prev_l != "TRACKING":
                    anchor_l = feats_l
                    start_pose_l = pose[:3]
                    for f in flt_l:
                        f.reset()
                dx = flt_l[0](feats_l[0] - anchor_l[0], now)
                dy = flt_l[1](feats_l[1] - anchor_l[1], now)
                dz = flt_l[2](feats_l[2] - anchor_l[2], now)
                raw_l = [
                    start_pose_l[0] + dx * J1_GAIN,
                    start_pose_l[1] - dz * DEPTH_GAIN,
                    start_pose_l[2] - dy * Z_GAIN,
                ]
                for i in range(3):
                    held = clamp(pose[i], raw_l[i] - DEADBAND[i], raw_l[i] + DEADBAND[i])
                    pose[i] = clamp(held, *POSE_LIMITS[i])

            # ---- 右手更新腕部与夹爪: J5 (pose[3]), Pitch (pose[4]), J6 (closed) ----
            if st_r == "TRACKING" and feats_r is not None:
                if prev_r != "TRACKING":
                    anchor_r = feats_r
                    start_pose_r = pose[3:5]
                    pinch_hist.clear()
                    for f in flt_r:
                        f.reset()
                d_roll = flt_r[0](angle_diff_deg(feats_r[3], anchor_r[3]), now)
                d_pitch = flt_r[1](angle_diff_deg(feats_r[5], anchor_r[5]), now)
                raw_r = [
                    start_pose_r[0] + d_roll,
                    start_pose_r[1] + d_pitch * PITCH_GAIN,
                ]
                for k, idx in enumerate((3, 4)):
                    held = clamp(pose[idx], raw_r[k] - DEADBAND[idx], raw_r[k] + DEADBAND[idx])
                    pose[idx] = clamp(held, *POSE_LIMITS[idx])

                pinch_hist.append(feats_r[4])
                if len(pinch_hist) == 3:
                    mid = sorted(pinch_hist)[1]
                    if mid < PINCH_CLOSE:
                        closed = True
                    elif mid > PINCH_OPEN:
                        closed = False

            if is_any:
                target = solve_ik(pose, GRIP_CLOSE_DEG if closed else GRIP_OPEN_DEG)
                with ctrl_lock:
                    ctrl_shared["target_joints"] = target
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
        cv2.line(frame, (w // 2, 42), (w // 2, h - 34), (90, 90, 90), 1)

        ws_tag = "WS:OK" if ws_ok else ("DRY" if dry_run else "WS:OFF")
        cv2.putText(frame, f"DUAL-NPU {fps_smooth:.1f}FPS ({infer_ms:.1f}ms) | {ws_tag} | STALL:{stall_cnt}",
                    (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2)
        cv2.putText(frame, f"L-ARM: {st_l} (R:{pose[1]:.0f} Z:{pose[2]:.0f})",
                    (int(LEFT_BOX[0]*w) + 6, int(LEFT_BOX[1]*h) + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col_l, 2)
        pinch_str = f"{feats_r[4]:.2f}" if feats_r else "--"
        cv2.putText(frame, f"R-WRIST: {st_r} ({'CLOSE' if closed else 'OPEN'} {pinch_str})",
                    (int(RIGHT_BOX[0]*w) + 6, int(RIGHT_BOX[1]*h) + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, col_r, 2)

        if estop:
            cv2.putText(frame, "ESTOP LATCHED! Clear E-STOP on web/CLI",
                        (12, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 0, 255), 2)

        cv2.putText(frame, " ".join(f"J{i+1}:{a:+.0f}" for i, a in enumerate(joints)),
                    (12, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (255, 255, 255), 2)

        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok:
            with jpeg_lock:
                latest_jpeg = buf.tobytes()


def gen_frames():
    while True:
        with jpeg_lock:
            fb = latest_jpeg
        if fb is not None:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + fb + b"\r\n"
        time.sleep(0.04)


@app.route("/")
def index():
    return '<h3>RK3588S Stage 5: Dual-Hand Parallel NPU Teleop</h3><img src="/video_feed" />'


@app.route("/video_feed")
def video_feed():
    return Response(gen_frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ws", default="", help="ESP32-S3 WebSocket 地址（不填则纯网页预览）")
    args = parser.parse_args()
    threading.Thread(target=control_loop, args=(args.ws,), daemon=True).start()
    threading.Thread(target=vision_loop, args=(args.ws,), daemon=True).start()
    app.run(host="0.0.0.0", port=5000, threaded=True)
