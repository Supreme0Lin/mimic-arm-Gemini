"""
SO-101 实时视觉手势遥操作上位机 (Stage 5 - RK3588S NPU 硬件加速版)

特性：
- 纯 RK3588S NPU (RKNNLite) 推理：
  1. 寻手阶段：hand_detector_rk3588.rknn (192x192) 解码 MediaPipe SSD 2016 锚框定位手掌；
  2. 追踪阶段：仅运行 hand_landmarks_rk3588.rknn (224x224)，直接输出 21 点图像坐标 + 21 点米制 3D world_landmarks，
     单帧推理约 10~18 ms，轻松跑满 30 FPS 摄像头！
- 完整继承 v5 的 25Hz 临界阻尼控制、ESP32-S3 状态同步、FK 初始化、断线/网页移位重同步与急停 HUD。
- 不传 --ws 参数时为纯网页预览模式（DRY-RUN），方便先对比 NPU 画面效果。
"""

import argparse
import collections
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

# ---- 夹爪与手感标定参数 ----
GRIP_OPEN_DEG = 84.0    # 最大开合度的 70% (-2.6 + 123.6 * 0.70 ≈ 84.0°)
GRIP_CLOSE_DEG = -2.6   # 最小闭合角度 (与真机网页最小张角一致，安全限位 [-3.0, 121.0])
PINCH_CLOSE = 0.40
PINCH_OPEN = 0.70

SAFE_BOX = (0.20, 0.15, 0.80, 0.85)
DEPTH_GAIN = 300.0
PITCH_GAIN = 1.0
PITCH_SIGN = -1.0
DEADBAND = [1.0, 5.0, 3.0, 4.0, 5.0]
POSE_LIMITS = [(-75.0, 75.0), (60.0, 195.0), (25.0, 195.0), (-85.0, 85.0), (-50.0, 50.0)]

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
    """生成 MediaPipe Palm Detection 192x192 的 2016 个 SSD 锚点中心 (24x24x2 + 12x12x6)"""
    anchors = []
    for grid, count in ((24, 2), (12, 6)):
        for y in range(grid):
            cy = (y + 0.5) / grid
            for x in range(grid):
                cx = (x + 0.5) / grid
                for _ in range(count):
                    anchors.append((cx, cy))
    return np.array(anchors, dtype=np.float32)  # (2016, 2)


class NpuHandTracker:
    """RK3588S NPU 两阶段手部追踪器：寻手(Detector) + 高速追踪(Landmarks)"""

    def __init__(self, det_path, lm_path):
        self.anchors = generate_palm_anchors()
        self.det = RKNNLite()
        assert self.det.load_rknn(det_path) == 0, f"加载检测模型失败: {det_path}"
        assert self.det.init_runtime(core_mask=RKNNLite.NPU_CORE_0) == 0, "Detector NPU 初始化失败"

        self.lm = RKNNLite()
        assert self.lm.load_rknn(lm_path) == 0, f"加载关键点模型失败: {lm_path}"
        assert self.lm.init_runtime(core_mask=RKNNLite.NPU_CORE_1) == 0, "Landmarks NPU 初始化失败"

        self.roi = None  # (x1, y1, x2, y2) 正方形像素 ROI

    def _detect_palm_roi(self, rgb):
        """在 192x192 letterbox 图上运行 NPU 手掌检测，返回正方形像素 ROI"""
        h, w = rgb.shape[:2]
        scale = 192.0 / max(h, w)
        nh, nw = int(round(h * scale)), int(round(w * scale))
        resized = cv2.resize(rgb, (nw, nh))
        pad_x, pad_y = (192 - nw) // 2, (192 - nh) // 2
        canvas = np.zeros((192, 192, 3), dtype=np.uint8)
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized

        inp = np.expand_dims(canvas.astype(np.float32) / 255.0, axis=0)
        outs = self.det.inference(inputs=[inp])
        # outs: [(1, 2016, 18), (1, 2016, 1)]
        boxes, logits = outs[0][0], outs[1][0, :, 0]
        idx = int(np.argmax(logits))
        score = 1.0 / (1.0 + math.exp(-float(clamp(logits[idx], -20.0, 20.0))))
        if score < 0.55:
            return None

        ax, ay = self.anchors[idx]
        cx = ax * 192.0 + float(boxes[idx, 0])
        cy = ay * 192.0 + float(boxes[idx, 1])
        bw = float(boxes[idx, 2])
        bh = float(boxes[idx, 3])

        # 映射回原图像素坐标，并适当向上偏移和放大以包住整只手
        cx_img = (cx - pad_x) / scale
        cy_img = (cy - pad_y) / scale
        side = max(bw, bh) / scale * 2.6
        cy_img -= side * 0.15
        half = side * 0.5
        return (cx_img - half, cy_img - half, cx_img + half, cy_img + half)

    def _run_landmarks(self, rgb, roi):
        """裁剪正方形 ROI 到 224x224 送入 NPU，返回 (lms_norm, world_lms, score)"""
        h, w = rgb.shape[:2]
        x1, y1, x2, y2 = roi
        side = max(x2 - x1, 32.0)

        # 用 warpAffine 安全裁剪（自动黑边填充越界区域）
        src_pts = np.float32([[x1, y1], [x2, y1], [x1, y2]])
        dst_pts = np.float32([[0, 0], [224, 0], [0, 224]])
        M = cv2.getAffineTransform(src_pts, dst_pts)
        crop = cv2.warpAffine(rgb, M, (224, 224), borderValue=(0, 0, 0))

        inp = np.expand_dims(crop.astype(np.float32) / 255.0, axis=0)
        outs = self.lm.inference(inputs=[inp])
        # outs: [(1, 63), (1, 1), (1, 1), (1, 63)]
        raw_lm = outs[0][0].reshape(21, 3)
        score = float(outs[1].reshape(-1)[0])
        raw_world = outs[3][0].reshape(21, 3)

        if score < 0.5:
            return None, None, score

        # 224x224 坐标映射回原图归一化坐标 (0~1)
        lms = np.empty((21, 3), dtype=np.float32)
        lms[:, 0] = (x1 + (raw_lm[:, 0] / 224.0) * side) / w
        lms[:, 1] = (y1 + (raw_lm[:, 1] / 224.0) * side) / h
        lms[:, 2] = (raw_lm[:, 2] / 224.0) * (side / w)
        return lms, raw_world, score

    def process(self, rgb):
        """返回 (lms_21x3, world_21x3, mode_str, infer_ms)"""
        t0 = time.perf_counter()
        mode = "TRACK"
        if self.roi is None:
            mode = "DETECT"
            self.roi = self._detect_palm_roi(rgb)
            if self.roi is None:
                return None, None, mode, (time.perf_counter() - t0) * 1000.0

        lms, world, score = self._run_landmarks(rgb, self.roi)
        if lms is None:
            self.roi = None
            return None, None, mode, (time.perf_counter() - t0) * 1000.0

        # 由当前 21 点更新下一帧的追踪 ROI（无需再跑 Detector）
        h, w = rgb.shape[:2]
        xs = lms[:, 0] * w
        ys = lms[:, 1] * h
        min_x, max_x = float(np.min(xs)), float(np.max(xs))
        min_y, max_y = float(np.min(ys)), float(np.max(ys))
        cx, cy = 0.5 * (min_x + max_x), 0.5 * (min_y + max_y)
        side = max(max_x - min_x, max_y - min_y) * 1.85
        half = max(side * 0.5, 40.0)
        self.roi = (cx - half, cy - half, cx + half, cy + half)

        return lms, world, mode, (time.perf_counter() - t0) * 1000.0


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
    def __init__(self, arm_sec=1.0, hold_timeout=0.35, idle_timeout=2.0):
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


def vision_loop(ws_url):
    global latest_jpeg
    cap = init_camera()
    tracker = NpuHandTracker(DET_MODEL_PATH, LM_MODEL_PATH)
    dry_run = not bool(ws_url)

    filters = [
        OneEuroFilter(1.0, 0.06),
        OneEuroFilter(1.0, 0.06),
        OneEuroFilter(0.5, 0.03),
        OneEuroFilter(1.0, 0.01),
        OneEuroFilter(0.8, 0.01),
    ]
    clutch = ClutchStateMachine()
    pose = fk_from_joints(HOME_JOINTS)
    anchor, start_pose = None, None
    closed = False
    history = collections.deque(maxlen=3)

    prev_t = time.perf_counter()
    fps_smooth = 0.0
    print(f"[INFO] Stage 5 NPU 遥操作已启动 | WS={ws_url or 'DRY-RUN(纯画面预览)'}")

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.005)
            continue
        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        now = time.monotonic()

        lms, world, mode, infer_ms = tracker.process(rgb)

        dt = time.perf_counter() - prev_t
        prev_t = time.perf_counter()
        if dt > 0:
            fps_smooth = 0.9 * fps_smooth + 0.1 * (1.0 / dt)

        with ctrl_lock:
            if ctrl_shared["vis_need_resync"]:
                fw_ang = list(ctrl_shared["fw_angles"])
                pose = fk_from_joints(fw_ang)
                closed = fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                clutch.reset()
                anchor, start_pose = None, None
                history.clear()
                for f in filters:
                    f.reset()
                ctrl_shared["vis_need_resync"] = False
            synced = True if dry_run else ctrl_shared["state_synced"]
            estop = ctrl_shared["fw_estop"]
            stall_cnt = ctrl_shared["fw_stall_count"]
            ws_ok = ctrl_shared["ws_connected"]
            live_fw_ang = list(ctrl_shared["fw_angles"])
            live_cur_ang = list(ctrl_shared["cur_joints"])

        feats, inside = None, False
        if lms is not None and world is not None:
            feats = extract_features_np(lms, world, w, h)
            inside = SAFE_BOX[0] <= feats[0] <= SAFE_BOX[2] and SAFE_BOX[1] <= feats[1] <= SAFE_BOX[3]
            pts = [(int(lms[i, 0] * w), int(lms[i, 1] * h)) for i in range(21)]
            for a, b in HAND_CONNECTIONS:
                cv2.line(frame, pts[a], pts[b], (0, 220, 255), 2)
            for idx, pt in enumerate(pts):
                cv2.circle(frame, pt, 4, (0, 0, 255) if idx in (4, 8) else (255, 255, 0), -1)
            if tracker.roi is not None:
                rx1, ry1, rx2, ry2 = [int(v) for v in tracker.roi]
                cv2.rectangle(frame, (rx1, ry1), (rx2, ry2), (255, 180, 0), 1)

        if estop or not synced:
            clutch.reset()
            state = "ESTOP" if estop else "WAIT_SYNC"
            with ctrl_lock:
                ctrl_shared["tracking"] = False
        else:
            prev = clutch.state
            state = clutch.update(feats is not None, inside, now)
            if state == "TRACKING" and feats is not None:
                if prev != "TRACKING":
                    if not dry_run and max(abs(a - b) for a, b in zip(live_fw_ang, live_cur_ang)) > 5.0:
                        pose = fk_from_joints(live_fw_ang)
                        closed = live_fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                        with ctrl_lock:
                            ctrl_shared["ctrl_need_resync"] = True
                    anchor, start_pose = feats, list(pose)
                    history.clear()
                    for f in filters:
                        f.reset()
                deltas = [
                    feats[0] - anchor[0],
                    feats[1] - anchor[1],
                    feats[2] - anchor[2],
                    angle_diff_deg(feats[3], anchor[3]),
                    angle_diff_deg(feats[5], anchor[5]),
                ]
                dx, dy, dz, roll, pitch = [f(v, now) for f, v in zip(filters, deltas)]
                raw = [
                    start_pose[0] + dx * 120.0,
                    start_pose[1] - dz * DEPTH_GAIN,
                    start_pose[2] - dy * 160.0,
                    start_pose[3] + roll,
                    start_pose[4] + pitch * PITCH_GAIN,
                ]
                for i in range(5):
                    held = clamp(pose[i], raw[i] - DEADBAND[i], raw[i] + DEADBAND[i])
                    pose[i] = clamp(held, *POSE_LIMITS[i])

                history.append(feats[4])
                if len(history) == 3:
                    mid = sorted(history)[1]
                    if mid < PINCH_CLOSE:
                        closed = True
                    elif mid > PINCH_OPEN:
                        closed = False

                target = solve_ik(pose, GRIP_CLOSE_DEG if closed else GRIP_OPEN_DEG)
                with ctrl_lock:
                    ctrl_shared["target_joints"] = target
                    ctrl_shared["tracking"] = True
            else:
                with ctrl_lock:
                    ctrl_shared["tracking"] = False

        with ctrl_lock:
            joints = list(ctrl_shared["cur_joints"])

        color = (0, 0, 255) if estop else ((0, 255, 0) if state == "TRACKING" else (0, 220, 255))
        cv2.rectangle(
            frame,
            (int(SAFE_BOX[0] * w), int(SAFE_BOX[1] * h)),
            (int(SAFE_BOX[2] * w), int(SAFE_BOX[3] * h)),
            color,
            2,
        )
        pinch_str = f"{feats[4]:.2f}" if feats else "--"
        ws_tag = "WS:OK" if ws_ok else ("DRY" if dry_run else "WS:OFF")
        cv2.putText(
            frame,
            f"NPU {fps_smooth:.1f}FPS ({infer_ms:.1f}ms {mode}) | {state} | {ws_tag}",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            color,
            2,
        )
        cv2.putText(
            frame,
            f"R:{pose[1]:.0f} Z:{pose[2]:.0f} PITCH:{pose[4]:+.0f} | PINCH:{pinch_str} {'CLOSED' if closed else 'OPEN'} | STALL:{stall_cnt}",
            (12, 56),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.54,
            (0, 255, 255),
            2,
        )
        if estop:
            cv2.putText(
                frame,
                "ESTOP LATCHED! Clear E-STOP on web/CLI to resume",
                (12, 88),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 0, 255),
                2,
            )
        cv2.putText(
            frame,
            " ".join(f"J{i+1}:{a:+.0f}" for i, a in enumerate(joints)),
            (12, h - 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2,
        )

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
    return '<h3>RK3588S Stage 5: Pure NPU Hand Teleop</h3><img src="/video_feed" />'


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
