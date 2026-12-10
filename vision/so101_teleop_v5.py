"""
SO-101 实时视觉手势遥操作上位机 (Stage 4 v5 - 自包含完整版)

集成特性：
- 任务 4：解析 ESP32-S3 广播的 type=state 遥测（angles / estop / stall_count），
  首帧 angles 到达前不发指令；由实际关节角正运动学（FK）初始化目标姿态（建议先回到 Home 位再接管，
  工作空间内任意姿态启动零猛跳）；断线重连/网页移位后自动重同步；
  急停锁存时停止发送并在 HUD 醒目提示，解除后自动重同步并重置离合器。
- 任务 5：保留 v4 全部核心算法（二阶临界阻尼 + 速度/加速度限幅、world landmarks 3D 捏合 +
  3 帧中值滤波 + 迟滞开关、抗倾斜 4 段掌骨深度、棘轮离合器、死区滞回、手掌俯仰控制 J4）。
"""

import argparse
import collections
import json
import math
import subprocess
import threading
import time

import cv2
import mediapipe as mp
import websocket
from flask import Flask, Response

# ---- 硬件与模型路径 ----
DEV_NODE = "/dev/video11"
MODEL_PATH = "/home/firefly/so101_vision/models/hand_landmarker.task"
WIDTH, HEIGHT, TARGET_FPS = 640, 480, 30
INFER_W, INFER_H = 480, 360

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

# ---- 夹爪标定参数 (握拳闭合 / 张手张开) ----
GRIP_OPEN_DEG = 90.0    # 张开角度
GRIP_CLOSE_DEG = -2.5   # 闭合角度 (实测完全捏合为 -2.6°；抓硬物可微调至 0~5°)
PINCH_CLOSE = 1.15      # 握拳读数低于此值 -> 闭合
PINCH_OPEN = 1.45       # 张手读数高于此值 -> 张开；两者之间保持原状态

# ---- 手感与增益标定参数 ----
SAFE_BOX = (0.20, 0.15, 0.80, 0.85)
DEPTH_GAIN = 300.0      # 伸缩灵敏度
PITCH_GAIN = 1.0        # 俯仰灵敏度
PITCH_SIGN = -1.0       # 抬头/低头方向反了改为 1.0
DEADBAND = [1.0, 5.0, 3.0, 4.0, 5.0]  # [J1(deg), R(mm), Z(mm), J5(deg), Pitch(deg)]
POSE_LIMITS = [(-75.0, 75.0), (60.0, 195.0), (25.0, 195.0), (-85.0, 85.0), (-50.0, 50.0)]

# ---- 25Hz 临界阻尼平滑参数 ----
CONTROL_HZ = 25.0
CONTROL_DT = 1.0 / CONTROL_HZ
SERVO_DURATION_MS = 100
OMEGA = 8.0             # 越大越跟手，越小越稳
VMAX = [70.0, 60.0, 60.0, 80.0, 100.0, 150.0]      # deg/s
AMAX = [300.0, 250.0, 250.0, 350.0, 500.0, 900.0]  # deg/s^2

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


def fk_from_joints(angles):
    """由实际关节角 [J1..J6] 正运动学反算目标工作空间姿态 [J1, R, Z, J5, pitch]"""
    j1, j2, j3, j4, j5 = angles[0], angles[1], angles[2], angles[3], angles[4]
    phi2_deg = 180.0 - j2
    phi3_deg = phi2_deg - (180.0 + j3)
    phi2 = math.radians(phi2_deg)
    phi3 = math.radians(phi3_deg)

    r = L2 * math.cos(phi2) + L3 * math.cos(phi3)
    z = L2 * math.sin(phi2) + L3 * math.sin(phi3)
    # solve_ik 中 j4 = -phi3_deg + PITCH_SIGN * pitch
    pitch = (j4 + phi3_deg) * PITCH_SIGN

    pose = [j1, r, z, j5, pitch]
    return [clamp(v, lo, hi) for v, (lo, hi) in zip(pose, POSE_LIMITS)]


def solve_ik(pose, grip_deg):
    """由工作空间姿态 [J1, R, Z, J5, pitch] 与夹爪角度反解 [J1..J6]"""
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

    raw = [j1, j2, j3, j4, j5, grip_deg]
    return [clamp(ang, lo, hi) for ang, (lo, hi) in zip(raw, JOINT_LIMITS)]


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
    """双向 WebSocket 客户端：发送关节指令 + 持续解析固件 type=state 遥测"""
    def __init__(self, url):
        self.url = url
        self.ws = None
        self.connected = False
        self.last_try = 0.0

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
    """25Hz 带速度/加速度限制的临界阻尼平滑控制线程"""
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


def extract_features(lms, world, w, h):
    palm = (0, 5, 9, 17)
    cx = sum(lms[i].x for i in palm) / 4.0
    cy = sum(lms[i].y for i in palm) / 4.0

    # 抗倾斜单目深度: 真实 3D 掌骨投影长度 / 图像像素长度
    segs = ((0, 5), (0, 9), (0, 17), (5, 17))
    px = sum(math.hypot((lms[a].x - lms[b].x) * w, (lms[a].y - lms[b].y) * h) for a, b in segs)
    m = sum(math.hypot(world[a].x - world[b].x, world[a].y - world[b].y) for a, b in segs)
    cz = 1333.0 * m / max(px, 1.0)

    roll = math.degrees(math.atan2((lms[17].y - lms[5].y) * h, (lms[17].x - lms[5].x) * w))

    def dist3d(a, b):
        return math.dist((world[a].x, world[a].y, world[a].z), (world[b].x, world[b].y, world[b].z))

    pinch = sum(dist3d(0, tip) for tip in (8, 12, 16, 20)) / (4.0 * max(dist3d(0, 9), 1e-4))
    pitch = math.degrees(math.atan2(world[0].z - world[9].z, world[0].y - world[9].y))
    return cx, cy, cz, roll, pinch, pitch


def vision_loop(ws_url):
    global latest_jpeg
    cap = init_camera()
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
    freeze_until = 0.0

    options = mp.tasks.vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.6,
    )

    t0 = time.monotonic()
    with mp.tasks.vision.HandLandmarker.create_from_options(options) as landmarker:
        print(f"[INFO] Stage 4 v5 已启动 | WS={ws_url or 'DRY-RUN'}")
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]

            rgb = cv2.cvtColor(cv2.resize(frame, (INFER_W, INFER_H)), cv2.COLOR_BGR2RGB)
            now = time.monotonic()
            res = landmarker.detect_for_video(
                mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb),
                int((now - t0) * 1000),
            )

            # 同步固件首帧角度或急停解除后的实际姿态
            with ctrl_lock:
                if ctrl_shared["vis_need_resync"]:
                    fw_ang = list(ctrl_shared["fw_angles"])
                    pose = fk_from_joints(fw_ang)
                    closed = fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                    clutch.reset()
                    anchor, start_pose = None, None
                    freeze_until = 0.0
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
            if res.hand_landmarks and res.hand_world_landmarks:
                lms = res.hand_landmarks[0]
                feats = extract_features(lms, res.hand_world_landmarks[0], w, h)
                inside = SAFE_BOX[0] <= feats[0] <= SAFE_BOX[2] and SAFE_BOX[1] <= feats[1] <= SAFE_BOX[3]
                pts = [(int(p.x * w), int(p.y * h)) for p in lms]
                for a, b in HAND_CONNECTIONS:
                    cv2.line(frame, pts[a], pts[b], (0, 220, 255), 2)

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
                        # 若空闲期间机械臂被网页端/外力移动超过 5°，接管前先与实际角度重同步
                        if not dry_run and max(abs(a - b) for a, b in zip(live_fw_ang, live_cur_ang)) > 5.0:
                            pose = fk_from_joints(live_fw_ang)
                            closed = live_fw_ang[5] < (GRIP_CLOSE_DEG + GRIP_OPEN_DEG) * 0.5
                            with ctrl_lock:
                                ctrl_shared["ctrl_need_resync"] = True
                        anchor, start_pose = feats, list(pose)
                        freeze_until = 0.0
                        for f in filters:
                            f.reset()

                    # 1. 先即时判断握拳/张手状态，状态切换时冻结位姿 0.5 秒防止握拳瞬间机械臂后缩
                    fist_val = feats[4]
                    if fist_val < PINCH_CLOSE and not closed:
                        closed = True
                        freeze_until = now + 0.5
                    elif fist_val > PINCH_OPEN and closed:
                        closed = False
                        freeze_until = now + 0.5

                    # 2. 非抓握冻结期才更新机械臂位置，冻结结束时重新锚定手位避免跳变
                    if now >= freeze_until:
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
                    else:
                        anchor, start_pose = feats, list(pose)
                        for f in filters:
                            f.reset()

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
                f"{state} | {ws_tag} | PINCH:{pinch_str} {'CLOSED' if closed else 'OPEN'}",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                color,
                2,
            )
            cv2.putText(
                frame,
                f"R:{pose[1]:.0f} Z:{pose[2]:.0f} PITCH:{pose[4]:+.0f} | STALL:{stall_cnt}",
                (12, 56),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (0, 255, 255),
                2,
            )
            if estop:
                cv2.putText(
                    frame,
                    "ESTOP LATCHED! Clear E-STOP on web/CLI to resume",
                    (12, 90),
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
        time.sleep(0.05)


@app.route("/")
def index():
    return '<h3>RK3588S SO-101 Teleop v5</h3><img src="/video_feed" />'


@app.route("/video_feed")
def video_feed():
    return Response(gen_frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ws", default="", help="ESP32-S3 WebSocket 地址，例如 ws://172.16.30.22/ws")
    args = parser.parse_args()
    threading.Thread(target=control_loop, args=(args.ws,), daemon=True).start()
    threading.Thread(target=vision_loop, args=(args.ws,), daemon=True).start()
    app.run(host="0.0.0.0", port=5000, threaded=True)
