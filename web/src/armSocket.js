/**
 * @file armSocket.js
 * @brief SO-101 WebSocket 双向实时通信、自动地址规范化、RTT 延迟探测与 40ms 节流控制器
 *
 * 【协议兼容说明】
 * - 前端 -> ESP32-S3:
 *   1. 滑块连续拖动 (40ms Throttle + Trailing 保底):
 *      `{"cmd": "set_joints", "angles": [j1..j6], "duration_ms": 115, "speed": 1400}`
 *   2. 力矩开关:
 *      `{"cmd": "torque", "enable": true}`
 *   3. 快捷安全动作:
 *      `{"cmd": "action", "name": "home"|"park"|"estop"|"freeze"|"clear_estop", "duration_ms": 750}`
 *   4. 夹爪开合百分比与限扭:
 *      `{"cmd": "grip", "percent": 50, "torque": 500, "duration_ms": 280}`
 *   5. 全局速度倍率:
 *      `{"cmd": "set_speed", "scale": 100}`
 * - ESP32-S3 -> 前端:
 *   1. 握手配置帧: `{"type": "config", "joints": [{"id":1,"name":"...","min":...,"max":...}], "speed_scale":100}`
 *   2. 10Hz 状态帧: `{"type": "state", "angles": [...], "targets": [...], "torque": ..., "estop": ..., ...}`
 */

const STORAGE_WS_URL_KEY = 'so101_ws_url_v1';

/**
 * 将用户输入的简写 IP 或主机名规范化为合法的 `ws://.../ws` 地址
 * 例如输入 `192.168.4.1` -> `ws://192.168.4.1/ws`；输入 `192.168.1.25:81` -> `ws://192.168.1.25:81/ws`
 */
export function normalizeWsUrl(rawInput) {
  let s = (rawInput || '').trim();
  if (!s) {
    s = 'ws://192.168.4.1/ws';
  }
  if (!/^wss?:\/\//i.test(s)) {
    const proto = window.location.protocol === 'https:' ? 'wss://' : 'ws://';
    s = proto + s;
  }
  try {
    const u = new URL(s);
    if (!u.pathname || u.pathname === '/') {
      u.pathname = '/ws';
    }
    return u.toString();
  } catch {
    return s;
  }
}

export function getSavedWsUrl() {
  return localStorage.getItem(STORAGE_WS_URL_KEY) || 'ws://192.168.4.1/ws';
}

export function saveWsUrl(url) {
  localStorage.setItem(STORAGE_WS_URL_KEY, url);
}

export class ArmSocketClient {
  /**
   * @param {Object} handlers
   * @param {(connected: boolean, url: string, reason?: string) => void} handlers.onConnectionChange
   * @param {(cfg: Object) => void} handlers.onConfig
   * @param {(state: Object) => void} handlers.onState
   * @param {(rttMs: number) => void} handlers.onRtt
   * @param {(throttledActive: boolean) => void} [handlers.onThrottleActivity]
   */
  constructor(handlers = {}) {
    this.handlers = handlers;
    this.ws = null;
    this.url = getSavedWsUrl();
    this.connected = false;

    /* 40ms 滑块高频发送节流器状态 (Leading + Trailing 双保底，绝不丢失松手最后一帧!) */
    this.throttleIntervalMs = 40;
    this.lastJointSendTs = 0;
    this.pendingAngles = null;
    this.pendingDurationMs = 115;
    this.trailingTimer = null;

    /* RTT 心跳定时器 */
    this.pingTimer = null;
  }

  connect(rawUrl) {
    this.disconnect();
    this.url = normalizeWsUrl(rawUrl);
    saveWsUrl(this.url);

    try {
      this.ws = new WebSocket(this.url);
    } catch (err) {
      this.handlers.onConnectionChange?.(false, this.url, err.message);
      return;
    }

    this.ws.onopen = () => {
      this.connected = true;
      this.handlers.onConnectionChange?.(true, this.url);
      /* 主动请求一次固件安全限位配置并开启 2s 一次的 RTT 探测 */
      this.sendRaw({ cmd: 'get_config' });
      this._startPingLoop();
    };

    this.ws.onmessage = (ev) => {
      if (typeof ev.data !== 'string') return;
      try {
        const msg = JSON.parse(ev.data);
        if (msg.type === 'state' || Array.isArray(msg.angles)) {
          this.handlers.onState?.(msg);
        } else if (msg.type === 'config') {
          this.handlers.onConfig?.(msg);
        } else if (msg.type === 'pong' && typeof msg.ts === 'number') {
          const rtt = Math.max(1, Math.round(Date.now() - msg.ts));
          this.handlers.onRtt?.(rtt);
        }
      } catch {
        /* 忽略格式异常帧 */
      }
    };

    this.ws.onerror = () => {
      /* 错误后随之触发 onclose，统一在 onclose 更新状态 */
    };

    this.ws.onclose = () => {
      const wasConnected = this.connected;
      this.connected = false;
      this._stopPingLoop();
      this.ws = null;
      this.handlers.onConnectionChange?.(false, this.url, wasConnected ? '连接已断开' : '无法连接到 ESP32-S3');
    };
  }

  disconnect() {
    this._stopPingLoop();
    if (this.trailingTimer) {
      clearTimeout(this.trailingTimer);
      this.trailingTimer = null;
    }
    if (this.ws) {
      this.ws.onclose = null;
      try {
        this.ws.close();
      } catch {
        /* ignore */
      }
      this.ws = null;
    }
    if (this.connected) {
      this.connected = false;
      this.handlers.onConnectionChange?.(false, this.url, '手动断开');
    }
  }

  sendRaw(obj) {
    if (!this.connected || !this.ws || this.ws.readyState !== WebSocket.OPEN) {
      return false;
    }
    try {
      this.ws.send(JSON.stringify(obj));
      return true;
    } catch {
      return false;
    }
  }

  /**
   * 40ms 节流发送六轴联动目标角（拖动滑块时高频调用，保证每秒最多发 25 帧且松手末尾帧 100% 送达）
   * @param {number[]} anglesDeg 长度为 6 的目标角度数组
   * @param {number} [durationMs=115] 平滑插补耗时
   */
  sendJointsThrottled(anglesDeg, durationMs = 115) {
    const rounded = anglesDeg.map((v) => Math.round(v * 100) / 100);
    if (!this.connected) return;

    const now = performance.now();
    const elapsed = now - this.lastJointSendTs;

    const flushNow = (ang, dur) => {
      this.lastJointSendTs = performance.now();
      this.handlers.onThrottleActivity?.(true);
      this.sendRaw({
        cmd: 'set_joints',
        angles: ang,
        duration_ms: dur,
        speed: 1400,
      });
      setTimeout(() => this.handlers.onThrottleActivity?.(false), 70);
    };

    if (elapsed >= this.throttleIntervalMs && !this.trailingTimer) {
      flushNow(rounded, durationMs);
    } else {
      this.pendingAngles = rounded;
      this.pendingDurationMs = durationMs;
      if (!this.trailingTimer) {
        const waitMs = Math.max(8, this.throttleIntervalMs - elapsed);
        this.trailingTimer = setTimeout(() => {
          this.trailingTimer = null;
          if (this.pendingAngles) {
            const ang = this.pendingAngles;
            const dur = this.pendingDurationMs;
            this.pendingAngles = null;
            flushNow(ang, dur);
          }
        }, waitMs);
      }
    }
  }

  /**
   * 点对点立即发送六轴目标角（用于预设姿态或关键帧回放，不走滑块短周期节流）
   */
  sendJointsImmediate(anglesDeg, durationMs = 700) {
    if (this.trailingTimer) {
      clearTimeout(this.trailingTimer);
      this.trailingTimer = null;
      this.pendingAngles = null;
    }
    const rounded = anglesDeg.map((v) => Math.round(v * 100) / 100);
    return this.sendRaw({
      cmd: 'set_joints',
      angles: rounded,
      duration_ms: durationMs,
      speed: Math.round(180000 / Math.max(100, durationMs)),
    });
  }

  sendTorque(enable, jointId = null) {
    const payload = { cmd: 'torque', enable: Boolean(enable) };
    if (jointId !== null) payload.joint = jointId;
    return this.sendRaw(payload);
  }

  sendAction(name, durationMs = undefined) {
    const payload = { cmd: 'action', name };
    if (typeof durationMs === 'number') payload.duration_ms = durationMs;
    return this.sendRaw(payload);
  }

  sendGripper(percent, torquePermille = 500, durationMs = 280) {
    return this.sendRaw({
      cmd: 'grip',
      percent: Math.round(percent * 10) / 10,
      torque: torquePermille,
      duration_ms: durationMs,
    });
  }

  sendSpeedScale(scalePct) {
    return this.sendRaw({ cmd: 'set_speed', scale: Math.round(scalePct) });
  }

  _startPingLoop() {
    this._stopPingLoop();
    const firePing = () => {
      if (this.connected) {
        this.sendRaw({ cmd: 'ping', ts: Date.now() });
      }
    };
    firePing();
    this.pingTimer = setInterval(firePing, 2000);
  }

  _stopPingLoop() {
    if (this.pingTimer) {
      clearInterval(this.pingTimer);
      this.pingTimer = null;
    }
  }
}
