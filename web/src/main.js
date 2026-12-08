/**
 * @file main.js
 * @brief SO-101 6-DOF 网页版 3D 数字孪生与实时控制系统主控制器
 *
 * 【核心交互与安全设计】
 * 1. 默认关节限位严格匹配你的 SO-101 真机折叠零位实测安全范围（连接 ESP32-S3 后还会根据 `config` 握手包动态 100% 同步）；
 * 2. 双模式零冲突切换：
 *    - `Control` (虚拟控真机)：拖动滑块 -> 3D 模型 60fps 立即响应 + 40ms 节流发包给 ESP32；轨道上同时显示青色真机角度游标；
 *    - `Follow`  (跟随真机示教)：切换时可自动释放真机扭矩，手掰真机 -> 10Hz 回传经阻尼插值丝滑驱动网页 3D 机械臂与滑块！
 * 3. 示教录制与轨迹回放：支持采集关键帧序列并按设定耗时一键循环/顺序回放。
 */

import './style.css';
import {
  ArmScene3D,
  DEFAULT_KINEMATICS_MAP,
  loadKinematicsMap,
} from './armScene3D.js';
import { ArmSocketClient, getSavedWsUrl } from './armSocket.js';

/* 与 ESP32-S3 `main/board_config.h` 严格对齐的真机实测安全限位配置 */
const jointConfigs = [
  { id: 1, name: 'J1_Base',       cn: '底座水平旋转', min: -111.5, max: 117.5, home: 0.0 },
  { id: 2, name: 'J2_Shoulder',   cn: '肩部大臂俯仰', min:    3.5, max: 207.0, home: 3.5 },
  { id: 3, name: 'J3_Elbow',      cn: '肘部小臂屈伸', min: -162.0, max:  -4.0, home: -4.0 },
  { id: 4, name: 'J4_WristPitch', cn: '腕部俯仰关节', min: -176.5, max:  20.5, home: 0.0 },
  { id: 5, name: 'J5_WristRoll',  cn: '腕部轴向滚转', min:  -90.0, max:  90.0, home: 0.0 },
  { id: 6, name: 'J6_Gripper',    cn: '末端平行夹爪', min:   -3.0, max: 121.0, home: 0.0 },
];

/* 全局前端状态 */
const appState = {
  mode: 'control', // 'control' | 'follow'
  wsConnected: false,
  hasInitialSync: false,
  torqueEnabled: false,
  estopLatched: false,
  speedScale: 100,
  moveDurationMs: 700,

  /* 用户操控目标角 vs 真机最新回传角 */
  commandAngles: [0.0, 3.5, -4.0, 0.0, 0.0, 0.0],
  realAngles:    [0.0, 3.5, -4.0, 0.0, 0.0, 0.0],
  currentsMa:    [0, 0, 0, 0, 0, 0],
  loadsPct:      [0, 0, 0, 0, 0, 0],
  tempsC:        [0, 0, 0, 0, 0, 0],

  /* 示教录制关键帧列表: [{ angles: [6], durationMs: 700 }] */
  keyframes: [],
  isPlayingTrajectory: false,
  playAbortFlag: false,
};

const clamp = (v, min, max) => Math.min(max, Math.max(min, v));

/* ============================================================================
 * 1. 初始化 Three.js 3D 数字孪生场景
 * ============================================================================ */
const viewportEl = document.getElementById('viewport-canvas-wrap');
const modelBadgeEl = document.getElementById('model-source-badge');
const tcpReadoutEl = document.getElementById('tcp-coords-readout');

const scene3D = new ArmScene3D(viewportEl, {
  onModelSourceChange(sourceLabel, isUrdf) {
    modelBadgeEl.textContent = sourceLabel;
    modelBadgeEl.className = isUrdf
      ? 'text-[11px] font-mono font-medium px-2 py-0.5 rounded bg-emerald-950 text-emerald-300 border border-emerald-700/70'
      : 'text-[11px] font-mono font-medium px-2 py-0.5 rounded bg-stone-800 text-stone-300 border border-stone-700/70';
  },
  onTcpUpdate(tcp) {
    const fmt = (n) => (n >= 0 ? `+${n}` : `${n}`);
    tcpReadoutEl.textContent = `X: ${fmt(tcp.x)}  Y: ${fmt(tcp.y)}  Z: ${fmt(tcp.z)}`;
  },
});

/* ============================================================================
 * 2. 动态生成 J1 ~ J6 六轴精细控制与单轴遥测卡片
 * ============================================================================ */
const cardsContainer = document.getElementById('joints-cards-container');
const jointDomRefs = [];

function buildJointCards() {
  cardsContainer.innerHTML = '';
  jointDomRefs.length = 0;

  jointConfigs.forEach((jc, idx) => {
    const card = document.createElement('div');
    card.className = 'rounded-xl bg-stone-900/90 border border-stone-800 p-3 space-y-2 transition';

    const gripperQuickRow =
      idx === 5
        ? `
      <div class="flex items-center gap-1.5 pt-1">
        <span class="text-[11px] text-stone-400 mr-1">夹爪快捷:</span>
        <button type="button" data-grip-pct="0" class="px-2 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-[11px] text-stone-200 cursor-pointer">闭合 0%</button>
        <button type="button" data-grip-pct="45" class="px-2 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-[11px] text-stone-200 cursor-pointer">半开 45%</button>
        <button type="button" data-grip-pct="100" class="px-2 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-[11px] text-stone-200 cursor-pointer">全开 100%</button>
      </div>`
        : '';

    card.innerHTML = `
      <div class="flex items-center justify-between gap-2">
        <div class="flex items-center gap-2">
          <span class="w-5 h-5 rounded bg-stone-800 border border-stone-700 text-[11px] font-mono font-semibold flex items-center justify-center text-amber-400">
            ${jc.id}
          </span>
          <div>
            <div class="text-xs font-semibold text-stone-100 leading-tight">${jc.cn} <span class="text-stone-500 font-mono font-normal">${jc.name}</span></div>
            <div id="j-limit-label-${idx}" class="text-[10px] font-mono text-stone-500">
              安全限位 [${jc.min.toFixed(1)}°, ${jc.max.toFixed(1)}°]
            </div>
          </div>
        </div>
        <div class="text-right font-mono">
          <div class="text-xs">
            <span class="text-stone-500 text-[10px]">目标</span>
            <span id="j-cmd-val-${idx}" class="text-amber-400 font-semibold">${appState.commandAngles[idx].toFixed(1)}°</span>
          </div>
          <div class="text-[11px]">
            <span class="text-stone-500 text-[10px]">真机</span>
            <span id="j-real-val-${idx}" class="text-sky-400">--.-°</span>
          </div>
        </div>
      </div>

      <!-- 滑块轨道 + 真机实时回传游标指示针 -->
      <div class="relative pt-1 pb-0.5">
        <input
          id="j-slider-${idx}"
          type="range"
          min="${jc.min}"
          max="${jc.max}"
          step="0.5"
          value="${appState.commandAngles[idx]}"
          class="joint-slider w-full block"
        />
        <div
          id="j-real-tick-${idx}"
          title="真机实时回传角度位置"
          class="pointer-events-none absolute top-1 w-1 h-2.5 -ml-0.5 rounded-full bg-sky-400/90 opacity-0 transition-opacity"
          style="left: 50%;"
        ></div>
      </div>

      <!-- 微调步进按钮组 + 单轴电流/负载/温度遥测 -->
      <div class="flex flex-wrap items-center justify-between gap-2 pt-0.5">
        <div class="inline-flex items-center gap-1 font-mono text-[11px]">
          <button type="button" data-step="-5" class="px-1.5 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-stone-300 cursor-pointer">-5°</button>
          <button type="button" data-step="-1" class="px-1.5 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-stone-300 cursor-pointer">-1°</button>
          <button type="button" data-step="1"  class="px-1.5 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-stone-300 cursor-pointer">+1°</button>
          <button type="button" data-step="5"  class="px-1.5 py-0.5 rounded bg-stone-800 hover:bg-stone-700 text-stone-300 cursor-pointer">+5°</button>
        </div>
        <div id="j-telemetry-${idx}" class="text-[10px] font-mono text-stone-400 flex items-center gap-2">
          <span>0 mA</span>
          <span>0.0%</span>
          <span>--°C</span>
        </div>
      </div>
      ${gripperQuickRow}
    `;

    cardsContainer.appendChild(card);

    const sliderEl = card.querySelector(`#j-slider-${idx}`);
    const cmdValEl = card.querySelector(`#j-cmd-val-${idx}`);
    const realValEl = card.querySelector(`#j-real-val-${idx}`);
    const realTickEl = card.querySelector(`#j-real-tick-${idx}`);
    const limitLabelEl = card.querySelector(`#j-limit-label-${idx}`);
    const telemetryEl = card.querySelector(`#j-telemetry-${idx}`);

    /* 滑块拖动事件：60fps 驱动 3D 模型 + 40ms 节流发给 ESP32-S3 */
    sliderEl.addEventListener('input', () => {
      if (appState.mode !== 'control') return;
      const val = clamp(parseFloat(sliderEl.value), jc.min, jc.max);
      appState.commandAngles[idx] = val;
      cmdValEl.textContent = `${val.toFixed(1)}°`;
      scene3D.setAngles(appState.commandAngles, true);
      socketClient.sendJointsThrottled(appState.commandAngles, 115);
    });

    /* 微调按钮事件 (-5° / -1° / +1° / +5°) */
    card.querySelectorAll('button[data-step]').forEach((btn) => {
      btn.addEventListener('click', () => {
        if (appState.mode !== 'control') {
          setControlMode('control', false);
        }
        const delta = parseFloat(btn.getAttribute('data-step'));
        const nextVal = clamp(appState.commandAngles[idx] + delta, jc.min, jc.max);
        appState.commandAngles[idx] = nextVal;
        sliderEl.value = String(nextVal);
        cmdValEl.textContent = `${nextVal.toFixed(1)}°`;
        scene3D.setAngles(appState.commandAngles, false);
        socketClient.sendJointsThrottled(appState.commandAngles, 220);
      });
    });

    /* 夹爪快捷百分比按钮 */
    if (idx === 5) {
      card.querySelectorAll('button[data-grip-pct]').forEach((btn) => {
        btn.addEventListener('click', () => {
          if (appState.mode !== 'control') {
            setControlMode('control', false);
          }
          const pct = parseFloat(btn.getAttribute('data-grip-pct'));
          const deg = jc.min + (pct / 100) * (jc.max - jc.min);
          appState.commandAngles[5] = deg;
          sliderEl.value = String(deg);
          cmdValEl.textContent = `${deg.toFixed(1)}°`;
          scene3D.setAngles(appState.commandAngles, false);
          if (appState.wsConnected) {
            socketClient.sendGripper(pct, 500, 280);
          }
        });
      });
    }

    jointDomRefs.push({
      card,
      sliderEl,
      cmdValEl,
      realValEl,
      realTickEl,
      limitLabelEl,
      telemetryEl,
    });
  });
}

function refreshCommandUI() {
  jointConfigs.forEach((jc, i) => {
    const ref = jointDomRefs[i];
    if (!ref) return;
    const v = clamp(appState.commandAngles[i], jc.min, jc.max);
    appState.commandAngles[i] = v;
    ref.sliderEl.value = String(v);
    ref.cmdValEl.textContent = `${v.toFixed(1)}°`;
  });
}

function refreshRealFeedbackUI() {
  jointConfigs.forEach((jc, i) => {
    const ref = jointDomRefs[i];
    if (!ref) return;
    const realDeg = appState.realAngles[i];
    ref.realValEl.textContent = `${realDeg.toFixed(1)}°`;

    const span = Math.max(1, jc.max - jc.min);
    const pct = clamp(((realDeg - jc.min) / span) * 100, 0, 100);
    ref.realTickEl.style.left = `${pct}%`;
    ref.realTickEl.style.opacity = appState.wsConnected ? '1' : '0';

    const curr = appState.currentsMa[i] || 0;
    const load = appState.loadsPct[i] || 0;
    const temp = appState.tempsC[i] || 0;
    const highLoadClass = Math.abs(curr) >= 950 || Math.abs(load) >= 55 ? 'text-amber-400 font-semibold' : '';
    const highTempClass = temp >= 60 ? 'text-red-400 font-semibold' : '';

    ref.telemetryEl.innerHTML = `
      <span class="${highLoadClass}">${curr} mA</span>
      <span class="${highLoadClass}">${load >= 0 ? '+' : ''}${load.toFixed(1)}%</span>
      <span class="${highTempClass}">${temp > 0 ? `${temp}°C` : '--°C'}</span>
    `;
  });
}

/* ============================================================================
 * 3. WebSocket 双向实时连接与遥测处理
 * ============================================================================ */
const wsUrlInput = document.getElementById('ws-url-input');
const btnWsConnect = document.getElementById('btn-ws-connect');
const wsStatusDot = document.getElementById('ws-status-dot');
const throttleIndicatorEl = document.getElementById('ws-throttle-indicator');

const metricOnlineEl = document.getElementById('metric-online');
const metricVoltageEl = document.getElementById('metric-voltage');
const metricTempEl = document.getElementById('metric-temp');
const metricStallEl = document.getElementById('metric-stall');
const metricRttEl = document.getElementById('metric-rtt');
const torquePillEl = document.getElementById('torque-state-pill');
const safetyBannerEl = document.getElementById('safety-alert-banner');
const safetyAlertTextEl = document.getElementById('safety-alert-text');

wsUrlInput.value = getSavedWsUrl();

let lastSeenStallCount = 0;

const socketClient = new ArmSocketClient({
  onConnectionChange(connected, normalizedUrl, reason) {
    appState.wsConnected = connected;
    appState.hasInitialSync = false;
    wsUrlInput.value = normalizedUrl;

    if (connected) {
      wsStatusDot.className = 'w-2 h-2 rounded-full bg-emerald-400 shrink-0';
      btnWsConnect.textContent = '断开连接';
      btnWsConnect.className =
        'px-3 py-1.5 rounded-md text-xs font-medium bg-stone-800 hover:bg-stone-700 text-stone-200 border border-stone-700 transition cursor-pointer shrink-0';
      throttleIndicatorEl.textContent = '已连接 · 节流 40ms';
    } else {
      wsStatusDot.className = 'w-2 h-2 rounded-full bg-stone-500 shrink-0';
      btnWsConnect.textContent = '连接真机';
      btnWsConnect.className =
        'px-3 py-1.5 rounded-md text-xs font-medium bg-amber-500 hover:bg-amber-400 text-stone-950 transition cursor-pointer shrink-0';
      metricOnlineEl.textContent = '--/6';
      metricRttEl.textContent = '-- ms';
      torquePillEl.textContent = reason ? `离线 (${reason})` : '力矩: 离线仿真';
      throttleIndicatorEl.textContent = '离线 3D 预览模式';
      safetyBannerEl.classList.add('hidden');
      refreshRealFeedbackUI();
    }
  },

  onConfig(cfg) {
    /* 自动将固件 main/board_config.h 中硬编码的真实安全限位 100% 同步到网页滑块！ */
    if (Array.isArray(cfg.joints)) {
      cfg.joints.forEach((j, idx) => {
        if (idx < 6 && typeof j.min === 'number' && typeof j.max === 'number' && j.min < j.max) {
          jointConfigs[idx].min = j.min;
          jointConfigs[idx].max = j.max;
          jointConfigs[idx].home = clamp(0, j.min, j.max);

          const ref = jointDomRefs[idx];
          if (ref) {
            ref.sliderEl.min = String(j.min);
            ref.sliderEl.max = String(j.max);
            ref.limitLabelEl.textContent = `安全限位 [${j.min.toFixed(1)}°, ${j.max.toFixed(1)}°]`;
          }
        }
      });
      refreshCommandUI();
    }
    if (typeof cfg.speed_scale === 'number') {
      appState.speedScale = cfg.speed_scale;
      document.getElementById('speed-scale-slider').value = String(cfg.speed_scale);
      document.getElementById('speed-scale-label').textContent = `${cfg.speed_scale}%`;
    }
  },

  onState(msg) {
    if (Array.isArray(msg.angles) && msg.angles.length >= 6) {
      for (let i = 0; i < 6; i++) {
        appState.realAngles[i] = Number(msg.angles[i]) || 0;
      }
    }
    if (Array.isArray(msg.currents_ma)) appState.currentsMa = msg.currents_ma;
    if (Array.isArray(msg.loads_pct)) appState.loadsPct = msg.loads_pct;
    if (Array.isArray(msg.temps_c)) appState.tempsC = msg.temps_c;

    /* 首次连上真机时，自动把网页滑块和 3D 姿态同步为真机当前真实姿态，防止误触滑块造成机械臂跳变！ */
    if (!appState.hasInitialSync && Array.isArray(msg.angles)) {
      appState.hasInitialSync = true;
      appState.commandAngles = [...appState.realAngles];
      refreshCommandUI();
      scene3D.setAngles(appState.realAngles, true);
    }

    /* 若处于“跟随真机示教 (Follow)”模式，用真机 10Hz 角度实时驱动网页 3D 数字孪生与滑块！ */
    if (appState.mode === 'follow') {
      appState.commandAngles = [...appState.realAngles];
      refreshCommandUI();
      scene3D.setAngles(appState.realAngles, false);
    }

    refreshRealFeedbackUI();

    /* 更新顶部整机遥测指标 */
    if (typeof msg.online === 'number') {
      metricOnlineEl.textContent = `${msg.online}/6`;
      metricOnlineEl.className =
        msg.online === 6 ? 'font-semibold text-emerald-400' : 'font-semibold text-amber-400';
    }
    if (typeof msg.voltage_v === 'number') {
      metricVoltageEl.textContent = `${msg.voltage_v.toFixed(2)} V`;
      metricVoltageEl.className =
        msg.voltage_v >= 10.0 ? 'font-semibold text-emerald-400' : 'font-semibold text-red-400';
    }
    if (typeof msg.peak_temp_c === 'number') {
      metricTempEl.textContent = `${msg.peak_temp_c} °C`;
      metricTempEl.className =
        msg.peak_temp_c >= 62 ? 'font-semibold text-red-400' : 'font-semibold text-stone-200';
    }
    if (typeof msg.stall_count === 'number') {
      metricStallEl.textContent = String(msg.stall_count);
      if (msg.stall_count > lastSeenStallCount) {
        metricStallEl.className = 'font-semibold text-amber-400';
      }
      lastSeenStallCount = msg.stall_count;
    }

    if (typeof msg.torque === 'boolean') {
      appState.torqueEnabled = msg.torque;
      torquePillEl.textContent = msg.torque ? '力矩: ON (闭环锁力)' : '力矩: OFF (可手掰示教)';
      torquePillEl.className = msg.torque
        ? 'px-2.5 py-1.5 rounded-lg bg-emerald-950/85 backdrop-blur border border-emerald-800/80 text-[11px] font-mono text-emerald-300'
        : 'px-2.5 py-1.5 rounded-lg bg-amber-950/85 backdrop-blur border border-amber-800/80 text-[11px] font-mono text-amber-300';
    }

    if (typeof msg.estop === 'boolean') {
      appState.estopLatched = msg.estop;
      if (msg.estop) {
        safetyAlertTextEl.textContent =
          '安全保护已锁存：机械臂处于 Freeze Hold 原地锁位悬停状态（防坠落支撑中）。请排查障碍后点击右侧解除急停。';
        safetyBannerEl.classList.remove('hidden');
      } else {
        safetyBannerEl.classList.add('hidden');
      }
    }
  },

  onRtt(rttMs) {
    metricRttEl.textContent = `${rttMs} ms`;
  },

  onThrottleActivity(active) {
    if (!appState.wsConnected) return;
    throttleIndicatorEl.textContent = active ? 'TX 同步下发中...' : '已连接 · 节流 40ms';
    throttleIndicatorEl.className = active
      ? 'text-[11px] font-mono text-amber-400'
      : 'text-[11px] font-mono text-stone-500';
  },
});

btnWsConnect.addEventListener('click', () => {
  if (appState.wsConnected) {
    socketClient.disconnect();
  } else {
    socketClient.connect(wsUrlInput.value);
  }
});

wsUrlInput.addEventListener('keydown', (e) => {
  if (e.key === 'Enter') {
    socketClient.connect(wsUrlInput.value);
  }
});

/* ============================================================================
 * 4. 双模式切换（虚拟控制真机 vs 跟随真机手掰示教）
 * ============================================================================ */
const btnModeControl = document.getElementById('mode-btn-control');
const btnModeFollow = document.getElementById('mode-btn-follow');

function setControlMode(nextMode, autoReleaseTorqueOnFollow = true) {
  appState.mode = nextMode;
  const isControl = nextMode === 'control';

  btnModeControl.className = isControl
    ? 'px-3 py-1.5 rounded-md text-xs font-medium transition cursor-pointer bg-amber-500 text-stone-950'
    : 'px-3 py-1.5 rounded-md text-xs font-medium transition cursor-pointer text-stone-300 hover:text-stone-100';

  btnModeFollow.className = !isControl
    ? 'px-3 py-1.5 rounded-md text-xs font-medium transition cursor-pointer bg-sky-400 text-stone-950'
    : 'px-3 py-1.5 rounded-md text-xs font-medium transition cursor-pointer text-stone-300 hover:text-stone-100';

  jointDomRefs.forEach((ref) => {
    ref.sliderEl.disabled = !isControl;
  });

  if (!isControl && appState.wsConnected) {
    if (autoReleaseTorqueOnFollow) {
      /* 切入示教跟随时自动释放全臂扭矩，方便用户直接手掰机械臂观察 3D 数字孪生实时随动 */
      socketClient.sendTorque(false);
    }
    appState.commandAngles = [...appState.realAngles];
    refreshCommandUI();
    scene3D.setAngles(appState.realAngles, false);
  } else if (isControl && appState.wsConnected) {
    /* 切回网页控制前先将滑块对齐真机当前角，杜绝切换瞬间猛跳 */
    appState.commandAngles = [...appState.realAngles];
    refreshCommandUI();
  }
}

btnModeControl.addEventListener('click', () => setControlMode('control', false));
btnModeFollow.addEventListener('click', () => setControlMode('follow', true));

document.getElementById('btn-sync-sliders-from-real').addEventListener('click', () => {
  appState.commandAngles = [...appState.realAngles];
  refreshCommandUI();
  scene3D.setAngles(appState.commandAngles, false);
});

/* ============================================================================
 * 5. 快捷安全动作按钮（Home / Park折叠卸力 / Freeze急停 / 力矩开关 / 预设工作位）
 * ============================================================================ */
document.getElementById('btn-action-home').addEventListener('click', () => {
  setControlMode('control', false);
  const homePose = jointConfigs.map((jc) => clamp(0, jc.min, jc.max));
  appState.commandAngles = homePose;
  refreshCommandUI();
  scene3D.setAngles(homePose, false);
  socketClient.sendAction('home', appState.moveDurationMs);
});

document.getElementById('btn-action-park').addEventListener('click', () => {
  setControlMode('control', false);
  const parkPose = [
    clamp(0, jointConfigs[0].min, jointConfigs[0].max),
    clamp(3.5, jointConfigs[1].min, jointConfigs[1].max),
    clamp(-4.0, jointConfigs[2].min, jointConfigs[2].max),
    clamp(20.5, jointConfigs[3].min, jointConfigs[3].max),
    clamp(0, jointConfigs[4].min, jointConfigs[4].max),
    clamp(10.0, jointConfigs[5].min, jointConfigs[5].max),
  ];
  appState.commandAngles = parkPose;
  refreshCommandUI();
  scene3D.setAngles(parkPose, false);
  socketClient.sendAction('park', Math.max(1100, appState.moveDurationMs));
});

document.getElementById('btn-action-estop').addEventListener('click', () => {
  appState.playAbortFlag = true;
  socketClient.sendAction('estop');
  if (appState.wsConnected) {
    appState.commandAngles = [...appState.realAngles];
    refreshCommandUI();
    scene3D.setAngles(appState.realAngles, true);
  }
});

document.getElementById('btn-banner-clear-estop').addEventListener('click', () => {
  socketClient.sendAction('clear_estop');
});

document.getElementById('btn-torque-on').addEventListener('click', () => {
  socketClient.sendTorque(true);
});

document.getElementById('btn-torque-off').addEventListener('click', () => {
  socketClient.sendTorque(false);
});

document.getElementById('btn-pose-ready').addEventListener('click', () => {
  setControlMode('control', false);
  const readyPose = [0, 65, -75, -15, 0, 30].map((deg, i) =>
    clamp(deg, jointConfigs[i].min, jointConfigs[i].max)
  );
  appState.commandAngles = readyPose;
  refreshCommandUI();
  scene3D.setAngles(readyPose, false);
  socketClient.sendJointsImmediate(readyPose, appState.moveDurationMs);
});

/* 全局速度倍率与动作耗时滑块 */
const speedSlider = document.getElementById('speed-scale-slider');
const speedLabel = document.getElementById('speed-scale-label');
speedSlider.addEventListener('input', () => {
  appState.speedScale = parseInt(speedSlider.value, 10);
  speedLabel.textContent = `${appState.speedScale}%`;
});
speedSlider.addEventListener('change', () => {
  socketClient.sendSpeedScale(appState.speedScale);
});

const durSlider = document.getElementById('move-duration-slider');
const durLabel = document.getElementById('move-duration-label');
durSlider.addEventListener('input', () => {
  appState.moveDurationMs = parseInt(durSlider.value, 10);
  durLabel.textContent = `${appState.moveDurationMs} ms`;
});

/* ============================================================================
 * 6. 视口工具栏：相机复位、关节轴环开关、本地 URDF/STL 导入与模型零位校准弹窗
 * ============================================================================ */
document.getElementById('btn-reset-camera').addEventListener('click', () => {
  scene3D.resetCamera();
});

const btnToggleAxes = document.getElementById('btn-toggle-axes');
btnToggleAxes.addEventListener('click', () => {
  const visible = scene3D.toggleJointRings();
  btnToggleAxes.textContent = `关节轴环: ${visible ? '开' : '关'}`;
});

document.getElementById('urdf-folder-input').addEventListener('change', async (ev) => {
  const res = await scene3D.loadLocalURDFFolder(ev.target.files);
  if (!res.ok) {
    alert(res.reason);
  }
});

/* 模型运动学零位与极性校准弹窗 */
const kinModal = document.getElementById('kinematics-modal');
const kinRowsEl = document.getElementById('kinematics-calib-rows');

function openKinematicsModal() {
  const map = loadKinematicsMap();
  kinRowsEl.innerHTML = '';
  map.forEach((item, idx) => {
    const row = document.createElement('div');
    row.className = 'flex items-center justify-between gap-2 bg-stone-950/70 border border-stone-800 rounded-lg px-3 py-2';
    row.innerHTML = `
      <span class="text-stone-200">${item.label}</span>
      <div class="flex items-center gap-3">
        <label class="flex items-center gap-1 text-stone-400">
          方向
          <select data-kin-sign="${idx}" class="bg-stone-800 border border-stone-700 rounded px-1.5 py-0.5 text-stone-100">
            <option value="1" ${item.sign === 1 ? 'selected' : ''}>+1 正向</option>
            <option value="-1" ${item.sign === -1 ? 'selected' : ''}>-1 反向</option>
          </select>
        </label>
        <label class="flex items-center gap-1 text-stone-400">
          视觉偏置(°)
          <input
            type="number"
            step="1"
            value="${item.offsetDeg}"
            data-kin-offset="${idx}"
            class="w-16 bg-stone-800 border border-stone-700 rounded px-1.5 py-0.5 text-stone-100 text-right"
          />
        </label>
      </div>
    `;
    kinRowsEl.appendChild(row);
  });
  kinModal.classList.remove('hidden');
}

document.getElementById('btn-open-kinematics-modal').addEventListener('click', openKinematicsModal);
document.getElementById('btn-close-kinematics-modal').addEventListener('click', () => {
  kinModal.classList.add('hidden');
});

document.getElementById('btn-reset-kinematics-defaults').addEventListener('click', () => {
  scene3D.updateKinematicsMap(structuredClone(DEFAULT_KINEMATICS_MAP));
  openKinematicsModal();
});

document.getElementById('btn-save-kinematics-modal').addEventListener('click', () => {
  const updated = structuredClone(DEFAULT_KINEMATICS_MAP);
  kinRowsEl.querySelectorAll('select[data-kin-sign]').forEach((sel) => {
    const i = parseInt(sel.getAttribute('data-kin-sign'), 10);
    updated[i].sign = parseInt(sel.value, 10) === -1 ? -1 : 1;
  });
  kinRowsEl.querySelectorAll('input[data-kin-offset]').forEach((inp) => {
    const i = parseInt(inp.getAttribute('data-kin-offset'), 10);
    updated[i].offsetDeg = parseFloat(inp.value) || 0;
  });
  scene3D.updateKinematicsMap(updated);
  kinModal.classList.add('hidden');
});

/* ============================================================================
 * 7. 数字孪生示教关键帧录制与自动轨迹回放
 * ============================================================================ */
const keyframesListEl = document.getElementById('keyframes-list');
const keyframeBadgeEl = document.getElementById('keyframe-count-badge');
const btnPlayKeyframes = document.getElementById('btn-play-keyframes');

function renderKeyframesList() {
  keyframeBadgeEl.textContent = `${appState.keyframes.length} 帧`;
  if (appState.keyframes.length === 0) {
    keyframesListEl.innerHTML = `
      <p class="text-stone-500 py-1 font-sans">
        提示：可切换到「跟随真机示教」手掰机械臂（或用滑块摆姿），点击「+ 记录当前姿态帧」采集动作序列并一键回放。
      </p>`;
    return;
  }

  keyframesListEl.innerHTML = '';
  appState.keyframes.forEach((kf, idx) => {
    const item = document.createElement('div');
    item.className =
      'flex items-center justify-between gap-2 px-2.5 py-1.5 rounded bg-stone-950/70 border border-stone-800/90 hover:border-stone-700';
    const poseStr = kf.angles.map((a) => a.toFixed(0)).join(', ');
    item.innerHTML = `
      <span class="truncate">#${idx + 1} [${poseStr}] · ${kf.durationMs}ms</span>
      <div class="flex items-center gap-1.5 shrink-0">
        <button type="button" data-kf-goto="${idx}" class="text-amber-400 hover:text-amber-300 cursor-pointer">执行</button>
        <button type="button" data-kf-del="${idx}" class="text-stone-500 hover:text-red-400 cursor-pointer">删</button>
      </div>
    `;
    keyframesListEl.appendChild(item);
  });

  keyframesListEl.querySelectorAll('button[data-kf-goto]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = parseInt(btn.getAttribute('data-kf-goto'), 10);
      const kf = appState.keyframes[idx];
      if (!kf) return;
      setControlMode('control', false);
      appState.commandAngles = [...kf.angles];
      refreshCommandUI();
      scene3D.setAngles(kf.angles, false);
      socketClient.sendJointsImmediate(kf.angles, kf.durationMs);
    });
  });

  keyframesListEl.querySelectorAll('button[data-kf-del]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = parseInt(btn.getAttribute('data-kf-del'), 10);
      appState.keyframes.splice(idx, 1);
      renderKeyframesList();
    });
  });
}

document.getElementById('btn-add-keyframe').addEventListener('click', () => {
  const sourceAngles =
    appState.mode === 'follow' && appState.wsConnected
      ? [...appState.realAngles]
      : [...appState.commandAngles];
  appState.keyframes.push({
    angles: sourceAngles.map((v) => Math.round(v * 10) / 10),
    durationMs: appState.moveDurationMs,
  });
  renderKeyframesList();
});

document.getElementById('btn-clear-keyframes').addEventListener('click', () => {
  appState.playAbortFlag = true;
  appState.keyframes = [];
  renderKeyframesList();
});

btnPlayKeyframes.addEventListener('click', async () => {
  if (appState.isPlayingTrajectory) {
    appState.playAbortFlag = true;
    return;
  }
  if (appState.keyframes.length === 0) return;

  setControlMode('control', false);
  appState.isPlayingTrajectory = true;
  appState.playAbortFlag = false;
  btnPlayKeyframes.textContent = '停止回放';

  for (let i = 0; i < appState.keyframes.length; i++) {
    if (appState.playAbortFlag) break;
    const kf = appState.keyframes[i];
    appState.commandAngles = [...kf.angles];
    refreshCommandUI();
    scene3D.setAngles(kf.angles, false);
    socketClient.sendJointsImmediate(kf.angles, kf.durationMs);
    await new Promise((r) => setTimeout(r, kf.durationMs + 120));
  }

  appState.isPlayingTrajectory = false;
  btnPlayKeyframes.textContent = '回放轨迹';
});

/* 启动挂载 */
buildJointCards();
refreshCommandUI();
renderKeyframesList();
scene3D.setAngles(appState.commandAngles, true);
