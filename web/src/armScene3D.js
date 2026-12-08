/**
 * @file armScene3D.js
 * @brief SO-101 六轴机械臂 Three.js 3D 数字孪生渲染引擎（URDF + STL 加载器 & 高精度程序化 6 轴兜底模型双引擎）
 *
 * 【真机折叠零位运动学 1:1 对齐说明】
 * 你的 SO-101 真机已完成 NVS 零点标定，采用“紧凑折叠收纳姿态”作为 0° 基准：
 * - J1_Base       (ID=1): [-111.5°, +117.5°], 0° 正前，绕竖直 Y 轴水平旋转
 * - J2_Shoulder   (ID=2): [  +3.5°, +207.0°], +3.5° 大臂向后折叠卧倒，+65°~+95° 抬臂竖立前探，+180° 大幅前俯
 * - J3_Elbow      (ID=3): [-162.0°,   -4.0°], -4.0° 小臂贴合大臂完全折叠，-70°~-100° 向前展开小臂
 * - J4_WristPitch (ID=4): [-176.5°,  +20.5°], 0° 腕部折叠顺延，负向抬起/展开手腕俯仰
 * - J5_WristRoll  (ID=5): [ -90.0°,  +90.0°], 0° 夹爪水平端平，绕末端纵轴滚转
 * - J6_Gripper    (ID=6): [  -3.0°, +121.0°], 0° 双指闭合夹紧，+121° 完全张开
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import URDFLoader from 'urdf-loader';

const KINEMATICS_STORAGE_KEY = 'so101_kinematics_calib_v1';

/**
 * 出厂默认视觉零位偏置与极性：使真机在折叠 0° (`[0, 3.5, -4, 0, 0, 0]`) 时，3D 模型呈现真实紧凑后仰折叠态；
 * 在工作展开位 (`[0, 65, -75, -15, 0, 30]`) 时，大臂抬起、小臂前伸、夹爪微张！
 */
export const DEFAULT_KINEMATICS_MAP = [
  { id: 1, label: 'J1 底座旋转', sign: 1, offsetDeg: 0 },
  { id: 2, label: 'J2 肩部大臂', sign: 1, offsetDeg: 0 },
  { id: 3, label: 'J3 肘部小臂', sign: 1, offsetDeg: 0 },
  { id: 4, label: 'J4 腕部俯仰', sign: 1, offsetDeg: 0 },
  { id: 5, label: 'J5 腕部滚转', sign: 1, offsetDeg: 0 },
  { id: 6, label: 'J6 末端夹爪', sign: 1, offsetDeg: 0 },
];

export function loadKinematicsMap() {
  try {
    const raw = localStorage.getItem(KINEMATICS_STORAGE_KEY);
    if (!raw) return structuredClone(DEFAULT_KINEMATICS_MAP);
    const parsed = JSON.parse(raw);
    if (Array.isArray(parsed) && parsed.length === 6) {
      return parsed.map((item, idx) => ({
        id: idx + 1,
        label: DEFAULT_KINEMATICS_MAP[idx].label,
        sign: item.sign === -1 ? -1 : 1,
        offsetDeg: Number.isFinite(Number(item.offsetDeg)) ? Number(item.offsetDeg) : 0,
      }));
    }
  } catch {
    /* fallback */
  }
  return structuredClone(DEFAULT_KINEMATICS_MAP);
}

export function saveKinematicsMap(mapArr) {
  localStorage.setItem(KINEMATICS_STORAGE_KEY, JSON.stringify(mapArr));
}

export class ArmScene3D {
  /**
   * @param {HTMLElement} container 3D 画布挂载容器
   * @param {Object} callbacks
   * @param {(sourceName: string, isUrdf: boolean) => void} [callbacks.onModelSourceChange]
   * @param {(tcpMm: {x: number, y: number, z: number}) => void} [callbacks.onTcpUpdate]
   */
  constructor(container, callbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;

    this.kinematicsMap = loadKinematicsMap();
    this.showJointRings = true;
    this.isUrdfActive = false;

    /* 当前平滑插值显示角度 & 目标显示角度 (60fps 丝滑插值吸收 10Hz 网络包间隔) */
    this.displayAngles = [0, 3.5, -4.0, 0, 0, 0];
    this.desiredAngles = [0, 3.5, -4.0, 0, 0, 0];

    this.proceduralNodes = null;
    this.urdfRobot = null;
    this.urdfJointNames = [];
    this.jointRingMeshes = [];

    this._initThree();
    this._buildEnvironment();
    this._buildProceduralSO101();
    this._tryAutoLoadPublicURDF();
    this._bindResize();

    this._lastFrameTs = performance.now();
    this._animate = this._animate.bind(this);
    requestAnimationFrame(this._animate);
  }

  _initThree() {
    const w = this.container.clientWidth || 800;
    const h = this.container.clientHeight || 560;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0c0a09);
    this.scene.fog = new THREE.FogExp2(0x0c0a09, 0.42);

    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.01, 20);
    this.defaultCamPos = new THREE.Vector3(0.46, 0.36, 0.52);
    this.defaultCamTarget = new THREE.Vector3(0.02, 0.14, 0.0);
    this.camera.position.copy(this.defaultCamPos);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(w, h);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.12;

    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.copy(this.defaultCamTarget);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.minDistance = 0.2;
    this.controls.maxDistance = 2.2;
    this.controls.maxPolarAngle = Math.PI * 0.52;
    this.controls.update();
  }

  _buildEnvironment() {
    /* 柔和环境半球光 + 主投影方向光 + 冷色调边缘轮廓补光 */
    const hemi = new THREE.HemisphereLight(0xf5f5f4, 0x1c1917, 0.85);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xfff7ed, 2.1);
    keyLight.position.set(0.65, 1.1, 0.55);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 0.1;
    keyLight.shadow.camera.far = 3.0;
    const d = 0.55;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.bias = -0.0005;
    this.scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.65);
    rimLight.position.set(-0.7, 0.5, -0.65);
    this.scene.add(rimLight);

    /* 工作台阴影承接底面与双层精密刻度网格 (1 格 = 5cm) */
    const floorGeo = new THREE.CircleGeometry(1.4, 64);
    const floorMat = new THREE.MeshStandardMaterial({
      color: 0x141210,
      roughness: 0.92,
      metalness: 0.08,
    });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -0.001;
    floor.receiveShadow = true;
    this.scene.add(floor);

    const grid = new THREE.GridHelper(1.2, 24, 0x44403c, 0x23201e);
    grid.position.y = 0.0;
    this.scene.add(grid);

    /* 世界基准小坐标轴 (X=前/红, Y=上/绿, Z=右/蓝) */
    const axes = new THREE.AxesHelper(0.075);
    axes.position.set(-0.25, 0.002, -0.25);
    this.scene.add(axes);

    this.robotRoot = new THREE.Group();
    this.scene.add(this.robotRoot);
  }

  /**
   * 构建高辨识度、真实还原 SO-101 比例与 STS3215 舵机造型的程序化 6 轴机械臂模型（零外部文件立即可跑！）
   * 尺寸单位：米 (m)
   * - 底座高度 ~56mm，大臂长 116mm，小臂长 108mm，腕部连杆 58mm，双指平行夹爪 66mm
   */
  _buildProceduralSO101() {
    this._clearCurrentRobot();
    this.jointRingMeshes = [];

    /* SO-101 经典暖白/橙黑撞色 3D 打印件 + 飞特黑色铝合金舵机材质 */
    const matShellCream = new THREE.MeshStandardMaterial({
      color: 0xe7e5e4,
      roughness: 0.42,
      metalness: 0.12,
    });
    const matShellAmber = new THREE.MeshStandardMaterial({
      color: 0xf59e0b,
      roughness: 0.36,
      metalness: 0.18,
    });
    const matServoBlack = new THREE.MeshStandardMaterial({
      color: 0x1f1e1d,
      roughness: 0.48,
      metalness: 0.42,
    });
    const matAlloyDark = new THREE.MeshStandardMaterial({
      color: 0x3f3c39,
      roughness: 0.32,
      metalness: 0.72,
    });
    const matRubberPad = new THREE.MeshStandardMaterial({
      color: 0x0ea5e9,
      roughness: 0.6,
      metalness: 0.1,
    });

    const enableShadow = (obj) => {
      obj.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
        }
      });
    };

    const makeServoBlock = (w = 0.045, h = 0.025, d = 0.034) => {
      const grp = new THREE.Group();
      const body = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), matServoBlack);
      const horn = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, d + 0.004, 20), matAlloyDark);
      horn.rotation.x = Math.PI / 2;
      grp.add(body, horn);
      return grp;
    };

    const makeAxisRing = (radius, axis = 'z', colorHex = 0xf59e0b) => {
      const geo = new THREE.TorusGeometry(radius, 0.0018, 10, 40);
      const mat = new THREE.MeshBasicMaterial({ color: colorHex, transparent: true, opacity: 0.78 });
      const ring = new THREE.Mesh(geo, mat);
      if (axis === 'y') ring.rotation.x = Math.PI / 2;
      if (axis === 'x') ring.rotation.y = Math.PI / 2;
      ring.visible = this.showJointRings;
      this.jointRingMeshes.push(ring);
      return ring;
    };

    const root = new THREE.Group();

    /* 0. 桌面吸盘固定底座 */
    const basePlate = new THREE.Mesh(new THREE.CylinderGeometry(0.056, 0.064, 0.014, 36), matServoBlack);
    basePlate.position.y = 0.007;
    const baseClamp = new THREE.Mesh(new THREE.BoxGeometry(0.085, 0.012, 0.052), matServoBlack);
    baseClamp.position.set(-0.02, 0.006, 0);
    const baseTower = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.046, 0.036, 32), matShellCream);
    baseTower.position.y = 0.032;
    /* 正前方指示鼻翼 (+X 方向为机械臂正前方) */
    const frontMarker = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.004, 0.014), matShellAmber);
    frontMarker.position.set(0.052, 0.014, 0);
    root.add(basePlate, baseClamp, baseTower, frontMarker);

    /* 1. J1_Base: 底座水平旋转关节 (绕 +Y 轴) */
    const j1Pivot = new THREE.Group();
    j1Pivot.position.set(0, 0.052, 0);
    root.add(j1Pivot);

    const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.036, 0.038, 0.014, 32), matShellAmber);
    turret.position.y = 0.007;
    const shoulderForkL = new THREE.Mesh(new THREE.BoxGeometry(0.034, 0.038, 0.008), matShellCream);
    shoulderForkL.position.set(0, 0.026, 0.022);
    const shoulderForkR = shoulderForkL.clone();
    shoulderForkR.position.z = -0.022;
    const j1Ring = makeAxisRing(0.045, 'y', 0xf59e0b);
    j1Ring.position.y = 0.002;
    j1Pivot.add(turret, shoulderForkL, shoulderForkR, j1Ring);

    /* 2. J2_Shoulder: 肩部大臂俯仰关节 (绕 Z 轴)
     * 运动学定义：当真机 J2 = 0° (+3.5°) 时，大臂向后折叠卧倒 (-X 侧低角度)；
     * 当 J2 增大至 +90° 时大臂竖直指天 (+Y)；当 J2 > +90° 时大臂向前俯探 (+X)！
     */
    const j2Pivot = new THREE.Group();
    j2Pivot.position.set(0, 0.034, 0);
    j1Pivot.add(j2Pivot);

    const j2Servo = makeServoBlock(0.042, 0.026, 0.034);
    const j2Ring = makeAxisRing(0.026, 'z', 0xf59e0b);
    j2Pivot.add(j2Servo, j2Ring);

    /* 大臂连杆容器：沿局部 -X 方向延伸 L2 = 0.116m，因此 J2=0° 时指向后方 (-X) 收纳，J2=+90°(顺时针绕 -Z) 时竖直向上 (+Y) */
    const upperArmLen = 0.116;
    const upperBeamA = new THREE.Mesh(new THREE.BoxGeometry(upperArmLen, 0.022, 0.007), matShellCream);
    upperBeamA.position.set(-upperArmLen / 2, 0.008, 0.021);
    const upperBeamB = upperBeamA.clone();
    upperBeamB.position.z = -0.021;
    const upperSpine = new THREE.Mesh(new THREE.BoxGeometry(upperArmLen * 0.72, 0.01, 0.034), matShellAmber);
    upperSpine.position.set(-upperArmLen * 0.48, 0.015, 0);
    j2Pivot.add(upperBeamA, upperBeamB, upperSpine);

    /* 3. J3_Elbow: 肘部小臂屈伸关节 (位于大臂末端 (-upperArmLen, 0.008, 0))
     * 运动学定义：当真机 J3 = 0° (-4°) 时，小臂回折贴合在大臂上方 (+X 方向指回底座，完全折叠收纳！)；
     * 当真机 J3 向负方向走到 -90° / -150° 时，小臂向外展开伸直！
     */
    const j3Pivot = new THREE.Group();
    j3Pivot.position.set(-upperArmLen, 0.008, 0);
    j2Pivot.add(j3Pivot);

    const j3Servo = makeServoBlock(0.038, 0.024, 0.032);
    const j3Ring = makeAxisRing(0.023, 'z', 0x38bdf8);
    j3Pivot.add(j3Servo, j3Ring);

    /* 小臂连杆：在 J3 局部坐标系中沿 +X 方向延伸 L3 = 0.108m (折叠 0° 时正好贴合大臂指回肩部！) */
    const forearmLen = 0.108;
    const foreBeamA = new THREE.Mesh(new THREE.BoxGeometry(forearmLen, 0.018, 0.006), matShellCream);
    foreBeamA.position.set(forearmLen / 2, 0.014, 0.018);
    const foreBeamB = foreBeamA.clone();
    foreBeamB.position.z = -0.018;
    const foreBridge = new THREE.Mesh(new THREE.BoxGeometry(forearmLen * 0.65, 0.008, 0.03), matServoBlack);
    foreBridge.position.set(forearmLen * 0.5, 0.02, 0);
    j3Pivot.add(foreBeamA, foreBeamB, foreBridge);

    /* 4. J4_WristPitch: 腕部俯仰关节 (位于小臂末端 (+forearmLen, 0.014, 0)) */
    const j4Pivot = new THREE.Group();
    j4Pivot.position.set(forearmLen, 0.014, 0);
    j3Pivot.add(j4Pivot);

    const j4Servo = makeServoBlock(0.034, 0.022, 0.028);
    const j4Ring = makeAxisRing(0.02, 'z', 0xf59e0b);
    const wristBracket = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.024, 0.03), matShellAmber);
    wristBracket.position.set(0.024, 0, 0);
    j4Pivot.add(j4Servo, j4Ring, wristBracket);

    /* 5. J5_WristRoll: 腕部滚转关节 (绕局部 +X 轴旋转) */
    const j5Pivot = new THREE.Group();
    j5Pivot.position.set(0.048, 0, 0);
    j4Pivot.add(j5Pivot);

    const rollFlange = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.019, 0.014, 24), matAlloyDark);
    rollFlange.rotation.z = Math.PI / 2;
    const j5Ring = makeAxisRing(0.021, 'x', 0x34d399);
    const gripperBase = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.026, 0.048), matServoBlack);
    gripperBase.position.set(0.018, 0, 0);
    j5Pivot.add(rollFlange, j5Ring, gripperBase);

    /* 6. J6_Gripper: 双指平行联动夹爪 (0° = 双指闭合贴紧, +121° = 双指张开至最大 68mm 开距) */
    const jawLeft = new THREE.Group();
    const jawRight = new THREE.Group();
    jawLeft.position.set(0.032, 0, 0.005);
    jawRight.position.set(0.032, 0, -0.005);

    const makeFinger = (sideSign) => {
      const g = new THREE.Group();
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.014, 0.006), matShellCream);
      arm.position.set(0.023, 0, sideSign * 0.003);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.016, 0.003), matRubberPad);
      pad.position.set(0.034, 0, -sideSign * 0.001);
      g.add(arm, pad);
      return g;
    };
    jawLeft.add(makeFinger(1));
    jawRight.add(makeFinger(-1));
    j5Pivot.add(jawLeft, jawRight);

    /* 末端 TCP 坐标追踪点 (位于双指夹持中心) */
    const tcpAnchor = new THREE.Object3D();
    tcpAnchor.position.set(0.066, 0, 0);
    j5Pivot.add(tcpAnchor);

    enableShadow(root);
    this.robotRoot.add(root);

    this.proceduralNodes = {
      root,
      j1Pivot,
      j2Pivot,
      j3Pivot,
      j4Pivot,
      j5Pivot,
      jawLeft,
      jawRight,
      tcpAnchor,
    };
    this.isUrdfActive = false;
    this.callbacks.onModelSourceChange?.('程序化 SO-101 几何体', false);
    this._applyJointAnglesToModel(this.displayAngles);
  }

  /**
   * 尝试自动探测并加载 `/models/so101.urdf`（若用户未放入文件则静默保持程序化模型，不抛红字错误）
   */
  async _tryAutoLoadPublicURDF() {
    try {
      const resp = await fetch('/models/so101.urdf', { method: 'GET' });
      if (!resp.ok) return;
      const text = await resp.text();
      /* Vite 开发服务器对不存在路径会 fallback 返回 index.html，需校验 XML 根节点确实是 <robot */
      if (!text.includes('<robot')) return;
      this._parseAndMountURDFText(text, '/models/');
    } catch {
      /* 本地未放入 URDF，保持程序化 6 轴模型即可 */
    }
  }

  /**
   * 支持用户在网页右上角直接选择本地电脑上的 URDF + STL 文件夹一键渲染！
   * @param {FileList} fileList
   */
  async loadLocalURDFFolder(fileList) {
    if (!fileList || fileList.length === 0) return { ok: false, reason: '未选择文件' };
    const files = Array.from(fileList);
    const urdfFile = files.find((f) => f.name.toLowerCase().endsWith('.urdf'));
    if (!urdfFile) {
      return { ok: false, reason: '所选文件夹中未找到 .urdf 文件' };
    }

    /* 建立文件名 -> Blob URL 映射表，兼容任意相对 mesh 路径 */
    const blobMap = new Map();
    for (const f of files) {
      if (/\.(stl|dae|obj)$/i.test(f.name)) {
        blobMap.set(f.name.toLowerCase(), URL.createObjectURL(f));
      }
    }

    const urdfText = await urdfFile.text();
    this._parseAndMountURDFText(urdfText, '', blobMap, urdfFile.name);
    return { ok: true, name: urdfFile.name };
  }

  _parseAndMountURDFText(urdfText, basePath = '/models/', localBlobMap = null, customLabel = 'so101.urdf') {
    const loader = new URDFLoader();
    loader.workingPath = basePath;

    loader.loadMeshCb = (path, manager, onComplete) => {
      let resolvedUrl = path;
      if (localBlobMap) {
        const baseName = path.split('/').pop().toLowerCase();
        if (localBlobMap.has(baseName)) {
          resolvedUrl = localBlobMap.get(baseName);
        }
      }
      const stlLoader = new STLLoader(manager);
      stlLoader.load(
        resolvedUrl,
        (geom) => {
          geom.computeVertexNormals();
          const mesh = new THREE.Mesh(
            geom,
            new THREE.MeshStandardMaterial({
              color: 0xe7e5e4,
              roughness: 0.42,
              metalness: 0.15,
            })
          );
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          onComplete(mesh);
        },
        undefined,
        () => {
          /* 单个 STL 缺失时用小占位几何体容错，防止整臂加载中断 */
          const fallback = new THREE.Mesh(
            new THREE.BoxGeometry(0.03, 0.03, 0.03),
            new THREE.MeshStandardMaterial({ color: 0xf59e0b })
          );
          onComplete(fallback);
        }
      );
    };

    try {
      const robot = loader.parse(urdfText);
      /* URDF 标准为 Z-up，Three.js 为 Y-up，旋转 -90° 对齐地面 */
      robot.rotation.x = -Math.PI / 2;

      this._clearCurrentRobot();
      this.urdfRobot = robot;
      this.robotRoot.add(robot);

      /* 按顺序提取全部可动关节 (revolute / continuous / prismatic) */
      this.urdfJointNames = Object.keys(robot.joints).filter(
        (k) => robot.joints[k].jointType !== 'fixed'
      );
      this.isUrdfActive = true;
      this.callbacks.onModelSourceChange?.(`URDF 网格 (${customLabel})`, true);
      this._applyJointAnglesToModel(this.displayAngles);
    } catch (err) {
      console.warn('URDF 解析失败，自动回退至程序化 SO-101 几何模型:', err);
      this._buildProceduralSO101();
    }
  }

  _clearCurrentRobot() {
    while (this.robotRoot.children.length > 0) {
      const child = this.robotRoot.children[0];
      this.robotRoot.remove(child);
    }
    this.proceduralNodes = null;
    this.urdfRobot = null;
    this.urdfJointNames = [];
  }

  /**
   * 更新目标显示角度数组（由滑块拖动或 10Hz 真机 WebSocket 状态调用）
   * @param {number[]} angles6 长度为 6 的关节角 (度)
   * @param {boolean} [instant=false] true=立即跳变到位(滑块本地拖动)，false=60fps 平滑插值(10Hz 真机跟随)
   */
  setAngles(angles6, instant = false) {
    if (!Array.isArray(angles6) || angles6.length < 6) return;
    for (let i = 0; i < 6; i++) {
      const v = Number(angles6[i]);
      if (Number.isFinite(v)) {
        this.desiredAngles[i] = v;
        if (instant) {
          this.displayAngles[i] = v;
        }
      }
    }
    if (instant) {
      this._applyJointAnglesToModel(this.displayAngles);
    }
  }

  updateKinematicsMap(newMap) {
    this.kinematicsMap = newMap;
    saveKinematicsMap(newMap);
    this._applyJointAnglesToModel(this.displayAngles);
  }

  resetCamera() {
    this.camera.position.copy(this.defaultCamPos);
    this.controls.target.copy(this.defaultCamTarget);
    this.controls.update();
  }

  toggleJointRings() {
    this.showJointRings = !this.showJointRings;
    for (const r of this.jointRingMeshes) {
      r.visible = this.showJointRings;
    }
    return this.showJointRings;
  }

  _mappedDeg(idx, rawDeg) {
    const cfg = this.kinematicsMap[idx] || { sign: 1, offsetDeg: 0 };
    return cfg.sign * rawDeg + cfg.offsetDeg;
  }

  _applyJointAnglesToModel(anglesDeg) {
    const d2r = THREE.MathUtils.degToRad;
    const m0 = this._mappedDeg(0, anglesDeg[0]);
    const m1 = this._mappedDeg(1, anglesDeg[1]);
    const m2 = this._mappedDeg(2, anglesDeg[2]);
    const m3 = this._mappedDeg(3, anglesDeg[3]);
    const m4 = this._mappedDeg(4, anglesDeg[4]);
    const m5 = this._mappedDeg(5, anglesDeg[5]);

    if (this.isUrdfActive && this.urdfRobot) {
      const names = this.urdfJointNames;
      const vals = [m0, m1, m2, m3, m4, m5];
      for (let i = 0; i < Math.min(6, names.length); i++) {
        this.urdfRobot.setJointValue(names[i], d2r(vals[i]));
      }
    } else if (this.proceduralNodes) {
      const n = this.proceduralNodes;
      /*
       * 程序化模型与真机折叠零位几何映射：
       * - J1: 绕竖直 Y 轴水平旋转
       * - J2: +3.5° 时大臂向后低卧 (+16° 仰角避碰底盘)，+90° 竖直向上，+150° 大幅向前伸展
       * - J3: -4° 时小臂与大臂夹角紧凑折叠贴合 (-12° 微倾角避碰)，当 J3 走向 -90° / -150° 时小臂向上向前展开！
       * - J4: 腕部俯仰随动
       * - J5: 绕腕部纵轴 X 滚转
       * - J6: 0° 闭合，121° 张开双指平行滑动 (5mm ~ 34mm 半开距)
       */
      n.j1Pivot.rotation.y = d2r(-m0);
      n.j2Pivot.rotation.z = -d2r(m1 + 12.0);
      n.j3Pivot.rotation.z = d2r(-m2 + 10.0);
      n.j4Pivot.rotation.z = d2r(-m3 - 12.0);
      n.j5Pivot.rotation.x = d2r(m4);

      const gripRatio = THREE.MathUtils.clamp(m5 / 121.0, 0, 1);
      const halfSpread = 0.003 + gripRatio * 0.028;
      n.jawLeft.position.z = halfSpread;
      n.jawRight.position.z = -halfSpread;

      /* 计算实时世界末端 TCP 坐标 (换算为毫米显示，X=前, Y=左/右, Z=高度) */
      n.root.updateMatrixWorld(true);
      const wp = new THREE.Vector3();
      n.tcpAnchor.getWorldPosition(wp);
      this.callbacks.onTcpUpdate?.({
        x: Math.round(wp.x * 1000),
        y: Math.round(-wp.z * 1000),
        z: Math.round(wp.y * 1000),
      });
    }
  }

  _bindResize() {
    const onResize = () => {
      if (!this.container) return;
      const w = this.container.clientWidth || 800;
      const h = this.container.clientHeight || 560;
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h);
    };
    this._resizeObserver = new ResizeObserver(onResize);
    this._resizeObserver.observe(this.container);
    window.addEventListener('resize', onResize);
  }

  _animate(nowTs) {
    requestAnimationFrame(this._animate);
    const dt = Math.min(0.08, (nowTs - this._lastFrameTs) / 1000);
    this._lastFrameTs = nowTs;

    /* 指数阻尼平滑插值 (10Hz 真机回传在 60fps 画面中零卡顿过渡) */
    const alpha = 1 - Math.exp(-18 * dt);
    let dirty = false;
    for (let i = 0; i < 6; i++) {
      const diff = this.desiredAngles[i] - this.displayAngles[i];
      if (Math.abs(diff) > 0.01) {
        this.displayAngles[i] += diff * alpha;
        dirty = true;
      } else if (diff !== 0) {
        this.displayAngles[i] = this.desiredAngles[i];
        dirty = true;
      }
    }
    if (dirty) {
      this._applyJointAnglesToModel(this.displayAngles);
    }

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
