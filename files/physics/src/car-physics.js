/**
 * car-physics.js — 真实汽车驾驶物理（6DOF 刚体 + 四轮独立悬挂）
 *
 * 特性：
 * - 发动机转速/扭矩曲线/功率，怠速/红线，自动挡+手动挡，FWD/RWD/AWD。
 * - 四轮独立弹簧-阻尼悬挂（内部 240Hz 细分积分保证稳定）。
 * - 轮胎：Pacejka 简化纵向滑移 + 侧偏角模型，摩擦椭圆组合，抓地力与侧向滑移。
 * - ABS（单轮滑移率调制）、TCS（驱动轮打滑减扭）、ESP（偏航率差动制动）。
 * - 手刹锁后轮（漂移），驻车防溜车，坡道起步。
 * - 空气阻力、滚动阻力、下压力；重心转移由载荷转移模型 + 悬挂几何自然产生。
 * - 转向角随速度衰减（低速灵巧、高速稳定）。
 * - 碰撞反馈：位置推离 + 冲量 + 摩擦（由 CollisionSystem 执行，含 CCD）。
 *
 * 单位：米/千克/秒，Y 轴向上，+Z 车头，+X 右。
 */
import { RigidBodyBase } from './physics-world.js';
import { Vec3, Quat, clamp, lerp, smoothstep, integrateQuat, DEG2RAD } from './math-utils.js';
import { Layers } from './collision-system.js';

const TMP = {
  down: new Vec3(), up: new Vec3(), fwd: new Vec3(), right: new Vec3(),
  anchor: new Vec3(), wheelPos: new Vec3(), contact: new Vec3(), rayStart: new Vec3(),
  rel: new Vec3(), force: new Vec3(), torque: new Vec3(),
  localVel: new Vec3(), angVel: new Vec3(), w: new Vec3(),
};

let nextWheelId = 1;

/** 默认发动机扭矩曲线插值表（rpm, N·m） */
function makeTorqueCurve(points) {
  const sorted = [...points].sort((a, b) => a[0] - b[0]);
  return {
    points: sorted,
    /** @returns {number} 扭矩 N·m */
    at(rpm) {
      const p = sorted;
      if (rpm <= p[0][0]) return p[0][1];
      if (rpm >= p[p.length - 1][0]) return p[p.length - 1][1];
      for (let i = 0; i < p.length - 1; i++) {
        if (rpm >= p[i][0] && rpm <= p[i + 1][0]) {
          const t = (rpm - p[i][0]) / (p[i + 1][0] - p[i][0]);
          return lerp(p[i][1], p[i + 1][1], t);
        }
      }
      return 0;
    },
  };
}

/** Pacejka 风格纵向摩擦系数 μ(slipRatio) */
function muLongitudinal(s) {
  const B = 11, C = 1.75, D = 1.05;
  return D * Math.sin(C * Math.atan(B * s));
}
/** 侧向摩擦系数 μ(slipAngle rad) */
function muLateral(a) {
  const B = 6.5, C = 1.35, D = 1.0;
  return D * Math.sin(C * Math.atan(B * a));
}

const DEFAULT_CONFIG = {
  mass: 1500,                       // kg
  inertiaYaw: 2400,                 // kg·m²（绕 Y）
  inertiaPitch: 1800,
  inertiaRoll: 900,
  wheelbase: 2.75,                  // m
  trackFront: 1.6, trackRear: 1.6,  // m
  wheelRadius: 0.34,                // m
  wheelInertia: 1.8,                // kg·m²
  cgHeight: 0.55,                   // 重心高度（高于地面）
  cgToFront: 0.48,                  // 重心到前轴距离比例（<0.5 → 偏后）
  drive: 'awd',                     // 'fwd' | 'rwd' | 'awd'
  torqueSplit: 0.5,                 // AWD 前轴扭矩比例
  engine: {
    idleRpm: 850, redlineRpm: 7000, revLimitRpm: 7200,
    inertia: 0.25,                  // kg·m²（折算到飞轮）
    torqueCurve: [[850, 150], [1500, 210], [2500, 290], [3500, 335], [4500, 330], [5500, 300], [6500, 245], [7000, 190]],
  },
  gearbox: {
    automatic: true,
    ratios: [3.4, 2.1, 1.5, 1.15, 0.9, 0.72], // 1..N 挡
    reverseRatio: 3.2,
    finalDrive: 3.9,
    efficiency: 0.85,
    shiftTime: 0.18,               // 换挡扭矩中断时长 s
    upshiftRpm: 6300, downshiftRpm: 2600,
  },
  suspension: {
    springK: 38000,                 // N/m（每轮）
    damperC: 4200,                  // N·s/m
    travel: 0.18,                   // m 行程
    restOffset: 0.42,               // 静止时轮心相对车身锚点距离（>travel/2 悬空距离）
    antiRollBar: 0.35,              // 防倾杆系数
    sampleAboveAnchor: 0.06,        // V0.1.1：地面射线起点在锚点上方的采样窗口 (m)，禁止命中头顶面
    bumpTravel: 0.06,               // V0.1.1：触底后渐进行程 (m)
    bumpStiffness: 6,               // V0.1.1：触底附加刚度 = springK × 此值
    bumpDamping: 2,                 // V0.1.1：触底附加阻尼 = damperC × 此值
    maxForceFactor: 1.2,            // V0.1.1：单轮悬挂力上限 = 此值 × m × g（防触底弹飞）
  },
  brakes: {
    maxTorque: 1500,                // N·m/轮（全力刹车，约 1.2g）
    frontBias: 0.62,                // 前轮制动力比例
    handbrakeTorque: 2600,          // 手刹（后轮，可锁死）
    absEnabled: true, absSlip: 0.18,// ABS 目标滑移率
  },
  steering: {
    maxAngleLow: 0.62,              // rad 低速最大前轮转角（≈35°）
    maxAngleHigh: 0.09,             // rad 高速（≈5°）
    speedFactor: 0.09,              // 保留兼容
    speedRef: 4.5,                  // 速度敏感参考速度 m/s：f = 1/(1+(v/speedRef)^2)
    speedSensitive: true,
  },
  aero: { cdA: 0.72, downforce: 0.35, rho: 1.225 },
  rollingResistance: 0.014,
  tire: { muPeak: 1.05, gripScale: 1.0, lateralStiffness: 1.0 },
  tcs: { enabled: true, slipThreshold: 0.22 },
  esp: { enabled: true, yawGain: 1.0, threshold: 0.06, strength: 0.9 },
};

export class CarPhysics extends RigidBodyBase {
  /**
   * @param {CollisionSystem} collision
   * @param {Object} config 完整车辆参数（见 config/car-config.json）
   * @param {Object} [options] {position, yaw, id, collisionLayer}
   */
  constructor(collision, config, options = {}) {
    super({ mass: config.mass ?? DEFAULT_CONFIG.mass, id: options.id, position: options.position });
    this.cfg = this._mergeConfig(config);
    this.collision = collision;
    this.collisionLayer = options.collisionLayer ?? Layers.VEHICLE;
    this.quat = Quat.fromEuler(options.yaw ?? 0, 0, 0);
    this.prevQuat = this.quat.clone();

    const c = this.cfg;
    this.engineCurve = makeTorqueCurve(c.engine.torqueCurve);
    this.mass = c.mass;

    // 四轮：0=FL 1=FR 2=RL 3=RR（+Z 前，+X 右）
    const hf = c.wheelbase * (1 - c.cgToFront);  // 重心到前轴
    const hr = c.wheelbase * c.cgToFront;        // 重心到后轴
    this.lf = hf; this.lr = hr;
    const halfWB = c.wheelbase / 2, halfTF = c.trackFront / 2, halfTR = c.trackRear / 2;
    const local = [
      { x: -halfTF, z: halfWB }, { x: halfTF, z: halfWB },
      { x: -halfTR, z: -halfWB }, { x: halfTR, z: -halfWB },
    ];
    const isDrive = (i) => c.drive === 'awd' || (c.drive === 'fwd' && i < 2) || (c.drive === 'rwd' && i >= 2);
    const isFront = (i) => i < 2;
    this.wheels = local.map((l, i) => ({
      id: nextWheelId++,
      index: i,
      localX: l.x, localZ: l.z,
      isFront: isFront(i),
      isDrive: isDrive(i),
      isRear: i >= 2,
      // 动态状态
      compression: 0, compressionVel: 0,
      omega: 0,            // 轮子角速度 rad/s
      spinAngle: 0,        // 累计自转（渲染用）
      steer: 0,            // 前轮转角
      grounded: false,
      contactPoint: new Vec3(),
      groundNormal: new Vec3(0, 1, 0),
      groundFriction: 1,
      Fz: 0, Fx: 0, Fy: 0,
      slipRatio: 0, slipAngle: 0,
      brakeTorque: 0, driveTorque: 0,
      absActive: false, tcsActive: false,
    }));

    // 发动机/变速箱状态
    this.engine = { rpm: c.engine.idleRpm, torque: 0 };
    this.gear = 0;              // 0=N, 1..n, -1=R
    this.gearRatios = c.gearbox.ratios;
    this.shiftTimer = 0;
    this.prevGear = 0;
    this.throttle = 0;
    this.steerInput = 0;
    this.brakeInput = 0;
    this.handbrakeInput = 0;
    this.reverseRequest = false;
    this.parkingBrake = false;
    this.autoReverse = true;    // 自动挡：D 挡低速给油自动倒车（简化挂 R）

    this.steerAngle = 0;        // 当前前轮实际转角（渲染/物理共用）
    this._parkHold = true;      // auto-hold 默认开启（油门/刹车输入即释放）
    this._reverseBraking = false; // 自动挡：正向行驶中请求 R 时先自动制动
    this._groundPenetration = 0;  // 锚点压入地面的最大深度（采样窗口内）
    this.espActive = false;
    this.collisionEvents = [];
    this._elapsed = 0;
    this._internalSteps = 4;    // 60Hz 子步内再分 240Hz 悬挂积分

    // 内部重力积分项
    this._gravity = { x: 0, y: -9.81 * c.mass, z: 0 };
  }

  _mergeConfig(user) {
    const out = JSON.parse(JSON.stringify(DEFAULT_CONFIG));
    const deep = (dst, src) => {
      if (!src || typeof src !== 'object') return dst;
      for (const k of Object.keys(src)) {
        if (src[k] && typeof src[k] === 'object' && !Array.isArray(src[k]) && dst[k] && typeof dst[k] === 'object' && !Array.isArray(dst[k])) {
          deep(dst[k], src[k]);
        } else if (Array.isArray(src[k])) {
          dst[k] = src[k].slice();
        } else {
          dst[k] = src[k];
        }
      }
      return dst;
    };
    return deep(out, user);
  }

  /** 设置驾驶员输入：{steer:-1..1, throttle:0..1, brake:0..1, handbrake:0..1, gearUp?, gearDown?, reverse?} */
  setInput(input) {
    if (!input) return;
    if (input.steer !== undefined) this.steerInput = clamp(input.steer, -1, 1);
    if (input.throttle !== undefined) this.throttle = clamp(input.throttle, 0, 1);
    if (input.brake !== undefined) this.brakeInput = clamp(input.brake, 0, 1);
    if (input.handbrake !== undefined) this.handbrakeInput = clamp(input.handbrake, 0, 1);
    if (input.reverse !== undefined) this.reverseRequest = !!input.reverse;
    if (!this.cfg.gearbox.automatic) {
      if (input.gearUp) this._manualShift(1);
      if (input.gearDown) this._manualShift(-1);
      if (input.gearNeutral) this.gear = 0;
    }
  }

  _manualShift(dir) {
    const n = this.gearRatios.length;
    let g = this.gear + dir;
    if (g > n) g = n;
    if (g < -1) g = -1;
    if (g === 0 && dir > 0) g = 1;
    if (g === 0 && dir < 0) g = -1;
    if (g !== this.gear) {
      this.prevGear = this.gear;
      this.gear = g;
      this.shiftTimer = this.cfg.gearbox.shiftTime;
    }
  }

  /** 引擎 rpm → 轮子扭矩总传动比（含挡位、终传、效率） */
  _driveRatio() {
    const gb = this.cfg.gearbox;
    if (this.gear === 0) return 0;
    const r = this.gear === -1 ? gb.reverseRatio : gb.ratios[this.gear - 1];
    return r * gb.finalDrive * gb.efficiency;
  }

  /* ---------------- 物理子步 ---------------- */

  /** @override 由 PhysicsWorld 每 60Hz 调用 */
  substep(dt) {
    if (!this.enabled) return;
    this.snapshotPrevious();
    this.collisionEvents.length = 0;
    this._elapsed += dt;
    this._groundPenetration = 0;
    const sx = this.position.x, sy = this.position.y, sz = this.position.z;
    const sub = dt / this._internalSteps;
    for (let i = 0; i < this._internalSteps; i++) this._stepInternal(sub);
    // 位置回退到步起点：由 collision.resolveBody 用 CCD 分段扫掠统一推进并处理碰撞
    // （避免积分与扫掠重复推进位置）
    this.position.x = sx; this.position.y = sy; this.position.z = sz;
    const evts = this.collision.resolveBody(this, dt, Layers.STATIC, this._dynamicPeers());
    if (evts && evts.length) for (const e of evts) this.collisionEvents.push(e);
    // 地面穿透硬校正：锚点压入地面（仅采样窗口以内）→ 向上抬回，并消除向下速度
    if (this._groundPenetration > 0.004) {
      this.position.y += Math.min(this._groundPenetration, 0.06);
      if (this.velocity.y < 0) this.velocity.y *= 0.5;
    }
    this._groundPenetration = 0;
    this._updateSleepState();
  }

  _dynamicPeers() {
    // PhysicsWorld 注册的其他 CarPhysics 实例
    if (!this.world) return null;
    const peers = [];
    for (const b of this.world.bodies.values()) {
      if (b !== this && b instanceof CarPhysics && b.enabled) peers.push(b);
    }
    return peers.length ? peers : null;
  }

  _stepInternal(dt) {
    const c = this.cfg;
    // 1. 发动机 + 变速箱
    this._updateEngine(dt);
    // 2. 悬挂与接地检测
    this._updateSuspension(dt);
    // 3. 载荷转移
    this._updateLoads();
    // 4. 轮胎力
    this._updateTireForces(dt);
    // 5. 制动与电控（ABS/TCS/ESP）
    this._updateBrakes(dt);
    // 6. 积分
    this._integrate(dt);
  }

  _updateEngine(dt) {
    const c = this.cfg, en = c.engine, gb = c.gearbox;
    // 驱动轮平均转速 → 传动比反推发动机转速
    let wheelRpm = 0, n = 0;
    for (const w of this.wheels) if (w.isDrive) { wheelRpm += w.omega * 9.5493; n++; }
    if (n) wheelRpm /= n;
    const ratio = this._driveRatio();
    let targetRpm;
    if (ratio !== 0) {
      targetRpm = Math.abs(wheelRpm) * ratio;
    } else {
      // 空挡：油门直接轰转速
      targetRpm = en.idleRpm + this.throttle * (en.redlineRpm - en.idleRpm);
    }
    // 离合打滑：起步时引擎转速允许高于轮速反推值（低挡低速给油 → 转速拉高）
    const launchSlip = (1 - smoothstep(0, 9, this.speed)) * this.throttle;
    if (ratio !== 0) targetRpm = Math.max(targetRpm, en.idleRpm + launchSlip * 1900);
    if (ratio !== 0 && targetRpm < en.idleRpm) targetRpm = lerp(en.idleRpm, targetRpm, 0.2);
    // 换挡时短暂断开
    let effTarget = targetRpm;
    if (this.shiftTimer > 0) effTarget = lerp(targetRpm, en.idleRpm + this.throttle * 1500, 0.7);
    // rpm 趋近（引擎惯性）
    const rate = ratio !== 0 && this.throttle > 0.05 ? 6 : 3.5;
    this.engine.rpm = lerp(this.engine.rpm, clamp(effTarget, en.idleRpm * 0.8, en.revLimitRpm), 1 - Math.exp(-rate * dt));
    if (this.throttle < 0.03 && ratio !== 0) {
      this.engine.rpm = lerp(this.engine.rpm, Math.max(en.idleRpm, targetRpm), 1 - Math.exp(-2 * dt));
    }
    // 扭矩
    let torque = this.engineCurve.at(this.engine.rpm) * this.throttle;
    if (this.shiftTimer > 0) torque *= 0.15; // 换挡扭矩中断
    if (this.gear === 0) torque = 0;
    this.engine.torque = torque;
    this.shiftTimer = Math.max(0, this.shiftTimer - dt);

    // 自动挡换挡（含 D/R 切换；倒车由输入 reverseRequest 驱动）
    if (gb.automatic && this.shiftTimer <= 0) {
      const vSigned = TMP.localVel.copy(this.quat.rotateInv(this.velocity)).z;
      if (this.reverseRequest) {
        // 前进中请求 R：_updateBrakes 先自动制动，车速降到 1.2 m/s 以下再挂 R
        if (this.gear !== -1 && vSigned < 1.2) {
          this.prevGear = this.gear; this.gear = -1; this.shiftTimer = gb.shiftTime;
        }
      } else if (this.gear === -1) {
        // 松开 R：立即回空挡，随后油门可入 D（倒车中给油 = 前行）
        this.prevGear = this.gear; this.gear = 0; this.shiftTimer = Math.min(gb.shiftTime, 0.1);
      } else {
        const r = this.engine.rpm;
        if (this.gear > 0 && r > gb.upshiftRpm && this.throttle > 0.2 && this.gear < gb.ratios.length) {
          this.prevGear = this.gear; this.gear++; this.shiftTimer = gb.shiftTime;
        } else if (this.gear > 1 && r < gb.downshiftRpm) {
          this.prevGear = this.gear; this.gear--; this.shiftTimer = gb.shiftTime;
        } else if (this.gear === 0 && this.throttle > 0.15) {
          this.gear = 1;
        }
      }
    }
  }

  _updateSuspension(dt) {
    const c = this.cfg, sus = c.suspension;
    const q = this.quat;
    TMP.up.copy(q.up());
    TMP.down.set(-TMP.up.x, -TMP.up.y, -TMP.up.z);
    // V0.1.1 地面采样：射线只从锚点上方 sampleAboveAnchor(默认 0.06m) 处向下。
    // 旧实现从锚点上方 H(=rest+r+travel≈0.94m) 起射 → 把车轮上方的匝道/桥面/低净空板
    // 误判为“脚下地面”（d<0 → compRaw 暴涨 → 触底力爆表 → 车辆弹飞/侧倾）。
    const above = sus.sampleAboveAnchor ?? 0.06;
    const maxDist = sus.restOffset + c.wheelRadius + above;
    const av = this.angularVelocity, vv = this.velocity;

    for (const w of this.wheels) {
      // 轮位锚点（车身局部固定点，世界系）
      TMP.anchor.set(w.localX, 0, w.localZ);
      TMP.anchor.copy(q.rotate(TMP.anchor)).add(this.position);
      TMP.rayStart.set(
        TMP.anchor.x + TMP.up.x * above,
        TMP.anchor.y + TMP.up.y * above,
        TMP.anchor.z + TMP.up.z * above);
      const hit = this.collision.raycastGround(TMP.rayStart, TMP.down, maxDist);
      if (!hit) {
        // 悬空：弹簧回伸
        w.grounded = false;
        w.compression = Math.max(0, w.compression - (sus.travel * dt * 2));
        w.vUp = 0;
        w.Fz = 0;
        continue;
      }
      // anchor 沿悬挂轴到地面的距离（d<0 仅可能出现在 above 采样窗口内的少量穿透）
      const d = hit.distance - above;
      const comp = sus.restOffset + c.wheelRadius - d;
      if (comp <= 0) {
        // 未触地（地面在悬挂可达范围之外）
        w.grounded = false;
        w.compression = Math.max(0, w.compression - (sus.travel * dt * 2));
        w.vUp = 0;
        w.Fz = 0;
        continue;
      }
      w.grounded = true;
      w.groundFriction = hit.friction;
      w.contactPoint.copy(hit.point);
      w.groundNormal.copy(hit.normal);
      w._compRaw = comp; // 未限幅压缩量（仅用于计算有限的触底附加力）
      w.compression = Math.min(comp, sus.travel);
      if (d < 0) this._groundPenetration = Math.max(this._groundPenetration, -d);
      // 接触点沿悬挂轴的速度（阻尼用，避免几何压缩跳变）
      const rx = hit.point.x - this.position.x;
      const ry = hit.point.y - this.position.y;
      const rz = hit.point.z - this.position.z;
      const vpx = vv.x + av.y * rz - av.z * ry;
      const vpy = vv.y + av.z * rx - av.x * rz;
      const vpz = vv.z + av.x * ry - av.y * rx;
      w.vUp = vpx * TMP.up.x + vpy * TMP.up.y + vpz * TMP.up.z;
    }

    // 防倾杆：左右轮压缩差 → 施加反力矩
    const fl = this.wheels[0], fr = this.wheels[1], rl = this.wheels[2], rr = this.wheels[3];
    const arbFront = (fl.compression - fr.compression) * sus.antiRollBar * sus.springK;
    const arbRear = (rl.compression - rr.compression) * sus.antiRollBar * sus.springK;
    this._arbFront = arbFront; this._arbRear = arbRear;
  }

  _updateLoads() {
    const c = this.cfg;
    // 局部加速度（含重力投影）
    const localVel = TMP.localVel.copy(this.quat.rotateInv(this.velocity));
    const ax = localVel.x, az = localVel.z; // 简化：用速度变化近似
    // 静态载荷
    const m = this.mass, g = 9.81;
    const FzF = m * g * c.cgToFront;
    const FzR = m * g * (1 - c.cgToFront);
    // 纵向转移（用实际纵向力估计：驱动+制动合力在每轮 Fx 上，用加速度更稳）
    const longAccel = this._lastLongAccel ?? 0;
    const transfer = m * longAccel * c.cgHeight / c.wheelbase;
    const frontLoad = FzF - transfer;
    const rearLoad = FzR + transfer;
    // 侧向转移（用每轮侧向力或 yaw rate × v 估计）
    const latAccel = this._lastLatAccel ?? 0;
    const latTransfer = m * latAccel * c.cgHeight / c.trackFront;
    const w = this.wheels;
    w[0].Fz = Math.max(0, frontLoad / 2 + latTransfer * 0.5);
    w[1].Fz = Math.max(0, frontLoad / 2 - latTransfer * 0.5);
    w[2].Fz = Math.max(0, rearLoad / 2 + latTransfer * 0.5);
    w[3].Fz = Math.max(0, rearLoad / 2 - latTransfer * 0.5);
    // 悬挂力（弹簧+阻尼，沿轮轴方向施加于车身）
    const sus = c.suspension;
    const bumpTravel = sus.bumpTravel ?? 0.06;
    const bumpK = sus.bumpStiffness ?? 6;
    const bumpD = sus.bumpDamping ?? 2;
    const maxSpringForce = (sus.maxForceFactor ?? 1.2) * m * g; // 单轮 1.2mg（旧实现 5mg/轮 → 可弹飞）
    for (const wh of w) {
      if (!wh.grounded) { wh.suspensionForce = 0; continue; }
      // 触底 bump stop：仅对有限行程(≤bumpTravel)渐进增刚 + 附加阻尼 + 单轮限幅
      const raw = wh._compRaw ?? wh.compression;
      const over = Math.min(Math.max(0, raw - sus.travel), bumpTravel);
      const spring = sus.springK * (wh.compression + bumpK * over);
      let dampF = -sus.damperC * (wh.vUp ?? 0); // vUp<0（压缩中）→ 阻尼向上
      if (over > 0) dampF += -sus.damperC * bumpD * (wh.vUp ?? 0);
      let total = spring + dampF;
      total = total < 0 ? 0 : (total > maxSpringForce ? maxSpringForce : total);
      wh.suspensionForce = total;
    }
    // 防倾杆：压缩更大的一侧获得额外支撑、另一侧减少（抵抗侧倾）。
    // 旧实现方向相反（FL-=arb / FR+=arb）→ 放大侧倾，实测侧倾 2.35°→6.15°。
    w[0].suspensionForce = clamp(w[0].suspensionForce + this._arbFront, 0, maxSpringForce);
    w[1].suspensionForce = clamp(w[1].suspensionForce - this._arbFront, 0, maxSpringForce);
    w[2].suspensionForce = clamp(w[2].suspensionForce + this._arbRear, 0, maxSpringForce);
    w[3].suspensionForce = clamp(w[3].suspensionForce - this._arbRear, 0, maxSpringForce);
  }

  _updateTireForces(dt) {
    const c = this.cfg;
    const q = this.quat;
    // 车身局部速度与角速度
    const localVel = TMP.localVel.copy(q.rotateInv(this.velocity));
    const localAng = TMP.angVel.copy(q.rotateInv(this.angularVelocity));
    const vx = localVel.z, vy = localVel.x;
    const wz = localAng.y;

    for (const w of this.wheels) {
      if (!w.grounded) { w.Fx = 0; w.Fy = 0; w.FxWheel = 0; w.FyWheel = 0; continue; }
      const r = c.wheelRadius;
      const l = w.isFront ? this.lf : -this.lr;
      const steer = w.isFront ? w.steer : 0;
      const cosS = Math.cos(steer), sinS = Math.sin(steer);
      // 轮轴点速度（车体系）：纵向 vx、横向 vy + l*wz；再旋转到车轮坐标系。
      // 旧实现在 vx<0（倒车）时 atan2(...,vx) 返回 ±π → 侧偏角被钳到 ±1.4 饱和 → 倒车乱甩。
      const vLatAxle = vy + l * wz;
      const vLongWheel = vx * cosS + vLatAxle * sinS;
      const vLatWheel = vLatAxle * cosS - vx * sinS;
      const alphaW = Math.atan2(vLatWheel, Math.max(Math.abs(vLongWheel), 0.5)); // 车轮侧偏角（滑动方向为正）
      w.slipAngle = -alphaW; // 对外字段沿用 v1 语义：前进时 ≈ steer - atan((vy+l*wz)/vx)
      // 纵向滑移率（沿车轮滚动方向）；分母设 2.5 m/s 下限避免 v→0 刚度爆炸
      const s = (w.omega * r - vLongWheel) / Math.max(Math.abs(w.omega * r), Math.abs(vLongWheel), 2.5);
      w.slipRatio = s;
      // 轮胎力（Pacejka × 载荷 × 地面摩擦），车轮坐标系
      const grip = c.tire.muPeak * c.tire.gripScale * w.groundFriction;
      const muX = muLongitudinal(clamp(s, -1, 1)) * grip;
      const muY = muLateral(clamp(alphaW, -1.4, 1.4)) * grip;
      let fxW = muX * w.Fz;   // 车轮纵向力
      let fyW = -muY * w.Fz;  // 车轮横向力（与侧偏滑动方向相反）
      // 摩擦椭圆组合
      const maxF = c.tire.muPeak * grip * w.Fz;
      const total2 = fxW * fxW + fyW * fyW;
      if (total2 > maxF * maxF * 0.999 && total2 > 1e-6) {
        const scale = (maxF * 0.999) / Math.sqrt(total2);
        fxW *= scale; fyW *= scale;
      }
      w.FxWheel = fxW; w.FyWheel = fyW;
      // 车轮坐标系 → 车体坐标系：车轮前向 f=(sinδ,0,cosδ)、右向 r=(cosδ,0,-sinδ)
      w.Fy = fxW * sinS + fyW * cosS; // 车体右向 (+X)
      w.Fx = fxW * cosS - fyW * sinS; // 车体前向 (+Z)
    }

    // 记录近似加速度（供下帧载荷转移使用）
    const totalFx = this.wheels.reduce((s, w) => s + w.Fx, 0);
    const totalFy = this.wheels.reduce((s, w) => s + w.Fy, 0);
    this._lastLongAccel = totalFx / this.mass;
    this._lastLatAccel = totalFy / this.mass;
  }

  _updateBrakes(dt) {
    const c = this.cfg, br = c.brakes;
    // 驻车防溜（auto-hold）：无油门/刹车输入且接近静止时夹紧，保持到有驱动/制动输入
    // → 坡道停车不溜车；松油门滑行到停止后自动驻停
    if (this.throttle > 0.05 || this.brakeInput > 0.05) this._parkHold = false;
    else if (this.speed < 0.5) this._parkHold = true;
    // V0.1.1：自动挡正向行驶中请求倒车（R）→ 先自动制动减速，降到 1.2 m/s 以下由变速箱切入 R
    const vSigned = TMP.localVel.copy(this.quat.rotateInv(this.velocity)).z;
    this._reverseBraking = c.gearbox.automatic && this.reverseRequest && this.gear !== -1 && vSigned > 1.2;
    // 转向角（前轮，随速度衰减：低速灵巧、高速稳定）
    const v = this.speed;
    let steerAmt = c.steering.maxAngleLow;
    if (c.steering.speedSensitive) {
      const ref = c.steering.speedRef ?? 4.5;
      const f = 1 / (1 + (v * v) / (ref * ref));
      steerAmt = lerp(c.steering.maxAngleHigh, c.steering.maxAngleLow, f);
    }
    const targetSteer = this.steerInput * steerAmt;
    const newSteer = targetSteer;
    for (const w of this.wheels) {
      if (w.isFront) w.steer = newSteer;
      // 制动力矩
      let brakeT = this.brakeInput * br.maxTorque * (w.isFront ? br.frontBias : 1 - br.frontBias) * 2;
      if (w.isRear) brakeT += this.handbrakeInput * br.handbrakeTorque;
      if (this._reverseBraking) {
        brakeT = Math.max(brakeT, br.maxTorque * 0.9 * (w.isFront ? br.frontBias : 1 - br.frontBias) * 2);
      }
      // 驻车防溜：auto-hold 或手刹开关
      if (this.parkingBrake || this._parkHold) {
        brakeT = Math.max(brakeT, br.maxTorque * 0.9);
      }
      w.brakeTorque = brakeT;
      // ABS：滑移率超阈值 → 调制
      w.absActive = false;
      if (br.absEnabled && brakeT > 0 && w.grounded) {
        const slip = Math.abs(w.slipRatio);
        if (slip > br.absSlip) {
          w.absActive = true;
          const release = clamp((slip - br.absSlip) / 0.15, 0, 0.95);
          w.brakeTorque *= (1 - release);
        }
      }
      // 驱动力矩
      let driveT = 0;
      if (w.isDrive && this.gear !== 0 && this.shiftTimer <= 0 && !this._reverseBraking) {
        const ratio = this._driveRatio();
        let engineT = this.engine.torque * ratio;
        if (this.gear === -1) engineT = -engineT; // V0.1.1：倒挡扭矩反向（旧实现 R 挡仍向前驱动力）
        // 扭矩分配：FWD/RWD 两驱动轮均分；AWD 按前后轴比例再均分到每轮
        if (c.drive === 'awd') {
          engineT *= (w.isFront ? c.torqueSplit : 1 - c.torqueSplit) * 0.5;
        } else {
          engineT *= 0.5;
        }
        // TCS
        w.tcsActive = false;
        if (c.tcs.enabled && Math.abs(w.slipRatio) > c.tcs.slipThreshold) {
          w.tcsActive = true;
          engineT *= clamp(1 - (Math.abs(w.slipRatio) - c.tcs.slipThreshold) / 0.2, 0, 1);
        }
        driveT = engineT;
      }
      w.driveTorque = driveT;
    }
    // ESP：偏航率误差 → 前外轮差动制动
    this.espActive = false;
    if (c.esp.enabled && Math.abs(vSigned) > 4) {
      const localAng = TMP.angVel.copy(this.quat.rotateInv(this.angularVelocity));
      const actual = localAng.y;
      const delta = newSteer;
      // 用有符号前向速度：倒车时期望偏航方向随行驶方向翻转
      const desired = (vSigned * Math.tan(delta)) / c.wheelbase * c.esp.yawGain;
      const err = actual - desired;
      if (Math.abs(err) > c.esp.threshold) {
        this.espActive = true;
        const corr = clamp(Math.abs(err) * c.esp.strength, 0, 1) * br.maxTorque * 0.8;
        const understeer = err < 0; // 实际不足 → 减内侧后轮
        if (delta > 0.01) {
          // 右转：外侧=左轮
          if (understeer) this.wheels[3].brakeTorque += corr * 0.6; // 内侧后轮
          else this.wheels[0].brakeTorque += corr;                  // 外侧前轮
        } else if (delta < -0.01) {
          if (understeer) this.wheels[2].brakeTorque += corr * 0.6;
          else this.wheels[1].brakeTorque += corr;
        }
      }
    }
    this.steerAngle = newSteer;
  }

  _integrate(dt) {
    const c = this.cfg;
    const q = this.quat;
    const up = TMP.up.copy(q.up());
    const fwd = TMP.fwd.copy(q.forward());
    const right = TMP.right.copy(q.right());

    // 清零合力/力矩
    const F = TMP.force.set(0, 0, 0);
    const tau = TMP.torque.set(0, 0, 0);

    // 重力
    F.y -= this.mass * 9.81;

    // 每轮贡献：悬挂力（沿 up）+ 轮胎力（沿局部前/右，世界系），全部作用于接地点
    // → 自然产生俯仰/侧倾恢复力矩与重心转移（6DOF 刚体）
    for (const w of this.wheels) {
      const sf = w.suspensionForce || 0;
      const fx = fwd.x * w.Fx + right.x * w.Fy + up.x * sf;
      const fy = fwd.y * w.Fx + right.y * w.Fy + up.y * sf;
      const fz = fwd.z * w.Fx + right.z * w.Fy + up.z * sf;
      F.x += fx; F.y += fy; F.z += fz;
      // 接触点相对重心的力矩（悬空轮无轮胎力/弹簧力，不产生力矩）
      if (w.grounded || sf > 0) {
        const rx = w.contactPoint.x - this.position.x;
        const ry = w.contactPoint.y - this.position.y;
        const rz = w.contactPoint.z - this.position.z;
        tau.x += ry * fz - rz * fy;
        tau.y += rz * fx - rx * fz;
        tau.z += rx * fy - ry * fx;
      }
      // 轮子自转动力学（等效惯量 = 轮自身 + 该轮分担的车身平动惯量，提升数值稳定）
      const r = c.wheelRadius;
      const iEff = c.wheelInertia + 0.5 * (this.mass / 4) * r * r;
      // 制动力矩方向与车轮当前旋转方向相反（倒车时也能刹停；旧实现恒为 -brake → 倒车踩刹反而加速）
      const brakeSign = w.omega < -0.05 ? -1 : 1;
      const brakeNet = w.brakeTorque * brakeSign;
      const netT = w.driveTorque - brakeNet - (w.FxWheel ?? w.Fx) * r;
      let newOmega = w.omega + (netT / iEff) * dt;
      // 制动/阻力不会使轮子反转：静止锁死，禁止反向穿越
      if (w.driveTorque <= 0 && w.brakeTorque > 0) {
        if (w.omega === 0) newOmega = 0;
        else if (Math.sign(newOmega) !== Math.sign(w.omega) && Math.abs(w.omega * r) < 2) newOmega = 0;
      }
      w.omega = newOmega;
      w.spinAngle += w.omega * dt;
    }

    // 空气阻力 + 滚动阻力（沿速度反方向）
    const v = this.velocity;
    const spd = this.speed;
    if (spd > 1e-3) {
      const aero = 0.5 * c.aero.rho * c.aero.cdA * spd * spd;
      const roll = c.rollingResistance * this.mass * 9.81 * Math.min(1, spd / 3);
      const drag = (aero + roll) / spd;
      F.x -= v.x * drag; F.y -= v.y * drag; F.z -= v.z * drag;
      // 下压力（沿 -up 作用于车身）
      const df = 0.5 * c.aero.rho * c.aero.downforce * spd * spd;
      F.y -= up.y * df; // up 近似竖直
    }

    // 线积分
    const invM = 1 / this.mass;
    this.velocity.x += F.x * invM * dt;
    this.velocity.y += F.y * invM * dt;
    this.velocity.z += F.z * invM * dt;
    this.position.x += this.velocity.x * dt;
    this.position.y += this.velocity.y * dt;
    this.position.z += this.velocity.z * dt;

    // 角积分（世界系角速度；绕 X = 俯仰用 inertiaPitch，绕 Z = 侧倾用 inertiaRoll）
    const av = this.angularVelocity;
    av.x += tau.x / c.inertiaPitch * dt;
    av.y += tau.y / c.inertiaYaw * dt;
    av.z += tau.z / c.inertiaRoll * dt;
    // 阻尼
    av.x *= (1 - 0.5 * dt); av.z *= (1 - 0.5 * dt);
    this.quat = integrateQuat(this.quat, av, dt);

    // 防翻滚稳定辅助：倾角超过 ~44° 施加回正（避免侧翻后底盘朝上穿透地面）
    const u = this.quat.up();
    if (u.y < 0.72) {
      const yawOnly = Quat.fromEuler(this.quat.yaw(), 0, 0);
      const amount = u.y < 0.25 ? 1 : 0.25;
      this.quat = Quat.slerp(this.quat, yawOnly, amount);
      // 清除导致翻覆的角速度分量（世界水平轴）
      av.x *= 0.5; av.z *= 0.5;
      if (amount === 1) { av.x = 0; av.z = 0; }
    }
  }

  _updateSleepState() {
    // 低速无输入进入休眠（省算力）
    this.sleeping = this.speed < 0.01 && this.throttle < 0.01 && this.brakeInput < 0.01 &&
      Math.abs(this.angularVelocity.x) < 0.01 && Math.abs(this.angularVelocity.z) < 0.01;
  }

  /* ---------------- 对外接口 ---------------- */

  /** 碰撞体描述（供 CollisionSystem） */
  getColliderOBB() {
    const c = this.cfg;
    return {
      center: this.position,
      half: { x: c.trackFront / 2 + 0.08, y: 0.75, z: c.wheelbase / 2 + 0.55 },
      quat: this.quat,
    };
  }

  /** 渲染/主工程读取的完整状态 */
  getState() {
    return {
      id: this.id,
      position: { ...this.position },
      quaternion: { x: this.quat.x, y: this.quat.y, z: this.quat.z, w: this.quat.w },
      velocity: { ...this.velocity },
      angularVelocity: { ...this.angularVelocity },
      speed: this.speed,
      speedKmh: this.speedKmh,
      gear: this.gear,
      rpm: this.engine.rpm,
      throttle: this.throttle,
      steerInput: this.steerInput,
      steerAngle: this.steerAngle,
      brake: this.brakeInput,
      handbrake: this.handbrakeInput,
      reverseRequest: this.reverseRequest,
      espActive: this.espActive,
      parkingBrake: this.parkingBrake,
      wheels: this.wheels.map((w) => ({
        grounded: w.grounded, compression: w.compression, steer: w.steer,
        spinAngle: w.spinAngle, omega: w.omega, slipRatio: w.slipRatio,
        slipAngle: w.slipAngle, abs: w.absActive, tcs: w.tcsActive, Fz: w.Fz,
      })),
    };
  }

  /** 重置到指定位置/朝向 */
  reset(position, yaw = 0) {
    this.position.set(position.x, position.y, position.z);
    this.prevPosition.x = this.position.x; this.prevPosition.y = this.position.y; this.prevPosition.z = this.position.z;
    this.quat = Quat.fromEuler(yaw, 0, 0);
    this.prevQuat.copy(this.quat);
    this.velocity.x = this.velocity.y = this.velocity.z = 0;
    this.angularVelocity.x = this.angularVelocity.y = this.angularVelocity.z = 0;
    this.engine.rpm = this.cfg.engine.idleRpm;
    this.engine.torque = 0;
    this.gear = 0;
    this.shiftTimer = 0;
    // V0.1.1：复位同时清零输入与内部状态（旧实现残留 throttle/steer/grounded/compRaw/parkHold）
    this.throttle = 0; this.brakeInput = 0; this.handbrakeInput = 0; this.steerInput = 0;
    this.reverseRequest = false;
    this.steerAngle = 0;
    this.espActive = false;
    this._parkHold = true;
    this._reverseBraking = false;
    this._lastLongAccel = 0; this._lastLatAccel = 0;
    this._groundPenetration = 0;
    this.sleeping = false;
    this.collisionEvents.length = 0;
    for (const w of this.wheels) {
      w.omega = 0; w.spinAngle = 0; w.compression = 0; w._compRaw = 0; w.vUp = 0;
      w.grounded = false; w.steer = 0; w.Fx = 0; w.Fy = 0; w.FxWheel = 0; w.FyWheel = 0;
      w.Fz = 0; w.slipRatio = 0; w.slipAngle = 0; w.brakeTorque = 0; w.driveTorque = 0;
      w.absActive = false; w.tcsActive = false; w.compressionVel = 0;
    }
  }
}

/** 根据 config JSON 创建汽车（供主工程/测试使用） */
export function createCar(collision, config, options) {
  return new CarPhysics(collision, config, options);
}

/** 常用民用车配置（与 config/car-config.json 对应） */
export const PresetCars = {
  sedan: () => JSON.parse(JSON.stringify(DEFAULT_CONFIG)),
  suv: () => {
    const c = JSON.parse(JSON.stringify(DEFAULT_CONFIG));
    c.mass = 1900; c.cgHeight = 0.62; c.wheelbase = 2.85; c.wheelRadius = 0.37;
    c.engine.torqueCurve = [[800, 200], [1500, 260], [2500, 340], [3500, 380], [4500, 360], [5500, 320], [6500, 250]];
    c.suspension.springK = 46000;
    return c;
  },
  sport: () => {
    const c = JSON.parse(JSON.stringify(DEFAULT_CONFIG));
    c.mass = 1350; c.cgHeight = 0.48; c.drive = 'rwd';
    c.engine.torqueCurve = [[900, 220], [2000, 330], [3000, 420], [4000, 460], [5000, 470], [6000, 430], [7000, 350]];
    c.engine.redlineRpm = 7600; c.engine.revLimitRpm = 7800;
    c.aero.cdA = 0.62; c.aero.downforce = 0.8;
    c.suspension.springK = 52000; c.suspension.damperC = 5200;
    return c;
  },
};
