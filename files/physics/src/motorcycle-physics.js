/**
 * motorcycle-physics.js — 摩托车驾驶物理（单轨 bicycle 模型 + roll/pitch 动力学）
 *
 * 与汽车物理完全独立，专为接入张雪 500RR / 820RR 等精细模型设计：
 * - 动态平衡：roll 由重力/离心力/骑手输入决定；低速自动辅助平衡（可开关）。
 * - 压弯：高速时 roll 主导转向（逆操舵效果），低速时车把几何转向主导。
 * - 前后轮独立悬挂、前后独立制动。
 * - 发动机 + 序列挡位模拟（1-N-R，挡位传动比、RPM）。
 * - 加速重心转移（后仰）、抬头（wheelie）与后轮离地（stoppie）。
 * - 侧滑及摔车（超过极限倾角/侧滑 → 倒地滑行 → 停止后重置）。
 * - 坡道行驶（重力分量自然作用）。
 * - 模型与物理解耦：物理只输出位姿/倾角/车把角/转速，由 vehicle-adapter 驱动模型。
 *
 * 坐标约定与汽车一致：Y 上、+Z 车头、+X 右；steer>0=车把右转=向右转；roll>0=右侧倾。
 * 单位：米/千克/秒。
 */
import { RigidBodyBase } from './physics-world.js';
import { Vec3, Quat, clamp, lerp, smoothstep, DEG2RAD } from './math-utils.js';
import { Layers } from './collision-system.js';

const TMP = {
  fwd: new Vec3(), right: new Vec3(), up: new Vec3(), down: new Vec3(),
  anchor: new Vec3(), wheelPos: new Vec3(), contact: new Vec3(), rayStart: new Vec3(),
  worldVel: new Vec3(),
};

const DEFAULT_BIKE_CONFIG = {
  mass: 215,               // kg（含骑手，500RR 级别）
  wheelbase: 1.43,         // m
  wheelRadiusF: 0.30,      // 前轮半径 17寸≈0.3
  wheelRadiusR: 0.32,
  cgHeight: 0.58,          // 重心高度
  cgToFront: 0.5,          // 重心纵向位置比例
  inertiaYaw: 55,          // kg·m²
  inertiaRoll: 28,
  inertiaPitch: 40,
  engine: {
    idleRpm: 1200, redlineRpm: 11500, revLimitRpm: 12000,
    torqueCurve: [[1200, 45], [3000, 58], [5000, 66], [7000, 70], [9000, 66], [10500, 58], [11500, 48]],
    inertia: 0.12,
  },
  gearbox: {
    ratios: [2.85, 2.06, 1.65, 1.38, 1.21, 1.08], // 6 速
    finalDrive: 3.05,
    efficiency: 0.9,
    shiftTime: 0.12,
    upshiftRpm: 10800, downshiftRpm: 4200,
  },
  suspension: {
    springKF: 22000, damperCF: 2800, travelF: 0.12, restOffsetF: 0.42,
    springKR: 26000, damperCR: 3200, travelR: 0.13, restOffsetR: 0.44,
  },
  brakes: { frontTorque: 900, rearTorque: 520 }, // N·m
  tire: { muPeak: 1.15, gripScale: 1.0, camberGain: 1.1 }, // 外倾推力增益
  aero: { cdA: 0.42, rho: 1.225 },
  balanceAssist: true,      // 低速自动平衡开关
  maxLean: 1.15,            // 极限倾角 rad（约 66°）
  maxSteer: 0.52,           // 车把最大转角 rad
  crash: { slideMu: 0.6, resetTime: 2.5 },
};

export class MotorcyclePhysics extends RigidBodyBase {
  /**
   * @param {CollisionSystem} collision
   * @param {Object} config（见 config/motorcycle-config.json）
   * @param {Object} [options] {position, yaw, id}
   */
  constructor(collision, config, options = {}) {
    super({ mass: config.mass ?? DEFAULT_BIKE_CONFIG.mass, id: options.id, position: options.position });
    this.cfg = this._mergeConfig(config);
    this.collision = collision;
    this.collisionLayer = options.collisionLayer ?? Layers.MOTORCYCLE;
    this.collisionEvents = [];

    const c = this.cfg;
    // 姿态：yaw(车头方向) / pitch(前倾) / roll(侧倾)
    this.yaw = options.yaw ?? 0;
    this.pitch = 0;
    this.roll = 0;
    this.rollRate = 0;
    this.pitchRate = 0;
    this.yawRate = 0;
    this.quat = Quat.fromEuler(this.yaw, 0, 0);
    this.prevQuat = this.quat.clone();

    // 局部速度（车身系）：vx=纵向（前进），vy=侧向（+X 右）
    this.vx = 0;
    this.vy = 0;

    // 车轮
    this.wheels = [
      { isFront: true, compression: 0, omega: 0, spinAngle: 0, grounded: false,
        contact: new Vec3(), normal: new Vec3(0, 1, 0), Fz: 0, slipAngle: 0, slipRatio: 0 },
      { isFront: false, compression: 0, omega: 0, spinAngle: 0, grounded: false,
        contact: new Vec3(), normal: new Vec3(0, 1, 0), Fz: 0, slipAngle: 0, slipRatio: 0 },
    ];

    // 传动状态
    this.engine = { rpm: c.engine.idleRpm, torque: 0 };
    this.gear = 0;
    this.shiftTimer = 0;

    // 输入
    this.steerInput = 0;     // 车把 -1..1（+右）
    this.leanInput = 0;      // 骑手压弯 -1..1（+右压）
    this.throttle = 0;
    this.frontBrake = 0;
    this.rearBrake = 0;
    this.balanceAssist = c.balanceAssist;

    // 状态
    this.steerAngle = 0;     // 实际车把角
    this.wheelie = false;
    this.stoppie = false;
    this.crashed = false;
    this.crashTimer = 0;
    this.crashDir = 0;       // 倒地方向（roll 符号）
    this._internalSteps = 4;
    this._lastLatAccel = 0;
    this._lastLongAccel = 0;
    this._crashSliding = false;
  }

  _mergeConfig(user) {
    const out = JSON.parse(JSON.stringify(DEFAULT_BIKE_CONFIG));
    const deep = (dst, src) => {
      for (const k of Object.keys(src || {})) {
        if (src[k] && typeof src[k] === 'object' && !Array.isArray(src[k]) && dst[k] && typeof dst[k] === 'object' && !Array.isArray(src[k])) deep(dst[k], src[k]);
        else if (Array.isArray(src[k])) dst[k] = src[k].slice();
        else dst[k] = src[k];
      }
      return dst;
    };
    return deep(out, user);
  }

  setInput(input) {
    if (!input) return;
    if (input.steer !== undefined) this.steerInput = clamp(input.steer, -1, 1);
    if (input.lean !== undefined) this.leanInput = clamp(input.lean, -1, 1);
    if (input.throttle !== undefined) this.throttle = clamp(input.throttle, 0, 1);
    if (input.frontBrake !== undefined) this.frontBrake = clamp(input.frontBrake, 0, 1);
    if (input.rearBrake !== undefined) this.rearBrake = clamp(input.rearBrake, 0, 1);
    if (input.balanceAssist !== undefined) this.balanceAssist = !!input.balanceAssist;
    if (input.gearUp) this._shift(1);
    if (input.gearDown) this._shift(-1);
    if (input.gearNeutral) this.gear = 0;
  }

  _shift(dir) {
    const n = this.cfg.gearbox.ratios.length;
    let g = this.gear + dir;
    g = clamp(g, 0, n);
    if (g === this.gear) return;
    this.gear = g;
    this.shiftTimer = this.cfg.gearbox.shiftTime;
  }

  _ratio() {
    const gb = this.cfg.gearbox;
    if (this.gear <= 0) return 0; // V0.1.1：gear=-1 时旧实现取 ratios[-2]=undefined → NaN
    return gb.ratios[this.gear - 1] * gb.finalDrive * gb.efficiency;
  }

  /* ---------------- 物理 ---------------- */

  substep(dt) {
    if (!this.enabled) return;
    this.snapshotPrevious();
    const sx = this.position.x, sy = this.position.y, sz = this.position.z;
    const sub = dt / this._internalSteps;
    for (let i = 0; i < this._internalSteps; i++) this._stepInternal(sub);
    this._setWorldVelocity();
    // 位置回退到步起点：由 collision.resolveBody 做 CCD 扫掠推进 + 碰撞响应
    this.position.x = sx; this.position.y = sy; this.position.z = sz;
    this.collisionEvents.length = 0;
    const evts = this.collision.resolveBody(this, dt, Layers.STATIC, this._dynamicPeers());
    if (evts && evts.length) for (const e of evts) this.collisionEvents.push(e);
    this._syncQuat();
    this.prevQuat.copy(this.quat);
  }

  _setWorldVelocity() {
    const v = this._worldVelocity(TMP.worldVel);
    this.velocity.x = v.x; this.velocity.y = v.y; this.velocity.z = v.z;
    return this.velocity;
  }

  _dynamicPeers() {
    if (!this.world) return null;
    const peers = [];
    for (const b of this.world.bodies.values()) {
      if (b !== this && b.enabled && b.getColliderOBB) peers.push(b);
    }
    return peers.length ? peers : null;
  }

  /** 局部速度 → 世界速度 */
  _worldVelocity(out) {
    const q = Quat.fromEuler(this.yaw, 0, 0);
    const f = q.forward(), r = q.right();
    out.set(f.x * this.vx + r.x * this.vy, f.y * this.vx + r.y * this.vy, f.z * this.vx + r.z * this.vy);
    return out;
  }

  _syncQuat() {
    this.quat = Quat.fromEuler(this.yaw, this.pitch, this.roll);
  }

  _stepInternal(dt) {
    const c = this.cfg;
    if (this.crashed) { this._stepCrashed(dt); return; }

    // ---- 0. 车把实际转角（随速度衰减：低速灵巧、高速稳定） ----
    const vAbs = Math.abs(this.vx);
    const steerScale = 1 - 0.72 * smoothstep(0, 60, vAbs);
    this.steerAngle = this.steerInput * this.cfg.maxSteer * steerScale;

    // ---- 1. 姿态基底 ----
    const yawQ = Quat.fromEuler(this.yaw, 0, 0);
    TMP.fwd.copy(yawQ.forward());
    TMP.right.copy(yawQ.right());

    // ---- 2. 悬挂与接地（前后轮，沿 -Y 世界方向近似 + 倾角修正） ----
    const roll = this.roll;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const halfWB = c.wheelbase / 2;
    // 前轮锚点（车身前上方，随 pitch 摆动）
    const pitchF = Math.sin(this.pitch) * halfWB;
    const pitchR = -Math.sin(this.pitch) * halfWB;
    const wheelSpecs = [
      { w: this.wheels[0], z: halfWB, pitchLift: -pitchF, r: c.wheelRadiusF, sus: { k: c.suspension.springKF, d: c.suspension.damperCF, travel: c.suspension.travelF, rest: c.suspension.restOffsetF } },
      { w: this.wheels[1], z: -halfWB, pitchLift: -pitchR, r: c.wheelRadiusR, sus: { k: c.suspension.springKR, d: c.suspension.damperCR, travel: c.suspension.travelR, rest: c.suspension.restOffsetR } },
    ];

    const bodyVy = this._worldVelocity(TMP.worldVel).y;
    for (const spec of wheelSpecs) {
      const w = spec.w;
      // 轮位锚点（固定于车身，考虑 roll 侧移 + pitch 抬升）
      const sideShift = -sr * c.cgHeight * 0.6;
      TMP.anchor.set(
        this.position.x + TMP.fwd.x * spec.z + TMP.right.x * sideShift,
        this.position.y + spec.pitchLift,
        this.position.z + TMP.fwd.z * spec.z + TMP.right.z * sideShift);
      TMP.down.set(-sr, -cr, 0);
      // V0.1.1：与汽车一致，射线仅从锚点上方 0.06m 的采样窗口内向下，避免把匝道/桥面误判为地面
      const above = 0.06;
      TMP.rayStart.set(TMP.anchor.x + sr * above, TMP.anchor.y + cr * above, TMP.anchor.z);
      const hit = this.collision.raycastGround(TMP.rayStart, TMP.down, spec.sus.rest + spec.r + above);
      if (!hit) {
        w.grounded = false;
        w.Fz = 0;
        w.compression = Math.max(0, w.compression - spec.sus.travel * dt * 2);
        continue;
      }
      const d = hit.distance - above; // anchor 沿 down 到地面的距离
      const compRaw = spec.sus.rest + spec.r - d;
      if (compRaw <= 0) {
        w.grounded = false;
        w.Fz = 0;
        w.compression = Math.max(0, w.compression - spec.sus.travel * dt * 2);
        continue;
      }
      w.grounded = true;
      w.contact.copy(hit.point);
      w.normal.copy(hit.normal);
      w._compRaw = compRaw;
      w.compression = Math.min(compRaw, spec.sus.travel);
      // 阻尼用车身垂直速度（压缩中 bodyVy<0 → 阻尼向上）；触底附加力限幅（旧实现无限 over*4）
      const over = Math.min(Math.max(0, compRaw - spec.sus.travel), 0.04);
      w.Fz = Math.max(0, spec.sus.k * (w.compression + over * 4) - spec.sus.d * bodyVy);
      w.Fz = Math.min(w.Fz, 2.5 * c.mass * 9.81);
    }

    // ---- 3. 载荷转移 ----
    const m = c.mass, g = 9.81;
    const wF = this.wheels[0], wR = this.wheels[1];
    const staticF = m * g * (1 - c.cgToFront);
    const staticR = m * g * c.cgToFront;
    const transfer = m * (this._lastLongAccel) * c.cgHeight / c.wheelbase;
    wF.Fz = Math.max(0, staticF - transfer);
    wR.Fz = Math.max(0, staticR + transfer);

    // ---- 4. 发动机与传动 ----
    this._updateEngine(dt);

    // ---- 5. 轮胎力 ----
    // 有效车把角（roll 会减弱转向几何）
    const steerEff = this.steerAngle * cr;
    // 侧偏角
    const vx = Math.max(this.vx, 0.5), vy = this.vy;
    const alphaF = steerEff - Math.atan2(vy + (c.wheelbase * (1 - c.cgToFront)) * this.yawRate, vx);
    const alphaR = -Math.atan2(vy - (c.wheelbase * c.cgToFront) * this.yawRate, vx);
    // 外倾推力（camber thrust）
    const camberF = roll * c.tire.camberGain * 0.55 * wF.Fz;
    const camberR = roll * c.tire.camberGain * 0.55 * wR.Fz;
    // 侧向力（Pacejka 简化 + 摩擦圆限制）
    const muPeak = c.tire.muPeak * c.tire.gripScale;
    const latF = this._muLat(alphaF) * muPeak * wF.Fz + camberF;
    const latR = this._muLat(alphaR) * muPeak * wR.Fz + camberR;
    // 纵向力
    const rF = c.wheelRadiusF, rR = c.wheelRadiusR;
    // 前轮：制动
    let longF = -this.frontBrake * c.brakes.frontTorque / rF;
    // 后轮：驱动 - 制动（链传动）
    let driveT = 0;
    if (this.gear !== 0 && this.shiftTimer <= 0) driveT = this.engine.torque * this._ratio();
    let longR = driveT / rR - this.rearBrake * c.brakes.rearTorque / rR;
    // 轮胎纵向滑移限幅
    const maxLongF = muPeak * wF.Fz, maxLongR = muPeak * wR.Fz;
    longF = clamp(longF, -maxLongF, maxLongF);
    longR = clamp(longR, -maxLongR, maxLongR);
    // 摩擦圆：纵向与侧向组合
    const combF = this._frictionCircle(longF, latF, maxLongF);
    const combR = this._frictionCircle(longR, latR, maxLongR);
    wF.Fx = combF[0]; wF.Fy = combF[1];
    wR.Fx = combR[0]; wR.Fy = combR[1];
    wF.slipAngle = alphaF; wR.slipAngle = alphaR;
    // 轮子角速度
    wF.omega = (vx) / rF; // 前轮纯滚动
    wF.spinAngle += wF.omega * dt;
    wR.omega = (vx + wR.slipRatio * vx) / rR;
    wR.spinAngle += wR.omega * dt;

    // ---- 6. 合力与加速度 ----
    const Fx = wF.Fx + wR.Fx;
    const Fy = wF.Fy + wR.Fy;
    // 空气阻力
    const drag = 0.5 * c.aero.rho * c.aero.cdA * Math.abs(this.vx) * this.vx;
    const ax = (Fx - drag) / m;
    const ay = Fy / m;
    // 重力坡道分量（用地面法线近似）
    const slope = 1 - Math.max(wF.normal.y, wR.normal.y);
    const axG = this._groundTilt(this.vx) * -9.81 * slope * 0.3;

    // ---- 7. yaw 动力学（侧向力 → 偏航力矩驱动，保证速度方向跟随车头） ----
    const vxAbs = Math.abs(this.vx);
    const muPeak2 = c.tire.muPeak * c.tire.gripScale;
    const aMax = muPeak2 * 9.81; // 最大侧向加速度（轮胎抓地极限）
    const lfM = c.wheelbase * (1 - c.cgToFront);
    const lrM = c.wheelbase * c.cgToFront;
    const yawTorque = lfM * wF.Fy - lrM * wR.Fy;
    this.yawRate += (yawTorque / c.inertiaYaw) * dt;
    this.yawRate *= Math.exp(-1.2 * dt); // 轮胎回正阻尼
    // 抓地极限：侧向加速度 ≤ μ·g（超出则推头/侧滑）
    const aLatReq = Math.abs(this.vx * this.yawRate);
    if (aLatReq > aMax && aLatReq > 1e-6) this.yawRate *= aMax / aLatReq;
    this.yaw += this.yawRate * dt;

    // ---- 8. roll 动力学 ----
    // 骑手压弯意图：车把转向需求 → 向心加速度 → 目标倾角 atan(a/g)
    const yawKin = this.vx * Math.tan(steerEff) / c.wheelbase;
    const aCmd = clamp(this.vx * yawKin, -aMax, aMax);
    let rollTarget = Math.atan(aCmd / g) + this.leanInput * 0.25;
    rollTarget = clamp(rollTarget, -c.maxLean * 0.92, c.maxLean * 0.92);

    const latAccel = this.vx * this.yawRate;
    const natural = m * g * c.cgHeight * Math.sin(roll)          // 重力（倾倒方向，不稳定）
      - m * latAccel * c.cgHeight * Math.cos(roll);              // 向心/离心（立起方向）
    let rollAcc;
    if (this.balanceAssist) {
      // 辅助模式：骑手/辅助控制器直接跟踪目标倾角（高速压弯、低速自动回正保持平衡）
      // 强 PD（ωn≈16 rad/s, ζ≈0.95），避免自然不稳定力矩把倾角推过极限
      const kp = 6.0 * m * g * c.cgHeight;
      const kd = 2 * 0.95 * Math.sqrt(kp * c.inertiaRoll);
      rollAcc = (kp * (rollTarget - roll) - kd * this.rollRate) / c.inertiaRoll;
    } else {
      // 无辅助：保留自然动力学（重力倾倒 + 离心扶正），骑手 lean 输入施压需手动维持平衡
      rollAcc = (natural + this.leanInput * (m * g * c.cgHeight * 1.2) - 30 * this.rollRate) / c.inertiaRoll;
    }
    this.rollRate += rollAcc * dt;
    this.roll += this.rollRate * dt;

    // ---- 9. pitch 动力学（抬头/后轮离地） ----
    let pitchTarget = 0.055 * clamp(ax / g, -1, 1); // 加速抬头(pitch>0)、刹车前倾
    // 大油门低挡 → wheelie
    const wheelieTorque = (this.throttle > 0.8 && this.gear > 0 && this.gear <= 2 && Math.abs(this.vx) < 25)
      ? (driveT / c.wheelRadiusR) * 0.16 : 0;
    // 前刹猛 → stoppie
    const stoppieTorque = (this.frontBrake > 0.7 && this.vx > 3) ? this.frontBrake * c.brakes.frontTorque * 0.0006 : 0;
    const pitchAcc = (-380 * (this.pitch - pitchTarget) - 42 * this.pitchRate + wheelieTorque - stoppieTorque) / c.inertiaPitch;
    this.pitchRate += pitchAcc * dt;
    this.pitch += this.pitchRate * dt;
    // 前/后轮离地判定
    this.wheelie = wF.Fz < 50 && this.vx > 0.5;
    this.stoppie = wR.Fz < 50 && this.vx > 0.5;
    if (this.wheelie) this.pitch = Math.min(this.pitch, 0.95); // 限制抬头角
    if (this.stoppie) this.pitch = Math.max(this.pitch, -0.7);

    // ---- 10. 速度积分（局部系） ----
    if (this.gear === -1) {
      // 倒挡：反向缓慢驱动
      const revForce = this.engine.torque * this._ratio() * 0.6 / c.wheelRadiusR;
      this.vx = Math.max(0, this.vx - (revForce + drag) / m * dt);
    } else {
      this.vx = Math.max(0, this.vx + (ax + axG) * dt);
    }
    // 侧向阻尼（轮胎侧偏恢复）
    // 侧向速度积分（轮胎侧向力 + 旋转耦合项）
    this.vy += (ay - this.vx * this.yawRate) * dt;
    // 侧向阻尼（轮胎侧偏恢复）
    this.vy *= Math.exp(-6 * dt);

    this._lastLongAccel = ax;
    this._lastLatAccel = latAccel;

    // ---- 11. 位置积分 ----
    const wv = this._worldVelocity(TMP.worldVel);
    this.position.x += wv.x * dt;
    this.position.y += wv.y * dt;
    this.position.z += wv.z * dt;

    // ---- 12. 摔车判定 ----
    const sideSlipRatio = Math.abs(this.vy) / Math.max(Math.abs(this.vx), 1);
    if (Math.abs(this.roll) > c.maxLean || (sideSlipRatio > 0.75 && Math.abs(this.vx) > 6)) {
      this._startCrash();
    }
  }

  _updateEngine(dt) {
    const c = this.cfg, en = c.engine;
    const ratio = this._ratio();
    let target;
    if (this.gear === -1) {
      // 倒挡：低速轰油
      target = en.idleRpm + this.throttle * 3500;
    } else if (ratio !== 0) {
      target = Math.abs(this.wheels[1].omega) * 9.5493 * ratio;
      target = Math.max(target, en.idleRpm * 0.6);
    } else {
      target = en.idleRpm + this.throttle * (en.redlineRpm - en.idleRpm);
    }
    if (this.shiftTimer > 0) target = lerp(target, en.idleRpm + this.throttle * 2000, 0.7);
    const rate = this.throttle > 0.05 ? 8 : 4;
    this.engine.rpm = lerp(this.engine.rpm, clamp(target, en.idleRpm * 0.5, en.revLimitRpm), 1 - Math.exp(-rate * dt));
    let torque = this._torqueAt(this.engine.rpm) * this.throttle;
    if (this.shiftTimer > 0) torque *= 0.2;
    this.engine.torque = torque;
    this.shiftTimer = Math.max(0, this.shiftTimer - dt);
    // 自动升档提示（摩托车一般不自动换挡，仅保护红线）
    if (this.engine.rpm >= en.revLimitRpm - 100) {
      this.engine.rpm = en.revLimitRpm - 100;
    }
  }

  _torqueAt(rpm) {
    const p = this.cfg.engine.torqueCurve;
    if (rpm <= p[0][0]) return p[0][1];
    if (rpm >= p[p.length - 1][0]) return p[p.length - 1][1];
    for (let i = 0; i < p.length - 1; i++) {
      if (rpm >= p[i][0] && rpm <= p[i + 1][0]) {
        const t = (rpm - p[i][0]) / (p[i + 1][0] - p[i][0]);
        return lerp(p[i][1], p[i + 1][1], t);
      }
    }
    return 0;
  }

  _muLat(a) {
    return Math.sin(1.35 * Math.atan(6.5 * a));
  }

  _frictionCircle(fx, fy, maxF) {
    const f2 = fx * fx + fy * fy;
    if (f2 > maxF * maxF && f2 > 1e-6) {
      const s = maxF / Math.sqrt(f2);
      return [fx * s, fy * s];
    }
    return [fx, fy];
  }

  /** 地面倾斜对纵向加速度的贡献（坡道） */
  _groundTilt(vx) {
    const w = this.wheels[0].grounded ? this.wheels[0] : this.wheels[1];
    if (!w.grounded) return 0;
    const n = w.normal;
    return Math.sign(vx) * Math.abs(n.y - 1);
  }

  _startCrash() {
    this.crashed = true;
    this.crashTimer = 0;
    this.crashDir = this.roll > 0 ? 1 : -1;
    // 摔车瞬间速度削减
    this.vx *= 0.85;
  }

  _stepCrashed(dt) {
    const c = this.cfg;
    this.crashTimer += dt;
    // 倒地姿态：roll 倒向 crashDir
    const targetRoll = this.crashDir * Math.PI / 2;
    this.roll = lerp(this.roll, targetRoll, 1 - Math.exp(-6 * dt));
    // 滑行摩擦减速
    const decel = 9.81 * c.crash.slideMu;
    this.vx = Math.max(0, this.vx - decel * dt);
    this.vy *= Math.exp(-4 * dt);
    const wv = this._worldVelocity(TMP.worldVel);
    this.position.x += wv.x * dt;
    this.position.y += wv.y * dt;
    this.position.z += wv.z * dt;
    // 原地碰撞推离
    this.collision.resolveBody(this, dt, Layers.STATIC, null);
    // 停止后等待重置
    if (this.vx < 0.3 && this.crashTimer > c.crash.resetTime) {
      this._resetAfterCrash();
    }
  }

  _resetAfterCrash() {
    this.crashed = false;
    this.roll = 0;
    this.rollRate = 0;
    this.pitch = 0;
    this.pitchRate = 0;
    this.vy = 0;
    this.vx = 0;
    this.yawRate = 0;
    this.gear = 0;
    this.engine.rpm = this.cfg.engine.idleRpm;
  }

  /* ---------------- 对外接口 ---------------- */

  getColliderOBB() {
    // 摩托车简化为窄盒（车身 + 骑手轮廓）
    return {
      center: this.position,
      half: { x: 0.42, y: 0.85, z: 1.05 },
      quat: this.quat,
    };
  }

  getState() {
    return {
      id: this.id,
      position: { ...this.position },
      quaternion: { x: this.quat.x, y: this.quat.y, z: this.quat.z, w: this.quat.w },
      yaw: this.yaw, pitch: this.pitch, roll: this.roll,
      rollRate: this.rollRate, yawRate: this.yawRate,
      velocity: { x: this.velocity.x, y: this.velocity.y, z: this.velocity.z },
      speed: this.speed, speedKmh: this.speedKmh,
      vx: this.vx, vy: this.vy,
      gear: this.gear, rpm: this.engine.rpm,
      steerAngle: this.steerAngle, steerInput: this.steerInput, leanInput: this.leanInput,
      throttle: this.throttle, frontBrake: this.frontBrake, rearBrake: this.rearBrake,
      wheelie: this.wheelie, stoppie: this.stoppie,
      crashed: this.crashed, balanceAssist: this.balanceAssist,
      wheels: this.wheels.map((w) => ({ grounded: w.grounded, compression: w.compression, omega: w.omega, spinAngle: w.spinAngle })),
    };
  }

  reset(position, yaw = 0) {
    this.position.set(position.x, position.y, position.z);
    this.yaw = yaw; this.pitch = 0; this.roll = 0;
    this.rollRate = 0; this.pitchRate = 0; this.yawRate = 0;
    this.vx = 0; this.vy = 0;
    this.gear = 0;
    this.engine.rpm = this.cfg.engine.idleRpm;
    this.crashed = false;
    this._syncQuat();
    this.prevQuat.copy(this.quat);
    this.velocity.x = this.velocity.y = this.velocity.z = 0;
  }
}
