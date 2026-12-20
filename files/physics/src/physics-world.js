/**
 * physics-world.js — 物理世界主循环
 *
 * - 固定物理时间步长（默认 60Hz），渲染帧率无关（30/60/90/120/144 均可）。
 * - 累加器 + 最大子步限制：切后台/掉帧后物理不加速、不螺旋。
 * - 渲染插值：每个动态体保存上一物理状态，渲染层用 alpha 插值。
 * - 暂停/恢复、时间缩放、后台节流保护。
 *
 * 单位：米/千克/秒，Y 轴向上。
 */
import { clamp, Vec3 } from './math-utils.js';

let nextBodyId = 1;

export class PhysicsWorld {
  /**
   * @param {Object} [options]
   * @param {number} [options.fixedDt=1/60] 物理子步时长（秒）
   * @param {number} [options.maxSubSteps=8] 单帧最大物理子步数
   * @param {number} [options.maxFrameTime=0.25] 单帧最长可消化渲染时间（防后台切回加速）
   */
  constructor(options = {}) {
    this.fixedDt = options.fixedDt ?? (1 / 60);
    this.maxSubSteps = options.maxSubSteps ?? 8;
    this.maxFrameTime = options.maxFrameTime ?? 0.25;
    this.timeScale = 1;
    this.paused = false;

    this.accumulator = 0;      // 未消耗的时间
    this.alpha = 0;            // 渲染插值系数 [0,1)
    this.elapsed = 0;          // 累计物理时间
    this.frameCount = 0;       // 渲染帧计数
    this.subStepCount = 0;     // 累计物理子步计数

    this.bodies = new Map();   // id -> 动态刚体
    this._bodyOrder = [];      // 稳定迭代顺序
    this._preSubstep = [];     // 每子步前回调
    this._postSubstep = [];    // 每子步后回调
    this._onPauseChange = null;
  }

  /** 注册动态刚体（车辆）。body 需实现 substep(dt, world) */
  addBody(body) {
    if (body.id == null) body.id = nextBodyId++;
    if (this.bodies.has(body.id)) return body;
    this.bodies.set(body.id, body);
    this._bodyOrder.push(body);
    body.world = this;
    return body;
  }

  removeBody(body) {
    if (!this.bodies.has(body.id)) return;
    this.bodies.delete(body.id);
    const i = this._bodyOrder.indexOf(body);
    if (i >= 0) this._bodyOrder.splice(i, 1);
  }

  onPreSubstep(fn) { this._preSubstep.push(fn); }
  onPostSubstep(fn) { this._postSubstep.push(fn); }

  setPaused(paused) {
    if (this.paused === paused) return;
    this.paused = paused;
    if (paused) this.accumulator = 0;
    if (this._onPauseChange) this._onPauseChange(paused);
  }

  togglePause() { this.setPaused(!this.paused); }

  /**
   * 每渲染帧调用。
   * @param {number} renderDt 距上一渲染帧的真实秒数（clamped）
   * @returns {number} 本帧执行的物理子步数
   */
  step(renderDt) {
    if (!(renderDt > 0) || this.paused) {
      // 暂停时 alpha 保持 0，渲染层显示当前物理状态
      return 0;
    }
    // 防后台切换异常：单帧最多消化 maxFrameTime
    const dt = Math.min(renderDt, this.maxFrameTime) * this.timeScale;
    this.accumulator += dt;

    let n = 0;
    const EPS = 1e-7; // 浮点容忍：避免 144FPS 等非整除帧率长期少跑 1 个子步
    while (this.accumulator >= this.fixedDt - EPS && n < this.maxSubSteps) {
      this._substep();
      this.accumulator -= this.fixedDt;
      n++;
    }
    // 吃掉多余时间，避免“掉帧后疯狂追帧”
    if (n === this.maxSubSteps) this.accumulator = 0;
    if (this.accumulator < 0) this.accumulator = 0;

    this.alpha = clamp(this.accumulator / this.fixedDt, 0, 1);
    this.frameCount++;
    return n;
  }

  _substep() {
    const dt = this.fixedDt;
    this.elapsed += dt;
    this.subStepCount++;
    for (let i = 0; i < this._preSubstep.length; i++) this._preSubstep[i](dt, this);
    for (let i = 0; i < this._bodyOrder.length; i++) {
      const body = this._bodyOrder[i];
      body.substep(dt, this);
    }
    for (let i = 0; i < this._postSubstep.length; i++) this._postSubstep[i](dt, this);
  }

  /** 渲染插值：body 需提供 prevPosition/prevQuat/position/quat */
  interpolatePosition(body, out) {
    out.set(
      body.prevPosition.x + (body.position.x - body.prevPosition.x) * this.alpha,
      body.prevPosition.y + (body.position.y - body.prevPosition.y) * this.alpha,
      body.prevPosition.z + (body.position.z - body.prevPosition.z) * this.alpha);
    return out;
  }

  /** 释放全部资源 */
  dispose() {
    this.bodies.clear();
    this._bodyOrder.length = 0;
    this._preSubstep.length = 0;
    this._postSubstep.length = 0;
  }
}

/**
 * 刚体基类（车辆物理共用）：位置/朝向 + 速度/角速度 + 上一状态（渲染插值）。
 * 速度/角速度均为世界系；角速度向量 = 旋转轴 × 角速率。
 */
export class RigidBodyBase {
  constructor(options = {}) {
    this.id = options.id ?? nextBodyId++;
    this.mass = options.mass ?? 1200; // kg
    this.position = options.position ? new Vec3(options.position.x ?? 0, options.position.y ?? 0, options.position.z ?? 0) : new Vec3();
    this.quat = options.quat ? options.quat : null;
    this.velocity = { x: 0, y: 0, z: 0 };          // 世界系 m/s
    this.angularVelocity = { x: 0, y: 0, z: 0 };   // 世界系 rad/s（绕轴×速率）
    this.prevPosition = { x: this.position.x, y: this.position.y, z: this.position.z };
    this.prevQuat = this.quat ? this.quat.clone() : null;
    this.sleeping = false;
    this.enabled = true;
    this.userData = {};
  }

  /** 物理子步前备份状态（渲染插值用） */
  snapshotPrevious() {
    this.prevPosition.x = this.position.x;
    this.prevPosition.y = this.position.y;
    this.prevPosition.z = this.position.z;
    if (this.prevQuat && this.quat) this.prevQuat.copy(this.quat);
  }

  /** 世界系速度大小 (m/s) */
  get speed() {
    const v = this.velocity;
    return Math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  }

  /** 车速表读数 km/h */
  get speedKmh() { return this.speed * 3.6; }
}
