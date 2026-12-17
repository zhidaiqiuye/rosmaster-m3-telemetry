/**
 * kinematics.ts —— 纯数学与坐标变换工具函数（便于 Vitest 单元测试覆盖）。
 */

export interface QuaternionLike {
  x?: number
  y?: number
  z?: number
  w?: number
}

export interface MapView {
  /** 每米对应的屏幕像素数 */
  scale: number
  /** 屏幕中心对应的世界 X 坐标（m） */
  ox: number
  /** 屏幕中心对应的世界 Y 坐标（m） */
  oy: number
}

export function quaternionToYaw(q: QuaternionLike): number {
  const x = q.x ?? 0
  const y = q.y ?? 0
  const z = q.z ?? 0
  const w = q.w ?? 1
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}

export function wrapAngle(rad: number): number {
  return Math.atan2(Math.sin(rad), Math.cos(rad))
}

export function speedMagnitude(vx: number | null, vy: number | null): number | null {
  if (vx === null && vy === null) return null
  return Math.hypot(vx ?? 0, vy ?? 0)
}

/**
 * 麦轮合速度限幅：当同时按下前后与左右横移（斜向 45°）时，
 * 保持方向不变并将线速度模长限制在 maxLinear 以内。
 */
export function clampPlanarVelocity(
  vx: number,
  vy: number,
  maxLinear: number
): { vx: number; vy: number } {
  const norm = Math.hypot(vx, vy)
  if (norm <= maxLinear || norm === 0 || maxLinear <= 0) {
    return { vx, vy }
  }
  const ratio = maxLinear / norm
  return { vx: vx * ratio, vy: vy * ratio }
}

/**
 * 世界坐标 (odom: x 向前, y 向左) -> 屏幕像素坐标 (sx 向右, sy 向下)。
 * 约定屏幕向右为 +X，向上为 +Y，符合常规平面导航直观。
 */
export function worldToScreen(
  x: number,
  y: number,
  view: MapView,
  width: number,
  height: number
): [number, number] {
  return [width / 2 + (x - view.ox) * view.scale, height / 2 - (y - view.oy) * view.scale]
}

export function screenToWorld(
  sx: number,
  sy: number,
  view: MapView,
  width: number,
  height: number
): [number, number] {
  return [view.ox + (sx - width / 2) / view.scale, view.oy - (sy - height / 2) / view.scale]
}

/** 计算接近目标像素间距的「1 / 2 / 5 × 10^n」世界坐标网格步长（单位 m）。 */
export function niceGridStep(targetPixels: number, scale: number): number {
  const safeScale = Math.max(scale, 1e-6)
  const raw = targetPixels / safeScale
  const power = Math.pow(10, Math.floor(Math.log10(raw)))
  for (const m of [1, 2, 5, 10]) {
    if (m * power >= raw) return m * power
  }
  return 10 * power
}

/**
 * 将单车局部里程计坐标 (x, y, yaw) 按初始摆放偏移 (offsetX, offsetY, offsetYawDeg)
 * 变换到多车共享的全局地图坐标系中。
 */
export function applyPoseOffset(
  x: number,
  y: number,
  yaw: number,
  offsetX: number,
  offsetY: number,
  offsetYawDeg: number
): { x: number; y: number; yaw: number } {
  const rad = (offsetYawDeg * Math.PI) / 180
  if (Math.abs(rad) < 1e-9) {
    return { x: x + offsetX, y: y + offsetY, yaw }
  }
  const c = Math.cos(rad)
  const s = Math.sin(rad)
  return {
    x: offsetX + x * c - y * s,
    y: offsetY + x * s + y * c,
    yaw: wrapAngle(yaw + rad)
  }
}

export function applyPointOffset(
  x: number,
  y: number,
  offsetX: number,
  offsetY: number,
  offsetYawDeg: number
): [number, number] {
  const rad = (offsetYawDeg * Math.PI) / 180
  if (Math.abs(rad) < 1e-9) {
    return [x + offsetX, y + offsetY]
  }
  const c = Math.cos(rad)
  const s = Math.sin(rad)
  return [offsetX + x * c - y * s, offsetY + x * s + y * c]
}
