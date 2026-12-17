import { describe, expect, it } from 'vitest'
import {
  applyPointOffset,
  applyPoseOffset,
  clampPlanarVelocity,
  niceGridStep,
  quaternionToYaw,
  screenToWorld,
  speedMagnitude,
  worldToScreen,
  wrapAngle
} from '@/utils/kinematics'

describe('kinematics utilities', () => {
  it('converts unit quaternion to expected yaw angle', () => {
    expect(quaternionToYaw({ x: 0, y: 0, z: 0, w: 1 })).toBeCloseTo(0, 6)
    const half = Math.PI / 4
    expect(quaternionToYaw({ x: 0, y: 0, z: Math.sin(half), w: Math.cos(half) })).toBeCloseTo(
      Math.PI / 2,
      6
    )
  })

  it('wraps angles into [-pi, pi]', () => {
    expect(wrapAngle(Math.PI * 3)).toBeCloseTo(Math.PI, 5)
    expect(wrapAngle(-Math.PI * 1.5)).toBeCloseTo(Math.PI / 2, 5)
  })

  it('clamps diagonal mecanum velocity while preserving direction', () => {
    const clamped = clampPlanarVelocity(0.5, 0.5, 0.5)
    expect(Math.hypot(clamped.vx, clamped.vy)).toBeCloseTo(0.5, 6)
    expect(clamped.vx).toBeCloseTo(clamped.vy, 6)

    const within = clampPlanarVelocity(0.2, 0.1, 0.5)
    expect(within).toEqual({ vx: 0.2, vy: 0.1 })
  })

  it('round-trips worldToScreen and screenToWorld coordinates', () => {
    const view = { scale: 120, ox: 1.5, oy: -0.75 }
    const [sx, sy] = worldToScreen(2.25, 0.4, view, 800, 600)
    const [wx, wy] = screenToWorld(sx, sy, view, 800, 600)
    expect(wx).toBeCloseTo(2.25, 6)
    expect(wy).toBeCloseTo(0.4, 6)
  })

  it('computes clean 1-2-5 grid steps and planar speed magnitude', () => {
    expect(niceGridStep(60, 120)).toBe(0.5)
    expect(niceGridStep(60, 30)).toBe(2)
    expect(speedMagnitude(3, 4)).toBeCloseTo(5, 6)
    expect(speedMagnitude(null, null)).toBeNull()
  })

  it('transforms local pose and trail points by initial robot placement offset', () => {
    // 车体局部向前走 1m，初始朝向偏置 +90° 且起点在 (2, 3) => 全局应在 (2, 4), yaw = +90°
    const pose = applyPoseOffset(1, 0, 0, 2, 3, 90)
    expect(pose.x).toBeCloseTo(2, 6)
    expect(pose.y).toBeCloseTo(4, 6)
    expect(pose.yaw).toBeCloseTo(Math.PI / 2, 6)

    const [px, py] = applyPointOffset(1, 0, 2, 3, 90)
    expect(px).toBeCloseTo(2, 6)
    expect(py).toBeCloseTo(4, 6)
  })
})
