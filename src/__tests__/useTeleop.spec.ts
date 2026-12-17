import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { effectScope, ref } from 'vue'
import { useTeleop } from '@/composables/useTeleop'
import { TELEOP } from '@/config/topics'

describe('useTeleop omnidirectional safety controls', () => {
  beforeEach(() => {
    vi.useFakeTimers()
  })

  afterEach(() => {
    vi.useRealTimers()
  })

  it('blocks driving until armed and clamps diagonal W+Q mecanum velocity', () => {
    const connected = ref(true)
    const published: Array<[number, number, number]> = []
    const onAcquire = vi.fn()
    const onRelease = vi.fn()

    const scope = effectScope()
    const teleop = scope.run(() =>
      useTeleop({
        connected: () => connected.value,
        publish: (vx, vy, wz) => published.push([vx, vy, wz]),
        onAcquire,
        onRelease
      })
    )!

    // 未解锁时按住前进不应发布任何指令
    teleop.press('forward')
    expect(published).toHaveLength(0)

    // 解锁后按 Q（左平移）与 W（前进）
    teleop.setArmed(true)
    expect(onAcquire).toHaveBeenCalledTimes(1)
    teleop.setGear('normal') // linear = 0.5, strafe = 0.5
    teleop.press('strafeLeft')
    expect(published[0]).toEqual([0, 0.5, 0])

    teleop.press('forward')
    vi.advanceTimersByTime(TELEOP.publishIntervalMs)
    const latest = published[published.length - 1]
    expect(Math.hypot(latest[0], latest[1])).toBeCloseTo(0.5, 5)
    expect(latest[0]).toBeGreaterThan(0)
    expect(latest[1]).toBeGreaterThan(0)

    // 全部松开后立即补发 stopBurstCount 帧零速
    published.length = 0
    teleop.release('forward')
    teleop.release('strafeLeft')
    vi.advanceTimersByTime(TELEOP.stopBurstCount * TELEOP.publishIntervalMs)
    expect(published).toHaveLength(TELEOP.stopBurstCount)
    expect(published.every(([vx, vy, wz]) => vx === 0 && vy === 0 && wz === 0)).toBe(true)

    scope.stop()
  })

  it('halts on window blur and disarms when disconnected', () => {
    const connected = ref(true)
    const published: Array<[number, number, number]> = []

    const scope = effectScope()
    const teleop = scope.run(() =>
      useTeleop({
        connected: () => connected.value,
        publish: (vx, vy, wz) => published.push([vx, vy, wz])
      })
    )!

    teleop.setArmed(true)
    teleop.press('right')
    expect(published[0][2]).toBeLessThan(0)

    // 窗口失焦触发自动补发零速
    published.length = 0
    window.dispatchEvent(new Event('blur'))
    vi.advanceTimersByTime(TELEOP.stopBurstCount * TELEOP.publishIntervalMs)
    expect(published.length).toBe(TELEOP.stopBurstCount)
    expect(published[0]).toEqual([0, 0, 0])

    // 断线自动回到已锁定
    connected.value = false
    vi.runAllTimers()
    // 触发 watch 刷新
    return Promise.resolve().then(() => {
      expect(teleop.state.armed).toBe(false)
      scope.stop()
    })
  })

  it('prevents arming when another client holds the control lease', () => {
    const scope = effectScope()
    const teleop = scope.run(() =>
      useTeleop({
        connected: () => true,
        lockedByOther: () => true,
        publish: vi.fn()
      })
    )!

    teleop.setArmed(true)
    expect(teleop.state.armed).toBe(false)
    expect(teleop.state.error).toContain('占用')
    scope.stop()
  })

  it('supports continuous 2D analog joystick vector with unit clamping and Escape lockout', () => {
    const published: Array<[number, number, number]> = []
    const onRelease = vi.fn()

    const scope = effectScope()
    const teleop = scope.run(() =>
      useTeleop({
        connected: () => true,
        publish: (vx, vy, wz) => published.push([vx, vy, wz]),
        onRelease
      })
    )!

    // 未解锁时摇杆输入被忽略
    teleop.setAnalogVector(0.8, 0.8)
    expect(published).toHaveLength(0)

    teleop.setArmed(true)
    teleop.setGear('normal') // linear = 0.5
    teleop.setAnalogVector(1.0, 1.0) // 超出单位圆应被归一化到 0.5 模长
    expect(published.length).toBeGreaterThan(0)
    const [vx, vy, wz] = published[published.length - 1]
    expect(Math.hypot(vx, vy)).toBeCloseTo(0.5, 5)
    expect(wz).toBe(0)

    // 松手回中应补发零速
    published.length = 0
    teleop.clearAnalogVector()
    vi.advanceTimersByTime(TELEOP.stopBurstCount * TELEOP.publishIntervalMs)
    expect(published).toHaveLength(TELEOP.stopBurstCount)
    expect(published.every(([x, y, z]) => x === 0 && y === 0 && z === 0)).toBe(true)

    // 按 ESC 立即锁定并释放控制权
    window.dispatchEvent(new KeyboardEvent('keydown', { code: 'Escape' }))
    expect(teleop.state.armed).toBe(false)
    expect(onRelease).toHaveBeenCalledTimes(1)

    scope.stop()
  })
})
