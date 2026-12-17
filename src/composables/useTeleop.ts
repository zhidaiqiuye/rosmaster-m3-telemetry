/**
 * useTeleop —— 键盘 / 屏幕按钮 / 2D 虚拟摇杆麦轮全向遥控，统一转成 /cmd_vel 三自由度速度指令 (vx, vy, wz)。
 *
 * 安全约定：
 *   1. 必须先「解锁」才响应按键与摇杆，避免误触就开车；
 *   2. 按住按键或拖拽摇杆期间按 10 Hz 持续重复发布；
 *   3. 斜向移动或摇杆拖拽统一按单位圆限幅在当前档位线速度内；
 *   4. 松开、松手、空格、ESC、窗口失焦、标签页隐藏、断线，任一发生都立即补发零速；
 *   5. 断线或被另一端占用控制权时无法发布，状态直接回到「已锁定」。
 */
import { computed, onScopeDispose, reactive, watch } from 'vue'
import { TELEOP, type TeleopGearKey } from '@/config/topics'
import { clampPlanarVelocity } from '@/utils/kinematics'

export type TeleopDirection =
  | 'forward'
  | 'backward'
  | 'strafeLeft'
  | 'strafeRight'
  | 'left'
  | 'right'

export interface TeleopState {
  /** 是否已解锁，解锁后按键与摇杆才生效 */
  armed: boolean
  gear: TeleopGearKey
  /** 当前按住的方向键 */
  pressed: Record<TeleopDirection, boolean>
  /** 2D 虚拟摇杆是否处于激活拖拽态 */
  analogActive: boolean
  /** 最近一次发布的指令 */
  vx: number
  vy: number
  wz: number
  publishedAt: number | null
  error: string | null
}

const KEY_MAP: Record<string, TeleopDirection> = {
  KeyW: 'forward',
  ArrowUp: 'forward',
  KeyS: 'backward',
  ArrowDown: 'backward',
  KeyQ: 'strafeLeft',
  KeyE: 'strafeRight',
  KeyA: 'left',
  ArrowLeft: 'left',
  KeyD: 'right',
  ArrowRight: 'right'
}

/** 焦点在输入控件里时不拦截按键。 */
function isTypingTarget(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false
  const tag = target.tagName
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable
}

export function useTeleop(options: {
  connected: () => boolean
  lockedByOther?: () => boolean
  publish: (vx: number, vy: number, wz: number) => void
  onAcquire?: () => void
  onRelease?: () => void
}) {
  const state = reactive<TeleopState>({
    armed: false,
    gear: 'slow',
    pressed: {
      forward: false,
      backward: false,
      strafeLeft: false,
      strafeRight: false,
      left: false,
      right: false
    },
    analogActive: false,
    vx: 0,
    vy: 0,
    wz: 0,
    publishedAt: null,
    error: null
  })

  const analog = reactive({
    vxRatio: 0,
    vyRatio: 0
  })

  let timer: ReturnType<typeof setInterval> | null = null
  let burstTimers: Array<ReturnType<typeof setTimeout>> = []

  const gear = computed(
    () => TELEOP.gears.find((g) => g.key === state.gear) ?? TELEOP.gears[0]
  )

  const anyPressed = computed(
    () =>
      state.analogActive ||
      state.pressed.forward ||
      state.pressed.backward ||
      state.pressed.strafeLeft ||
      state.pressed.strafeRight ||
      state.pressed.left ||
      state.pressed.right
  )

  function clearInputs(): void {
    state.pressed.forward = false
    state.pressed.backward = false
    state.pressed.strafeLeft = false
    state.pressed.strafeRight = false
    state.pressed.left = false
    state.pressed.right = false
    state.analogActive = false
    analog.vxRatio = 0
    analog.vyRatio = 0
  }

  /** 按当前按键或摇杆向量算出三自由度目标速度，斜向合速度限幅在当前档位内。 */
  function targetTwist(): { vx: number; vy: number; wz: number } {
    const left = state.pressed.left ? 1 : 0
    const right = state.pressed.right ? 1 : 0
    const wz = (left - right) * gear.value.angular

    if (state.analogActive) {
      const clamped = clampPlanarVelocity(
        analog.vxRatio * gear.value.linear,
        analog.vyRatio * gear.value.strafe,
        gear.value.linear
      )
      return { vx: clamped.vx, vy: clamped.vy, wz }
    }

    const forward = state.pressed.forward ? 1 : 0
    const backward = state.pressed.backward ? 1 : 0
    const strafeLeft = state.pressed.strafeLeft ? 1 : 0
    const strafeRight = state.pressed.strafeRight ? 1 : 0

    const rawVx = (forward - backward) * gear.value.linear
    const rawVy = (strafeLeft - strafeRight) * gear.value.strafe
    const clamped = clampPlanarVelocity(rawVx, rawVy, gear.value.linear)

    return {
      vx: clamped.vx,
      vy: clamped.vy,
      wz
    }
  }

  function send(vx: number, vy: number, wz: number): void {
    try {
      options.publish(vx, vy, wz)
      state.vx = vx
      state.vy = vy
      state.wz = wz
      state.publishedAt = Date.now()
      state.error = null
    } catch (error) {
      state.error = error instanceof Error ? error.message : '指令发送失败'
      clearTimers()
      clearInputs()
    }
  }

  function clearTimers(): void {
    if (timer !== null) {
      clearInterval(timer)
      timer = null
    }
    burstTimers.forEach((t) => clearTimeout(t))
    burstTimers = []
  }

  function startLoop(): void {
    if (timer !== null) return
    burstTimers.forEach((t) => clearTimeout(t))
    burstTimers = []
    const first = targetTwist()
    send(first.vx, first.vy, first.wz)
    timer = setInterval(() => {
      if (!anyPressed.value) {
        halt()
        return
      }
      const next = targetTwist()
      send(next.vx, next.vy, next.wz)
    }, TELEOP.publishIntervalMs)
  }

  /** 立即停发并补发若干帧零速。 */
  function halt(): void {
    clearTimers()
    clearInputs()

    if (!options.connected() || !state.armed) {
      state.vx = 0
      state.vy = 0
      state.wz = 0
      return
    }
    for (let i = 0; i < TELEOP.stopBurstCount; i += 1) {
      burstTimers.push(setTimeout(() => send(0, 0, 0), i * TELEOP.publishIntervalMs))
    }
  }

  /** 外部强制锁定（例如全局急停、死手超时、ESC 或被其他窗口占用）。 */
  function forceDisarm(reason?: string): void {
    clearTimers()
    clearInputs()
    state.armed = false
    state.vx = 0
    state.vy = 0
    state.wz = 0
    if (reason) state.error = reason
  }

  function press(direction: TeleopDirection): void {
    if (!state.armed || !options.connected() || options.lockedByOther?.()) return
    state.pressed[direction] = true
    startLoop()
  }

  function release(direction: TeleopDirection): void {
    if (!state.pressed[direction]) return
    state.pressed[direction] = false
    if (!anyPressed.value) halt()
  }

  /** 2D 虚拟摇杆连续归一化输入（vxRatio, vyRatio ∈ [-1, 1]）。 */
  function setAnalogVector(vxRatio: number, vyRatio: number): void {
    if (!state.armed || !options.connected() || options.lockedByOther?.()) return
    const norm = Math.hypot(vxRatio, vyRatio)
    if (norm > 1) {
      analog.vxRatio = vxRatio / norm
      analog.vyRatio = vyRatio / norm
    } else {
      analog.vxRatio = vxRatio
      analog.vyRatio = vyRatio
    }
    state.analogActive = true
    startLoop()
  }

  function clearAnalogVector(): void {
    if (!state.analogActive) return
    state.analogActive = false
    analog.vxRatio = 0
    analog.vyRatio = 0
    if (!anyPressed.value) halt()
  }

  function setArmed(next: boolean): void {
    if (next && !options.connected()) {
      state.error = '未连接小车，无法解锁遥控'
      return
    }
    if (next && options.lockedByOther?.()) {
      state.error = '遥控控制权正被另一个浏览器窗口占用'
      return
    }
    state.error = null
    if (next) {
      try {
        options.onAcquire?.()
        state.armed = true
      } catch (error) {
        state.error = error instanceof Error ? error.message : '申请遥控权失败'
        state.armed = false
      }
    } else {
      halt()
      state.armed = false
      options.onRelease?.()
    }
  }

  function setGear(key: TeleopGearKey): void {
    state.gear = key
  }

  /* ------------------------------------------------------------ 键盘 */

  function onKeyDown(event: KeyboardEvent): void {
    if (!state.armed || isTypingTarget(event.target)) return
    if (event.code === 'Escape') {
      event.preventDefault()
      setArmed(false)
      return
    }
    if (event.code === 'Space') {
      event.preventDefault()
      if (!event.repeat) halt()
      return
    }
    const direction = KEY_MAP[event.code]
    if (!direction) return
    event.preventDefault()
    if (event.repeat) return
    press(direction)
  }

  function onKeyUp(event: KeyboardEvent): void {
    const direction = KEY_MAP[event.code]
    if (!direction) return
    release(direction)
  }

  /** 失焦或切走标签页时收不到 keyup，必须主动清键并停发。 */
  function onInterrupt(): void {
    if (anyPressed.value || state.armed) halt()
  }

  function attach(): void {
    window.addEventListener('keydown', onKeyDown)
    window.addEventListener('keyup', onKeyUp)
    window.addEventListener('blur', onInterrupt)
    document.addEventListener('visibilitychange', onInterrupt)
  }

  function detach(): void {
    window.removeEventListener('keydown', onKeyDown)
    window.removeEventListener('keyup', onKeyUp)
    window.removeEventListener('blur', onInterrupt)
    document.removeEventListener('visibilitychange', onInterrupt)
  }

  watch(
    () => options.connected(),
    (connected) => {
      if (!connected) {
        forceDisarm()
      }
    }
  )

  attach()

  onScopeDispose(() => {
    detach()
    clearTimers()
  })

  return {
    state,
    gear,
    anyPressed,
    targetTwist,
    press,
    release,
    setAnalogVector,
    clearAnalogVector,
    halt,
    forceDisarm,
    setArmed,
    setGear
  }
}
