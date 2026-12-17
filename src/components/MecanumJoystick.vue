<script setup lang="ts">
import { computed, ref } from 'vue'
import type { TeleopDirection } from '@/composables/useTeleop'

const props = defineProps<{
  disabled: boolean
  vx: number
  vy: number
  maxLinear: number
  leftPressed: boolean
  rightPressed: boolean
}>()

const emit = defineEmits<{
  (e: 'analog', vxRatio: number, vyRatio: number): void
  (e: 'analog-end'): void
  (e: 'press', direction: TeleopDirection): void
  (e: 'release', direction: TeleopDirection): void
  (e: 'halt'): void
}>()

const padRef = ref<HTMLDivElement | null>(null)
const dragging = ref(false)
const activePointerId = ref<number | null>(null)
const knobNormX = ref(0) // 屏幕水平 [-1, 1]（左 -1, 右 +1）
const knobNormY = ref(0) // 屏幕垂直 [-1, 1]（上 -1, 下 +1）

const MAX_TRAVEL_PX = 44

/** 未拖拽时同步反映键盘输出的 (vx, vy) 方向，提供实时视觉反馈。 */
const displayOffset = computed(() => {
  if (dragging.value) {
    return {
      x: knobNormX.value * MAX_TRAVEL_PX,
      y: knobNormY.value * MAX_TRAVEL_PX
    }
  }
  const denom = Math.max(props.maxLinear, 1e-4)
  const nx = Math.max(-1, Math.min(1, -props.vy / denom))
  const ny = Math.max(-1, Math.min(1, -props.vx / denom))
  const len = Math.hypot(nx, ny)
  const scale = len > 1 ? 1 / len : 1
  return {
    x: nx * scale * MAX_TRAVEL_PX,
    y: ny * scale * MAX_TRAVEL_PX
  }
})

function updateFromPointer(event: PointerEvent): void {
  const el = padRef.value
  if (!el) return
  const rect = el.getBoundingClientRect()
  const cx = rect.left + rect.width / 2
  const cy = rect.top + rect.height / 2
  const maxR = Math.max(20, rect.width / 2 - 22)

  let nx = (event.clientX - cx) / maxR
  let ny = (event.clientY - cy) / maxR
  const norm = Math.hypot(nx, ny)
  if (norm > 1) {
    nx /= norm
    ny /= norm
  }
  knobNormX.value = nx
  knobNormY.value = ny

  // 屏幕向上 (-ny) => 前进 (+vx)，屏幕向左 (-nx) => 左横移 (+vy)
  const vxRatio = Math.abs(ny) < 0.05 ? 0 : -ny
  const vyRatio = Math.abs(nx) < 0.05 ? 0 : -nx
  emit('analog', vxRatio, vyRatio)
}

function onPointerDown(event: PointerEvent): void {
  if (props.disabled) return
  dragging.value = true
  activePointerId.value = event.pointerId
  ;(event.currentTarget as HTMLElement)?.setPointerCapture?.(event.pointerId)
  updateFromPointer(event)
}

function onPointerMove(event: PointerEvent): void {
  if (!dragging.value || event.pointerId !== activePointerId.value) return
  if (props.disabled) {
    stopDrag()
    return
  }
  updateFromPointer(event)
}

function stopDrag(): void {
  if (!dragging.value) return
  dragging.value = false
  activePointerId.value = null
  knobNormX.value = 0
  knobNormY.value = 0
  emit('analog-end')
}
</script>

<template>
  <div class="joy-wrap" :class="{ 'joy-wrap--off': disabled }">
    <div
      ref="padRef"
      class="joy-pad"
      role="application"
      aria-label="麦轮全向 2D 虚拟摇杆"
      @pointerdown.prevent="onPointerDown"
      @pointermove="onPointerMove"
      @pointerup="stopDrag"
      @pointercancel="stopDrag"
    >
      <svg class="joy-rings" viewBox="0 0 140 140" aria-hidden="true">
        <circle cx="70" cy="70" r="64" class="ring-outer" />
        <circle cx="70" cy="70" r="34" class="ring-inner" />
        <line x1="70" y1="8" x2="70" y2="132" class="axis" />
        <line x1="8" y1="70" x2="132" y2="70" class="axis" />
      </svg>

      <span class="dir dir--n">+X</span>
      <span class="dir dir--s">-X</span>
      <span class="dir dir--w">+Y</span>
      <span class="dir dir--e">-Y</span>

      <div
        class="knob"
        :class="{ 'knob--active': dragging || Math.hypot(vx, vy) > 0.01 }"
        :style="{ transform: `translate(${displayOffset.x}px, ${displayOffset.y}px)` }"
      ></div>
    </div>

    <div class="yaw-col">
      <button
        type="button"
        class="yaw-btn"
        :class="{ 'yaw-btn--on': leftPressed }"
        :disabled="disabled"
        @pointerdown.prevent="emit('press', 'left')"
        @pointerup="emit('release', 'left')"
        @pointerleave="emit('release', 'left')"
        @pointercancel="emit('release', 'left')"
      >
        <span class="yaw-glyph">↺</span>
        <span>左转 · A</span>
      </button>

      <button
        type="button"
        class="yaw-btn yaw-btn--stop"
        :disabled="disabled"
        @click="emit('halt')"
      >
        <span class="yaw-glyph">■</span>
        <span>停止 · 空格</span>
      </button>

      <button
        type="button"
        class="yaw-btn"
        :class="{ 'yaw-btn--on': rightPressed }"
        :disabled="disabled"
        @pointerdown.prevent="emit('press', 'right')"
        @pointerup="emit('release', 'right')"
        @pointerleave="emit('release', 'right')"
        @pointercancel="emit('release', 'right')"
      >
        <span class="yaw-glyph">↻</span>
        <span>右转 · D</span>
      </button>
    </div>
  </div>
</template>

<style scoped>
.joy-wrap {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-3);
}

.joy-wrap--off {
  opacity: 0.48;
}

.joy-pad {
  position: relative;
  width: 140px;
  height: 140px;
  flex: none;
  border-radius: 50%;
  background: var(--surface-inset);
  cursor: grab;
  touch-action: none;
  user-select: none;
}

.joy-pad:active {
  cursor: grabbing;
}

.joy-wrap--off .joy-pad {
  cursor: not-allowed;
}

.joy-rings {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  pointer-events: none;
}

.ring-outer {
  fill: none;
  stroke: var(--border-strong);
  stroke-width: 1.5;
}

.ring-inner {
  fill: none;
  stroke: var(--border-subtle);
  stroke-width: 1;
  stroke-dasharray: 3 3;
}

.axis {
  stroke: var(--border-subtle);
  stroke-width: 1;
}

.dir {
  position: absolute;
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
  pointer-events: none;
}

.dir--n {
  top: 4px;
  left: 50%;
  transform: translateX(-50%);
}

.dir--s {
  bottom: 4px;
  left: 50%;
  transform: translateX(-50%);
}

.dir--w {
  left: 5px;
  top: 50%;
  transform: translateY(-50%);
}

.dir--e {
  right: 5px;
  top: 50%;
  transform: translateY(-50%);
}

.knob {
  position: absolute;
  top: 50%;
  left: 50%;
  width: 34px;
  height: 34px;
  margin: -17px 0 0 -17px;
  border-radius: 50%;
  border: 2px solid var(--border-strong);
  background: var(--surface-panel);
  box-shadow: var(--shadow-panel);
  pointer-events: none;
  transition: border-color var(--dur-state) var(--ease-out),
    background-color var(--dur-state) var(--ease-out);
}

.knob--active {
  border-color: var(--series-linear);
  background: var(--surface-inset);
  box-shadow: 0 0 0 4px var(--armed-glow);
}

.yaw-col {
  flex: 1;
  display: flex;
  flex-direction: column;
  gap: var(--space-2);
}

.yaw-btn {
  display: flex;
  align-items: center;
  justify-content: center;
  gap: var(--space-2);
  height: 38px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  cursor: pointer;
  touch-action: none;
  user-select: none;
}

.yaw-btn--on {
  border-color: var(--series-linear);
  color: var(--series-linear);
}

.yaw-btn--stop {
  border-color: var(--status-fault);
  color: var(--status-fault);
}

.yaw-btn:disabled {
  cursor: not-allowed;
}

.yaw-glyph {
  font-size: var(--text-sm);
}
</style>
