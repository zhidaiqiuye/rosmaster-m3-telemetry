<script setup lang="ts">
import { computed, ref } from 'vue'
import { TELEOP, type SyncMissionRequest, type SyncMissionState } from '@/config/topics'
import type { TeleopDirection, TeleopState } from '@/composables/useTeleop'
import MecanumJoystick from '@/components/MecanumJoystick.vue'
import SyncMissionPanel from '@/components/SyncMissionPanel.vue'

const props = defineProps<{
  state: TeleopState
  targetName: string
  targetColor: string
  targetIds: string[]
  mission: SyncMissionState
  connected: boolean
  lockedByOther: boolean
  notice: string | null
  anyPressed: boolean
  gearLabel: string
  gearLinear: number
  gearAngular: number
}>()

const emit = defineEmits<{
  (e: 'arm', value: boolean): void
  (e: 'gear', key: string): void
  (e: 'press', direction: TeleopDirection): void
  (e: 'release', direction: TeleopDirection): void
  (e: 'analog', vxRatio: number, vyRatio: number): void
  (e: 'analog-end'): void
  (e: 'halt'): void
  (e: 'start-mission', req: SyncMissionRequest): void
  (e: 'stop-mission'): void
}>()

const controlMode = ref<'joystick' | 'keys' | 'mission'>('joystick')

const canArm = computed(() => props.connected && !props.lockedByOther)

const directionButtons: Array<{ dir: TeleopDirection; label: string; key: string; glyph: string }> = [
  { dir: 'strafeLeft', label: '左移', key: 'Q', glyph: '↖' },
  { dir: 'forward', label: '前进', key: 'W', glyph: '▲' },
  { dir: 'strafeRight', label: '右移', key: 'E', glyph: '↗' },
  { dir: 'left', label: '左转', key: 'A', glyph: '↺' },
  { dir: 'right', label: '右转', key: 'D', glyph: '↻' },
  { dir: 'backward', label: '后退', key: 'S', glyph: '▼' }
]

const statusText = computed(() => {
  if (!props.connected) return '未连接，遥控不可用'
  if (props.lockedByOther) return '另一窗口正持有遥控权'
  if (!props.state.armed) return '已锁定，按键与摇杆不生效'
  return props.anyPressed ? '正在下发全向速度指令' : '已解锁 · W/A/S/D/Q/E 或摇杆行驶'
})

const statusClass = computed(() => {
  if (!props.connected) return 'chip--missing'
  if (props.lockedByOther || !props.state.armed) return 'chip--stale'
  return props.anyPressed ? 'chip--live' : 'chip--armed'
})

function barStyle(value: number, max: number): Record<string, string> {
  const ratio = Math.max(-1, Math.min(1, value / Math.max(max, 1e-4)))
  const widthPct = Math.abs(ratio) * 50
  const leftPct = ratio >= 0 ? 50 : 50 - widthPct
  return { left: `${leftPct}%`, width: `${widthPct}%` }
}
</script>

<template>
  <section class="panel" :class="{ 'panel--armed': state.armed }">
    <header class="panel__head">
      <div class="head__left">
        <span v-if="state.armed" class="armed-dot" aria-hidden="true"></span>
        <span v-else class="target-dot" :style="{ background: targetColor }" aria-hidden="true"></span>
        <h2 class="panel__title">遥控 · {{ targetName || '未选中' }}</h2>
      </div>

      <div class="mode-switch" role="tablist" aria-label="操控视图">
        <button
          type="button"
          class="mode-btn"
          :class="{ 'mode-btn--on': controlMode === 'joystick' }"
          @click="controlMode = 'joystick'"
        >
          摇杆
        </button>
        <button
          type="button"
          class="mode-btn"
          :class="{ 'mode-btn--on': controlMode === 'keys' }"
          @click="controlMode = 'keys'"
        >
          按键
        </button>
        <button
          type="button"
          class="mode-btn"
          :class="{ 'mode-btn--on': controlMode === 'mission' }"
          @click="controlMode = 'mission'"
        >
          一起出发
        </button>
      </div>
    </header>

    <div class="panel__body">
      <SyncMissionPanel
        v-if="controlMode === 'mission'"
        :connected="connected"
        :target-ids="targetIds"
        :target-label="targetName"
        :mission="mission"
        @start-mission="(req) => emit('start-mission', req)"
        @stop-mission="emit('stop-mission')"
      />

      <template v-else>
      <div class="row">
        <button
          type="button"
          class="arm"
          :class="{ 'arm--on': state.armed }"
          :disabled="!canArm && !state.armed"
          :aria-pressed="state.armed"
          @click="emit('arm', !state.armed)"
        >
          {{ state.armed ? '已解锁 · ESC 锁定' : '解锁遥控' }}
        </button>

        <div class="gears" role="radiogroup" aria-label="速度档位">
          <button
            v-for="g in TELEOP.gears"
            :key="g.key"
            type="button"
            role="radio"
            class="gear"
            :class="{ 'gear--on': state.gear === g.key }"
            :aria-checked="state.gear === g.key"
            :disabled="!state.armed"
            @click="emit('gear', g.key)"
          >
            {{ g.label }}
          </button>
        </div>
      </div>

      <MecanumJoystick
        v-if="controlMode === 'joystick'"
        :disabled="!state.armed"
        :vx="state.vx"
        :vy="state.vy"
        :max-linear="gearLinear"
        :left-pressed="state.pressed.left"
        :right-pressed="state.pressed.right"
        @analog="(vxr, vyr) => emit('analog', vxr, vyr)"
        @analog-end="emit('analog-end')"
        @press="(d) => emit('press', d)"
        @release="(d) => emit('release', d)"
        @halt="emit('halt')"
      />

      <div v-else class="pad" :class="{ 'pad--off': !state.armed }">
        <button
          v-for="btn in directionButtons"
          :key="btn.dir"
          type="button"
          class="pad__btn"
          :class="[`pad__btn--${btn.dir}`, { 'pad__btn--on': state.pressed[btn.dir] }]"
          :disabled="!state.armed"
          :aria-label="btn.label"
          @pointerdown.prevent="emit('press', btn.dir)"
          @pointerup="emit('release', btn.dir)"
          @pointerleave="emit('release', btn.dir)"
          @pointercancel="emit('release', btn.dir)"
          @keydown.enter.prevent="emit('press', btn.dir)"
          @keyup.enter="emit('release', btn.dir)"
        >
          <span class="pad__glyph" aria-hidden="true">{{ btn.glyph }}</span>
          <span class="pad__key">{{ btn.label }} · {{ btn.key }}</span>
        </button>

        <button
          type="button"
          class="pad__btn pad__btn--stop"
          :disabled="!state.armed"
          aria-label="停止"
          @click="emit('halt')"
        >
          <span class="pad__glyph" aria-hidden="true">■</span>
          <span class="pad__key">停止 · 空格</span>
        </button>
      </div>

      <dl class="readout">
        <div class="cell">
          <dt>vx</dt>
          <dd class="tabular">{{ state.vx.toFixed(2) }}</dd>
          <div class="meter">
            <span class="meter__zero"></span>
            <span class="meter__fill meter__fill--vx" :style="barStyle(state.vx, gearLinear)"></span>
          </div>
        </div>
        <div class="cell">
          <dt>vy</dt>
          <dd class="tabular">{{ state.vy.toFixed(2) }}</dd>
          <div class="meter">
            <span class="meter__zero"></span>
            <span class="meter__fill meter__fill--vy" :style="barStyle(state.vy, gearLinear)"></span>
          </div>
        </div>
        <div class="cell">
          <dt>wz</dt>
          <dd class="tabular">{{ state.wz.toFixed(2) }}</dd>
          <div class="meter">
            <span class="meter__zero"></span>
            <span class="meter__fill meter__fill--wz" :style="barStyle(state.wz, gearAngular)"></span>
          </div>
        </div>
      </dl>

      <div class="foot">
        <span class="chip" :class="statusClass">{{ statusText }}</span>
        <span class="gear-cap tabular">{{ gearLabel }} {{ gearLinear.toFixed(1) }}m/s</span>
      </div>
      </template>

      <p v-if="state.error" class="err">{{ state.error }}</p>
      <p v-else-if="notice" class="err">{{ notice }}</p>
    </div>
  </section>
</template>

<style scoped>
.panel {
  display: flex;
  flex-direction: column;
  background: var(--surface-panel);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  box-shadow: var(--shadow-panel);
  transition: border-color var(--dur-state) var(--ease-out),
    box-shadow var(--dur-state) var(--ease-out);
}

.panel--armed {
  border-color: var(--status-warn);
  box-shadow: 0 0 0 1px var(--status-warn), 0 0 18px var(--armed-glow);
}

.panel__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: var(--space-2) var(--space-3);
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.head__left {
  display: flex;
  align-items: center;
  gap: 6px;
}

.armed-dot,
.target-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
}

.armed-dot {
  background: var(--status-warn);
  animation: pulse-warn 1.4s ease-in-out infinite;
}

@keyframes pulse-warn {
  0%,
  100% {
    opacity: 1;
    transform: scale(1);
  }
  50% {
    opacity: 0.45;
    transform: scale(0.85);
  }
}

.panel__title {
  margin: 0;
  font-size: var(--text-base);
  font-weight: 600;
}

.mode-switch {
  display: inline-flex;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  overflow: hidden;
}

.mode-btn {
  height: 24px;
  padding: 0 var(--space-2);
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.mode-btn--on {
  background: var(--surface-inset);
  color: var(--text-primary);
  font-weight: 600;
}

.panel__body {
  display: flex;
  flex-direction: column;
  gap: var(--space-2);
  padding: var(--space-3);
}

.row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: var(--space-2);
}

.arm {
  height: 30px;
  padding: 0 var(--space-3);
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: transparent;
  color: var(--text-primary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  font-weight: 600;
  cursor: pointer;
}

.arm--on {
  border-color: var(--status-warn);
  background: var(--armed-glow);
  color: var(--status-warn);
}

.arm:disabled {
  color: var(--text-muted);
  border-color: var(--border-subtle);
  cursor: not-allowed;
}

.gears {
  display: flex;
  gap: var(--space-1);
}

.gear {
  height: 30px;
  padding: 0 var(--space-2);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.gear--on {
  border-color: var(--series-linear);
  color: var(--series-linear);
}

.gear:disabled {
  color: var(--text-muted);
  cursor: not-allowed;
  opacity: 0.6;
}

.pad {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  grid-template-areas:
    'strafeLeft forward strafeRight'
    'left stop right'
    '. backward .';
  gap: 6px;
}

.pad--off {
  opacity: 0.45;
}

.pad__btn {
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 1px;
  min-height: 44px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-sans);
  cursor: pointer;
  touch-action: none;
  user-select: none;
}

.pad__btn--strafeLeft {
  grid-area: strafeLeft;
}

.pad__btn--forward {
  grid-area: forward;
}

.pad__btn--strafeRight {
  grid-area: strafeRight;
}

.pad__btn--backward {
  grid-area: backward;
}

.pad__btn--left {
  grid-area: left;
}

.pad__btn--right {
  grid-area: right;
}

.pad__btn--stop {
  grid-area: stop;
  border-color: var(--status-fault);
  color: var(--status-fault);
}

.pad__btn--on {
  border-color: var(--series-linear);
  background: var(--surface-panel);
  color: var(--series-linear);
  transform: scale(0.97);
}

.pad__btn:disabled {
  cursor: not-allowed;
}

.pad__glyph {
  font-size: var(--text-base);
  line-height: 1;
}

.pad__key {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}

.readout {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
  margin: 0;
}

.cell {
  padding: 6px var(--space-2);
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
}

.cell dt {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}

.cell dd {
  margin: 1px 0 4px;
  font-family: var(--font-mono);
  font-size: var(--text-base);
  font-weight: 600;
}

.meter {
  position: relative;
  height: 4px;
  border-radius: 2px;
  background: var(--border-subtle);
  overflow: hidden;
}

.meter__zero {
  position: absolute;
  top: 0;
  bottom: 0;
  left: 50%;
  width: 1px;
  background: var(--text-muted);
}

.meter__fill {
  position: absolute;
  top: 0;
  bottom: 0;
  border-radius: 2px;
}

.meter__fill--vx {
  background: var(--series-linear);
}

.meter__fill--vy {
  background: var(--series-strafe);
}

.meter__fill--wz {
  background: var(--series-angular);
}

.foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
}

.gear-cap {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-muted);
}

.chip {
  display: inline-block;
  padding: 2px var(--space-2);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.chip--live {
  border-color: var(--status-live);
  color: var(--status-live);
}

.chip--armed {
  border-color: var(--status-warn);
  color: var(--status-warn);
}

.chip--stale {
  border-color: var(--border-strong);
  color: var(--text-secondary);
}

.chip--missing {
  border-color: var(--status-fault);
  color: var(--status-fault);
}

.err {
  margin: 0;
  font-size: var(--text-xs);
  color: var(--status-fault);
}
</style>
