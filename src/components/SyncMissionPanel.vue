<script setup lang="ts">
import { reactive } from 'vue'
import type { SyncMissionRequest, SyncMissionState } from '@/config/topics'

const props = defineProps<{
  connected: boolean
  targetIds: string[]
  targetLabel: string
  mission: SyncMissionState
}>()

const emit = defineEmits<{
  (e: 'start-mission', req: SyncMissionRequest): void
  (e: 'stop-mission'): void
}>()

const form = reactive({
  vx: 0.35,
  vy: 0,
  wz: 0,
  durationSec: 5.0,
  useDistance: true,
  distanceM: 1.5
})

function applyPreset(
  vx: number,
  vy: number,
  wz: number,
  durationSec: number,
  distanceM: number | null
): void {
  form.vx = vx
  form.vy = vy
  form.wz = wz
  form.durationSec = durationSec
  form.useDistance = distanceM !== null
  if (distanceM !== null) form.distanceM = distanceM
}

function launch(): void {
  if (!props.connected || props.targetIds.length === 0) return
  emit('start-mission', {
    robotIds: [...props.targetIds],
    vx: Number(form.vx) || 0,
    vy: Number(form.vy) || 0,
    wz: Number(form.wz) || 0,
    durationSec: Math.max(0.2, Math.min(30, Number(form.durationSec) || 3)),
    distanceM: form.useDistance ? Math.max(0.1, Number(form.distanceM) || 1.0) : null
  })
}
</script>

<template>
  <div class="mission-box">
    <p class="target-line">
      目标：<b>{{ targetLabel || '未选中车辆' }}</b>
    </p>

    <div class="presets">
      <button
        type="button"
        class="preset-btn"
        :disabled="mission.active"
        @click="applyPreset(0.35, 0, 0, 6.0, 1.5)"
      >
        同步前进 1.5m
      </button>
      <button
        type="button"
        class="preset-btn"
        :disabled="mission.active"
        @click="applyPreset(0, 0.3, 0, 5.0, 1.0)"
      >
        同步左移 1.0m
      </button>
      <button
        type="button"
        class="preset-btn"
        :disabled="mission.active"
        @click="applyPreset(0, 0, 0.8, 2.0, null)"
      >
        同步转 90°
      </button>
    </div>

    <div class="fields">
      <label class="f">
        <span>vx (m/s)</span>
        <input v-model.number="form.vx" type="number" step="0.05" min="-0.8" max="0.8" class="in" :disabled="mission.active" />
      </label>
      <label class="f">
        <span>vy (m/s)</span>
        <input v-model.number="form.vy" type="number" step="0.05" min="-0.8" max="0.8" class="in" :disabled="mission.active" />
      </label>
      <label class="f">
        <span>wz (rad/s)</span>
        <input v-model.number="form.wz" type="number" step="0.1" min="-2.0" max="2.0" class="in" :disabled="mission.active" />
      </label>
      <label class="f">
        <span>最长时长 (s)</span>
        <input v-model.number="form.durationSec" type="number" step="0.5" min="0.5" max="30" class="in" :disabled="mission.active" />
      </label>
      <label class="f f--span2">
        <span class="chk-row">
          <input v-model="form.useDistance" type="checkbox" :disabled="mission.active" />
          <span>达到里程自动停稳 (m)</span>
        </span>
        <input
          v-model.number="form.distanceM"
          type="number"
          step="0.2"
          min="0.1"
          max="30"
          class="in"
          :disabled="mission.active || !form.useDistance"
        />
      </label>
    </div>

    <div v-if="mission.active" class="running">
      <div class="prog">
        <div class="prog__bar" :style="{ width: `${Math.round(mission.progress * 100)}%` }"></div>
      </div>
      <div class="running__meta tabular">
        <span>同步执行中（{{ mission.robotIds.length }} 辆）</span>
        <span>剩余 {{ mission.remainingSec.toFixed(1) }}s</span>
      </div>
      <button type="button" class="act-btn act-btn--stop" @click="emit('stop-mission')">
        ■ 立即中止并刹停
      </button>
    </div>

    <button
      v-else
      type="button"
      class="act-btn act-btn--go"
      :disabled="!connected || targetIds.length === 0"
      @click="launch"
    >
      ▶ 同步一起出发（{{ targetIds.length }} 辆）
    </button>
  </div>
</template>

<style scoped>
.mission-box {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.target-line {
  margin: 0;
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.target-line b {
  color: var(--text-primary);
}

.presets {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 5px;
}

.preset-btn {
  height: 26px;
  padding: 0 4px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-sans);
  font-size: 11px;
  cursor: pointer;
}

.preset-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.fields {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
}

.f {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 10px;
  color: var(--text-muted);
}

.f--span2 {
  grid-column: span 2;
}

.chk-row {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  cursor: pointer;
}

.in {
  height: 28px;
  padding: 0 6px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  width: 100%;
}

.in:disabled {
  opacity: 0.5;
}

.running {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.prog {
  height: 6px;
  border-radius: 3px;
  background: var(--surface-inset);
  overflow: hidden;
}

.prog__bar {
  height: 100%;
  background: var(--series-linear);
  transition: width 120ms linear;
}

.running__meta {
  display: flex;
  justify-content: space-between;
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}

.act-btn {
  height: 34px;
  border-radius: var(--radius);
  font-family: var(--font-sans);
  font-size: var(--text-sm);
  font-weight: 600;
  cursor: pointer;
}

.act-btn--go {
  border: var(--border-w) solid var(--status-live);
  background: rgba(79, 178, 134, 0.16);
  color: var(--status-live);
}

.act-btn--go:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.act-btn--stop {
  border: var(--border-w) solid var(--status-fault);
  background: var(--status-fault);
  color: var(--on-danger);
}
</style>
