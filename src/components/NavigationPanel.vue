<script setup lang="ts">
import { computed, reactive, ref, watch } from 'vue'
import type {
  LidarScanData,
  NavGoalRequest,
  NavigationState,
  NavMode,
  NavStatus
} from '@/config/topics'

const props = defineProps<{
  robotName: string
  robotColor: string
  connected: boolean
  nav2Ready?: boolean
  navigation: NavigationState
  lidar: LidarScanData
  draftGoal: { x: number; y: number } | null
}>()

const emit = defineEmits<{
  (e: 'start', req: NavGoalRequest): void
  (e: 'cancel'): void
  (e: 'update-draft', goal: { x: number; y: number } | null): void
}>()

const form = reactive({
  mode: 'local_vfh' as NavMode,
  frameId: 'map',
  x: 2.8,
  y: 0.0,
  useYaw: false,
  yawDeg: 0,
  maxSpeed: 0.3,
  safetyDist: 0.45,
  avoidObstacles: true
})

watch(
  () => props.draftGoal,
  (g) => {
    if (g) {
      form.x = Number(g.x.toFixed(2))
      form.y = Number(g.y.toFixed(2))
    }
  }
)

const STATUS_META: Record<NavStatus, { label: string; tone: string }> = {
  idle: { label: '空闲', tone: 'muted' },
  navigating: { label: '导航中', tone: 'ok' },
  avoiding: { label: '雷达绕障', tone: 'warn' },
  reached: { label: '✓ 已到达', tone: 'ok' },
  blocked: { label: '路径受阻', tone: 'fault' },
  stuck: { label: '卡死保护', tone: 'fault' },
  lidar_stale: { label: '雷达离线', tone: 'fault' },
  cancelled: { label: '已取消', tone: 'muted' }
}

const initialDistance = ref<number | null>(null)
const bannerDismissed = ref(false)

watch(
  () => [props.navigation.active, props.navigation.distanceRemaining] as const,
  ([active, dist], prev) => {
    const wasActive = prev?.[0] ?? false
    if (!active) {
      if (props.navigation.state !== 'reached') {
        initialDistance.value = null
      }
      return
    }
    if (!wasActive) {
      initialDistance.value = dist !== null && dist > 0.05 ? dist : null
    } else if (initialDistance.value === null && dist !== null && dist > 0.05) {
      initialDistance.value = dist
    }
  },
  { immediate: true }
)

watch(
  () => [props.navigation.state, props.navigation.message] as const,
  () => {
    bannerDismissed.value = false
  }
)

const isResultBannerState = computed(() =>
  ['reached', 'blocked', 'stuck', 'lidar_stale'].includes(props.navigation.state)
)

const progressPct = computed(() => {
  if (props.navigation.state === 'reached') return 100
  const init = initialDistance.value
  const remain = props.navigation.distanceRemaining
  if (init === null || init <= 0 || remain === null || remain === undefined) return 0
  return Math.max(0, Math.min(100, Math.round((1 - remain / init) * 100)))
})

const elapsedText = computed(() => {
  const sec = props.navigation.elapsedSec
  return sec === null || sec === undefined ? null : `${sec.toFixed(1)}s`
})

const badge = computed(() => STATUS_META[props.navigation.state] ?? STATUS_META.idle)

const minObstacleText = computed(() => {
  const d = props.navigation.minObstacleDist ?? props.lidar.minRange
  return d === null || d === undefined ? '--' : `${d.toFixed(2)} m`
})

const remainText = computed(() => {
  const d = props.navigation.distanceRemaining
  return d === null || d === undefined ? '--' : `${d.toFixed(2)} m`
})

function onCoordInput(): void {
  if (Number.isFinite(form.x) && Number.isFinite(form.y)) {
    emit('update-draft', { x: Number(form.x), y: Number(form.y) })
  }
}

function submitNav(): void {
  const req: NavGoalRequest = {
    mode: form.mode,
    frameId: form.frameId,
    x: Number(form.x) || 0,
    y: Number(form.y) || 0,
    yawDeg: form.useYaw ? Number(form.yawDeg) || 0 : null,
    maxSpeed: Math.max(0.1, Math.min(0.8, Number(form.maxSpeed) || 0.3)),
    safetyDist: Math.max(0.25, Math.min(1.2, Number(form.safetyDist) || 0.45)),
    avoidObstacles: Boolean(form.avoidObstacles)
  }
  emit('start', req)
}
</script>

<template>
  <section class="panel">
    <header class="panel__head">
      <div class="head__left">
        <span class="dot" :style="{ background: robotColor }"></span>
        <h2 class="panel__title">雷达避障自主导航</h2>
        <span v-if="robotName" class="panel__target">{{ robotName }}</span>
      </div>
      <span class="badge" :class="`badge--${badge.tone}`">{{ badge.label }}</span>
    </header>

    <div class="body">
      <div class="mode-switch" role="tablist" aria-label="避障导航模式">
        <button
          type="button"
          class="mode-btn"
          :class="{ 'mode-btn--active': form.mode === 'local_vfh' }"
          :disabled="navigation.active"
          @click="form.mode = 'local_vfh'"
        >
          工作台无图避障
        </button>
        <button
          type="button"
          class="mode-btn"
          :class="{ 'mode-btn--active': form.mode === 'nav2' }"
          :disabled="navigation.active"
          @click="form.mode = 'nav2'"
        >
          车端 Nav2
        </button>
      </div>

      <div class="coord-grid">
        <label class="field">
          <span>目标 X (m)</span>
          <input
            v-model.number="form.x"
            type="number"
            step="0.1"
            class="input tabular"
            :disabled="navigation.active"
            @input="onCoordInput"
          />
        </label>
        <label class="field">
          <span>目标 Y (m)</span>
          <input
            v-model.number="form.y"
            type="number"
            step="0.1"
            class="input tabular"
            :disabled="navigation.active"
            @input="onCoordInput"
          />
        </label>
        <label class="field">
          <span class="yaw-label">
            <input v-model="form.useYaw" type="checkbox" :disabled="navigation.active" />
            <span>朝向 (°)</span>
          </span>
          <input
            v-model.number="form.yawDeg"
            type="number"
            step="15"
            min="-180"
            max="180"
            class="input tabular"
            :disabled="!form.useYaw || navigation.active"
          />
        </label>
      </div>

      <div v-if="form.mode === 'local_vfh'" class="param-row">
        <label class="field">
          <span>巡航速度 (m/s)</span>
          <input
            v-model.number="form.maxSpeed"
            type="number"
            step="0.05"
            min="0.1"
            max="0.8"
            class="input tabular"
            :disabled="navigation.active"
          />
        </label>
        <label class="field">
          <span>避障安全距 (m)</span>
          <input
            v-model.number="form.safetyDist"
            type="number"
            step="0.05"
            min="0.25"
            max="1.2"
            class="input tabular"
            :disabled="navigation.active"
          />
        </label>
        <label class="avoid-toggle">
          <input v-model="form.avoidObstacles" type="checkbox" :disabled="navigation.active" />
          <span>启用雷达避障</span>
        </label>
      </div>

      <div v-else class="nav2-row">
        <label class="field">
          <span>目标坐标系 (frame_id)</span>
          <select v-model="form.frameId" class="input" :disabled="navigation.active">
            <option value="map">map（SLAM/AMCL 全局图）</option>
            <option value="odom">odom（里程计坐标系）</option>
          </select>
        </label>
        <span class="nav2-tip" :class="nav2Ready ? 'nav2-tip--ok' : 'nav2-tip--warn'">
          {{ nav2Ready ? '● 车端 Nav2 就绪，下发 /goal_pose 自动规划避障' : '○ 未检测到车端 Nav2 节点' }}
        </span>
      </div>

      <div class="metrics tabular">
        <div class="metric">
          <span class="metric__k">剩余距离</span>
          <span class="metric__v">{{ remainText }}</span>
        </div>
        <div class="metric">
          <span class="metric__k">最近障碍</span>
          <span
            class="metric__v"
            :class="{
              'metric__v--danger':
                (navigation.minObstacleDist ?? lidar.minRange ?? 99) < form.safetyDist
            }"
          >
            {{ minObstacleText }}
          </span>
        </div>
      </div>

      <div v-if="navigation.active" class="progress-wrap">
        <div class="progress-meta tabular">
          <span>导航进度 {{ progressPct }}%</span>
          <span v-if="elapsedText">耗时 {{ elapsedText }}</span>
        </div>
        <div class="progress-track">
          <div class="progress-bar" :style="{ width: `${progressPct}%` }"></div>
        </div>
      </div>

      <div
        v-if="isResultBannerState && !bannerDismissed"
        class="result-banner"
        :class="navigation.state === 'reached' ? 'result-banner--ok' : 'result-banner--fault'"
        role="status"
      >
        <span class="result-banner__text">
          {{ navigation.state === 'reached' ? '✓ ' : '⚠ ' }}{{ navigation.message || badge.label }}
        </span>
        <button
          type="button"
          class="result-banner__close"
          aria-label="关闭提示"
          @click="bannerDismissed = true"
        >
          ×
        </button>
      </div>
      <p v-else-if="navigation.message" class="msg">{{ navigation.message }}</p>
      <p v-else class="msg msg--hint">
        可在地图工具栏点击「点击选点」直接拾取目标，或手动输入坐标后出发
      </p>

      <div class="actions">
        <button
          v-if="!navigation.active"
          type="button"
          class="btn btn--go"
          :disabled="!connected || !robotName"
          @click="submitNav"
        >
          {{ form.mode === 'nav2' ? '下发车端 Nav2 目标' : '开始避障导航' }}
        </button>
        <button v-else type="button" class="btn btn--stop" @click="emit('cancel')">
          取消导航并刹停
        </button>
      </div>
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
}

.panel__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: 6px var(--space-3);
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.head__left {
  display: flex;
  align-items: center;
  gap: 6px;
}

.dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
}

.panel__title {
  margin: 0;
  font-size: var(--text-base);
  font-weight: 600;
}

.panel__target {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-muted);
}

.badge {
  padding: 2px 7px;
  border-radius: var(--radius);
  font-size: 11px;
  font-weight: 600;
  border: var(--border-w) solid transparent;
}

.badge--muted {
  color: var(--text-muted);
  background: var(--surface-inset);
  border-color: var(--border-subtle);
}

.badge--ok {
  color: var(--status-ok, #4fb286);
  background: rgba(79, 178, 134, 0.14);
  border-color: rgba(79, 178, 134, 0.45);
}

.badge--warn {
  color: var(--status-warn, #f0a43a);
  background: rgba(240, 164, 58, 0.16);
  border-color: rgba(240, 164, 58, 0.5);
}

.badge--fault {
  color: var(--status-fault, #e0564b);
  background: rgba(224, 86, 75, 0.16);
  border-color: rgba(224, 86, 75, 0.5);
}

.body {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: var(--space-2) var(--space-3) var(--space-3);
}

.mode-switch {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 4px;
  padding: 2px;
  border-radius: var(--radius);
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
}

.mode-btn {
  height: 24px;
  border: none;
  border-radius: calc(var(--radius) - 1px);
  background: transparent;
  color: var(--text-secondary);
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
}

.mode-btn--active {
  background: var(--surface-panel);
  color: var(--text-primary);
  box-shadow: 0 1px 2px rgba(0, 0, 0, 0.25);
}

.mode-btn:disabled {
  opacity: 0.6;
  cursor: not-allowed;
}

.nav2-row {
  display: grid;
  grid-template-columns: 1.2fr 1fr;
  gap: 8px;
  align-items: end;
}

.nav2-tip {
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.35;
}

.nav2-tip--ok {
  color: var(--status-ok, #4fb286);
  font-weight: 500;
}

.nav2-tip--warn {
  color: var(--status-warn, #f0a43a);
}

.coord-grid,
.param-row {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
  align-items: end;
}

.field {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 11px;
  color: var(--text-secondary);
}

.yaw-label {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  cursor: pointer;
}

.input {
  width: 100%;
  height: 26px;
  padding: 0 6px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  box-sizing: border-box;
}

.input:disabled {
  opacity: 0.55;
  cursor: not-allowed;
}

.avoid-toggle {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 26px;
  font-size: 11px;
  color: var(--text-primary);
  cursor: pointer;
}

.metrics {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 6px;
}

.metric {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 4px 8px;
  border-radius: var(--radius);
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
  font-size: var(--text-xs);
}

.metric__k {
  color: var(--text-muted);
}

.metric__v {
  font-family: var(--font-mono);
  font-weight: 600;
  color: var(--text-primary);
}

.metric__v--danger {
  color: var(--status-fault, #e0564b);
}

.msg {
  margin: 0;
  font-size: 11px;
  color: var(--text-secondary);
  line-height: 1.4;
}

.msg--hint {
  color: var(--text-muted);
}

.progress-wrap {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.progress-meta {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 11px;
  color: var(--text-secondary);
}

.progress-track {
  height: 5px;
  border-radius: 999px;
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
  overflow: hidden;
}

.progress-bar {
  height: 100%;
  border-radius: 999px;
  background: var(--status-ok, #4fb286);
  transition: width 0.2s ease;
}

.result-banner {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 6px;
  padding: 6px 8px;
  border-radius: var(--radius);
  border: var(--border-w) solid transparent;
  font-size: 12px;
  font-weight: 600;
  line-height: 1.4;
}

.result-banner--ok {
  color: var(--status-ok, #4fb286);
  background: rgba(79, 178, 134, 0.14);
  border-color: rgba(79, 178, 134, 0.55);
}

.result-banner--fault {
  color: var(--status-fault, #e0564b);
  background: rgba(224, 86, 75, 0.14);
  border-color: rgba(224, 86, 75, 0.55);
}

.result-banner__text {
  flex: 1;
}

.result-banner__close {
  border: none;
  background: transparent;
  color: inherit;
  font-size: 14px;
  line-height: 1;
  padding: 0 2px;
  cursor: pointer;
  opacity: 0.75;
}

.result-banner__close:hover {
  opacity: 1;
}

.actions {
  display: flex;
  gap: 6px;
}

.btn {
  flex: 1;
  height: 30px;
  border-radius: var(--radius);
  border: var(--border-w) solid transparent;
  font-size: var(--text-xs);
  font-weight: 600;
  cursor: pointer;
}

.btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.btn--go {
  background: rgba(79, 178, 134, 0.2);
  border-color: rgba(79, 178, 134, 0.7);
  color: var(--status-ok, #4fb286);
}

.btn--stop {
  background: rgba(224, 86, 75, 0.2);
  border-color: rgba(224, 86, 75, 0.75);
  color: var(--status-fault, #e0564b);
}
</style>
