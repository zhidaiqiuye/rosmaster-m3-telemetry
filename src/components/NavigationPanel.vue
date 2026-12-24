<script setup lang="ts">
import { computed, reactive, ref, watch } from 'vue'
import type {
  LidarScanData,
  NavGoalRequest,
  NavigationState,
  NavMode,
  NavStatus,
  WaypointStatus
} from '@/config/topics'

const props = defineProps<{
  robotName: string
  robotColor: string
  connected: boolean
  nav2Ready?: boolean
  navigation: NavigationState
  lidar: LidarScanData
  draftGoal: { x: number; y: number } | null
  draftWaypoints: Array<{ x: number; y: number }>
  routeLoop: boolean
  navSubMode: 'single' | 'route'
}>()

const emit = defineEmits<{
  (e: 'start', req: NavGoalRequest): void
  (e: 'cancel'): void
  (e: 'update-draft', goal: { x: number; y: number } | null): void
  (e: 'update-waypoints', waypoints: Array<{ x: number; y: number }>): void
  (e: 'update-route-loop', loop: boolean): void
  (e: 'update-submode', mode: 'single' | 'route'): void
}>()

const routeSubMode = computed<'single' | 'route'>({
  get: () => props.navSubMode,
  set: (v) => emit('update-submode', v)
})

const form = reactive({
  mode: 'local_vfh' as NavMode,
  frameId: 'map',
  x: 2.8,
  y: 0.0,
  useYaw: false,
  yawDeg: 0,
  maxSpeed: 0.3,
  safetyDist: 0.3,
  avoidObstacles: true,
  skipUnreachable: false
})

watch(
  () => props.draftWaypoints.length,
  (len, prev) => {
    if (len > (prev ?? 0) && form.mode === 'local_vfh' && !props.navigation.active) {
      emit('update-submode', 'route')
    }
  }
)

watch(
  () =>
    Boolean(
      props.navigation.active &&
        props.navigation.route &&
        props.navigation.route.waypoints.length > 0
    ),
  (hasActiveRoute, wasActiveRoute) => {
    if (hasActiveRoute && !wasActiveRoute && form.mode === 'local_vfh') {
      emit('update-submode', 'route')
    }
  }
)

watch(
  () => props.draftGoal,
  (g) => {
    if (g) {
      form.x = Number(g.x.toFixed(2))
      form.y = Number(g.y.toFixed(2))
      if (!props.navigation.active && form.mode === 'local_vfh') {
        emit('update-submode', 'single')
      }
    }
  }
)

const STATUS_META: Record<NavStatus, { label: string; tone: string }> = {
  idle: { label: '空闲', tone: 'muted' },
  navigating: { label: '导航中', tone: 'ok' },
  avoiding: { label: '雷达绕障', tone: 'warn' },
  reached: { label: '✓ 已到达', tone: 'ok' },
  unreachable: { label: '路径不可达', tone: 'fault' },
  blocked: { label: '路径受阻', tone: 'fault' },
  stuck: { label: '卡死保护', tone: 'fault' },
  lidar_stale: { label: '雷达离线', tone: 'fault' },
  cancelled: { label: '已取消', tone: 'muted' }
}

const UNREACHABLE_HINTS: Record<string, string> = {
  goal_occupied: '建议：请在空旷地面重新选点',
  corridor_too_narrow: '建议：可适当调小「避障安全距」或选择更宽路径',
  path_blocked_enclosed: '建议：障碍物已封闭包围，请移除障碍或更换目标',
  no_progress_trap: '建议：环境复杂度较高，建议重新选点或切换车端 Nav2'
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
  ['reached', 'unreachable', 'blocked', 'stuck', 'lidar_stale'].includes(props.navigation.state)
)

const unreachableHint = computed(() => {
  if (props.navigation.state !== 'unreachable') return ''
  const reason = props.navigation.unreachableReason
  return reason ? UNREACHABLE_HINTS[reason] ?? '' : ''
})

const WP_STATUS_META: Record<WaypointStatus, { label: string; cls: string }> = {
  pending: { label: '待前往', cls: 'wp-tag--muted' },
  active: { label: '前往中', cls: 'wp-tag--ok' },
  reached: { label: '✓ 已到达', cls: 'wp-tag--ok' },
  skipped: { label: '已跳过', cls: 'wp-tag--warn' },
  unreachable: { label: '不可达', cls: 'wp-tag--fault' }
}

const activeRoute = computed(() => props.navigation.route ?? null)
const isRouteMode = computed(() => form.mode === 'local_vfh' && routeSubMode.value === 'route')

const estimatedRouteLength = computed(() => {
  const pts = props.draftWaypoints
  if (pts.length < 2) return 0
  let total = 0
  for (let i = 1; i < pts.length; i += 1) {
    total += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y)
  }
  if (props.routeLoop && pts.length >= 2) {
    total += Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].y - pts[pts.length - 1].y)
  }
  return total
})

const displayRouteLabel = computed(() => {
  const r = activeRoute.value
  if (!r) return ''
  const lap = r.loop ? ` · 第 ${r.lap} 圈` : ''
  return `航点 ${Math.min(r.currentIndex + 1, r.total)}/${r.total}${lap}`
})

const progressPct = computed(() => {
  const r = activeRoute.value
  if (r && r.total > 0) {
    if (props.navigation.state === 'reached') return 100
    const done = r.completedCount + r.skippedCount
    return Math.max(0, Math.min(100, Math.round((done / r.total) * 100)))
  }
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

function appendFormWaypoint(): void {
  const x = Number((Number(form.x) || 0).toFixed(2))
  const y = Number((Number(form.y) || 0).toFixed(2))
  emit('update-waypoints', [...props.draftWaypoints, { x, y }])
}

function moveWaypoint(idx: number, delta: -1 | 1): void {
  const next = idx + delta
  if (next < 0 || next >= props.draftWaypoints.length) return
  const arr = props.draftWaypoints.slice()
  const tmp = arr[idx]
  arr[idx] = arr[next]
  arr[next] = tmp
  emit('update-waypoints', arr)
}

function removeWaypoint(idx: number): void {
  const arr = props.draftWaypoints.slice()
  arr.splice(idx, 1)
  emit('update-waypoints', arr)
}

function submitNav(): void {
  const safety = Math.max(0.22, Math.min(1.2, Number(form.safetyDist) || 0.3))
  const maxSpd = Math.max(0.1, Math.min(0.8, Number(form.maxSpeed) || 0.3))
  if (isRouteMode.value) {
    if (props.draftWaypoints.length === 0) return
    const first = props.draftWaypoints[0]
    emit('start', {
      mode: 'local_vfh',
      frameId: form.frameId,
      x: first.x,
      y: first.y,
      yawDeg: null,
      waypoints: props.draftWaypoints.map((p) => ({ x: p.x, y: p.y })),
      loop: props.routeLoop,
      skipUnreachable: form.skipUnreachable,
      maxSpeed: maxSpd,
      safetyDist: safety,
      avoidObstacles: Boolean(form.avoidObstacles)
    })
    return
  }
  const req: NavGoalRequest = {
    mode: form.mode,
    frameId: form.frameId,
    x: Number(form.x) || 0,
    y: Number(form.y) || 0,
    yawDeg: form.useYaw ? Number(form.yawDeg) || 0 : null,
    maxSpeed: maxSpd,
    safetyDist: safety,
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

      <div v-if="form.mode === 'local_vfh'" class="submode-switch" role="tablist" aria-label="航点模式">
        <button
          type="button"
          class="submode-btn"
          :class="{ 'submode-btn--active': routeSubMode === 'single' }"
          :disabled="navigation.active"
          @click="routeSubMode = 'single'"
        >
          单点目标
        </button>
        <button
          type="button"
          class="submode-btn"
          :class="{ 'submode-btn--active': routeSubMode === 'route' }"
          :disabled="navigation.active"
          @click="routeSubMode = 'route'"
        >
          多点线路{{ draftWaypoints.length > 0 ? ` (${draftWaypoints.length})` : '' }}
        </button>
      </div>

      <div class="coord-grid">
        <label class="field">
          <span>{{ isRouteMode ? '添加 X (m)' : '目标 X (m)' }}</span>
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
          <span>{{ isRouteMode ? '添加 Y (m)' : '目标 Y (m)' }}</span>
          <input
            v-model.number="form.y"
            type="number"
            step="0.1"
            class="input tabular"
            :disabled="navigation.active"
            @input="onCoordInput"
          />
        </label>
        <div v-if="isRouteMode" class="field">
          <span>&nbsp;</span>
          <button
            type="button"
            class="add-wp-btn"
            :disabled="navigation.active"
            @click="appendFormWaypoint"
          >
            + 加入线路
          </button>
        </div>
        <label v-else class="field">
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

      <div v-if="isRouteMode" class="route-box">
        <div class="route-head tabular">
          <span v-if="activeRoute && navigation.active">
            {{ displayRouteLabel }}
          </span>
          <span v-else>
            共 {{ draftWaypoints.length }} 点
            <template v-if="draftWaypoints.length >= 2"> · 约 {{ estimatedRouteLength.toFixed(2) }} m</template>
          </span>
          <div v-if="!navigation.active && draftWaypoints.length > 0" class="route-head__ops">
            <button
              type="button"
              class="mini-btn"
              @click="emit('update-waypoints', draftWaypoints.slice(0, -1))"
            >
              撤销
            </button>
            <button type="button" class="mini-btn" @click="emit('update-waypoints', [])">清空</button>
          </div>
        </div>

        <ul v-if="activeRoute && navigation.active" class="wp-list tabular">
          <li v-for="(wp, idx) in activeRoute.waypoints" :key="`run-${idx}`" class="wp-item">
            <span class="wp-idx">#{{ idx + 1 }}</span>
            <span class="wp-coord">({{ wp.x.toFixed(2) }}, {{ wp.y.toFixed(2) }})</span>
            <span class="wp-tag" :class="WP_STATUS_META[wp.status]?.cls ?? 'wp-tag--muted'">
              {{ WP_STATUS_META[wp.status]?.label ?? wp.status }}
            </span>
          </li>
        </ul>
        <ul v-else-if="draftWaypoints.length > 0" class="wp-list tabular">
          <li v-for="(wp, idx) in draftWaypoints" :key="`draft-${idx}`" class="wp-item">
            <span class="wp-idx">#{{ idx + 1 }}</span>
            <span class="wp-coord">({{ wp.x.toFixed(2) }}, {{ wp.y.toFixed(2) }})</span>
            <span class="wp-ops">
              <button
                type="button"
                class="mini-btn"
                :disabled="idx === 0"
                title="上移"
                @click="moveWaypoint(idx, -1)"
              >
                ↑
              </button>
              <button
                type="button"
                class="mini-btn"
                :disabled="idx === draftWaypoints.length - 1"
                title="下移"
                @click="moveWaypoint(idx, 1)"
              >
                ↓
              </button>
              <button
                type="button"
                class="mini-btn mini-btn--del"
                title="删除"
                @click="removeWaypoint(idx)"
              >
                ×
              </button>
            </span>
          </li>
        </ul>
        <p v-else class="route-empty">点击地图工具栏「多点线路」连续选点，或输入坐标点「+ 加入线路」</p>

        <div class="route-opts">
          <label class="avoid-toggle">
            <input
              type="checkbox"
              :checked="routeLoop"
              :disabled="navigation.active"
              @change="emit('update-route-loop', ($event.target as HTMLInputElement).checked)"
            />
            <span>循环巡航</span>
          </label>
          <label class="avoid-toggle">
            <input v-model="form.skipUnreachable" type="checkbox" :disabled="navigation.active" />
            <span>跳过不可达途经点</span>
          </label>
        </div>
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
            step="0.02"
            min="0.22"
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
          <span>
            {{ activeRoute ? `${displayRouteLabel} · ` : '' }}导航进度 {{ progressPct }}%
          </span>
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
          <span>{{ navigation.state === 'reached' ? '✓ ' : '⚠ ' }}{{ navigation.message || badge.label }}</span>
          <span v-if="unreachableHint" class="result-banner__hint">{{ unreachableHint }}</span>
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
          :disabled="!connected || !robotName || (isRouteMode && draftWaypoints.length === 0)"
          @click="submitNav"
        >
          {{
            form.mode === 'nav2'
              ? '下发车端 Nav2 目标'
              : isRouteMode
                ? `开始多点线路导航 (${draftWaypoints.length} 点)`
                : '开始避障导航'
          }}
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
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.result-banner__hint {
  font-size: 11px;
  font-weight: 400;
  opacity: 0.9;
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

.submode-switch {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 4px;
}

.submode-btn {
  height: 22px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-secondary);
  font-size: 11px;
  font-weight: 500;
  cursor: pointer;
}

.submode-btn--active {
  border-color: var(--status-warn, #f0a43a);
  color: var(--status-warn, #f0a43a);
  background: rgba(240, 164, 58, 0.14);
  font-weight: 600;
}

.submode-btn:disabled {
  opacity: 0.6;
  cursor: not-allowed;
}

.add-wp-btn {
  width: 100%;
  height: 26px;
  padding: 0 6px;
  border: var(--border-w) solid rgba(240, 164, 58, 0.6);
  border-radius: var(--radius);
  background: rgba(240, 164, 58, 0.14);
  color: var(--status-warn, #f0a43a);
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
}

.add-wp-btn:disabled {
  opacity: 0.55;
  cursor: not-allowed;
}

.route-box {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 6px 8px;
  border-radius: var(--radius);
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
}

.route-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 11px;
  color: var(--text-secondary);
}

.route-head__ops {
  display: inline-flex;
  gap: 4px;
}

.wp-list {
  list-style: none;
  margin: 0;
  padding: 0;
  max-height: 132px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.wp-item {
  display: flex;
  align-items: center;
  gap: 6px;
  padding: 2px 4px;
  border-radius: 3px;
  background: var(--surface-panel);
  font-size: 11px;
}

.wp-idx {
  font-family: var(--font-mono);
  font-weight: 700;
  color: var(--status-warn, #f0a43a);
  min-width: 20px;
}

.wp-coord {
  flex: 1;
  font-family: var(--font-mono);
  color: var(--text-primary);
}

.wp-ops {
  display: inline-flex;
  gap: 2px;
}

.mini-btn {
  height: 18px;
  min-width: 18px;
  padding: 0 4px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: 3px;
  background: var(--surface-inset);
  color: var(--text-secondary);
  font-size: 10px;
  line-height: 1;
  cursor: pointer;
}

.mini-btn:disabled {
  opacity: 0.35;
  cursor: not-allowed;
}

.mini-btn--del {
  color: var(--status-fault, #e0564b);
}

.wp-tag {
  padding: 1px 5px;
  border-radius: 3px;
  font-size: 10px;
  font-weight: 600;
}

.wp-tag--muted {
  color: var(--text-muted);
}

.wp-tag--ok {
  color: var(--status-ok, #4fb286);
  background: rgba(79, 178, 134, 0.14);
}

.wp-tag--warn {
  color: var(--status-warn, #f0a43a);
  background: rgba(240, 164, 58, 0.14);
}

.wp-tag--fault {
  color: var(--status-fault, #e0564b);
  background: rgba(224, 86, 75, 0.14);
}

.route-empty {
  margin: 0;
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.35;
}

.route-opts {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding-top: 2px;
  border-top: var(--border-w) solid var(--border-subtle);
}
</style>
