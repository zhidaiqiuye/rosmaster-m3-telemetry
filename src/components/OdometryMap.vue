<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import type { RobotStatusPayload, Waypoint } from '@/services/gatewayService'
import type { MapRobotView } from '@/composables/useRosBridge'
import { useTheme } from '@/composables/useTheme'
import { niceGridStep, screenToWorld, worldToScreen, type MapView } from '@/utils/kinematics'

const CAR_LENGTH_M = 0.32
const CAR_WIDTH_M = 0.26
const DISTANCE_RINGS_M = [0.5, 1.0, 2.0]

const props = defineProps<{
  status?: RobotStatusPayload
  canNavigate: boolean
  robots: MapRobotView[]
  connected: boolean
  expanded?: boolean
}>()

const emit = defineEmits<{
  (e: 'navigate', points: Waypoint[]): void
  (e: 'cancel-navigation'): void
  (e: 'clear-trail', all: boolean): void
  (e: 'toggle-expand'): void
}>()

const { theme } = useTheme()

const wrapRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)
const follow = ref(true)
const showRings = ref(true)

const scaleBar = reactive({
  meters: 0.5,
  pixels: 60
})

const view = reactive<MapView>({
  scale: 120,
  ox: 0,
  oy: 0
})

const palette = reactive({
  bg: '#0b0e13',
  grid: '#1b212b',
  axis: '#364152',
  ring: 'rgba(154, 164, 178, 0.28)',
  textPrimary: '#e6e9ef',
  textMuted: '#6b7583',
  carWheel: '#49566a',
  carStroke: '#0b0e13',
  danger: '#e0564b'
})

let rafId: number | null = null
let resizeObserver: ResizeObserver | null = null
let dragStart: [number, number] | null = null

const activeRobot = computed(
  () => props.robots.find((r) => r.isActive) ?? props.robots[0] ?? null
)

const picking = ref(false)
const draft = ref<Waypoint[]>([])
const nav = computed(() => props.status?.navigation)
const upload = computed(() => props.status?.upload)
const ready = computed(() => props.connected && props.canNavigate && props.status?.online &&
  !props.status?.control.holderId && !props.status?.cmdVelConflict && activeHasPose.value)
function resetPick() {
  picking.value = false
  draft.value = []
}

function escapeGoal(event: KeyboardEvent) {
  if (event.key !== 'Escape') return
  if (nav.value?.active && nav.value.mine) emit('cancel-navigation')
  resetPick()
}
function ms(value?: number | null) {
  return value == null ? '—' : value.toFixed(1) + ' ms'
}

const anyPose = computed(() =>
  props.robots.some((r) => r.x !== null && r.y !== null && r.yaw !== null)
)

const activeHasPose = computed(
  () =>
    activeRobot.value !== null &&
    activeRobot.value.x !== null &&
    activeRobot.value.y !== null &&
    activeRobot.value.yaw !== null
)

const activeYawDegText = computed(() => {
  const yaw = activeRobot.value?.yaw
  return yaw === null || yaw === undefined ? '--' : `${((yaw * 180) / Math.PI).toFixed(1)}°`
})

function hexToRgb(hex: string): string {
  const clean = hex.replace('#', '').trim()
  if (clean.length === 6) {
    const r = parseInt(clean.slice(0, 2), 16)
    const g = parseInt(clean.slice(2, 4), 16)
    const b = parseInt(clean.slice(4, 6), 16)
    if (!Number.isNaN(r) && !Number.isNaN(g) && !Number.isNaN(b)) {
      return `${r}, ${g}, ${b}`
    }
  }
  return '76, 194, 214'
}

function samplePalette(): void {
  const target = wrapRef.value ?? document.documentElement
  const styles = getComputedStyle(target)
  const get = (name: string, fallback: string) => styles.getPropertyValue(name).trim() || fallback
  palette.bg = get('--map-bg', '#0b0e13')
  palette.grid = get('--map-grid', '#1b212b')
  palette.axis = get('--map-axis', '#364152')
  palette.ring = get('--map-ring', 'rgba(154, 164, 178, 0.28)')
  palette.textPrimary = get('--text-primary', '#e6e9ef')
  palette.textMuted = get('--text-muted', '#6b7583')
  palette.carWheel = get('--map-car-wheel', '#49566a')
  palette.carStroke = get('--map-car-stroke', '#0b0e13')
  palette.danger = get('--status-fault', '#e0564b')
}

watch(theme, () => {
  void nextTick(() => samplePalette())
})

function resizeCanvas(): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const rect = canvas.getBoundingClientRect()
  const dpr = window.devicePixelRatio || 1
  const nextW = Math.max(1, Math.round(rect.width * dpr))
  const nextH = Math.max(1, Math.round(rect.height * dpr))
  if (canvas.width !== nextW || canvas.height !== nextH) {
    canvas.width = nextW
    canvas.height = nextH
  }
}

function drawRobotTrail(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  width: number,
  height: number
): void {
  const pts = robot.trail
  if (pts.length < 2) return
  const rgb = hexToRgb(robot.color)
  const totalSegs = pts.length - 1
  const buckets = Math.min(18, totalSegs)
  const maxAlpha = robot.isActive ? 1.0 : 0.65

  ctx.lineWidth = robot.isActive ? 2.4 : 1.7
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'

  for (let b = 0; b < buckets; b += 1) {
    const startIdx = Math.floor((b * totalSegs) / buckets)
    const endIdx = Math.floor(((b + 1) * totalSegs) / buckets)
    const alpha = (0.16 + 0.84 * ((b + 1) / buckets)) * maxAlpha
    ctx.strokeStyle = `rgba(${rgb}, ${alpha.toFixed(3)})`
    ctx.beginPath()
    for (let i = startIdx; i <= endIdx; i += 1) {
      const [sx, sy] = worldToScreen(pts[i][0], pts[i][1], view, width, height)
      if (i === startIdx) ctx.moveTo(sx, sy)
      else ctx.lineTo(sx, sy)
    }
    if (b === buckets - 1 && robot.x !== null && robot.y !== null) {
      const [cx, cy] = worldToScreen(robot.x, robot.y, view, width, height)
      ctx.lineTo(cx, cy)
    }
    ctx.stroke()
  }
}

function drawRobotBody(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  width: number,
  height: number
): void {
  if (robot.x === null || robot.y === null || robot.yaw === null) return
  const [sx, sy] = worldToScreen(robot.x, robot.y, view, width, height)

  if (robot.isActive && showRings.value) {
    ctx.save()
    ctx.strokeStyle = palette.ring
    ctx.fillStyle = palette.textMuted
    ctx.lineWidth = 1
    ctx.setLineDash([4, 4])
    ctx.font = '10px Consolas, monospace'
    for (const radiusM of DISTANCE_RINGS_M) {
      const rPx = radiusM * view.scale
      if (rPx < 16 || rPx > Math.max(width, height) * 1.2) continue
      ctx.beginPath()
      ctx.arc(sx, sy, rPx, 0, Math.PI * 2)
      ctx.stroke()
      ctx.fillText(`${radiusM}m`, sx + rPx + 4, sy - 3)
    }
    ctx.restore()
  }

  const carL = Math.max(CAR_LENGTH_M * view.scale, 22)
  const carW = Math.max(CAR_WIDTH_M * view.scale, 16)
  const vx = robot.vx ?? 0
  const vy = robot.vy ?? 0

  ctx.save()
  ctx.globalAlpha = robot.online ? 1 : 0.45
  ctx.translate(sx, sy)
  ctx.rotate(-robot.yaw)

  if (Math.hypot(vx, vy) > 0.01) {
    const arrowX = vx * view.scale * 1.4
    const arrowY = -vy * view.scale * 1.4
    ctx.strokeStyle = palette.danger
    ctx.lineWidth = robot.isActive ? 2.2 : 1.5
    ctx.beginPath()
    ctx.moveTo(0, 0)
    ctx.lineTo(arrowX, arrowY)
    ctx.stroke()
  }

  const wl = carL * 0.28
  const ww = carW * 0.2
  ctx.fillStyle = palette.carWheel
  const wheelOffsets: Array<[number, number]> = [
    [carL / 2 - wl / 2, carW / 2],
    [carL / 2 - wl / 2, -carW / 2],
    [-carL / 2 + wl / 2, carW / 2],
    [-carL / 2 + wl / 2, -carW / 2]
  ]
  for (const [wx, wy] of wheelOffsets) {
    ctx.fillRect(wx - wl / 2, wy - ww / 2, wl, ww)
  }

  ctx.fillStyle = robot.color
  ctx.strokeStyle = robot.isActive ? palette.textPrimary : palette.carStroke
  ctx.lineWidth = robot.isActive ? 2 : 1.2
  ctx.fillRect(-carL / 2, -carW / 2 + ww / 2, carL, carW - ww)
  ctx.strokeRect(-carL / 2, -carW / 2 + ww / 2, carL, carW - ww)

  ctx.fillStyle = palette.carStroke
  ctx.beginPath()
  ctx.moveTo(carL / 2 - 2, 0)
  ctx.lineTo(carL / 2 - carL * 0.32, -carW * 0.22)
  ctx.lineTo(carL / 2 - carL * 0.32, carW * 0.22)
  ctx.closePath()
  ctx.fill()
  ctx.restore()

  // 车号标签
  ctx.save()
  ctx.font = robot.isActive ? 'bold 11px Consolas, monospace' : '10px Consolas, monospace'
  const label = robot.name
  const tw = ctx.measureText(label).width
  const bx = sx - tw / 2 - 4
  const by = sy - carW / 2 - 20
  ctx.fillStyle = palette.bg
  ctx.globalAlpha = 0.82
  ctx.fillRect(bx, by, tw + 8, 15)
  ctx.globalAlpha = 1
  ctx.strokeStyle = robot.color
  ctx.lineWidth = 1
  ctx.strokeRect(bx, by, tw + 8, 15)
  ctx.fillStyle = palette.textPrimary
  ctx.fillText(label, bx + 4, by + 11)
  ctx.restore()
}

function drawFrame(): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const ctx = canvas.getContext('2d')
  if (!ctx) return

  const width = canvas.clientWidth
  const height = canvas.clientHeight
  if (width <= 0 || height <= 0) return

  if (activeHasPose.value && follow.value && activeRobot.value) {
    view.ox += ((activeRobot.value.x as number) - view.ox) * 0.1
    view.oy += ((activeRobot.value.y as number) - view.oy) * 0.1
  }

  const dpr = window.devicePixelRatio || 1
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

  ctx.fillStyle = palette.bg
  ctx.fillRect(0, 0, width, height)

  /* ---- 自适应网格 ---- */
  const step = niceGridStep(64, view.scale)
  scaleBar.meters = step
  scaleBar.pixels = Math.max(24, Math.min(140, Math.round(step * view.scale)))

  const [x0, y1] = screenToWorld(0, 0, view, width, height)
  const [x1, y0] = screenToWorld(width, height, view, width, height)

  ctx.lineWidth = 1
  ctx.font = '10px Consolas, monospace'
  ctx.fillStyle = palette.textMuted

  for (let gx = Math.floor(x0 / step) * step; gx <= x1; gx += step) {
    const [sx] = worldToScreen(gx, 0, view, width, height)
    ctx.strokeStyle = Math.abs(gx) < 1e-9 ? palette.axis : palette.grid
    ctx.beginPath()
    ctx.moveTo(sx, 0)
    ctx.lineTo(sx, height)
    ctx.stroke()
    ctx.fillText(String(+gx.toFixed(2)), sx + 3, height - 6)
  }

  for (let gy = Math.floor(y0 / step) * step; gy <= y1; gy += step) {
    const [, sy] = worldToScreen(0, gy, view, width, height)
    ctx.strokeStyle = Math.abs(gy) < 1e-9 ? palette.axis : palette.grid
    ctx.beginPath()
    ctx.moveTo(0, sy)
    ctx.lineTo(width, sy)
    ctx.stroke()
    ctx.fillText(String(+gy.toFixed(2)), 4, sy - 3)
  }

  /* ---- 全局原点标记 ---- */
  const [ox, oy] = worldToScreen(0, 0, view, width, height)
  ctx.fillStyle = palette.textMuted
  ctx.beginPath()
  ctx.arc(ox, oy, 3.5, 0, Math.PI * 2)
  ctx.fill()
  ctx.fillText('原点', ox + 6, oy + 12)

  /* ---- 先画非激活车辆，再画当前选中车辆确保置顶 ---- */
  const ordered = [
    ...props.robots.filter((r) => !r.isActive),
    ...props.robots.filter((r) => r.isActive)
  ]
  for (const r of ordered) {
    drawRobotTrail(ctx, r, width, height)
  }
  for (const r of ordered) {
    drawRobotBody(ctx, r, width, height)
  }
  const points = nav.value?.active ? nav.value.points : draft.value
  const current = nav.value?.active ? nav.value.index : 0
  const robot = activeRobot.value
  if (!points?.length || !robot || robot.x === null || robot.y === null) return
  const screen = points.map(p => worldToScreen(p.x, p.y, view, width, height))
  ctx.save()
  ctx.strokeStyle = '#e99a23'
  ctx.lineWidth = 2
  ctx.setLineDash([6, 5])
  ctx.beginPath()
  ctx.moveTo(...worldToScreen(robot.x, robot.y, view, width, height))
  for (let i = current; i < screen.length; i++) ctx.lineTo(...screen[i])
  ctx.stroke()
  ctx.setLineDash([])
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.font = 'bold 12px sans-serif'
  screen.forEach(([x, y], i) => {
    ctx.globalAlpha = i < current ? 0.45 : 1
    ctx.fillStyle = i === screen.length - 1 ? '#24cab1' : '#ffc05b'
    ctx.beginPath()
    ctx.arc(x, y, 11, 0, 2 * Math.PI)
    ctx.fill()
    if (i === current) {
      ctx.beginPath()
      ctx.arc(x, y, 14, 0, 2 * Math.PI)
      ctx.stroke()
    }
    ctx.fillStyle = '#142331'
    ctx.fillText(String(i + 1), x, y)
  })
  ctx.restore()
}

function tick(): void {
  drawFrame()
  rafId = requestAnimationFrame(tick)
}

function onPointerDown(event: PointerEvent): void {
  if (event.button !== 0 || !event.isPrimary) return
  if (picking.value && ready.value && canvasRef.value) {
    const rect = canvasRef.value.getBoundingClientRect()
    const [x, y] = screenToWorld(event.clientX - rect.left, event.clientY - rect.top, view, rect.width, rect.height)
    if (draft.value.length < 64) draft.value.push({ x, y })
    return
  }
  dragStart = [event.clientX, event.clientY]
  follow.value = false
  ;(event.currentTarget as HTMLElement)?.setPointerCapture?.(event.pointerId)
}

function onPointerMove(event: PointerEvent): void {
  if (!dragStart) return
  view.ox -= (event.clientX - dragStart[0]) / view.scale
  view.oy += (event.clientY - dragStart[1]) / view.scale
  dragStart = [event.clientX, event.clientY]
}

function onPointerUp(): void {
  dragStart = null
}

function onWheel(event: WheelEvent): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const rect = canvas.getBoundingClientRect()
  const sx = event.clientX - rect.left
  const sy = event.clientY - rect.top
  const [wx, wy] = screenToWorld(sx, sy, view, rect.width, rect.height)
  const factor = event.deltaY < 0 ? 1.15 : 1 / 1.15
  view.scale = Math.min(1800, Math.max(8, view.scale * factor))
  const [nx, ny] = screenToWorld(sx, sy, view, rect.width, rect.height)
  view.ox += wx - nx
  view.oy += wy - ny
}

function recenterOrigin(): void {
  follow.value = false
  view.ox = 0
  view.oy = 0
}

watch([() => activeRobot.value?.id, ready, () => nav.value?.active], resetPick)

onMounted(() => {
  window.addEventListener('keydown', escapeGoal)
  samplePalette()
  resizeCanvas()
  if (wrapRef.value) {
    resizeObserver = new ResizeObserver(() => resizeCanvas())
    resizeObserver.observe(wrapRef.value)
  }
  rafId = requestAnimationFrame(tick)
})

onBeforeUnmount(() => {
  if (rafId !== null) cancelAnimationFrame(rafId)
  window.removeEventListener('keydown', escapeGoal)
  resizeObserver?.disconnect()
})
</script>

<template>
  <section class="panel">
    <header class="panel__head">
      <div class="head__left">
        <h2 class="panel__title">多车 2D 里程计地图</h2>
        <span v-if="activeRobot" class="panel__meta tabular">
          当前 {{ activeRobot.name }} · 里程 {{ activeRobot.distance.toFixed(2) }} m
        </span>
      </div>

      <div class="tools">
        <label class="toggle">
          <input v-model="follow" type="checkbox" />
          <span>跟随当前车</span>
        </label>
        <label class="toggle">
          <input v-model="showRings" type="checkbox" />
          <span>距离环</span>
        </label>
        <button type="button" class="tool-btn" @click="recenterOrigin">回原点</button>
        <button type="button" class="tool-btn" @click="emit('clear-trail', false)">清当前轨迹</button>
        <button
          v-if="robots.length > 1"
          type="button"
          class="tool-btn"
          @click="emit('clear-trail', true)"
        >
          清全部
        </button>
        <button type="button" class="tool-btn" @click="emit('toggle-expand')">
          {{ expanded ? '还原分屏' : '放大地图' }}
        </button>
      </div>
    </header>

    <div class="navigation">
      <template v-if="nav?.active">
        <button class="tool-btn stop" @click="emit('cancel-navigation')">取消导航</button>
        <span>{{ nav.message }} · 本段剩余 {{ nav.remaining?.toFixed(2) }} m</span>
      </template>
      <template v-else-if="picking">
        <button class="tool-btn" @click="resetPick">取消选点</button>
        <template v-if="draft.length">
          <span>{{ draft.length }} 个点{{ draft.length === 64 ? '（已满）' : '' }} · 绿色为终点</span>
          <button class="tool-btn" @click="draft.pop()">撤销上一点</button>
          <button class="tool-btn go" :disabled="!ready" @click="emit('navigate', draft)">开始导航</button>
        </template>
        <span v-else>依次点击地图添加途经点和终点</span>
      </template>
      <template v-else>
        <button class="tool-btn go" :disabled="!ready" @click="picking = true">地图选点</button>
        <span v-if="nav">{{ nav.message }}</span>
        <span v-else-if="!ready">需单车在线、定位有效且遥控锁定</span>
      </template>
      <span v-if="ready || nav?.active" class="warning">全向平移 · 无避障</span>
      <div class="quality" v-if="status?.online && status.upstreamSource !== 'mock' && upload"
           :title="upload.warning || '请同步车端与平台时钟。均值取最近 100 个有效样本，丢帧率按序号累计。'">
        上传时延 {{ ms(upload.latencyMs) }} · 均值 {{ ms(upload.meanMs) }} ·
        丢帧率 {{ upload.lossPct == null ? '—（无序号）' : upload.lossPct.toFixed(2) + '% (' + upload.lost + '/' + upload.expected + ')' }}
        <span v-if="upload.warning" class="warning">{{ upload.warning }}</span>
      </div>
      <span v-else class="quality">{{ status?.upstreamSource === 'mock' ? '模拟车' : '离线' }} · 上传时延 — · 丢帧率 —</span>
    </div>
    <div ref="wrapRef" class="stage">
      <canvas
        ref="canvasRef"
        class="canvas"
        :class="{ picking }"
        @pointerdown="onPointerDown"
        @pointermove="onPointerMove"
        @pointerup="onPointerUp"
        @pointercancel="onPointerUp"
        @wheel.prevent="onWheel"
      ></canvas>

      <div class="hud hud--tl">
        <svg class="axes-icon" viewBox="0 0 28 28" aria-hidden="true">
          <line x1="6" y1="22" x2="24" y2="22" class="ax-x" />
          <line x1="6" y1="22" x2="6" y2="4" class="ax-y" />
          <text x="19" y="19" class="ax-lbl">X</text>
          <text x="9" y="10" class="ax-lbl">Y</text>
        </svg>
        <span class="hud__vals tabular">
          {{ activeRobot?.name ?? '--' }} · X
          {{ activeRobot?.x === null || activeRobot?.x === undefined ? '--' : activeRobot.x.toFixed(2) }}
          · Y
          {{ activeRobot?.y === null || activeRobot?.y === undefined ? '--' : activeRobot.y.toFixed(2) }}
          · {{ activeYawDegText }}
        </span>
      </div>

      <div class="hud hud--bl">
        <div class="scalebar" :style="{ width: `${scaleBar.pixels}px` }"></div>
        <span class="tabular">{{ scaleBar.meters }} m</span>
      </div>

      <div class="overlay-br">
        <slot name="overlay" />
      </div>

      <div v-if="!anyPose" class="empty">
        <p class="empty__title">{{ connected ? '等待车队位姿数据' : '未连接本地后端' }}</p>
        <p class="empty__hint">滚轮缩放，拖拽平移；收到任意小车里程计帧后同屏绘制轨迹</p>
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
  min-height: 240px;
  height: 100%;
}

.panel__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: var(--space-2);
  padding: 6px var(--space-3);
  border-bottom: var(--border-w) solid var(--border-subtle);
  flex: none;
}

.head__left {
  display: flex;
  align-items: baseline;
  gap: var(--space-2);
}

.panel__title {
  margin: 0;
  font-size: var(--text-base);
  font-weight: 600;
}

.panel__meta {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-muted);
}

.tools {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-2);
}

.toggle {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: var(--text-xs);
  color: var(--text-secondary);
  cursor: pointer;
}

.tool-btn {
  height: 24px;
  padding: 0 var(--space-2);
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.navigation {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px 10px;
  padding: 5px var(--space-3);
  font-size: var(--text-xs);
  color: var(--text-secondary);
  border-bottom: var(--border-w) solid var(--border-subtle);
}
.quality { margin-left: auto; font-variant-numeric: tabular-nums; }
.warning { color: var(--warning, #ce8716); }
.tool-btn.go:not(:disabled) { background: #087974; color: white; }
.tool-btn.stop { background: #bd343c; color: white; }
.tool-btn:disabled { opacity: 0.55; cursor: not-allowed; }
.canvas.picking { cursor: crosshair; }
.stage {
  position: relative;
  flex: 1;
  min-height: 180px;
  overflow: hidden;
}

.canvas {
  display: block;
  width: 100%;
  height: 100%;
  cursor: grab;
  touch-action: none;
}

.canvas:active {
  cursor: grabbing;
}

.hud {
  position: absolute;
  display: inline-flex;
  align-items: center;
  gap: 8px;
  padding: 4px 8px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-elevated);
  backdrop-filter: blur(6px);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-secondary);
  pointer-events: none;
}

.hud--tl {
  top: 10px;
  left: 10px;
}

.hud--bl {
  left: 10px;
  bottom: 22px;
}

.hud__vals {
  color: var(--text-primary);
}

.axes-icon {
  width: 22px;
  height: 22px;
  flex: none;
}

.ax-x {
  stroke: var(--series-linear);
  stroke-width: 1.8;
}

.ax-y {
  stroke: var(--series-strafe);
  stroke-width: 1.8;
}

.ax-lbl {
  fill: var(--text-muted);
  font-size: 8px;
  font-family: var(--font-mono);
}

.scalebar {
  height: 6px;
  border-left: 1.5px solid var(--text-primary);
  border-right: 1.5px solid var(--text-primary);
  border-bottom: 1.5px solid var(--text-primary);
}

.overlay-br {
  position: absolute;
  right: 10px;
  bottom: 10px;
  z-index: 4;
}

.empty {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: var(--space-1);
  pointer-events: none;
  text-align: center;
  padding: var(--space-3);
}

.empty__title {
  margin: 0;
  font-size: var(--text-md);
  color: var(--text-secondary);
}

.empty__hint {
  margin: 0;
  font-size: var(--text-sm);
  color: var(--text-muted);
}
</style>
