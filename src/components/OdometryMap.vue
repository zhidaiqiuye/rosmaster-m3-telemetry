<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import TrialResults from './TrialResults.vue'
import type { RobotStatusPayload, Waypoint, DemoFault, Run } from '@/services/gatewayService'
import type { MapRobotView } from '@/composables/useRosBridge'
import { useTheme } from '@/composables/useTheme'
import { niceGridStep, screenToWorld, worldToScreen, type MapView } from '@/utils/kinematics'

const CAR_LENGTH_M = 0.25
const CAR_WIDTH_M = 0.20
const DISTANCE_RINGS_M = [0.5, 1.0, 2.0]

const props = defineProps<{
  status?: RobotStatusPayload
  calibrate: (id: string, pose: { x: number; y: number; yawDeg: number }) => Promise<void>
  canNavigate: boolean
  robots: MapRobotView[]
  connected: boolean
  expanded?: boolean
}>()

const emit = defineEmits<{
  (e: 'navigate', points: Waypoint[], speed: number, origin?: Waypoint, avoidance?: boolean): void
  (e: 'demo-fault', fault: DemoFault): void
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

const speed = ref(0.2)
const avoidance = ref(true)
const laser = computed(() => props.status?.laser)
const onboard = computed(() => props.status?.onboard)
const stopMargin = computed(() => onboard.value ? onboard.value.stopMargin : .05)
const protectedMode = computed(() => nav.value?.active ? !!nav.value.avoidance : avoidance.value)
const laserError = computed(() => {
  if (props.status?.upstreamSource === 'udp_bridge') return 'UDP 无雷达，请使用 rosbridge'
  if (!props.status?.upstreamConnected) return '等待雷达连接'
  if (onboard.value) return onboard.value.error
  return laser.value ? laser.value.error : '等待 /scan'
})
watch([() => activeRobot.value?.id, () => !!onboard.value], () => { avoidance.value = true })
const resultsOpen = ref(false)
const origin = ref<Waypoint>()
const picking = ref(false)
const draft = ref<Waypoint[]>([])
const nav = computed(() => props.status?.navigation)
const upload = computed(() => props.status?.upload)
const ready = computed(() => props.connected && props.canNavigate && props.status?.online &&
  !props.status?.control.holderId && !props.status?.cmdVelConflict && activeHasPose.value)
const editing = ref(false)
const saving = ref(false)
const editError = ref('')
const pose = reactive({ x: 0, y: 0, yawDeg: 0 })
const editable = computed(() => props.connected && props.canNavigate && !nav.value?.active &&
  props.status?.canCalibrate && activeHasPose.value)
const validPose = computed(() => Object.values(pose).every(Number.isFinite) &&
  Math.abs(pose.yawDeg) <= 360 && Math.max(Math.abs(pose.x), Math.abs(pose.y)) <= 10000)
function editPose() {
  const r = activeRobot.value
  if (!editable.value || r?.x == null || r.y == null || r.yaw == null) return
  resetPick()
  Object.assign(pose, { x: +r.x.toFixed(4), y: +r.y.toFixed(4), yawDeg: +(r.yaw * 180 / Math.PI).toFixed(2) })
  editing.value = true
  editError.value = ''
}
async function savePose() {
  const id = activeRobot.value?.id
  if (!id || !editable.value || !validPose.value || saving.value) return
  saving.value = true
  try {
    await props.calibrate(id, { ...pose })
    editing.value = false
  } catch (err) {
    editError.value = err instanceof Error ? err.message : '保存失败'
  } finally {
    saving.value = false
  }
}
watch([() => activeRobot.value?.id, () => props.status?.control.holderId, () => nav.value?.active], () => { editing.value = false })
function resetPick() {
  origin.value = undefined
  picking.value = false
  draft.value = []
}

function replay(run: Run) {
  resetPick()
  origin.value = { ...run.origin }
  draft.value = run.points.map(p => ({ ...p }))
  picking.value = true
  resultsOpen.value = false
}
const startDistance = computed(() => {
  const r = activeRobot.value
  if (!origin.value || r?.x == null || r.y == null) return 0
  return Math.hypot(origin.value.x - r.x, origin.value.y - r.y)
})
function demoRoute() {
  const r = activeRobot.value
  if (r?.x == null || r.y == null || props.status?.upstreamSource !== 'mock') return
  const {x, y} = r
  draft.value = [{ x:x + 0.45, y }, {x:x + 0.45, y:y + 0.35}, {x, y}]
  picking.value = true
}
function escapeGoal(event: KeyboardEvent) {
  if (event.key !== 'Escape') return
  editing.value = false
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

  const carL = CAR_LENGTH_M * view.scale
  const carW = CAR_WIDTH_M * view.scale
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
  const wheelY = (carW - ww) / 2
  const wheelOffsets: Array<[number, number]> = [
    [carL / 2 - wl / 2, wheelY],
    [carL / 2 - wl / 2, -wheelY],
    [-carL / 2 + wl / 2, wheelY],
    [-carL / 2 + wl / 2, -wheelY]
  ]
  for (const [wx, wy] of wheelOffsets) {
    ctx.fillRect(wx - wl / 2, wy - ww / 2, wl, ww)
  }

  ctx.fillStyle = robot.color
  ctx.strokeStyle = robot.isActive ? palette.textPrimary : palette.carStroke
  const stroke = Math.min(robot.isActive ? 2 : 1.2, carW * 0.08)
  ctx.lineWidth = stroke
  const bodyW = carW - 2 * ww
  ctx.fillRect(-carL / 2, -bodyW / 2, carL, bodyW)
  ctx.strokeRect((stroke - carL) / 2, (stroke - bodyW) / 2, carL - stroke, bodyW - stroke)

  ctx.fillStyle = palette.carStroke
  ctx.beginPath()
  ctx.moveTo(carL * 0.42, 0)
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
  const by = sy - (Math.abs(Math.sin(robot.yaw)) * carL + Math.abs(Math.cos(robot.yaw)) * carW) / 2 - 20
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
  const base = activeRobot.value
  if (protectedMode.value && base?.x != null && base.y != null && base.yaw != null && laser.value) {
    const c = Math.cos(base.yaw), s = Math.sin(base.yaw)
    ctx.save()
    ctx.fillStyle = '#ed5c47'
    for (const [dx, dy] of laser.value.points) {
      const [x, y] = worldToScreen(base.x + c * dx - s * dy, base.y + s * dx + c * dy, view, width, height)
      ctx.fillRect(x - 2, y - 2, 4, 4)
    }
    ctx.fillStyle = '#d99123'
    for (const [dx, dy] of laser.value.blind) {
      const [x,y] = worldToScreen(base.x+c*dx-s*dy, base.y+s*dx+c*dy, view, width, height)
      ctx.fillRect(x-3, y-3, 6, 6)
    }
    const [bx, by] = worldToScreen(base.x, base.y, view, width, height)
    ctx.strokeStyle = laserError.value ? '#ed5c47' : '#279e89'
    ctx.setLineDash([3, 4])
    ctx.beginPath()
    if (stopMargin.value != null && stopMargin.value > 0) {
      const r = stopMargin.value * view.scale
      const w = CAR_LENGTH_M * view.scale + 2 * r
      const h = CAR_WIDTH_M * view.scale + 2 * r
      ctx.save()
      ctx.translate(bx, by)
      ctx.rotate(-base.yaw)
      ctx.roundRect(-w / 2, -h / 2, w, h, r)
      ctx.restore()
    } else {
      ctx.arc(bx, by, view.scale * 0.34, 0, 2 * Math.PI)
    }
    ctx.stroke()
    if (nav.value?.active && nav.value.path?.length) {
      ctx.strokeStyle = '#0cb89b'
      ctx.lineWidth = 3
      ctx.setLineDash([])
      ctx.beginPath()
      ctx.moveTo(bx, by)
      for (const p of nav.value.path) ctx.lineTo(...worldToScreen(p.x, p.y, view, width, height))
      ctx.stroke()
    }
    ctx.restore()
  }
  const ordered = [
    ...props.robots.filter((r) => !r.isActive),
    ...props.robots.filter((r) => r.isActive)
  ]
  for (const r of ordered) {
    drawRobotTrail(ctx, r, width, height)
  }
  for (const r of ordered) {
    if (editing.value && r.isActive && validPose.value) {
      drawRobotBody(ctx, { ...r, x: pose.x, y: pose.y, yaw: pose.yawDeg * Math.PI / 180, name: r.name + ' · 预览' }, width, height)
    } else drawRobotBody(ctx, r, width, height)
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
  if (nav.value?.active && nav.value.avoidance) ctx.moveTo(...screen[current])
  else ctx.moveTo(...worldToScreen(robot.x, robot.y, view, width, height))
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
  const reference = nav.value?.active ? nav.value.planned : origin.value
  if (reference) {
    const [x, y] = worldToScreen(reference.x, reference.y, view, width, height)
    ctx.globalAlpha = 1
    ctx.strokeStyle = '#58cafa'
    ctx.beginPath()
    ctx.moveTo(...worldToScreen(robot.x, robot.y, view, width, height))
    ctx.lineTo(x, y)
    ctx.stroke()
    ctx.beginPath()
    ctx.arc(x, y, 7, 0, Math.PI * 2)
    ctx.stroke()
    ctx.fillStyle = '#1489c0'
    ctx.fillText(nav.value?.active ? '计划' : '起点', x, y - 18)
  }
  ctx.restore()
}

function tick(): void {
  drawFrame()
  rafId = requestAnimationFrame(tick)
}

function onPointerDown(event: PointerEvent): void {
  if (event.button !== 0 || !event.isPrimary) return
  if (editing.value && canvasRef.value && !saving.value) {
    const rect = canvasRef.value.getBoundingClientRect()
    const [x, y] = screenToWorld(event.clientX - rect.left, event.clientY - rect.top, view, rect.width, rect.height)
    pose.x = +x.toFixed(4)
    pose.y = +y.toFixed(4)
    return
  }
  if (picking.value && ready.value && canvasRef.value) {
    const rect = canvasRef.value.getBoundingClientRect()
    const [x, y] = screenToWorld(event.clientX - rect.left, event.clientY - rect.top, view, rect.width, rect.height)
    if (origin.value) return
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

    <form v-if="editing" class="navigation calibration" @submit.prevent="savePose">
      <strong>校准位姿</strong>
      <label class="speed">X <input v-model.number="pose.x" type="number" step="any" required /> m</label>
      <label class="speed">Y <input v-model.number="pose.y" type="number" step="any" required /> m</label>
      <label class="speed">朝向 <input v-model.number="pose.yawDeg" type="number" step="any" min="-360" max="360" required /> °</label>
      <input v-model.number="pose.yawDeg" aria-label="旋转车头" type="range" min="-180" max="180" step="1" />
      <button type="button" class="tool-btn" @click="Object.assign(pose, { x: 0, y: 0, yawDeg: 0 })">归零</button>
      <button type="submit" class="tool-btn go" :disabled="!editable || saving || !validPose">保存位姿</button>
      <button type="button" class="tool-btn" :disabled="saving" @click="editing = false">取消</button>
      <span v-if="!editable || editError" class="warning">{{ !editable ? '等待车辆停稳及定位恢复' : editError }}</span>
      <span v-else>点击地图定位 · 0° 向右，90° 向上 · 同步调整轨迹与导航坐标</span>
    </form>
    <div v-else class="navigation">
      <button class="tool-btn" @click="resultsOpen = true">实验对比</button>
      <span v-if="onboard" class="laser-key">Jetson 车端导航 · {{ onboard.startMargin === 0.05 ? '固定路线 · 起步及急停 5 cm' : onboard.edgeStopOnly ? '固定路线 · 仅外缘 5 cm 急停' : onboard.fixedRoute ? '固定路线 · 每段规划一次' : onboard.rectangularPlan ? '矩形车身规划' : '未确认新版规划' }}{{ onboard.heartbeatGrace === 2 ? ' · 心跳超时停车等待 2 秒' : '' }}</span>
      <span v-if="nav?.active">{{ protectedMode ? '自动绕行' : '原始直线' }}</span>
      <label v-else class="toggle">导航模式
        <select v-model="avoidance" aria-label="导航模式" class="tool-btn">
          <option :value="true">自动绕行</option>
          <option :value="false" :disabled="!!onboard && !onboard.directMode">原始直线{{ onboard && !onboard.directMode ? '（需更新 Jetson）' : '' }}</option>
        </select>
      </label>
      <label v-if="!nav?.active" class="speed">限速
        <input v-model.number="speed" aria-label="导航速度" type="number" min="0.05" max="0.25" step="0.01" /> m/s
      </label>
      <template v-if="nav?.active">
        <button class="tool-btn stop" @click="emit('cancel-navigation')">取消导航</button>
        <span>{{ nav.message }} · 剩余 {{ nav.remaining?.toFixed(2) }} m · {{ nav.speed }} m/s</span>
        <span v-if="nav.planned">用时 {{ nav.elapsed.toFixed(1) }} s · 偏差 {{ (nav.deviation * 100).toFixed(1) }} cm</span>
        <template v-if="nav.mine && nav.source === 'mock' && !nav.injected">
          <span>模拟异常</span>
          <button class="tool-btn" @click="emit('demo-fault','stale')">断流</button>
          <button class="tool-btn" @click="emit('demo-fault','jump')">跳变</button>
          <button class="tool-btn" @click="emit('demo-fault','blocked')">受阻</button>
        </template>
        <span v-if="nav.injected" class="warning">模拟异常已注入</span>
      </template>
      <template v-else-if="picking">
        <button class="tool-btn" @click="resetPick">取消选点</button>
        <template v-if="draft.length">
          <span>{{ draft.length }} 个点{{ draft.length === 64 ? '（已满）' : '' }} · 绿色为终点</span>
          <button v-if="!origin" class="tool-btn" @click="draft.pop()">撤销上一点</button>
          <span v-if="startDistance > 0.05" class="warning">请回到蓝色起点附近，当前相距 {{ startDistance.toFixed(2) }} m</span>
          <span v-if="!(speed >= 0.05 && speed <= 0.25)" class="warning">速度范围 0.05–0.25 m/s</span>
          <button class="tool-btn go" :disabled="!ready || ((avoidance || !!onboard) && !!laserError) || (!avoidance && !!onboard && !onboard.directMode) || startDistance > 0.05 || !(speed >= 0.05 && speed <= 0.25)" @click="emit('navigate', draft, speed, origin, avoidance)">开始导航</button>
        </template>
        <span v-else>依次点击地图添加途经点和终点</span>
      </template>
      <template v-else>
        <button class="tool-btn" :disabled="!editable" title="单车模式下锁定遥控，定位有效且停稳 0.5 秒后可调整" @click="editPose">校准位姿</button>
        <button class="tool-btn go" :disabled="!ready" @click="picking = true">地图选点</button>
        <button v-if="ready && status?.upstreamSource === 'mock'" class="tool-btn" @click="demoRoute">示例闭环</button>
        <button v-if="ready && nav?.origin" class="tool-btn" @click="replay(nav)">复用路线</button>
        <span v-if="nav" :class="{ warning: nav.outcome === 'fault' }">{{ nav.message }}{{ nav.outcome === 'fault' ? ' · 已中止并请求停车' : '' }}</span>
        <span v-else-if="!ready">需单车在线、定位有效且遥控锁定</span>
      </template>
      <span v-if="!protectedMode" class="warning">{{ onboard ? '不绕行' : '直达模式 · 无避障' }}</span>
      <span v-if="onboard && status?.online" class="laser-key">{{ stopMargin ? '车身外缘 ' + Math.round(stopMargin * 100) + ' cm 急停' : '未确认新版停车区（旧版车心 34 cm）' }}</span>
      <span v-if="(protectedMode || onboard) && laserError" class="warning">{{ laserError }}</span>
      <span v-else-if="protectedMode" class="laser-key" :title="laser?.frame">{{ status?.upstreamSource === 'mock' ? '模拟雷达' : '/scan' }} · <b>红点</b> 障碍 · 绿线 路径<span v-if="nav?.active"> · 重规划 {{ nav.replans }} 次</span></span>
      <span v-if="protectedMode && laser?.closest != null">最近 {{ laser.closest.toFixed(2) }} m<span v-if="laser.blind.length" class="warning"> · 橙点为盲区</span></span>
      <div class="quality" v-if="status?.online && status.upstreamSource !== 'mock' && upload"
           :title="upload.warning || '请同步车端与平台时钟。均值取最近 100 个有效样本，丢帧率按序号累计。'">
        上传时延 {{ ms(upload.latencyMs) }} · 均值 {{ ms(upload.meanMs) }} ·
        丢帧率 {{ upload.lossPct == null ? '—（无序号）' : upload.lossPct.toFixed(2) + '% (' + upload.lost + '/' + upload.expected + ')' }}
        <span v-if="upload.warning" class="warning">{{ upload.warning }}</span>
      </div>
      <span v-else class="quality">{{ status?.upstreamSource === 'mock' ? '模拟车' : '离线' }} · 上传时延 — · 丢帧率 —</span>
    </div>
    <TrialResults v-model="resultsOpen" :run="nav" :robot="activeRobot?.id" :ready="!!ready" @replay="replay" @stop="emit('cancel-navigation')" />
    <div ref="wrapRef" class="stage">
      <canvas
        ref="canvasRef"
        class="canvas"
        :class="{ picking: picking || editing }"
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
.speed input { width: 62px; color: var(--text-primary); background: var(--surface-inset); border: 1px solid var(--border-strong); border-radius: 4px; padding: 3px; }
.quality { margin-left: auto; font-variant-numeric: tabular-nums; }
.warning { color: var(--warning, #ce8716); }
.tool-btn.go:not(:disabled) { background: #087974; color: white; }
.tool-btn.stop { background: #bd343c; color: white; }
.tool-btn:disabled { opacity: 0.55; cursor: not-allowed; }
.calibration .speed input { width: 84px; }
.calibration input[type="range"] { width: 108px; accent-color: var(--accent); }
.laser-key { color: var(--text-primary); }
.laser-key b { color: #ed5c47; }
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
