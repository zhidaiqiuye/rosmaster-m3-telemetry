<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import type { MapRobotView } from '@/composables/useRosBridge'
import { useTheme } from '@/composables/useTheme'
import { niceGridStep, screenToWorld, worldToScreen, type MapView } from '@/utils/kinematics'

const CAR_LENGTH_M = 0.32
const CAR_WIDTH_M = 0.26
const DISTANCE_RINGS_M = [0.5, 1.0, 2.0]

const props = defineProps<{
  robots: MapRobotView[]
  connected: boolean
  expanded?: boolean
  draftGoal?: { x: number; y: number } | null
  draftWaypoints?: Array<{ x: number; y: number }>
  routeLoop?: boolean
  hideFinishedRoute?: boolean
}>()

const emit = defineEmits<{
  (e: 'clear-trail', all: boolean): void
  (e: 'toggle-expand'): void
  (e: 'pick-goal', x: number, y: number): void
  (e: 'append-waypoint', x: number, y: number): void
  (e: 'undo-waypoint'): void
  (e: 'clear-waypoints'): void
  (e: 'enter-goal-mode'): void
  (e: 'enter-route-mode'): void
  (e: 'add-obstacle', x: number, y: number): void
  (e: 'clear-obstacles'): void
}>()

const { theme } = useTheme()

const wrapRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)
const follow = ref(true)
const showRings = ref(true)
const showLidar = ref(true)
const interactMode = ref<'pan' | 'goal' | 'route' | 'obstacle'>('pan')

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
let pointerDownPos: [number, number] | null = null
let pointerMoved = false

const activeRobot = computed(
  () => props.robots.find((r) => r.isActive) ?? props.robots[0] ?? null
)
const activeIsMock = computed(() => activeRobot.value?.upstreamSource === 'mock')

const canClearRoute = computed(
  () =>
    (props.draftWaypoints?.length ?? 0) > 0 ||
    Boolean(
      !props.hideFinishedRoute &&
        !activeRobot.value?.navigation?.active &&
        (activeRobot.value?.navigation?.route?.waypoints?.length ?? 0) > 0
    )
)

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

function drawMockObstacles(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  width: number,
  height: number
): void {
  if (!robot.mockObstacles || robot.mockObstacles.length === 0) return
  ctx.save()
  for (const obs of robot.mockObstacles) {
    const [sx, sy] = worldToScreen(obs.x, obs.y, view, width, height)
    const rPx = Math.max(4, obs.radius * view.scale)
    ctx.beginPath()
    ctx.arc(sx, sy, rPx, 0, Math.PI * 2)
    ctx.fillStyle = 'rgba(224, 86, 75, 0.22)'
    ctx.fill()
    ctx.lineWidth = 1.4
    ctx.setLineDash([4, 3])
    ctx.strokeStyle = 'rgba(224, 86, 75, 0.85)'
    ctx.stroke()
  }
  ctx.restore()
}

function drawLidarScan(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  width: number,
  height: number
): void {
  if (!showLidar.value) return
  if (robot.x === null || robot.y === null || robot.yaw === null) return
  const sectors = robot.lidar?.sectors
  if (!sectors || sectors.length === 0) return

  const angleMin = robot.lidar.angleMin ?? -Math.PI
  const angleStep = robot.lidar.angleStep ?? (2 * Math.PI) / sectors.length
  const lidarOffset = ((robot.lidarYawOffsetDeg ?? 0) * Math.PI) / 180
  const rx = robot.x
  const ry = robot.y
  const ryaw = robot.yaw

  ctx.save()
  for (let i = 0; i < sectors.length; i += 1) {
    const dist = sectors[i]
    if (dist === null || dist === undefined || !Number.isFinite(dist) || dist <= 0.05) continue
    const worldAng = ryaw + angleMin + (i + 0.5) * angleStep + lidarOffset
    const px = rx + dist * Math.cos(worldAng)
    const py = ry + dist * Math.sin(worldAng)
    const [sx, sy] = worldToScreen(px, py, view, width, height)
    if (dist < 0.48) {
      ctx.fillStyle = '#e0564b'
    } else if (dist < 0.95) {
      ctx.fillStyle = '#f0a43a'
    } else {
      ctx.fillStyle = robot.isActive ? 'rgba(76, 194, 214, 0.85)' : 'rgba(76, 194, 214, 0.35)'
    }
    ctx.beginPath()
    ctx.arc(sx, sy, robot.isActive ? 2.6 : 1.8, 0, Math.PI * 2)
    ctx.fill()
  }
  ctx.restore()
}

function drawNavPlan(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  width: number,
  height: number
): void {
  const pts = robot.plan
  if (!pts || pts.length < 2) return
  ctx.save()
  ctx.beginPath()
  for (let i = 0; i < pts.length; i += 1) {
    const [sx, sy] = worldToScreen(pts[i][0], pts[i][1], view, width, height)
    if (i === 0) ctx.moveTo(sx, sy)
    else ctx.lineTo(sx, sy)
  }
  ctx.lineWidth = robot.isActive ? 2.6 : 1.8
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'
  ctx.setLineDash([6, 4])
  ctx.strokeStyle = 'rgba(79, 178, 134, 0.92)'
  ctx.stroke()
  ctx.restore()
}

function drawNavGoal(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  gx: number,
  gy: number,
  status: 'draft' | 'active' | 'unreachable',
  width: number,
  height: number
): void {
  const [gsx, gsy] = worldToScreen(gx, gy, view, width, height)
  ctx.save()

  const isDraft = status === 'draft'
  const isUnreachable = status === 'unreachable'

  if (robot.x !== null && robot.y !== null) {
    const [rsx, rsy] = worldToScreen(robot.x, robot.y, view, width, height)
    ctx.beginPath()
    ctx.setLineDash([5, 5])
    ctx.lineWidth = isDraft ? 1.2 : 1.8
    ctx.strokeStyle = isUnreachable
      ? 'rgba(224, 86, 75, 0.85)'
      : isDraft
        ? 'rgba(79, 178, 134, 0.55)'
        : 'rgba(79, 178, 134, 0.9)'
    ctx.moveTo(rsx, rsy)
    ctx.lineTo(gsx, gsy)
    ctx.stroke()
    ctx.setLineDash([])
  }

  // 靶心圆（不可达时叠加红色 × 警示）
  const color = isUnreachable ? '#e0564b' : isDraft ? '#f0a43a' : '#4fb286'
  ctx.strokeStyle = color
  ctx.lineWidth = 2
  ctx.beginPath()
  ctx.arc(gsx, gsy, 10, 0, Math.PI * 2)
  ctx.stroke()
  if (isUnreachable) {
    ctx.beginPath()
    ctx.moveTo(gsx - 5, gsy - 5)
    ctx.lineTo(gsx + 5, gsy + 5)
    ctx.moveTo(gsx + 5, gsy - 5)
    ctx.lineTo(gsx - 5, gsy + 5)
    ctx.stroke()
  } else {
    ctx.beginPath()
    ctx.arc(gsx, gsy, 3.5, 0, Math.PI * 2)
    ctx.fillStyle = color
    ctx.fill()
  }

  ctx.font = '600 10px Consolas, monospace'
  ctx.fillStyle = color
  const labelPrefix = isUnreachable ? '不可达' : isDraft ? '预设目标' : '目标'
  ctx.fillText(
    `${labelPrefix} (${gx.toFixed(2)}, ${gy.toFixed(2)})`,
    gsx + 12,
    gsy - 6
  )
  ctx.restore()
}

function drawRouteOverlay(
  ctx: CanvasRenderingContext2D,
  robot: MapRobotView,
  waypoints: Array<{ x: number; y: number; status: 'pending' | 'active' | 'reached' | 'skipped' | 'unreachable' | 'draft' }>,
  loop: boolean,
  isDraft: boolean,
  width: number,
  height: number
): void {
  if (waypoints.length === 0) return
  ctx.save()

  const screenPts = waypoints.map((wp) => worldToScreen(wp.x, wp.y, view, width, height))

  // 草稿态从当前车辆出发连到第 1 个航点，便于直观预览整条线路
  if (isDraft && robot.x !== null && robot.y !== null) {
    const [rsx, rsy] = worldToScreen(robot.x, robot.y, view, width, height)
    ctx.beginPath()
    ctx.setLineDash([5, 5])
    ctx.lineWidth = 1.6
    ctx.strokeStyle = 'rgba(240, 164, 58, 0.7)'
    ctx.moveTo(rsx, rsy)
    ctx.lineTo(screenPts[0][0], screenPts[0][1])
    ctx.stroke()
    ctx.setLineDash([])
  }

  // 逐段绘制航点折线
  for (let i = 0; i < screenPts.length - 1; i += 1) {
    const a = screenPts[i]
    const b = screenPts[i + 1]
    const nextStatus = waypoints[i + 1].status
    ctx.beginPath()
    ctx.moveTo(a[0], a[1])
    ctx.lineTo(b[0], b[1])
    if (nextStatus === 'reached') {
      ctx.setLineDash([])
      ctx.lineWidth = 2.0
      ctx.strokeStyle = 'rgba(79, 178, 134, 0.7)'
    } else if (nextStatus === 'active') {
      ctx.setLineDash([])
      ctx.lineWidth = 2.4
      ctx.strokeStyle = 'rgba(79, 178, 134, 0.95)'
    } else if (nextStatus === 'unreachable') {
      ctx.setLineDash([5, 4])
      ctx.lineWidth = 2.0
      ctx.strokeStyle = 'rgba(224, 86, 75, 0.9)'
    } else if (nextStatus === 'skipped') {
      ctx.setLineDash([4, 4])
      ctx.lineWidth = 1.6
      ctx.strokeStyle = 'rgba(160, 168, 180, 0.65)'
    } else {
      ctx.setLineDash([6, 4])
      ctx.lineWidth = isDraft ? 2.0 : 1.8
      ctx.strokeStyle = isDraft ? 'rgba(240, 164, 58, 0.9)' : 'rgba(76, 194, 214, 0.75)'
    }
    ctx.stroke()
  }

  // 循环巡航闭合虚线 (#N -> #1)
  if (loop && screenPts.length >= 2) {
    const last = screenPts[screenPts.length - 1]
    const first = screenPts[0]
    ctx.beginPath()
    ctx.setLineDash([4, 4])
    ctx.lineWidth = 1.5
    ctx.strokeStyle = isDraft ? 'rgba(240, 164, 58, 0.65)' : 'rgba(79, 178, 134, 0.65)'
    ctx.moveTo(last[0], last[1])
    ctx.lineTo(first[0], first[1])
    ctx.stroke()
  }
  ctx.setLineDash([])

  // 绘制带序号的航点徽章
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  for (let i = 0; i < waypoints.length; i += 1) {
    const wp = waypoints[i]
    const [sx, sy] = screenPts[i]
    let stroke = '#f0a43a'
    let fill = 'rgba(15, 20, 28, 0.9)'
    let textColor = '#f0a43a'
    let text = String(i + 1)

    if (wp.status === 'reached') {
      stroke = '#4fb286'
      fill = '#4fb286'
      textColor = '#0b0e13'
      text = '✓'
    } else if (wp.status === 'active') {
      stroke = '#4fb286'
      fill = 'rgba(15, 24, 22, 0.95)'
      textColor = '#4fb286'
      ctx.beginPath()
      ctx.arc(sx, sy, 14, 0, Math.PI * 2)
      ctx.strokeStyle = 'rgba(79, 178, 134, 0.45)'
      ctx.lineWidth = 2
      ctx.stroke()
    } else if (wp.status === 'pending') {
      stroke = '#4cc2d6'
      textColor = '#4cc2d6'
    } else if (wp.status === 'skipped') {
      stroke = '#9aa4b2'
      textColor = '#9aa4b2'
      text = '跳'
    } else if (wp.status === 'unreachable') {
      stroke = '#e0564b'
      textColor = '#e0564b'
      text = '×'
    }

    ctx.beginPath()
    ctx.arc(sx, sy, 10, 0, Math.PI * 2)
    ctx.fillStyle = fill
    ctx.fill()
    ctx.lineWidth = wp.status === 'active' ? 2.4 : 1.8
    ctx.strokeStyle = stroke
    ctx.stroke()

    ctx.font = wp.status === 'active' ? 'bold 11px Consolas, monospace' : 'bold 10px Consolas, monospace'
    ctx.fillStyle = textColor
    ctx.fillText(text, sx, sy + 0.5)
  }

  ctx.textAlign = 'left'
  ctx.textBaseline = 'alphabetic'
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
    drawMockObstacles(ctx, r, width, height)
  }
  for (const r of ordered) {
    drawLidarScan(ctx, r, width, height)
  }
  for (const r of ordered) {
    drawRobotTrail(ctx, r, width, height)
  }
  for (const r of ordered) {
    drawNavPlan(ctx, r, width, height)
  }
  for (const r of ordered) {
    const activeRoute = r.navigation?.route
    const isRunning = Boolean(r.navigation?.active)
    const isResult =
      r.navigation?.state === 'reached' || r.navigation?.state === 'unreachable'
    const hideFinished = r.isActive && Boolean(props.hideFinishedRoute)

    if (isRunning && activeRoute && activeRoute.waypoints.length > 0) {
      drawRouteOverlay(ctx, r, activeRoute.waypoints, activeRoute.loop, false, width, height)
    } else if (
      r.isActive &&
      !isRunning &&
      props.draftWaypoints &&
      props.draftWaypoints.length > 0
    ) {
      drawRouteOverlay(
        ctx,
        r,
        props.draftWaypoints.map((p) => ({ x: p.x, y: p.y, status: 'draft' as const })),
        Boolean(props.routeLoop),
        true,
        width,
        height
      )
    } else if (r.isActive && !isRunning && props.draftGoal) {
      drawNavGoal(ctx, r, props.draftGoal.x, props.draftGoal.y, 'draft', width, height)
    } else if (isRunning && r.navigation?.goal) {
      drawNavGoal(ctx, r, r.navigation.goal.x, r.navigation.goal.y, 'active', width, height)
    } else if (!hideFinished && isResult && activeRoute && activeRoute.waypoints.length > 0) {
      drawRouteOverlay(ctx, r, activeRoute.waypoints, activeRoute.loop, false, width, height)
    } else if (!hideFinished && isResult && r.navigation?.goal) {
      drawNavGoal(
        ctx,
        r,
        r.navigation.goal.x,
        r.navigation.goal.y,
        r.navigation.state === 'unreachable' ? 'unreachable' : 'active',
        width,
        height
      )
    }
  }
  for (const r of ordered) {
    drawRobotBody(ctx, r, width, height)
  }
}

function tick(): void {
  drawFrame()
  rafId = requestAnimationFrame(tick)
}

function toggleMode(mode: 'goal' | 'route' | 'obstacle'): void {
  const next = interactMode.value === mode ? 'pan' : mode
  interactMode.value = next
  if (next === 'goal') {
    emit('enter-goal-mode')
  } else if (next === 'route') {
    emit('enter-route-mode')
  }
}

function onPointerDown(event: PointerEvent): void {
  dragStart = [event.clientX, event.clientY]
  pointerDownPos = [event.clientX, event.clientY]
  pointerMoved = false
  if (interactMode.value === 'pan') {
    follow.value = false
  }
  ;(event.currentTarget as HTMLElement)?.setPointerCapture?.(event.pointerId)
}

function onPointerMove(event: PointerEvent): void {
  if (!dragStart) return
  if (pointerDownPos) {
    const dist = Math.hypot(event.clientX - pointerDownPos[0], event.clientY - pointerDownPos[1])
    if (dist > 5) {
      pointerMoved = true
      follow.value = false
    }
  }
  if (interactMode.value === 'pan' || pointerMoved) {
    view.ox -= (event.clientX - dragStart[0]) / view.scale
    view.oy += (event.clientY - dragStart[1]) / view.scale
  }
  dragStart = [event.clientX, event.clientY]
}

function onPointerUp(event: PointerEvent): void {
  if (!pointerMoved && pointerDownPos && interactMode.value !== 'pan') {
    const canvas = canvasRef.value
    if (canvas) {
      const rect = canvas.getBoundingClientRect()
      const sx = event.clientX - rect.left
      const sy = event.clientY - rect.top
      const [wx, wy] = screenToWorld(sx, sy, view, rect.width, rect.height)
      if (interactMode.value === 'goal') {
        emit('pick-goal', Number(wx.toFixed(2)), Number(wy.toFixed(2)))
      } else if (interactMode.value === 'route') {
        emit('append-waypoint', Number(wx.toFixed(2)), Number(wy.toFixed(2)))
      } else if (interactMode.value === 'obstacle') {
        emit('add-obstacle', Number(wx.toFixed(2)), Number(wy.toFixed(2)))
      }
    }
  }
  dragStart = null
  pointerDownPos = null
  pointerMoved = false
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

onMounted(() => {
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
        <label class="toggle">
          <input v-model="showLidar" type="checkbox" />
          <span>雷达点云</span>
        </label>
        <button
          type="button"
          class="tool-btn"
          :class="{ 'tool-btn--active': interactMode === 'goal' }"
          @click="toggleMode('goal')"
        >
          {{ interactMode === 'goal' ? '选点中(点击地图)' : '点击选点' }}
        </button>
        <button
          type="button"
          class="tool-btn"
          :class="{ 'tool-btn--warn': interactMode === 'route' }"
          @click="toggleMode('route')"
        >
          {{ interactMode === 'route' ? '连点规划中(点击地图)' : '多点线路' }}
        </button>
        <button
          v-if="(draftWaypoints?.length ?? 0) > 0"
          type="button"
          class="tool-btn"
          @click="emit('undo-waypoint')"
        >
          撤销点
        </button>
        <button
          v-if="canClearRoute"
          type="button"
          class="tool-btn"
          @click="emit('clear-waypoints')"
        >
          清线路
        </button>
        <button
          v-if="activeIsMock"
          type="button"
          class="tool-btn"
          :class="{ 'tool-btn--warn': interactMode === 'obstacle' }"
          @click="toggleMode('obstacle')"
        >
          {{ interactMode === 'obstacle' ? '放路障中' : '+模拟路障' }}
        </button>
        <button
          v-if="activeIsMock && (activeRobot?.mockObstacles?.length ?? 0) > 0"
          type="button"
          class="tool-btn"
          @click="emit('clear-obstacles')"
        >
          清路障
        </button>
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

    <div ref="wrapRef" class="stage">
      <canvas
        ref="canvasRef"
        class="canvas"
        :class="{ 'canvas--crosshair': interactMode !== 'pan' }"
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

.tool-btn--active {
  border-color: var(--status-ok, #4fb286);
  color: var(--status-ok, #4fb286);
  background: rgba(79, 178, 134, 0.14);
}

.tool-btn--warn {
  border-color: var(--status-warn, #f0a43a);
  color: var(--status-warn, #f0a43a);
  background: rgba(240, 164, 58, 0.14);
}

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

.canvas--crosshair {
  cursor: crosshair;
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
