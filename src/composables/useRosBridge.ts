/**
 * useRosBridge —— 多车通信状态层（支持 4~5 辆小车同时在线监测、单车聚焦遥控、全车急停与 2D 地图偏移变换）。
 */
import { computed, onScopeDispose, reactive, ref } from 'vue'
import type { ConnectionState, TopicRuntime } from '@/services/rosService'
import {
  GatewayService,
  type ControlLeaseState,
  type GatewayMessage,
  type GatewayTelemetryData,
  type RobotFullPayload,
  type RobotStatusPayload
} from '@/services/gatewayService'
import {
  BATTERY,
  SPEED_HISTORY_LIMIT,
  STALE_AFTER_MS,
  TRAIL_MAX_POINTS,
  loadConnectionProfile,
  saveConnectionProfile,
  type ConnectionProfile,
  type ControlScope,
  type FleetSettings,
  type LidarScanData,
  type MockObstacle,
  type NavGoalRequest,
  type NavigationState,
  type PoseSource,
  type RobotConfig,
  type SyncMissionRequest,
  type SyncMissionState
} from '@/config/topics'
import { applyPointOffset, applyPoseOffset } from '@/utils/kinematics'

export interface SpeedSample {
  t: number
  vx: number
  vy: number
  wz: number
}

export type TrailPoint = [number, number]
export type TopicHealth = 'waiting' | 'live' | 'stale' | 'missing'

export interface RobotRuntimeState {
  config: RobotConfig
  status: RobotStatusPayload
  odom: GatewayTelemetryData['odom']
  lidar: LidarScanData
  plan: TrailPoint[]
  distance: number
  battery: GatewayTelemetryData['battery']
  camera: GatewayTelemetryData['camera']
  topics: Record<string, TopicRuntime>
  trail: TrailPoint[]
  speedHistory: SpeedSample[]
}

export interface MapRobotView {
  id: string
  name: string
  color: string
  isActive: boolean
  online: boolean
  upstreamSource: string
  source: PoseSource
  x: number | null
  y: number | null
  yaw: number | null
  vx: number | null
  vy: number | null
  distance: number
  trail: TrailPoint[]
  plan: TrailPoint[]
  lidar: LidarScanData
  lidarYawOffsetDeg: number
  navigation: NavigationState
  mockObstacles: MockObstacle[]
}

const DEFAULT_CONTROL: ControlLeaseState = {
  holderId: null,
  isHolder: false,
  lockedByOther: false,
  deadmanTriggered: false
}

const EMPTY_ODOM: GatewayTelemetryData['odom'] = {
  x: null,
  y: null,
  yaw: null,
  vx: null,
  vy: null,
  wz: null,
  source: 'none',
  receivedAt: null
}

const EMPTY_LIDAR: LidarScanData = {
  sectors: [],
  angleMin: -Math.PI,
  angleStep: (2 * Math.PI) / 72,
  rangeMax: 12,
  minRange: null,
  receivedAt: null
}

const DEFAULT_NAVIGATION: NavigationState = {
  active: false,
  state: 'idle',
  unreachableReason: null,
  goal: null,
  route: null,
  distanceRemaining: null,
  minObstacleDist: null,
  steerAngleDeg: 0,
  elapsedSec: null,
  message: ''
}

function buildRobotRuntime(full: RobotFullPayload): RobotRuntimeState {
  const topicsMap: Record<string, TopicRuntime> = {}
  for (const item of full.data.topics ?? []) {
    topicsMap[item.key] = item
  }
  return {
    config: { ...full.config },
    status: {
      ...full.status,
      control: full.status.control ? { ...full.status.control } : { ...DEFAULT_CONTROL },
      navigation: full.status.navigation ? { ...full.status.navigation } : { ...DEFAULT_NAVIGATION },
      mockObstacles: full.status.mockObstacles ? full.status.mockObstacles.map((o) => ({ ...o })) : []
    },
    odom: { ...full.data.odom },
    lidar: full.data.lidar
      ? { ...full.data.lidar, sectors: [...full.data.lidar.sectors] }
      : { ...EMPTY_LIDAR, sectors: [] },
    plan: Array.isArray(full.data.plan) ? full.data.plan.map(([px, py]) => [px, py]) : [],
    distance: full.distance ?? full.data.distance ?? 0,
    battery: { ...full.data.battery },
    camera: { ...full.data.camera },
    topics: topicsMap,
    trail: (full.points ?? []).slice(-TRAIL_MAX_POINTS),
    speedHistory: (full.speedHistory ?? []).slice(-SPEED_HISTORY_LIMIT)
  }
}

export function useRosBridge(initialProfile?: ConnectionProfile) {
  const profile = reactive<ConnectionProfile>(
    initialProfile ? { ...initialProfile } : loadConnectionProfile()
  )

  const connection = reactive<ConnectionState>({
    status: 'idle',
    url: '',
    attempt: 0,
    nextRetryAt: null,
    lastError: null,
    connectedAt: null
  })

  const fleetSettings = reactive<FleetSettings>({ cmdLoopHz: 100 })
  const mission = reactive<SyncMissionState>({
    active: false,
    robotIds: [],
    vx: 0,
    vy: 0,
    wz: 0,
    durationSec: 0,
    distanceM: null,
    progress: 0,
    remainingSec: 0
  })
  const controlScope = ref<ControlScope>('single')
  const groupRobotIds = ref<string[]>([])
  const clientCount = ref(0)
  const controlNotice = ref<string | null>(null)
  const now = ref(Date.now())

  const robots = reactive<Record<string, RobotRuntimeState>>({})
  const activeRobotId = ref<string>('')

  let gatewayService: GatewayService | null = null
  let cleanups: Array<() => void> = []
  let ticker: ReturnType<typeof setInterval> | null = null

  function ensureActiveRobot(): void {
    const ids = Object.keys(robots)
    if (ids.length === 0) {
      activeRobotId.value = ''
      groupRobotIds.value = []
      return
    }
    if (!activeRobotId.value || !robots[activeRobotId.value]) {
      activeRobotId.value = ids[0]
    }
    const validGroup = groupRobotIds.value.filter((id) => Boolean(robots[id]?.config.enabled))
    if (validGroup.length === 0) {
      groupRobotIds.value = ids.filter((id) => robots[id].config.enabled)
    } else {
      groupRobotIds.value = validGroup
    }
  }

  function applyRobotData(target: RobotRuntimeState, status: RobotStatusPayload, data: GatewayTelemetryData): void {
    target.status = {
      ...status,
      control: status.control ? { ...status.control } : { ...DEFAULT_CONTROL },
      navigation: status.navigation ? { ...status.navigation } : { ...DEFAULT_NAVIGATION },
      mockObstacles: status.mockObstacles ? status.mockObstacles.map((o) => ({ ...o })) : []
    }
    target.battery = { ...data.battery }
    target.camera = { ...data.camera }
    if (data.lidar) {
      target.lidar = { ...data.lidar, sectors: [...data.lidar.sectors] }
    }
    if (Array.isArray(data.plan)) {
      target.plan = data.plan.map(([px, py]) => [px, py])
    }

    const prevOdomAt = target.odom.receivedAt
    target.odom = { ...data.odom }
    if (typeof data.distance === 'number') {
      target.distance = data.distance
    }

    if (
      data.odom.receivedAt !== null &&
      data.odom.receivedAt !== prevOdomAt &&
      data.odom.x !== null &&
      data.odom.y !== null
    ) {
      const last = target.trail[target.trail.length - 1]
      if (!last || Math.abs(last[0] - data.odom.x) + Math.abs(last[1] - data.odom.y) > 0.01) {
        const nextTrail = target.trail.slice()
        nextTrail.push([data.odom.x, data.odom.y])
        if (nextTrail.length > TRAIL_MAX_POINTS) {
          nextTrail.splice(0, nextTrail.length - TRAIL_MAX_POINTS)
        }
        target.trail = nextTrail
      }

      if (data.odom.vx !== null && data.odom.vy !== null && data.odom.wz !== null) {
        const nextSpeed = target.speedHistory.slice()
        nextSpeed.push({
          t: data.odom.receivedAt,
          vx: data.odom.vx,
          vy: data.odom.vy,
          wz: data.odom.wz
        })
        if (nextSpeed.length > SPEED_HISTORY_LIMIT) {
          nextSpeed.splice(0, nextSpeed.length - SPEED_HISTORY_LIMIT)
        }
        target.speedHistory = nextSpeed
      }
    }

    if (Array.isArray(data.topics)) {
      for (const item of data.topics) {
        target.topics[item.key] = item
      }
    }
  }

  function applyFleetSnapshot(map: Record<string, RobotFullPayload>): void {
    const incomingIds = new Set(Object.keys(map))
    for (const oldId of Object.keys(robots)) {
      if (!incomingIds.has(oldId)) delete robots[oldId]
    }
    for (const [rid, full] of Object.entries(map)) {
      robots[rid] = buildRobotRuntime(full)
    }
    ensureActiveRobot()
  }

  function applyGatewayMessage(msg: GatewayMessage): void {
    if (typeof msg.clientCount === 'number') {
      clientCount.value = msg.clientCount
    }
    if (msg.settings) {
      fleetSettings.cmdLoopHz = msg.settings.cmdLoopHz
    }
    if (msg.mission) {
      Object.assign(mission, msg.mission)
    }
    if (msg.notice) {
      controlNotice.value = msg.notice
    } else if (msg.kind === 'control_ack' && msg.ok === false && msg.message) {
      controlNotice.value = msg.message
    }

    if ((msg.kind === 'welcome' || msg.kind === 'fleet_config') && msg.robots) {
      applyFleetSnapshot(msg.robots)
      return
    }

    if (msg.kind === 'fleet_state' && msg.updates) {
      for (const [rid, upd] of Object.entries(msg.updates)) {
        const target = robots[rid]
        if (target) applyRobotData(target, upd.status, upd.data)
      }
      return
    }

    if ((msg.kind === 'status' || msg.kind === 'control') && msg.statuses) {
      for (const [rid, status] of Object.entries(msg.statuses)) {
        const target = robots[rid]
        if (target) {
          target.status = {
            ...status,
            control: status.control ? { ...status.control } : { ...DEFAULT_CONTROL }
          }
        }
      }
      return
    }

    if (msg.kind === 'control_ack' && msg.robotId && msg.status && robots[msg.robotId]) {
      robots[msg.robotId].status = {
        ...msg.status,
        control: msg.status.control ? { ...msg.status.control } : { ...DEFAULT_CONTROL }
      }
    }
  }

  function teardownTransport(): void {
    cleanups.forEach((fn) => fn())
    cleanups = []
    if (gatewayService) {
      gatewayService.disconnect()
      gatewayService = null
    }
    for (const key of Object.keys(robots)) {
      delete robots[key]
    }
    activeRobotId.value = ''
    clientCount.value = 0
  }

  function startGateway(): void {
    const svc = new GatewayService({ origin: profile.gatewayOrigin })
    gatewayService = svc
    cleanups.push(
      svc.onState((state) => {
        Object.assign(connection, state)
      })
    )
    cleanups.push(svc.onMessage((msg) => applyGatewayMessage(msg)))
    svc.connect()
  }

  /* ------------------------------------------------------------ 派生状态 */

  const isConnected = computed(() => connection.status === 'connected')

  const robotList = computed(() => Object.values(robots))

  const activeRobot = computed<RobotRuntimeState | null>(() =>
    activeRobotId.value ? (robots[activeRobotId.value] ?? null) : null
  )

  const onlineCount = computed(() => robotList.value.filter((r) => r.status.online).length)

  const isVehicleOnline = computed(() => Boolean(activeRobot.value?.status.online))

  const rxHz = computed(() => activeRobot.value?.status.rxHz ?? 0)

  const activeControl = computed<ControlLeaseState>(
    () => activeRobot.value?.status.control ?? DEFAULT_CONTROL
  )

  const targetRobotIds = computed<string[]>(() => {
    if (controlScope.value === 'group') {
      return groupRobotIds.value.filter((id) => Boolean(robots[id]?.config.enabled))
    }
    return activeRobotId.value && robots[activeRobotId.value]?.config.enabled
      ? [activeRobotId.value]
      : []
  })

  const targetLockedByOther = computed<boolean>(() =>
    targetRobotIds.value.some((id) => Boolean(robots[id]?.status.control.lockedByOther))
  )

  const targetDeadmanTriggered = computed<boolean>(() =>
    targetRobotIds.value.some((id) => Boolean(robots[id]?.status.control.deadmanTriggered))
  )

  const targetSummaryName = computed<string>(() => {
    if (controlScope.value === 'group') {
      const names = targetRobotIds.value.map((id) => robots[id]?.config.name ?? id)
      if (names.length === 0) return '未勾选车辆'
      return `编组 ${names.length} 辆 (${names.slice(0, 2).join(', ')}${names.length > 2 ? '…' : ''})`
    }
    return activeRobot.value?.config.name ?? ''
  })

  const odom = computed(() => activeRobot.value?.odom ?? EMPTY_ODOM)
  const lidar = computed(() => activeRobot.value?.lidar ?? EMPTY_LIDAR)
  const activeNavigation = computed<NavigationState>(
    () => activeRobot.value?.status.navigation ?? DEFAULT_NAVIGATION
  )
  const activeMockObstacles = computed<MockObstacle[]>(
    () => activeRobot.value?.status.mockObstacles ?? []
  )
  const distance = computed(() => activeRobot.value?.distance ?? 0)
  const battery = computed(() => activeRobot.value?.battery ?? { voltage: null, receivedAt: null })
  const batteryLow = computed(
    () => battery.value.voltage !== null && battery.value.voltage < BATTERY.lowWarn
  )
  const camera = computed(
    () => activeRobot.value?.camera ?? { src: null, format: '', fps: 0, receivedAt: null }
  )
  const speedHistory = computed(() => activeRobot.value?.speedHistory ?? [])
  const topics = computed(() => activeRobot.value?.topics ?? {})
  const topicList = computed(() => Object.values(topics.value))

  function healthOf(key: string): TopicHealth {
    const runtime = topics.value[key]
    if (!runtime) return 'waiting'
    if (runtime.available === false) return 'missing'
    if (runtime.lastMessageAt === null) return 'waiting'
    return now.value - runtime.lastMessageAt > STALE_AFTER_MS ? 'stale' : 'live'
  }

  /** 多车 2D 地图视图：按每辆车的 (offsetX, offsetY, offsetYawDeg) 变换到统一坐标系。 */
  const mapRobots = computed<MapRobotView[]>(() =>
    robotList.value
      .filter((r) => r.config.enabled)
      .map((r) => {
        const { offsetX, offsetY, offsetYawDeg } = r.config
        const hasPose = r.odom.x !== null && r.odom.y !== null && r.odom.yaw !== null
        const transformed = hasPose
          ? applyPoseOffset(
              r.odom.x as number,
              r.odom.y as number,
              r.odom.yaw as number,
              offsetX,
              offsetY,
              offsetYawDeg
            )
          : { x: null, y: null, yaw: null }

        const trail =
          offsetX === 0 && offsetY === 0 && offsetYawDeg === 0
            ? r.trail
            : r.trail.map(([tx, ty]) =>
                applyPointOffset(tx, ty, offsetX, offsetY, offsetYawDeg)
              )

        const nav = r.status.navigation ?? DEFAULT_NAVIGATION
        const navGoalTransformed =
          nav.goal !== null
            ? (() => {
                const [gx, gy] = applyPointOffset(
                  nav.goal.x,
                  nav.goal.y,
                  offsetX,
                  offsetY,
                  offsetYawDeg
                )
                return {
                  ...nav.goal,
                  x: gx,
                  y: gy,
                  yawDeg:
                    nav.goal.yawDeg !== null ? nav.goal.yawDeg + offsetYawDeg : null
                }
              })()
            : null

        const routeTransformed =
          nav.route
            ? {
                ...nav.route,
                waypoints: nav.route.waypoints.map((wp) => {
                  const [wx, wy] = applyPointOffset(
                    wp.x,
                    wp.y,
                    offsetX,
                    offsetY,
                    offsetYawDeg
                  )
                  return {
                    ...wp,
                    x: wx,
                    y: wy,
                    yawDeg:
                      wp.yawDeg !== null && wp.yawDeg !== undefined
                        ? wp.yawDeg + offsetYawDeg
                        : null
                  }
                })
              }
            : null

        const obstaclesTransformed = (r.status.mockObstacles ?? []).map((o) => {
          const [ox, oy] = applyPointOffset(o.x, o.y, offsetX, offsetY, offsetYawDeg)
          return { ...o, x: ox, y: oy }
        })

        const plan =
          offsetX === 0 && offsetY === 0 && offsetYawDeg === 0
            ? r.plan
            : r.plan.map(([px, py]) =>
                applyPointOffset(px, py, offsetX, offsetY, offsetYawDeg)
              )

        return {
          id: r.config.id,
          name: r.config.name,
          color: r.config.color,
          isActive: r.config.id === activeRobotId.value,
          online: r.status.online,
          upstreamSource: r.config.upstreamSource,
          source: r.odom.source,
          x: transformed.x,
          y: transformed.y,
          yaw: transformed.yaw,
          vx: r.odom.vx,
          vy: r.odom.vy,
          distance: r.distance,
          trail,
          plan,
          lidar: r.lidar,
          lidarYawOffsetDeg: r.config.lidarYawOffsetDeg ?? 0,
          navigation: { ...nav, goal: navGoalTransformed, route: routeTransformed },
          mockObstacles: obstaclesTransformed
        }
      })
  )

  /* ------------------------------------------------------------ 车队与操控动作 */

  function selectRobot(robotId: string): void {
    if (!robots[robotId] || robotId === activeRobotId.value) return
    if (controlScope.value === 'single' && activeRobotId.value && gatewayService && isConnected.value) {
      gatewayService.releaseTeleop(activeRobotId.value)
    }
    controlNotice.value = null
    activeRobotId.value = robotId
  }

  function setControlScope(scope: ControlScope): void {
    if (scope === controlScope.value) return
    releaseTeleop()
    controlNotice.value = null
    controlScope.value = scope
    if (scope === 'group' && groupRobotIds.value.length === 0) {
      selectAllGroupRobots()
    }
  }

  function toggleGroupRobot(robotId: string): void {
    if (!robots[robotId]?.config.enabled) return
    const exists = groupRobotIds.value.includes(robotId)
    if (exists) {
      groupRobotIds.value = groupRobotIds.value.filter((id) => id !== robotId)
    } else {
      groupRobotIds.value = [...groupRobotIds.value, robotId]
    }
  }

  function selectAllGroupRobots(): void {
    groupRobotIds.value = robotList.value.filter((r) => r.config.enabled).map((r) => r.config.id)
  }

  function acquireTeleop(): void {
    controlNotice.value = null
    if (!gatewayService) return
    if (controlScope.value === 'group') {
      if (targetRobotIds.value.length === 0) {
        throw new Error('请先在顶部车队栏勾选至少一辆小车')
      }
      gatewayService.acquireGroupTeleop(targetRobotIds.value)
      return
    }
    if (!activeRobotId.value) return
    gatewayService.acquireTeleop(activeRobotId.value)
  }

  function releaseTeleop(): void {
    if (!gatewayService) return
    if (controlScope.value === 'group') {
      gatewayService.releaseGroupTeleop(
        targetRobotIds.value.length > 0 ? targetRobotIds.value : Object.keys(robots)
      )
      return
    }
    if (!activeRobotId.value) return
    gatewayService.releaseTeleop(activeRobotId.value)
  }

  function publishTwist(vx: number, vy: number, wz: number): void {
    if (!gatewayService || !isConnected.value || targetRobotIds.value.length === 0) {
      throw new Error('未连接到后端或未选中目标小车')
    }
    if (controlScope.value === 'group') {
      gatewayService.publishGroupCmdVel(targetRobotIds.value, vx, vy, wz)
      return
    }
    gatewayService.publishCmdVel(targetRobotIds.value[0], vx, vy, wz)
  }

  async function startSyncMission(req: SyncMissionRequest): Promise<string> {
    if (!gatewayService || !isConnected.value) {
      throw new Error('未连接到本地后端')
    }
    const res = await gatewayService.startMission(req)
    Object.assign(mission, res.mission)
    return res.message
  }

  async function stopSyncMission(): Promise<void> {
    if (!gatewayService || !isConnected.value) return
    await gatewayService.stopMission()
  }

  async function setActiveCameraEnabled(enabled: boolean): Promise<void> {
    if (!gatewayService || !isConnected.value || !activeRobotId.value) return
    try {
      await gatewayService.setRobotCamera(activeRobotId.value, enabled)
    } catch {
      /* 忽略切换错误 */
    }
  }

  function stopAll(): { ok: boolean; message: string } {
    try {
      if (!gatewayService || !isConnected.value) {
        throw new Error('未连接到本地后端，无法执行全车急停')
      }
      gatewayService.sendHaltAll()
      return { ok: true, message: '已向车队全部小车发送 ALL STOP 零速急停' }
    } catch (error) {
      return { ok: false, message: error instanceof Error ? error.message : '急停发送失败' }
    }
  }

  async function addRobot(payload: Omit<RobotConfig, 'id'> & { id?: string }): Promise<void> {
    if (!gatewayService) throw new Error('未连接到本地后端')
    const created = await gatewayService.addRobot(payload)
    activeRobotId.value = created.config.id
  }

  async function updateRobot(robotId: string, config: RobotConfig): Promise<void> {
    if (!gatewayService) throw new Error('未连接到本地后端')
    await gatewayService.updateRobot(robotId, config)
  }

  async function deleteRobot(robotId: string): Promise<void> {
    if (!gatewayService) throw new Error('未连接到本地后端')
    await gatewayService.deleteRobot(robotId)
  }

  async function updateSettings(settings: FleetSettings): Promise<void> {
    if (!gatewayService) throw new Error('未连接到本地后端')
    const updated = await gatewayService.updateSettings(settings)
    fleetSettings.cmdLoopHz = updated.cmdLoopHz
  }

  async function clearTrail(all = false): Promise<void> {
    if (!gatewayService || !isConnected.value) return
    await gatewayService.clearTrail(all ? undefined : activeRobotId.value || undefined)
  }

  async function startNavigation(req: NavGoalRequest, robotId?: string): Promise<string> {
    const rid = robotId || activeRobotId.value
    if (!gatewayService || !isConnected.value || !rid) {
      throw new Error('未连接到本地后端或未选中目标小车')
    }
    const res = await gatewayService.startNavigation(rid, req)
    if (robots[rid]) {
      robots[rid].status.navigation = res.navigation
    }
    return res.message
  }

  async function cancelNavigation(robotId?: string): Promise<void> {
    const rid = robotId || activeRobotId.value
    if (!gatewayService || !isConnected.value || !rid) return
    const nav = await gatewayService.cancelNavigation(rid)
    if (robots[rid]) {
      robots[rid].status.navigation = nav
    }
  }

  async function addMockObstacle(x: number, y: number, radius = 0.28, robotId?: string): Promise<void> {
    const rid = robotId || activeRobotId.value
    if (!gatewayService || !isConnected.value || !rid) return
    const list = await gatewayService.addMockObstacle(rid, x, y, radius)
    if (robots[rid]) {
      robots[rid].status.mockObstacles = list
    }
  }

  async function clearMockObstacles(robotId?: string): Promise<void> {
    const rid = robotId || activeRobotId.value
    if (!gatewayService || !isConnected.value || !rid) return
    await gatewayService.clearMockObstacles(rid)
    if (robots[rid]) {
      robots[rid].status.mockObstacles = []
    }
  }

  async function setGatewayOrigin(origin: string): Promise<void> {
    profile.gatewayOrigin = origin.trim()
    saveConnectionProfile({ ...profile })
    teardownTransport()
    startGateway()
  }

  /* ------------------------------------------------------------ 生命周期 */

  function start(): void {
    if (ticker === null) {
      ticker = setInterval(() => {
        now.value = Date.now()
      }, 500)
    }
    teardownTransport()
    startGateway()
  }

  function shutdown(): void {
    if (ticker !== null) {
      clearInterval(ticker)
      ticker = null
    }
    teardownTransport()
  }

  onScopeDispose(() => {
    shutdown()
  })

  return {
    profile,
    connection,
    fleetSettings,
    mission,
    controlScope,
    groupRobotIds,
    targetRobotIds,
    targetLockedByOther,
    targetDeadmanTriggered,
    targetSummaryName,
    clientCount,
    controlNotice,
    robots,
    robotList,
    activeRobotId,
    activeRobot,
    onlineCount,
    mapRobots,
    topics,
    topicList,
    now,
    battery,
    batteryLow,
    odom,
    lidar,
    activeNavigation,
    activeMockObstacles,
    distance,
    camera,
    speedHistory,
    activeControl,
    isConnected,
    isVehicleOnline,
    rxHz,
    healthOf,
    selectRobot,
    setControlScope,
    toggleGroupRobot,
    selectAllGroupRobots,
    start,
    stopAll,
    publishTwist,
    acquireTeleop,
    releaseTeleop,
    startSyncMission,
    stopSyncMission,
    startNavigation,
    cancelNavigation,
    addMockObstacle,
    clearMockObstacles,
    setActiveCameraEnabled,
    addRobot,
    updateRobot,
    deleteRobot,
    updateSettings,
    clearTrail,
    setGatewayOrigin,
    shutdown
  }
}
