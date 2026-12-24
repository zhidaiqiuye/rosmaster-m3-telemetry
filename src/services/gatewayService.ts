/**
 * gatewayService.ts —— 多车本地 FastAPI 中转后端 WebSocket + REST 客户端。
 */
import type {
  FleetSettings,
  LidarScanData,
  MockObstacle,
  NavGoalRequest,
  NavigationState,
  PoseSource,
  RobotConfig,
  SyncMissionRequest,
  SyncMissionState,
  UpstreamSource
} from '@/config/topics'
import type { ConnectionState, TopicRuntime } from '@/services/rosService'

export interface ControlLeaseState {
  holderId: string | null
  isHolder: boolean
  lockedByOther: boolean
  deadmanTriggered: boolean
}

export interface RobotStatusPayload {
  online: boolean
  sender: string | null
  rxCount: number
  rxHz: number
  upstreamSource: UpstreamSource
  upstreamConnected: boolean
  lastError: string | null
  cmdVelConflict?: boolean
  cmdVelOtherPublishers?: string[]
  nav2Ready?: boolean
  odomConflict?: boolean
  odomPublishers?: string[]
  enabled: boolean
  control: ControlLeaseState
  navigation?: NavigationState
  mockObstacles?: MockObstacle[]
}

export interface GatewayTelemetryData {
  odom: {
    x: number | null
    y: number | null
    yaw: number | null
    vx: number | null
    vy: number | null
    wz: number | null
    source: PoseSource
    receivedAt: number | null
  }
  distance: number
  battery: { voltage: number | null; receivedAt: number | null }
  imu: {
    ax: number | null
    ay: number | null
    az: number | null
    gx: number | null
    gy: number | null
    gz: number | null
    receivedAt: number | null
  }
  lidar?: LidarScanData
  plan?: Array<[number, number]>
  camera: {
    src: string | null
    format: string
    fps: number
    receivedAt: number | null
  }
  cmdEcho: {
    vx: number | null
    vy: number | null
    wz: number | null
    receivedAt: number | null
  }
  topics: TopicRuntime[]
}

export interface GatewaySpeedSample {
  t: number
  vx: number
  vy: number
  wz: number
}

export interface RobotFullPayload {
  config: RobotConfig
  status: RobotStatusPayload
  data: GatewayTelemetryData
  points: Array<[number, number]>
  distance: number
  speedHistory: GatewaySpeedSample[]
}

export interface FleetStateUpdate {
  status: RobotStatusPayload
  data: GatewayTelemetryData
}

export interface GatewayMessage {
  kind: 'welcome' | 'fleet_config' | 'fleet_state' | 'status' | 'control' | 'control_ack'
  clientId?: string
  clientCount?: number
  settings?: FleetSettings
  mission?: SyncMissionState
  robots?: Record<string, RobotFullPayload>
  updates?: Record<string, FleetStateUpdate>
  statuses?: Record<string, RobotStatusPayload>
  robotId?: string | null
  status?: RobotStatusPayload
  notice?: string
  action?: string
  ok?: boolean
  message?: string
}

export interface GatewayServiceOptions {
  origin: string
  retryBaseMs?: number
  retryMaxMs?: number
}

type StateListener = (state: ConnectionState) => void
type MessageListener = (msg: GatewayMessage) => void

export function buildGatewayUrls(origin: string): { httpBase: string; wsUrl: string } {
  const trimmed = origin.trim().replace(/\/+$/, '')
  if (!trimmed) {
    const loc = globalThis.location
    if (!loc || !loc.host) {
      return { httpBase: 'http://127.0.0.1:8000', wsUrl: 'ws://127.0.0.1:8000/ws' }
    }
    const wsProto = loc.protocol === 'https:' ? 'wss:' : 'ws:'
    return {
      httpBase: '',
      wsUrl: `${wsProto}//${loc.host}/ws`
    }
  }
  const httpBase =
    trimmed.startsWith('http://') || trimmed.startsWith('https://')
      ? trimmed
      : `http://${trimmed}`
  const wsUrl = httpBase.replace(/^http/, 'ws') + '/ws'
  return { httpBase, wsUrl }
}

export class GatewayService {
  private httpBase: string
  private wsUrl: string
  private readonly retryBaseMs: number
  private readonly retryMaxMs: number

  private ws: WebSocket | null = null
  private retryTimer: ReturnType<typeof setTimeout> | null = null
  private manualClose = false

  private readonly stateListeners = new Set<StateListener>()
  private readonly messageListeners = new Set<MessageListener>()
  private state: ConnectionState

  constructor(options: GatewayServiceOptions) {
    const urls = buildGatewayUrls(options.origin)
    this.httpBase = urls.httpBase
    this.wsUrl = urls.wsUrl
    this.retryBaseMs = options.retryBaseMs ?? 1000
    this.retryMaxMs = options.retryMaxMs ?? 15000
    this.state = {
      status: 'idle',
      url: this.wsUrl,
      attempt: 0,
      nextRetryAt: null,
      lastError: null,
      connectedAt: null
    }
  }

  getState(): ConnectionState {
    return { ...this.state }
  }

  get isConnected(): boolean {
    return this.state.status === 'connected' && this.ws?.readyState === WebSocket.OPEN
  }

  onState(listener: StateListener): () => void {
    this.stateListeners.add(listener)
    listener(this.getState())
    return () => this.stateListeners.delete(listener)
  }

  onMessage(listener: MessageListener): () => void {
    this.messageListeners.add(listener)
    return () => this.messageListeners.delete(listener)
  }

  private patchState(patch: Partial<ConnectionState>): void {
    this.state = { ...this.state, ...patch }
    const snapshot = this.getState()
    this.stateListeners.forEach((fn) => fn(snapshot))
  }

  connect(): void {
    if (
      this.ws &&
      (this.ws.readyState === WebSocket.OPEN || this.ws.readyState === WebSocket.CONNECTING)
    ) {
      return
    }
    this.manualClose = false
    this.clearRetryTimer()
    this.patchState({
      status: this.state.attempt > 0 ? 'reconnecting' : 'connecting',
      nextRetryAt: null
    })

    let socket: WebSocket
    try {
      socket = new WebSocket(this.wsUrl)
    } catch (error) {
      this.patchState({
        lastError: error instanceof Error ? error.message : `无法连接 ${this.wsUrl}`
      })
      this.scheduleReconnect()
      return
    }
    this.ws = socket

    socket.onopen = () => {
      if (this.ws !== socket) return
      this.patchState({
        status: 'connected',
        attempt: 0,
        nextRetryAt: null,
        lastError: null,
        connectedAt: Date.now()
      })
    }

    socket.onmessage = (event) => {
      if (this.ws !== socket) return
      try {
        const msg = JSON.parse(String(event.data)) as GatewayMessage
        this.messageListeners.forEach((fn) => fn(msg))
      } catch {
        /* 忽略异常帧 */
      }
    }

    socket.onerror = () => {
      if (this.ws !== socket) return
      this.patchState({ lastError: `无法连接本地后端 ${this.wsUrl}` })
    }

    socket.onclose = () => {
      if (this.ws !== socket) return
      this.ws = null
      if (this.manualClose) return
      this.patchState({ status: 'reconnecting', connectedAt: null })
      this.scheduleReconnect()
    }
  }

  disconnect(): void {
    this.manualClose = true
    this.clearRetryTimer()
    if (this.ws) {
      try {
        this.ws.close()
      } catch {
        /* 忽略 */
      }
      this.ws = null
    }
    this.patchState({ status: 'closed', nextRetryAt: null, connectedAt: null })
  }

  private scheduleReconnect(): void {
    if (this.manualClose) return
    this.clearRetryTimer()
    const attempt = this.state.attempt + 1
    const delay = Math.min(this.retryBaseMs * 2 ** (attempt - 1), this.retryMaxMs)
    this.patchState({
      status: 'reconnecting',
      attempt,
      nextRetryAt: Date.now() + delay
    })
    this.retryTimer = setTimeout(() => {
      this.retryTimer = null
      this.connect()
    }, delay)
  }

  private clearRetryTimer(): void {
    if (this.retryTimer) {
      clearTimeout(this.retryTimer)
      this.retryTimer = null
    }
  }

  private sendJson(payload: Record<string, unknown>): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      throw new Error('未连接到本地后端，无法发送指令')
    }
    this.ws.send(JSON.stringify(payload))
  }

  acquireTeleop(robotId: string): void {
    this.sendJson({ type: 'teleop_acquire', robotId })
  }

  releaseTeleop(robotId: string): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return
    this.ws.send(JSON.stringify({ type: 'teleop_release', robotId }))
  }

  publishCmdVel(robotId: string, vx: number, vy: number, wz: number): void {
    this.sendJson({ type: 'cmd_vel', robotId, vx, vy, wz })
  }

  acquireGroupTeleop(robotIds: string[]): void {
    this.sendJson({ type: 'group_acquire', robotIds })
  }

  releaseGroupTeleop(robotIds: string[]): void {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return
    this.ws.send(JSON.stringify({ type: 'group_release', robotIds }))
  }

  publishGroupCmdVel(robotIds: string[], vx: number, vy: number, wz: number): void {
    this.sendJson({ type: 'group_cmd_vel', robotIds, vx, vy, wz })
  }

  sendHalt(robotId: string): void {
    this.sendJson({ type: 'halt', robotId })
  }

  sendHaltAll(): void {
    this.sendJson({ type: 'halt_all' })
  }

  async startMission(req: SyncMissionRequest): Promise<{ message: string; mission: SyncMissionState }> {
    const res = await fetch(`${this.httpBase}/api/fleet/mission/start`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(req)
    })
    if (!res.ok) {
      let detail = `启动同步发车失败 (HTTP ${res.status})`
      try {
        const body = (await res.json()) as { detail?: string }
        if (body.detail) detail = body.detail
      } catch {
        /* 忽略 */
      }
      throw new Error(detail)
    }
    return (await res.json()) as { message: string; mission: SyncMissionState }
  }

  async stopMission(): Promise<void> {
    const res = await fetch(`${this.httpBase}/api/fleet/mission/stop`, { method: 'POST' })
    if (!res.ok) throw new Error(`中止任务失败 (HTTP ${res.status})`)
  }

  async setRobotCamera(robotId: string, enabled: boolean): Promise<void> {
    const res = await fetch(
      `${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}/camera?enabled=${enabled ? 'true' : 'false'}`,
      { method: 'POST' }
    )
    if (!res.ok) throw new Error(`切换相机订阅失败 (HTTP ${res.status})`)
  }

  async addRobot(payload: Omit<RobotConfig, 'id'> & { id?: string }): Promise<RobotFullPayload> {
    const res = await fetch(`${this.httpBase}/api/fleet/robots`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    })
    if (!res.ok) throw new Error(`添加小车失败 (HTTP ${res.status})`)
    const body = (await res.json()) as { robot: RobotFullPayload }
    return body.robot
  }

  async updateRobot(robotId: string, config: RobotConfig): Promise<RobotFullPayload> {
    const res = await fetch(`${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(config)
    })
    if (!res.ok) throw new Error(`更新小车配置失败 (HTTP ${res.status})`)
    const body = (await res.json()) as { robot: RobotFullPayload }
    return body.robot
  }

  async deleteRobot(robotId: string): Promise<void> {
    const res = await fetch(`${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}`, {
      method: 'DELETE'
    })
    if (!res.ok) throw new Error(`删除小车失败 (HTTP ${res.status})`)
  }

  async updateSettings(settings: FleetSettings): Promise<FleetSettings> {
    const res = await fetch(`${this.httpBase}/api/fleet/settings`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(settings)
    })
    if (!res.ok) throw new Error(`更新控制频率失败 (HTTP ${res.status})`)
    const body = (await res.json()) as { settings: FleetSettings }
    return body.settings
  }

  async clearTrail(robotId?: string): Promise<void> {
    const path = robotId
      ? `/api/fleet/robots/${encodeURIComponent(robotId)}/trail/clear`
      : '/api/fleet/trail/clear'
    const res = await fetch(`${this.httpBase}${path}`, { method: 'POST' })
    if (!res.ok) throw new Error(`清除轨迹失败 (HTTP ${res.status})`)
  }

  async startNavigation(
    robotId: string,
    req: NavGoalRequest
  ): Promise<{ message: string; navigation: NavigationState }> {
    const res = await fetch(
      `${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}/navigate`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(req)
      }
    )
    if (!res.ok) {
      let detail = `启动自主导航失败 (HTTP ${res.status})`
      try {
        const body = (await res.json()) as { detail?: string }
        if (body.detail) detail = body.detail
      } catch {
        /* 忽略 */
      }
      throw new Error(detail)
    }
    return (await res.json()) as { message: string; navigation: NavigationState }
  }

  async cancelNavigation(robotId: string): Promise<NavigationState> {
    const res = await fetch(
      `${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}/navigate/cancel`,
      { method: 'POST' }
    )
    if (!res.ok) throw new Error(`取消自主导航失败 (HTTP ${res.status})`)
    const body = (await res.json()) as { navigation: NavigationState }
    return body.navigation
  }

  async addMockObstacle(
    robotId: string,
    x: number,
    y: number,
    radius = 0.28
  ): Promise<MockObstacle[]> {
    const res = await fetch(
      `${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}/mock-obstacles`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ x, y, radius })
      }
    )
    if (!res.ok) throw new Error(`添加模拟障碍物失败 (HTTP ${res.status})`)
    const body = (await res.json()) as { obstacles: MockObstacle[] }
    return body.obstacles
  }

  async clearMockObstacles(robotId: string): Promise<void> {
    const res = await fetch(
      `${this.httpBase}/api/fleet/robots/${encodeURIComponent(robotId)}/mock-obstacles`,
      { method: 'DELETE' }
    )
    if (!res.ok) throw new Error(`清空模拟障碍物失败 (HTTP ${res.status})`)
  }
}
