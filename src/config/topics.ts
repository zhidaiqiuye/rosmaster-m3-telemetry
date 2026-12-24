/**
 * 话题与多车连接配置 —— 换话题名 / 消息类型 / 车队默认参数只改这一个文件。
 */

export interface TopicSpec {
  key: string
  label: string
  name: string
  messageType: string
  throttleRate?: number
  queueLength?: number
}

export type TransportMode = 'gateway' | 'direct-rosbridge'
export type UpstreamSource = 'mock' | 'rosbridge' | 'udp_bridge'
export type PoseSource = 'odom' | 'odom_raw' | 'integrate' | 'none'
export type PoseSourceMode = 'auto' | 'odom' | 'odom_raw'
export type ControlScope = 'single' | 'group'

export interface RobotConfig {
  id: string
  name: string
  color: string
  upstreamSource: UpstreamSource
  carHost: string
  rosbridgePort: number
  udpPort: number
  carCmdPort: number
  poseSource?: PoseSourceMode
  offsetX: number
  offsetY: number
  offsetYawDeg: number
  lidarYawOffsetDeg?: number
  speedScale: number
  enabled: boolean
}

export interface LidarScanData {
  sectors: Array<number | null>
  angleMin: number
  angleStep: number
  rangeMax: number
  minRange: number | null
  receivedAt: number | null
}

export type NavMode = 'local_vfh' | 'nav2'

export type NavStatus =
  | 'idle'
  | 'navigating'
  | 'avoiding'
  | 'reached'
  | 'unreachable'
  | 'blocked'
  | 'stuck'
  | 'lidar_stale'
  | 'cancelled'

export type UnreachableReason =
  | 'goal_occupied'
  | 'path_blocked_enclosed'
  | 'corridor_too_narrow'
  | 'no_progress_trap'

export type WaypointStatus = 'pending' | 'active' | 'reached' | 'skipped' | 'unreachable'

export interface WaypointItem {
  x: number
  y: number
  yawDeg?: number | null
}

export interface RouteWaypointState extends WaypointItem {
  status: WaypointStatus
}

export interface NavigationRouteState {
  waypoints: RouteWaypointState[]
  currentIndex: number
  total: number
  completedCount: number
  skippedCount: number
  loop: boolean
  skipUnreachable: boolean
  lap: number
}

export interface NavGoalRequest {
  mode?: NavMode
  frameId?: string
  x: number
  y: number
  yawDeg?: number | null
  waypoints?: WaypointItem[]
  loop?: boolean
  skipUnreachable?: boolean
  maxSpeed: number
  safetyDist: number
  avoidObstacles: boolean
  goalTolerance?: number
}

export interface NavigationState {
  active: boolean
  mode?: NavMode
  algorithm?: string
  phase?: string
  attemptCount?: number
  state: NavStatus
  unreachableReason?: UnreachableReason | null
  goal: {
    mode?: NavMode
    frameId?: string
    x: number
    y: number
    yawDeg: number | null
    maxSpeed: number
    safetyDist: number
    avoidObstacles: boolean
    goalTolerance: number
  } | null
  route?: NavigationRouteState | null
  distanceRemaining: number | null
  minObstacleDist: number | null
  steerAngleDeg: number
  elapsedSec?: number | null
  message: string
}

export interface MockObstacle {
  id: string
  x: number
  y: number
  radius: number
}

export interface SyncMissionRequest {
  robotIds: string[]
  vx: number
  vy: number
  wz: number
  durationSec: number
  distanceM?: number | null
}

export interface SyncMissionState {
  active: boolean
  robotIds: string[]
  vx: number
  vy: number
  wz: number
  durationSec: number
  distanceM: number | null
  progress: number
  remainingSec: number
}

export interface FleetSettings {
  cmdLoopHz: number
}

export const CMD_HZ_OPTIONS = [20, 50, 100] as const

export const ROBOT_COLOR_PRESETS = [
  '#4CC2D6',
  '#F0A43A',
  '#4FB286',
  '#E0564B',
  '#A78BFA',
  '#F472B6'
] as const

export interface ConnectionProfile {
  mode: TransportMode
  gatewayOrigin: string
  upstreamSource: UpstreamSource
  carHost: string
  rosbridgePort: number
  udpPort: number
  carCmdPort: number
}

const STORAGE_KEY = 'm3-ros-console:connection-profile:v1'

export const ROSBRIDGE_URL: string =
  import.meta.env.VITE_ROSBRIDGE_URL ?? 'ws://192.168.137.55:9090'

function parseHostPort(url: string): { host: string; port: number } {
  try {
    const parsed = new URL(url)
    return {
      host: parsed.hostname || '192.168.137.55',
      port: parsed.port ? Number(parsed.port) : 9090
    }
  } catch {
    return { host: '192.168.137.55', port: 9090 }
  }
}

const parsedDefault = parseHostPort(ROSBRIDGE_URL)

export const DEFAULT_CONNECTION_PROFILE: ConnectionProfile = {
  mode: 'gateway',
  gatewayOrigin: import.meta.env.VITE_GATEWAY_ORIGIN ?? '',
  upstreamSource: 'mock',
  carHost: parsedDefault.host,
  rosbridgePort: parsedDefault.port,
  udpPort: 9000,
  carCmdPort: 9001
}

export function loadConnectionProfile(): ConnectionProfile {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY)
    if (!raw) return { ...DEFAULT_CONNECTION_PROFILE }
    const parsed = JSON.parse(raw) as Partial<ConnectionProfile>
    return {
      ...DEFAULT_CONNECTION_PROFILE,
      ...parsed,
      mode: parsed.mode === 'direct-rosbridge' ? 'direct-rosbridge' : 'gateway',
      upstreamSource:
        parsed.upstreamSource === 'rosbridge' || parsed.upstreamSource === 'udp_bridge'
          ? parsed.upstreamSource
          : 'mock',
      rosbridgePort: Number(parsed.rosbridgePort) || DEFAULT_CONNECTION_PROFILE.rosbridgePort,
      udpPort: Number(parsed.udpPort) || DEFAULT_CONNECTION_PROFILE.udpPort,
      carCmdPort: Number(parsed.carCmdPort) || DEFAULT_CONNECTION_PROFILE.carCmdPort
    }
  } catch {
    return { ...DEFAULT_CONNECTION_PROFILE }
  }
}

export function saveConnectionProfile(profile: ConnectionProfile): void {
  try {
    globalThis.localStorage?.setItem(STORAGE_KEY, JSON.stringify(profile))
  } catch {
    /* 静默忽略 */
  }
}

export function directRosbridgeUrl(profile: ConnectionProfile): string {
  return `ws://${profile.carHost}:${profile.rosbridgePort}`
}

export const STALE_AFTER_MS = 2000
export const SPEED_HISTORY_LIMIT = 120
export const TRAIL_MAX_POINTS = 3000

export const TOPICS = {
  battery: {
    key: 'battery',
    label: '电池电压',
    name: '/battery',
    messageType: 'std_msgs/msg/Float32'
  },
  odom: {
    key: 'odom',
    label: '里程计',
    name: '/odom_raw',
    messageType: 'nav_msgs/msg/Odometry',
    throttleRate: 50
  },
  lidar: {
    key: 'lidar',
    label: '激光雷达',
    name: '/scan',
    messageType: 'sensor_msgs/msg/LaserScan',
    throttleRate: 100
  },
  plan: {
    key: 'plan',
    label: 'Nav2 规划路径',
    name: '/plan',
    messageType: 'nav_msgs/msg/Path',
    throttleRate: 200
  },
  camera: {
    key: 'camera',
    label: '摄像头',
    name: '/camera/rgb/image_raw/compressed',
    messageType: 'sensor_msgs/msg/CompressedImage',
    throttleRate: 150,
    queueLength: 1
  }
} satisfies Record<string, TopicSpec>

export const CMD_VEL = {
  name: '/cmd_vel',
  messageType: 'geometry_msgs/msg/Twist'
} as const

export const TELEOP = {
  /** 按住方向键或拖拽摇杆时的前端心跳发布周期（毫秒，20 Hz，避免淹没单线程 rosbridge） */
  publishIntervalMs: 50,
  /** 松开后补发零速的次数 */
  stopBurstCount: 3,
  /** 速度档位：前进/横移线速度 m/s，角速度 rad/s */
  gears: [
    { key: 'slow', label: '慢速', linear: 0.2, strafe: 0.2, angular: 0.5 },
    { key: 'normal', label: '常速', linear: 0.5, strafe: 0.5, angular: 1.0 },
    { key: 'fast', label: '快速', linear: 0.8, strafe: 0.8, angular: 2.0 }
  ]
} as const

export type TeleopGearKey = (typeof TELEOP.gears)[number]['key']

export const BATTERY = {
  lowWarn: 10.3,
  min: 9.6,
  max: 12
} as const
