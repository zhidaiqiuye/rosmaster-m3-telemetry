<script setup lang="ts">
import { computed, onMounted, ref, watch } from 'vue'
import { ElMessage, ElNotification } from 'element-plus'
import StatusBar from '@/components/StatusBar.vue'
import FleetStrip from '@/components/FleetStrip.vue'
import FleetManagerDrawer from '@/components/FleetManagerDrawer.vue'
import OdometryMap from '@/components/OdometryMap.vue'
import SpeedChart from '@/components/SpeedChart.vue'
import CameraPanel from '@/components/CameraPanel.vue'
import BatteryPanel from '@/components/BatteryPanel.vue'
import PosePanel from '@/components/PosePanel.vue'
import TopicTable from '@/components/TopicTable.vue'
import TeleopPanel from '@/components/TeleopPanel.vue'
import NavigationPanel from '@/components/NavigationPanel.vue'
import { useRosBridge } from '@/composables/useRosBridge'
import { useTeleop, type TeleopDirection } from '@/composables/useTeleop'
import { applyPointOffset } from '@/utils/kinematics'
import {
  TOPICS,
  type ControlScope,
  type NavGoalRequest,
  type NavStatus,
  type RobotConfig,
  type SyncMissionRequest,
  type TeleopGearKey
} from '@/config/topics'

const bridge = useRosBridge()
const {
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
  robotList,
  activeRobotId,
  activeRobot,
  onlineCount,
  mapRobots,
  topics,
  topicList,
  now,
  battery,
  odom,
  lidar,
  activeNavigation,
  distance,
  camera,
  speedHistory,
  activeControl,
  isConnected,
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
  setGatewayOrigin
} = bridge

const mapExpanded = ref(false)
const cameraOpen = ref(false)
const topicsDrawerOpen = ref(false)
const fleetDrawerOpen = ref(false)
const draftGoal = ref<{ x: number; y: number } | null>(null)
const draftWaypointsByRobot = ref<Record<string, Array<{ x: number; y: number }>>>({})
const draftRouteLoop = ref(false)
const navSubMode = ref<'single' | 'route'>('single')
const hiddenRouteRunByRobot = ref<Record<string, boolean>>({})
const prevNavStateByRobot: Record<string, NavStatus> = {}
const prevRouteProgressByRobot: Record<
  string,
  { completed: number; skipped: number; lap: number }
> = {}

const activeDraftWaypoints = computed<Array<{ x: number; y: number }>>(
  () => draftWaypointsByRobot.value[activeRobotId.value] ?? []
)

const draftGoalWorld = computed<{ x: number; y: number } | null>(() => {
  const g = draftGoal.value
  const cfg = activeRobot.value?.config
  if (!g) return null
  if (!cfg || (cfg.offsetX === 0 && cfg.offsetY === 0 && cfg.offsetYawDeg === 0)) {
    return g
  }
  const [wx, wy] = applyPointOffset(g.x, g.y, cfg.offsetX, cfg.offsetY, cfg.offsetYawDeg)
  return { x: wx, y: wy }
})

const activeDraftWaypointsWorld = computed<Array<{ x: number; y: number }>>(() => {
  const cfg = activeRobot.value?.config
  const list = activeDraftWaypoints.value
  if (!cfg || (cfg.offsetX === 0 && cfg.offsetY === 0 && cfg.offsetYawDeg === 0)) {
    return list
  }
  return list.map((p) => {
    const [wx, wy] = applyPointOffset(p.x, p.y, cfg.offsetX, cfg.offsetY, cfg.offsetYawDeg)
    return { x: wx, y: wy }
  })
})

function playNavChime(kind: 'success' | 'error'): void {
  try {
    const AudioCtx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext
    if (!AudioCtx) return
    const ctx = new AudioCtx()
    const now = ctx.currentTime
    const notes = kind === 'success' ? [523.25, 659.25] : [330, 247]
    notes.forEach((freq, idx) => {
      const osc = ctx.createOscillator()
      const gain = ctx.createGain()
      osc.type = 'sine'
      osc.frequency.setValueAtTime(freq, now + idx * 0.14)
      gain.gain.setValueAtTime(0.08, now + idx * 0.14)
      gain.gain.exponentialRampToValueAtTime(0.001, now + idx * 0.14 + 0.22)
      osc.connect(gain)
      gain.connect(ctx.destination)
      osc.start(now + idx * 0.14)
      osc.stop(now + idx * 0.14 + 0.24)
    })
    window.setTimeout(() => {
      void ctx.close().catch(() => {})
    }, 600)
  } catch {
    // 无音频环境或浏览器自动播放策略阻止时静默忽略
  }
}

watch(
  () =>
    robotList.value.map((r) => ({
      id: r.config.id,
      name: r.config.name,
      state: r.status.navigation?.state ?? 'idle',
      message: r.status.navigation?.message ?? '',
      route: r.status.navigation?.route ?? null
    })),
  (entries) => {
    for (const item of entries) {
      const prev = prevNavStateByRobot[item.id]
      prevNavStateByRobot[item.id] = item.state
      const wasRunning = prev === 'navigating' || prev === 'avoiding'

      if (item.state === 'navigating' || item.state === 'avoiding') {
        if (hiddenRouteRunByRobot.value[item.id]) {
          hiddenRouteRunByRobot.value = {
            ...hiddenRouteRunByRobot.value,
            [item.id]: false
          }
        }
      }

      if (item.route && (item.state === 'navigating' || item.state === 'avoiding')) {
        const prevProg = prevRouteProgressByRobot[item.id]
        const curProg = {
          completed: item.route.completedCount,
          skipped: item.route.skippedCount,
          lap: item.route.lap
        }
        prevRouteProgressByRobot[item.id] = curProg
        if (prevProg && item.id === activeRobotId.value) {
          if (curProg.lap > prevProg.lap) {
            ElMessage.success(`${item.name} 已进入第 ${curProg.lap} 圈循环巡航`)
          } else if (curProg.skipped > prevProg.skipped) {
            ElMessage.warning(`${item.name} 已跳过不可达途经点，前往下一航点`)
          } else if (curProg.completed > prevProg.completed) {
            ElMessage.success(
              `${item.name} 已抵达第 ${curProg.completed}/${item.route.total} 航点`
            )
          }
        }
      } else {
        delete prevRouteProgressByRobot[item.id]
      }

      if (!wasRunning) continue
      if (item.state === 'reached') {
        ElNotification.success({
          title: `${item.name} 导航完成`,
          message: item.message || '已顺利到达目标点',
          duration: 5000,
          position: 'top-right'
        })
        playNavChime('success')
        if (item.id === activeRobotId.value) {
          draftGoal.value = null
        }
        if ((draftWaypointsByRobot.value[item.id]?.length ?? 0) > 0) {
          draftWaypointsByRobot.value = {
            ...draftWaypointsByRobot.value,
            [item.id]: []
          }
        }
      } else if (item.state === 'unreachable') {
        ElNotification.error({
          title: `${item.name} 路径不可达`,
          message: item.message || '目标路径不可达，已安全停机',
          duration: 6000,
          position: 'top-right'
        })
        playNavChime('error')
      } else if (
        item.state === 'blocked' ||
        item.state === 'stuck' ||
        item.state === 'lidar_stale'
      ) {
        ElNotification.error({
          title: `${item.name} 导航中止`,
          message: item.message || '导航异常停止',
          duration: 6000,
          position: 'top-right'
        })
        playNavChime('error')
      }
    }
  },
  { immediate: true }
)

const lockedByOther = computed(
  () => targetLockedByOther.value || mission.active || activeNavigation.value.active
)

const teleop = useTeleop({
  connected: () => isConnected.value && targetRobotIds.value.length > 0,
  lockedByOther: () => lockedByOther.value,
  publish: publishTwist,
  onAcquire: acquireTeleop,
  onRelease: releaseTeleop
})

const topicTotal = computed(() => topicList.value.length)
const topicLive = computed(
  () => topicList.value.filter((t) => healthOf(t.key) === 'live').length
)
const topicHasIssue = computed(() =>
  topicList.value.some((t) => {
    const h = healthOf(t.key)
    if (t.key === TOPICS.camera.key) return false
    return h === 'stale' || h === 'missing'
  })
)

watch(lockedByOther, (locked) => {
  if (locked && teleop.state.armed) {
    teleop.forceDisarm('遥控控制权正被另一窗口占用')
  }
})

watch(
  () => targetDeadmanTriggered.value,
  (triggered) => {
    if (triggered && teleop.state.armed) {
      teleop.forceDisarm('控制心跳超时（>500ms），后端已自动触发零速保护')
    }
  }
)

watch(
  () => activeControl.value.holderId,
  (holderId, prevHolderId) => {
    if (controlScope.value === 'single' && prevHolderId && holderId === null && teleop.state.armed) {
      teleop.forceDisarm()
    }
  }
)

watch(cameraOpen, (open) => {
  void setActiveCameraEnabled(open)
})

watch(activeRobotId, (nextId, prevId) => {
  if (cameraOpen.value && prevId && nextId && prevId !== nextId) {
    void setActiveCameraEnabled(true)
  }
})

function onSelectRobot(robotId: string): void {
  if (controlScope.value === 'single' && teleop.state.armed) {
    teleop.forceDisarm()
  }
  selectRobot(robotId)
}

function onChangeScope(scope: ControlScope): void {
  if (teleop.state.armed) {
    teleop.forceDisarm()
  }
  setControlScope(scope)
}

function onToggleGroupRobot(robotId: string): void {
  if (teleop.state.armed) {
    teleop.forceDisarm()
  }
  toggleGroupRobot(robotId)
}

async function onStartMission(req: SyncMissionRequest): Promise<void> {
  if (teleop.state.armed) {
    teleop.forceDisarm()
    releaseTeleop()
  }
  try {
    const msg = await startSyncMission(req)
    ElMessage.success(msg)
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '启动同步发车失败')
  }
}

async function onStopMission(): Promise<void> {
  try {
    await stopSyncMission()
    ElMessage.warning('已中止车队同步发车')
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '中止任务失败')
  }
}

function worldToActiveRobotLocal(wx: number, wy: number): { x: number; y: number } {
  const cfg = activeRobot.value?.config
  if (!cfg || (cfg.offsetX === 0 && cfg.offsetY === 0 && cfg.offsetYawDeg === 0)) {
    return { x: wx, y: wy }
  }
  const dx = wx - cfg.offsetX
  const dy = wy - cfg.offsetY
  const rad = (-cfg.offsetYawDeg * Math.PI) / 180
  const c = Math.cos(rad)
  const s = Math.sin(rad)
  return {
    x: Number((dx * c - dy * s).toFixed(2)),
    y: Number((dx * s + dy * c).toFixed(2))
  }
}

function onPickGoal(wx: number, wy: number): void {
  navSubMode.value = 'single'
  if (activeRobotId.value) {
    hiddenRouteRunByRobot.value = {
      ...hiddenRouteRunByRobot.value,
      [activeRobotId.value]: true
    }
  }
  draftGoal.value = worldToActiveRobotLocal(wx, wy)
  ElMessage.info(`已拾取目标点 (${draftGoal.value.x.toFixed(2)}, ${draftGoal.value.y.toFixed(2)})`)
}

function setActiveDraftWaypoints(list: Array<{ x: number; y: number }>): void {
  const rid = activeRobotId.value
  if (!rid) return
  draftWaypointsByRobot.value = {
    ...draftWaypointsByRobot.value,
    [rid]: list
  }
  if (list.length === 0) {
    hiddenRouteRunByRobot.value = {
      ...hiddenRouteRunByRobot.value,
      [rid]: true
    }
  }
}

function onAppendWaypoint(wx: number, wy: number): void {
  navSubMode.value = 'route'
  if (activeRobotId.value) {
    hiddenRouteRunByRobot.value = {
      ...hiddenRouteRunByRobot.value,
      [activeRobotId.value]: true
    }
  }
  const pt = worldToActiveRobotLocal(wx, wy)
  const next = [...activeDraftWaypoints.value, pt]
  setActiveDraftWaypoints(next)
  ElMessage.info(`已添加航点 #${next.length} (${pt.x.toFixed(2)}, ${pt.y.toFixed(2)})`)
}

function onUndoWaypoint(): void {
  if (activeDraftWaypoints.value.length === 0) return
  setActiveDraftWaypoints(activeDraftWaypoints.value.slice(0, -1))
}

function onClearWaypoints(): void {
  setActiveDraftWaypoints([])
  if (activeRobotId.value) {
    hiddenRouteRunByRobot.value = {
      ...hiddenRouteRunByRobot.value,
      [activeRobotId.value]: true
    }
  }
}

async function onStartNav(req: NavGoalRequest): Promise<void> {
  if (teleop.state.armed) {
    teleop.forceDisarm()
    releaseTeleop()
  }
  try {
    const msg = await startNavigation(req)
    draftGoal.value = { x: req.x, y: req.y }
    ElMessage.success(msg)
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '启动自主导航失败')
  }
}

async function onCancelNav(): Promise<void> {
  try {
    await cancelNavigation()
    ElMessage.warning('已取消自主导航')
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '取消导航失败')
  }
}

async function onAddObstacle(wx: number, wy: number): Promise<void> {
  const local = worldToActiveRobotLocal(wx, wy)
  try {
    await addMockObstacle(local.x, local.y)
    ElMessage.success(`已放置模拟障碍物 (${local.x.toFixed(2)}, ${local.y.toFixed(2)})`)
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '添加模拟障碍物失败')
  }
}

async function onClearObstacles(): Promise<void> {
  try {
    await clearMockObstacles()
    ElMessage.info('已清空当前小车模拟障碍物')
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '清空障碍物失败')
  }
}

function onGear(key: string): void {
  teleop.setGear(key as TeleopGearKey)
}

function onPress(direction: TeleopDirection): void {
  teleop.press(direction)
}

function onRelease(direction: TeleopDirection): void {
  teleop.release(direction)
}

async function onChangeHz(hz: number): Promise<void> {
  try {
    await updateSettings({ cmdLoopHz: hz })
    ElMessage.success(`控制输出频率已切换至 ${hz} Hz`)
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '切换频率失败')
  }
}

async function onClearTrail(all: boolean): Promise<void> {
  try {
    await clearTrail(all)
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '清除轨迹失败')
  }
}

async function onAddRobot(payload: Omit<RobotConfig, 'id'>): Promise<void> {
  await addRobot(payload)
}

async function onUpdateRobot(robotId: string, config: RobotConfig): Promise<void> {
  await updateRobot(robotId, config)
}

async function onDeleteRobot(robotId: string): Promise<void> {
  await deleteRobot(robotId)
}

onMounted(() => start())
</script>

<template>
  <div class="cockpit">
    <StatusBar
      :connection="connection"
      :connected="isConnected"
      :online-count="onlineCount"
      :total-count="robotList.length"
      :client-count="clientCount"
      :active-name="activeRobot?.config.name ?? ''"
      :active-error="activeRobot?.status.lastError ?? null"
      :rx-hz="rxHz"
      :now="now"
      :armed="teleop.state.armed"
      :driving="teleop.anyPressed.value"
      :topic-live="topicLive"
      :topic-total="topicTotal"
      :topic-has-issue="topicHasIssue"
      :camera-open="cameraOpen"
      :camera-has-frame="camera.src !== null"
      :camera-fps="camera.fps"
      :stop-all-action="stopAll"
      @toggle-topics="topicsDrawerOpen = !topicsDrawerOpen"
      @toggle-camera="cameraOpen = !cameraOpen"
      @open-fleet="fleetDrawerOpen = true"
    />

    <FleetStrip
      :robots="robotList"
      :active-id="activeRobotId"
      :control-scope="controlScope"
      :group-robot-ids="groupRobotIds"
      :cmd-loop-hz="fleetSettings.cmdLoopHz"
      :connected="isConnected"
      @select="onSelectRobot"
      @change-scope="onChangeScope"
      @toggle-group="onToggleGroupRobot"
      @select-all-group="selectAllGroupRobots"
      @open-manager="fleetDrawerOpen = true"
      @change-hz="onChangeHz"
    />

    <main class="workspace">
      <section class="workspace__main">
        <div class="main__map" :class="{ 'main__map--expanded': mapExpanded }">
          <OdometryMap
            :robots="mapRobots"
            :connected="isConnected"
            :expanded="mapExpanded"
            :draft-goal="navSubMode === 'single' ? draftGoalWorld : null"
            :draft-waypoints="navSubMode === 'route' ? activeDraftWaypointsWorld : []"
            :route-loop="draftRouteLoop"
            :hide-finished-route="Boolean(hiddenRouteRunByRobot[activeRobotId])"
            @clear-trail="onClearTrail"
            @toggle-expand="mapExpanded = !mapExpanded"
            @pick-goal="onPickGoal"
            @append-waypoint="onAppendWaypoint"
            @undo-waypoint="onUndoWaypoint"
            @clear-waypoints="onClearWaypoints"
            @enter-goal-mode="navSubMode = 'single'"
            @enter-route-mode="navSubMode = 'route'"
            @add-obstacle="onAddObstacle"
            @clear-obstacles="onClearObstacles"
          >
            <template #overlay>
              <CameraPanel
                v-if="cameraOpen"
                :src="camera.src"
                :format="camera.format"
                :fps="camera.fps"
                :received-at="camera.receivedAt"
                :now="now"
                :connected="isConnected"
                :health="healthOf(TOPICS.camera.key)"
                :topic-name="topics[TOPICS.camera.key]?.name ?? TOPICS.camera.name"
                @close="cameraOpen = false"
              />
            </template>
          </OdometryMap>
        </div>

        <div v-if="!mapExpanded" class="main__chart">
          <SpeedChart :samples="speedHistory" :connected="isConnected" />
        </div>
      </section>

      <aside class="workspace__side">
        <NavigationPanel
          :robot-name="activeRobot?.config.name ?? ''"
          :robot-color="activeRobot?.config.color ?? '#4CC2D6'"
          :connected="isConnected"
          :nav2-ready="activeRobot?.status.nav2Ready ?? false"
          :navigation="activeNavigation"
          :lidar="lidar"
          :draft-goal="draftGoal"
          :draft-waypoints="activeDraftWaypoints"
          :route-loop="draftRouteLoop"
          :nav-sub-mode="navSubMode"
          @start="onStartNav"
          @cancel="onCancelNav"
          @update-draft="(g) => (draftGoal = g)"
          @update-waypoints="setActiveDraftWaypoints"
          @update-route-loop="(v) => (draftRouteLoop = v)"
          @update-submode="(m) => (navSubMode = m)"
        />

        <TeleopPanel
          :state="teleop.state"
          :target-name="targetSummaryName"
          :target-color="activeRobot?.config.color ?? '#4CC2D6'"
          :target-ids="targetRobotIds"
          :mission="mission"
          :connected="isConnected && targetRobotIds.length > 0"
          :locked-by-other="lockedByOther"
          :notice="controlNotice"
          :any-pressed="teleop.anyPressed.value"
          :gear-label="teleop.gear.value.label"
          :gear-linear="teleop.gear.value.linear"
          :gear-angular="teleop.gear.value.angular"
          @arm="teleop.setArmed"
          @gear="onGear"
          @press="onPress"
          @release="onRelease"
          @analog="(vxr, vyr) => teleop.setAnalogVector(vxr, vyr)"
          @analog-end="teleop.clearAnalogVector"
          @halt="teleop.halt"
          @start-mission="onStartMission"
          @stop-mission="onStopMission"
        />

        <PosePanel
          :x="odom.x"
          :y="odom.y"
          :yaw="odom.yaw"
          :vx="odom.vx"
          :vy="odom.vy"
          :wz="odom.wz"
          :distance="distance"
          :source="odom.source"
          :received-at="odom.receivedAt"
          :now="now"
          :health="healthOf(TOPICS.odom.key)"
        />

        <BatteryPanel
          :voltage="battery.voltage"
          :received-at="battery.receivedAt"
          :now="now"
          :connected="isConnected"
          :health="healthOf(TOPICS.battery.key)"
        />
      </aside>
    </main>

    <!-- 多车车队管理抽屉 -->
    <FleetManagerDrawer
      :open="fleetDrawerOpen"
      :robots="robotList"
      :gateway-origin="profile.gatewayOrigin"
      @close="fleetDrawerOpen = false"
      @add="onAddRobot"
      @update="onUpdateRobot"
      @delete="onDeleteRobot"
      @set-origin="setGatewayOrigin"
    />

    <!-- 话题诊断右侧滑出抽屉 -->
    <div v-if="topicsDrawerOpen" class="drawer-backdrop" @click.self="topicsDrawerOpen = false">
      <div class="drawer" role="dialog" aria-label="ROS 话题诊断状态">
        <header class="drawer__head">
          <h2>ROS 话题诊断 · {{ activeRobot?.config.name ?? '' }}</h2>
          <button type="button" class="drawer__close" @click="topicsDrawerOpen = false">
            关闭
          </button>
        </header>
        <div class="drawer__body">
          <TopicTable :topics="topicList" :now="now" :health-of="healthOf" />
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.cockpit {
  display: flex;
  flex-direction: column;
  height: 100vh;
  overflow: hidden;
  background: var(--surface-page);
}

.workspace {
  flex: 1;
  min-height: 0;
  display: grid;
  grid-template-columns: minmax(0, 1fr) 396px;
  gap: var(--grid-gap);
  padding: var(--page-pad);
}

.workspace__main {
  min-height: 0;
  display: flex;
  flex-direction: column;
  gap: var(--grid-gap);
}

.main__map {
  flex: 1.9;
  min-height: 0;
}

.main__map--expanded {
  flex: 1;
}

.main__chart {
  flex: 1;
  min-height: 180px;
}

.workspace__side {
  min-height: 0;
  display: flex;
  flex-direction: column;
  gap: var(--grid-gap);
  overflow-y: auto;
  padding-right: 2px;
}

.drawer-backdrop {
  position: fixed;
  inset: 0;
  z-index: 40;
  background: rgba(0, 0, 0, 0.45);
  display: flex;
  justify-content: flex-end;
}

.drawer {
  width: min(560px, 92vw);
  height: 100%;
  background: var(--surface-page);
  border-left: var(--border-w) solid var(--border-strong);
  display: flex;
  flex-direction: column;
}

.drawer__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: var(--space-3) var(--space-4);
  background: var(--surface-panel);
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.drawer__head h2 {
  margin: 0;
  font-size: var(--text-md);
  font-weight: 600;
}

.drawer__close {
  height: 28px;
  padding: 0 var(--space-3);
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-size: var(--text-xs);
  cursor: pointer;
}

.drawer__body {
  flex: 1;
  overflow-y: auto;
  padding: var(--space-3);
}

@media (max-width: 1199px) {
  .cockpit {
    height: auto;
    min-height: 100vh;
    overflow: visible;
  }

  .workspace {
    grid-template-columns: minmax(0, 1fr);
    overflow: visible;
  }

  .main__map {
    min-height: 360px;
  }

  .main__chart {
    min-height: 240px;
  }

  .workspace__side {
    overflow: visible;
  }
}
</style>
