<script setup lang="ts">
import { reactive, ref, watch } from 'vue'
import { ElMessage, ElMessageBox } from 'element-plus'
import type { RobotRuntimeState } from '@/composables/useRosBridge'
import {
  ROBOT_COLOR_PRESETS,
  type PoseSourceMode,
  type RobotConfig,
  type UpstreamSource
} from '@/config/topics'

const props = defineProps<{
  open: boolean
  robots: RobotRuntimeState[]
  gatewayOrigin: string
}>()

const emit = defineEmits<{
  (e: 'close'): void
  (e: 'add', payload: Omit<RobotConfig, 'id'>): Promise<void> | void
  (e: 'update', robotId: string, config: RobotConfig): Promise<void> | void
  (e: 'delete', robotId: string): Promise<void> | void
  (e: 'set-origin', origin: string): Promise<void> | void
}>()

const editingId = ref<string | null>(null)
const saving = ref(false)
const originDraft = ref(props.gatewayOrigin)

const form = reactive<Omit<RobotConfig, 'id'>>({
  name: 'M3-02',
  color: ROBOT_COLOR_PRESETS[1],
  upstreamSource: 'rosbridge' as UpstreamSource,
  carHost: '192.168.137.56',
  rosbridgePort: 9090,
  udpPort: 9000,
  carCmdPort: 9001,
  poseSource: 'auto' as PoseSourceMode,
  offsetX: 0,
  offsetY: 0,
  offsetYawDeg: 0,
  lidarYawOffsetDeg: 0,
  speedScale: 1.0,
  enabled: true
})

watch(
  () => props.gatewayOrigin,
  (val) => {
    originDraft.value = val
  }
)

function prepareAdd(): void {
  editingId.value = null
  const idx = props.robots.length + 1
  form.name = `M3-0${idx}`
  form.color = ROBOT_COLOR_PRESETS[(idx - 1) % ROBOT_COLOR_PRESETS.length]
  form.upstreamSource = 'rosbridge'
  form.carHost = `192.168.137.${54 + idx}`
  form.rosbridgePort = 9090
  form.udpPort = 9000
  form.carCmdPort = 9001
  form.poseSource = 'auto'
  form.offsetX = 0
  form.offsetY = Number(((idx - 1) * 0.6).toFixed(2))
  form.offsetYawDeg = 0
  form.lidarYawOffsetDeg = 0
  form.speedScale = 1.0
  form.enabled = true
}

function startEdit(robot: RobotRuntimeState): void {
  editingId.value = robot.config.id
  Object.assign(form, {
    name: robot.config.name,
    color: robot.config.color,
    upstreamSource: robot.config.upstreamSource,
    carHost: robot.config.carHost,
    rosbridgePort: robot.config.rosbridgePort,
    udpPort: robot.config.udpPort,
    carCmdPort: robot.config.carCmdPort,
    poseSource: robot.config.poseSource ?? 'auto',
    offsetX: robot.config.offsetX,
    offsetY: robot.config.offsetY,
    offsetYawDeg: robot.config.offsetYawDeg,
    lidarYawOffsetDeg: robot.config.lidarYawOffsetDeg ?? 0,
    speedScale: robot.config.speedScale ?? 1.0,
    enabled: robot.config.enabled
  })
}

async function submitForm(): Promise<void> {
  if (!form.name.trim()) {
    ElMessage.warning('请输入小车名称')
    return
  }
  saving.value = true
  try {
    const cleanPayload: Omit<RobotConfig, 'id'> = {
      name: form.name.trim(),
      color: form.color,
      upstreamSource: form.upstreamSource,
      carHost: form.carHost.trim() || '192.168.137.55',
      rosbridgePort: Number(form.rosbridgePort) || 9090,
      udpPort: Number(form.udpPort) || 9000,
      carCmdPort: Number(form.carCmdPort) || 9001,
      poseSource: form.poseSource ?? 'auto',
      offsetX: Number(form.offsetX) || 0,
      offsetY: Number(form.offsetY) || 0,
      offsetYawDeg: Number(form.offsetYawDeg) || 0,
      lidarYawOffsetDeg: Math.max(-180, Math.min(180, Number(form.lidarYawOffsetDeg) || 0)),
      speedScale: Math.max(0.5, Math.min(1.5, Number(form.speedScale) || 1.0)),
      enabled: Boolean(form.enabled)
    }
    if (editingId.value) {
      await emit('update', editingId.value, { id: editingId.value, ...cleanPayload })
      ElMessage.success(`已更新 ${cleanPayload.name}`)
    } else {
      await emit('add', cleanPayload)
      ElMessage.success(`已添加 ${cleanPayload.name}`)
      prepareAdd()
    }
  } catch (error) {
    ElMessage.error(error instanceof Error ? error.message : '保存失败')
  } finally {
    saving.value = false
  }
}

async function removeRobot(robot: RobotRuntimeState): Promise<void> {
  if (props.robots.length <= 1) {
    ElMessage.warning('至少保留一辆小车配置')
    return
  }
  try {
    await ElMessageBox.confirm(`确认删除小车「${robot.config.name}」并断开连接？`, '删除小车', {
      confirmButtonText: '删除',
      cancelButtonText: '取消',
      type: 'warning'
    })
  } catch {
    return
  }
  await emit('delete', robot.config.id)
  if (editingId.value === robot.config.id) prepareAdd()
  ElMessage.success(`已删除 ${robot.config.name}`)
}

function saveOrigin(): void {
  emit('set-origin', originDraft.value.trim())
  ElMessage.success('已更新后端地址并重连')
}
</script>

<template>
  <div v-if="open" class="backdrop" @click.self="emit('close')">
    <aside class="drawer" role="dialog" aria-label="多车车队管理">
      <header class="drawer__head">
        <div>
          <h2>车队管理（{{ robots.length }} 辆）</h2>
          <p class="sub">配置保存在后端 fleet_config.json，支持混合 rosbridge、UDP 与 Mock</p>
        </div>
        <button type="button" class="btn" @click="emit('close')">关闭</button>
      </header>

      <div class="drawer__body">
        <!-- 现有小车列表 -->
        <section class="section">
          <div class="section__head">
            <h3>已配置小车</h3>
            <button type="button" class="btn btn--accent" @click="prepareAdd">+ 新增小车</button>
          </div>

          <ul class="car-list">
            <li
              v-for="r in robots"
              :key="r.config.id"
              class="car-item"
              :class="{ 'car-item--editing': editingId === r.config.id }"
            >
              <div class="car-item__info">
                <span class="swatch" :style="{ background: r.config.color }"></span>
                <div class="car-item__text">
                  <strong>{{ r.config.name }}</strong>
                  <span class="mono">
                    {{ r.config.id }} · {{ r.config.upstreamSource }} · {{ r.config.carHost }}
                    <template v-if="r.config.offsetX || r.config.offsetY || r.config.offsetYawDeg">
                      · 偏移({{ r.config.offsetX }}, {{ r.config.offsetY }}, {{ r.config.offsetYawDeg }}°)
                    </template>
                  </span>
                </div>
              </div>
              <div class="car-item__ops">
                <button type="button" class="btn" @click="startEdit(r)">编辑</button>
                <button type="button" class="btn btn--danger" @click="removeRobot(r)">删除</button>
              </div>
            </li>
          </ul>
        </section>

        <!-- 新增 / 编辑表单 -->
        <form class="section form" @submit.prevent="submitForm">
          <div class="section__head">
            <h3>{{ editingId ? `编辑小车 (${editingId})` : '新增小车' }}</h3>
            <label class="enable-toggle">
              <input v-model="form.enabled" type="checkbox" />
              <span>启用连接</span>
            </label>
          </div>

          <div class="grid">
            <label class="field">
              <span>小车名称</span>
              <input v-model="form.name" class="input" placeholder="M3-02" required />
            </label>

            <label class="field">
              <span>接入模式</span>
              <select v-model="form.upstreamSource" class="input">
                <option value="rosbridge">rosbridge 代理 (WS:9090)</option>
                <option value="udp_bridge">UDP 双向桥接 (共享端口)</option>
                <option value="mock">Mock 模拟小车</option>
              </select>
            </label>

            <label v-if="form.upstreamSource !== 'mock'" class="field">
              <span>小车 IP</span>
              <input v-model="form.carHost" class="input" placeholder="192.168.137.56" />
            </label>

            <label v-if="form.upstreamSource === 'rosbridge'" class="field">
              <span>rosbridge 端口</span>
              <input v-model.number="form.rosbridgePort" type="number" class="input" />
            </label>

            <template v-if="form.upstreamSource === 'udp_bridge'">
              <label class="field">
                <span>电脑接收 UDP 端口</span>
                <input v-model.number="form.udpPort" type="number" class="input" />
              </label>
              <label class="field">
                <span>车端控制端口</span>
                <input v-model.number="form.carCmdPort" type="number" class="input" />
              </label>
            </template>

            <div class="field field--full">
              <span>地图区分颜色</span>
              <div class="colors">
                <button
                  v-for="c in ROBOT_COLOR_PRESETS"
                  :key="c"
                  type="button"
                  class="color-dot"
                  :class="{ 'color-dot--on': form.color === c }"
                  :style="{ background: c }"
                  @click="form.color = c"
                ></button>
              </div>
            </div>

            <label class="field">
              <span>位姿源锁定 (防 /odom 跳变)</span>
              <select v-model="form.poseSource" class="input">
                <option value="auto">自动（优先 /odom，5s 抗抖动）</option>
                <option value="odom">锁定 /odom（EKF 融合）</option>
                <option value="odom_raw">锁定 /odom_raw（底盘原始）</option>
              </select>
            </label>
            <label class="field">
              <span>初始偏移 X (m)</span>
              <input v-model.number="form.offsetX" type="number" step="0.1" class="input" />
            </label>
            <label class="field">
              <span>初始偏移 Y (m)</span>
              <input v-model.number="form.offsetY" type="number" step="0.1" class="input" />
            </label>
            <label class="field">
              <span>初始朝向偏置 (°)</span>
              <input v-model.number="form.offsetYawDeg" type="number" step="5" class="input" />
            </label>
            <label class="field">
              <span>雷达安装偏角 (°)</span>
              <input
                v-model.number="form.lidarYawOffsetDeg"
                type="number"
                step="15"
                min="-180"
                max="180"
                class="input"
              />
            </label>
            <label class="field">
              <span>速度微调系数 (0.5~1.5)</span>
              <input
                v-model.number="form.speedScale"
                type="number"
                step="0.05"
                min="0.5"
                max="1.5"
                class="input"
              />
            </label>
          </div>

          <div class="form__foot">
            <button type="submit" class="btn btn--primary" :disabled="saving">
              {{ saving ? '保存中...' : editingId ? '保存修改并重连' : '添加到车队' }}
            </button>
          </div>
        </form>

        <!-- 后端网关地址 -->
        <section class="section">
          <div class="section__head">
            <h3>本地后端地址（一般留空走默认代理）</h3>
          </div>
          <div class="origin-row">
            <input
              v-model="originDraft"
              class="input"
              placeholder="留空走同源代理 /ws，或填 http://127.0.0.1:8000"
            />
            <button type="button" class="btn" @click="saveOrigin">应用</button>
          </div>
        </section>
      </div>
    </aside>
  </div>
</template>

<style scoped>
.backdrop {
  position: fixed;
  inset: 0;
  z-index: 45;
  background: rgba(0, 0, 0, 0.48);
  display: flex;
  justify-content: flex-end;
}

.drawer {
  width: min(560px, 94vw);
  height: 100%;
  background: var(--surface-page);
  border-left: var(--border-w) solid var(--border-strong);
  display: flex;
  flex-direction: column;
}

.drawer__head {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: var(--space-3);
  padding: var(--space-3) var(--space-4);
  background: var(--surface-panel);
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.drawer__head h2 {
  margin: 0;
  font-size: var(--text-md);
  font-weight: 600;
}

.sub {
  margin: 2px 0 0;
  font-size: var(--text-xs);
  color: var(--text-muted);
}

.drawer__body {
  flex: 1;
  overflow-y: auto;
  padding: var(--space-3);
  display: flex;
  flex-direction: column;
  gap: var(--space-3);
}

.section {
  background: var(--surface-panel);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  padding: var(--space-3);
  display: flex;
  flex-direction: column;
  gap: var(--space-2);
}

.section__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
}

.section__head h3 {
  margin: 0;
  font-size: var(--text-sm);
  font-weight: 600;
}

.car-list {
  list-style: none;
  margin: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.car-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: 8px 10px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
}

.car-item--editing {
  border-color: var(--series-linear);
}

.car-item__info {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}

.swatch {
  width: 10px;
  height: 10px;
  border-radius: 50%;
  flex: none;
}

.car-item__text {
  display: flex;
  flex-direction: column;
  min-width: 0;
}

.car-item__text strong {
  font-size: var(--text-sm);
}

.mono {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-muted);
  word-break: break-all;
}

.car-item__ops {
  display: flex;
  gap: 6px;
  flex: none;
}

.grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: var(--space-2);
}

.field {
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.field--full {
  grid-column: span 2;
}

.input {
  height: 30px;
  padding: 0 8px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  width: 100%;
}

.colors {
  display: flex;
  gap: 8px;
}

.color-dot {
  width: 22px;
  height: 22px;
  border-radius: 50%;
  border: 2px solid transparent;
  cursor: pointer;
}

.color-dot--on {
  border-color: var(--text-primary);
  transform: scale(1.1);
}

.enable-toggle {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: var(--text-xs);
  color: var(--text-secondary);
  cursor: pointer;
}

.form__foot {
  display: flex;
  justify-content: flex-end;
  margin-top: 4px;
}

.origin-row {
  display: flex;
  gap: 8px;
}

.btn {
  height: 28px;
  padding: 0 10px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.btn--accent {
  border-color: var(--series-linear);
  color: var(--series-linear);
}

.btn--primary {
  border-color: var(--status-warn);
  background: var(--armed-glow);
  color: var(--status-warn);
  font-weight: 600;
}

.btn--danger {
  border-color: var(--status-fault);
  color: var(--status-fault);
}
</style>
