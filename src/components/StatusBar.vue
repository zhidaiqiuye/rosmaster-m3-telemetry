<script setup lang="ts">
import { computed } from 'vue'
import { ElMessage } from 'element-plus'
import type { ConnectionState } from '@/services/rosService'
import { useTheme } from '@/composables/useTheme'

const props = defineProps<{
  connection: ConnectionState
  connected: boolean
  onlineCount: number
  totalCount: number
  clientCount: number
  activeName: string
  activeError: string | null
  rxHz: number
  now: number
  armed: boolean
  driving: boolean
  topicLive: number
  topicTotal: number
  topicHasIssue: boolean
  cameraOpen: boolean
  cameraHasFrame: boolean
  cameraFps: number
  stopAllAction: () => { ok: boolean; message: string }
}>()

const emit = defineEmits<{
  (e: 'toggle-topics'): void
  (e: 'toggle-camera'): void
  (e: 'open-fleet'): void
}>()

const { theme, themes, setTheme } = useTheme()

const statusText = computed(() => {
  if (props.connection.status === 'connected') {
    return props.onlineCount > 0
      ? `在线 ${props.onlineCount}/${props.totalCount} 辆`
      : '后端已连 · 等待小车'
  }
  switch (props.connection.status) {
    case 'connecting':
      return '连接中'
    case 'reconnecting':
      return '重连中'
    case 'closed':
      return '已断开'
    default:
      return '未连接'
  }
})

const retryText = computed(() => {
  if (props.connection.status !== 'reconnecting' || props.connection.nextRetryAt === null) return ''
  const seconds = Math.max(0, Math.ceil((props.connection.nextRetryAt - props.now) / 1000))
  return `#${props.connection.attempt} (${seconds}s)`
})

const dotClass = computed(() => {
  if (props.connection.status === 'connected') {
    if (props.onlineCount > 0) return props.rxHz > 0 ? 'dot dot--live-pulse' : 'dot dot--connected'
    return 'dot dot--reconnecting'
  }
  return `dot dot--${props.connection.status}`
})

const errorHint = computed(() => {
  if (!props.connected) return props.connection.lastError
  return props.activeError
})

/** 全车急停 ALL STOP：零弹窗延迟，点击瞬间向车队全部小车下发零速。 */
function triggerAllStop(): void {
  const result = props.stopAllAction()
  if (result.ok) ElMessage.warning(result.message)
  else ElMessage.error(result.message)
}
</script>

<template>
  <header class="statusbar-wrap" :class="{ 'statusbar-wrap--armed': armed }">
    <div class="statusbar">
      <div class="statusbar__state">
        <span :class="dotClass" aria-hidden="true"></span>
        <span class="statusbar__label tabular">{{ statusText }}</span>
        <span v-if="activeName" class="badge">焦点 · {{ activeName }}</span>
        <span class="metric tabular"><b>{{ rxHz }}</b> Hz</span>
        <span v-if="connected" class="metric tabular">在线端 <b>{{ clientCount }}</b></span>
        <span v-if="armed" class="armed-pill">
          <i class="armed-pill__dot" aria-hidden="true"></i>
          操控 {{ activeName }} · ESC 锁定
        </span>
        <span v-if="retryText" class="statusbar__retry tabular">{{ retryText }}</span>
        <span v-if="errorHint" class="statusbar__error">{{ errorHint }}</span>
      </div>

      <div class="statusbar__actions">
        <div class="theme-group" role="radiogroup" aria-label="工作台主题">
          <button
            v-for="item in themes"
            :key="item.id"
            type="button"
            role="radio"
            class="theme-btn"
            :class="{ 'theme-btn--on': theme === item.id }"
            :aria-checked="theme === item.id"
            :title="item.label"
            @click="setTheme(item.id)"
          >
            {{ item.shortLabel }}
          </button>
        </div>

        <button
          type="button"
          class="pill-btn"
          :class="{ 'pill-btn--on': cameraOpen, 'pill-btn--muted': !cameraHasFrame && !cameraOpen }"
          :aria-pressed="cameraOpen"
          title="展开或收起当前小车的摄像头画中画浮窗"
          @click="emit('toggle-camera')"
        >
          <span v-if="cameraHasFrame" class="mini-dot mini-dot--live" aria-hidden="true"></span>
          <span>{{ cameraHasFrame ? `相机 ${cameraFps}fps` : '相机' }}</span>
        </button>

        <button
          type="button"
          class="pill-btn tabular"
          :class="{ 'pill-btn--warn': topicHasIssue }"
          title="查看当前小车的 ROS 话题健康状态"
          @click="emit('toggle-topics')"
        >
          <span>话题 {{ topicLive }}/{{ topicTotal }}</span>
        </button>

        <button class="pill-btn" type="button" @click="emit('open-fleet')">车队管理</button>

        <button
          class="stop"
          :class="{ 'stop--active': driving || armed }"
          type="button"
          :disabled="!connected"
          title="立即向车队全部小车下发零速并锁定所有遥控权"
          @click="triggerAllStop"
        >
          全车急停
        </button>
      </div>
    </div>
  </header>
</template>

<style scoped>
.statusbar-wrap {
  position: relative;
  z-index: 20;
  background: var(--surface-panel);
  border-bottom: var(--border-w) solid var(--border-subtle);
  flex: none;
  transition: border-color var(--dur-state) var(--ease-out);
}

.statusbar-wrap--armed {
  border-bottom: 2px solid var(--status-warn);
}

.statusbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-3);
  min-height: var(--statusbar-h);
  padding: 6px var(--page-pad);
}

.statusbar__state {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: var(--space-2);
  min-width: 0;
}

.statusbar__actions {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  flex: none;
}

.statusbar__label {
  font-size: var(--text-base);
  font-weight: 600;
}

.badge {
  padding: 2px 7px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.metric {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.metric b {
  color: var(--text-primary);
}

.armed-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 2px 8px;
  border: var(--border-w) solid var(--status-warn);
  border-radius: var(--radius);
  background: var(--armed-glow);
  color: var(--status-warn);
  font-size: var(--text-xs);
  font-weight: 600;
}

.armed-pill__dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--status-warn);
}

.statusbar__retry,
.statusbar__error {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.statusbar__error {
  color: var(--status-warn);
}

.dot {
  width: 9px;
  height: 9px;
  border-radius: 50%;
  background: var(--text-muted);
  flex: none;
}

.dot--connected,
.dot--live-pulse {
  background: var(--status-live);
}

.dot--live-pulse {
  box-shadow: 0 0 0 0 var(--status-live);
  animation: live-pulse 2s ease-out infinite;
}

@keyframes live-pulse {
  0% {
    box-shadow: 0 0 0 0 rgba(79, 178, 134, 0.55);
  }
  70% {
    box-shadow: 0 0 0 6px rgba(79, 178, 134, 0);
  }
  100% {
    box-shadow: 0 0 0 0 rgba(79, 178, 134, 0);
  }
}

.dot--connecting,
.dot--reconnecting {
  background: var(--status-warn);
}

.dot--closed,
.dot--idle {
  background: var(--status-fault);
}

.theme-group {
  display: inline-flex;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
  overflow: hidden;
}

.theme-btn {
  height: 30px;
  padding: 0 8px;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.theme-btn--on {
  background: var(--surface-panel);
  color: var(--text-primary);
  font-weight: 600;
}

.pill-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 30px;
  padding: 0 10px;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-primary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.pill-btn--muted {
  color: var(--text-muted);
  border-color: var(--border-subtle);
}

.pill-btn--on {
  border-color: var(--series-linear);
  color: var(--series-linear);
}

.pill-btn--warn {
  border-color: var(--status-warn);
  color: var(--status-warn);
}

.mini-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
}

.mini-dot--live {
  background: var(--status-live);
}

.stop {
  flex: none;
  min-width: 88px;
  height: 32px;
  padding: 0 var(--space-3);
  border: var(--border-w) solid var(--status-fault);
  border-radius: var(--radius);
  background: var(--status-fault);
  color: var(--on-danger);
  font-family: var(--font-sans);
  font-size: var(--text-sm);
  font-weight: 700;
  cursor: pointer;
  transition: transform var(--dur-press) var(--ease-out), box-shadow var(--dur-state) var(--ease-out);
}

.stop--active {
  box-shadow: 0 0 0 3px var(--danger-glow);
}

.stop:disabled {
  background: transparent;
  color: var(--text-muted);
  border-color: var(--border-subtle);
  cursor: not-allowed;
}

.stop:active:not(:disabled) {
  transform: scale(0.96);
}
</style>
