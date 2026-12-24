<script setup lang="ts">
import type { RobotRuntimeState } from '@/composables/useRosBridge'
import { CMD_HZ_OPTIONS, type ControlScope, type UpstreamSource } from '@/config/topics'

defineProps<{
  robots: RobotRuntimeState[]
  activeId: string
  controlScope: ControlScope
  groupRobotIds: string[]
  cmdLoopHz: number
  connected: boolean
}>()

const emit = defineEmits<{
  (e: 'select', robotId: string): void
  (e: 'change-scope', scope: ControlScope): void
  (e: 'toggle-group', robotId: string): void
  (e: 'select-all-group'): void
  (e: 'open-manager'): void
  (e: 'change-hz', hz: number): void
}>()

const SOURCE_SHORT: Record<UpstreamSource, string> = {
  mock: 'Mock',
  rosbridge: 'WS',
  udp_bridge: 'UDP'
}
</script>

<template>
  <nav class="fleet-strip" aria-label="车队切换与编组控制栏">
    <div class="fleet-strip__list">
      <!-- 单车 / 多车同步模式切换 -->
      <div class="scope-switch" role="radiogroup" aria-label="控制范围">
        <button
          type="button"
          role="radio"
          class="scope-btn"
          :class="{ 'scope-btn--on': controlScope === 'single' }"
          :aria-checked="controlScope === 'single'"
          @click="emit('change-scope', 'single')"
        >
          单车
        </button>
        <button
          type="button"
          role="radio"
          class="scope-btn"
          :class="{ 'scope-btn--on': controlScope === 'group' }"
          :aria-checked="controlScope === 'group'"
          @click="emit('change-scope', 'group')"
        >
          多车同步
        </button>
      </div>

      <div
        v-for="r in robots"
        :key="r.config.id"
        class="car-pill"
        :class="{
          'car-pill--active': r.config.id === activeId,
          'car-pill--grouped': controlScope === 'group' && groupRobotIds.includes(r.config.id),
          'car-pill--disabled': !r.config.enabled
        }"
        :style="r.config.id === activeId ? { borderColor: r.config.color } : undefined"
      >
        <input
          v-if="controlScope === 'group'"
          type="checkbox"
          class="group-chk"
          :disabled="!r.config.enabled"
          :checked="groupRobotIds.includes(r.config.id)"
          :aria-label="`勾选 ${r.config.name} 参与同步控制`"
          @change="emit('toggle-group', r.config.id)"
        />
        <button type="button" class="car-pill__main" @click="emit('select', r.config.id)">
          <span class="car-color" :style="{ background: r.config.color }" aria-hidden="true"></span>
          <span class="car-name">{{ r.config.name }}</span>
          <span class="car-src">{{ SOURCE_SHORT[r.config.upstreamSource] }}</span>
          <span
            v-if="r.status.nav2Ready"
            class="nav2-badge"
            title="已检测到车端 Nav2 导航节点（velocity_smoother / controller_server / behavior_server）就绪"
          >
            Nav2
          </span>
          <span
            v-if="r.status.cmdVelConflict || r.status.odomConflict"
            class="conflict-badge"
            :title="[
              r.status.cmdVelConflict
                ? `/cmd_vel 异常发布者：${(r.status.cmdVelOtherPublishers ?? []).join(', ')}`
                : '',
              r.status.odomConflict
                ? `/odom 多发布者冲突：${(r.status.odomPublishers ?? []).join(', ')}`
                : ''
            ].filter(Boolean).join('；')"
          >
            冲突
          </span>
          <span
            class="car-state tabular"
            :class="r.status.online ? 'car-state--on' : 'car-state--off'"
          >
            <template v-if="!r.config.enabled">停用</template>
            <template v-else-if="r.status.online">
              {{ r.battery.voltage !== null ? `${r.battery.voltage.toFixed(1)}V` : '在线' }}
            </template>
            <template v-else>离线</template>
          </span>
        </button>
      </div>

      <button
        v-if="controlScope === 'group'"
        type="button"
        class="add-btn"
        :disabled="!connected"
        @click="emit('select-all-group')"
      >
        全选
      </button>

      <button
        type="button"
        class="add-btn"
        :disabled="!connected"
        title="添加或编辑多车配置"
        @click="emit('open-manager')"
      >
        + 管理车队
      </button>
    </div>

    <div class="hz-ctrl" role="radiogroup" aria-label="控制输出频率">
      <span class="hz-label">控频</span>
      <button
        v-for="hz in CMD_HZ_OPTIONS"
        :key="hz"
        type="button"
        role="radio"
        class="hz-btn tabular"
        :class="{ 'hz-btn--on': cmdLoopHz === hz }"
        :aria-checked="cmdLoopHz === hz"
        :disabled="!connected"
        @click="emit('change-hz', hz)"
      >
        {{ hz }}Hz
      </button>
    </div>
  </nav>
</template>

<style scoped>
.fleet-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: 5px var(--page-pad);
  background: var(--surface-inset);
  border-bottom: var(--border-w) solid var(--border-subtle);
  flex: none;
}

.fleet-strip__list {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  min-width: 0;
}

.scope-switch {
  display: inline-flex;
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  background: var(--surface-panel);
  overflow: hidden;
  flex: none;
}

.scope-btn {
  height: 26px;
  padding: 0 8px;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: 11px;
  cursor: pointer;
}

.scope-btn--on {
  background: var(--armed-glow);
  color: var(--status-warn);
  font-weight: 600;
}

.car-pill {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 28px;
  padding: 0 8px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-panel);
  color: var(--text-primary);
  transition: border-color var(--dur-state) var(--ease-out);
}

.car-pill--active {
  border-width: 1.5px;
}

.car-pill--grouped {
  box-shadow: inset 0 0 0 1px var(--armed-glow);
}

.car-pill--disabled {
  opacity: 0.52;
}

.group-chk {
  margin: 0;
  cursor: pointer;
  accent-color: var(--status-warn);
}

.car-pill__main {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 100%;
  padding: 0;
  border: none;
  background: transparent;
  color: inherit;
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.car-pill--active .car-pill__main {
  font-weight: 600;
}

.car-color {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  flex: none;
}

.car-name {
  white-space: nowrap;
}

.car-src {
  padding: 0 4px;
  border-radius: 2px;
  background: var(--surface-inset);
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}

.nav2-badge {
  padding: 0 4px;
  border-radius: 2px;
  background: rgba(79, 178, 134, 0.16);
  color: var(--status-ok, #4fb286);
  font-size: 10px;
  font-weight: 600;
}

.conflict-badge {
  padding: 0 4px;
  border-radius: 2px;
  background: var(--danger-glow);
  color: var(--status-fault);
  font-size: 10px;
  font-weight: 600;
}

.car-state {
  font-family: var(--font-mono);
  font-size: 10px;
}

.car-state--on {
  color: var(--status-live);
}

.car-state--off {
  color: var(--text-muted);
}

.add-btn {
  height: 28px;
  padding: 0 10px;
  border: var(--border-w) dashed var(--border-strong);
  border-radius: var(--radius);
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: var(--text-xs);
  cursor: pointer;
}

.add-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.hz-ctrl {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  flex: none;
}

.hz-label {
  font-size: 11px;
  color: var(--text-muted);
  margin-right: 3px;
}

.hz-btn {
  height: 24px;
  padding: 0 7px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-panel);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 11px;
  cursor: pointer;
}

.hz-btn--on {
  border-color: var(--series-linear);
  color: var(--series-linear);
  font-weight: 600;
}

.hz-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}
</style>
