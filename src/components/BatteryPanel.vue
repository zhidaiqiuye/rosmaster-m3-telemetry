<script setup lang="ts">
import { computed } from 'vue'
import { BATTERY } from '@/config/topics'
import type { TopicHealth } from '@/composables/useRosBridge'

const props = defineProps<{
  voltage: number | null
  receivedAt: number | null
  now: number
  connected: boolean
  health: TopicHealth
}>()

const hasValue = computed(() => props.voltage !== null)

const age = computed(() => {
  if (props.receivedAt === null) return ''
  const seconds = (props.now - props.receivedAt) / 1000
  return seconds < 1 ? '刚刚' : `${seconds.toFixed(1)}s 前`
})

const low = computed(() => hasValue.value && (props.voltage as number) < BATTERY.lowWarn)

/** 告警线 (10.3V) 在 9.6V~12.0V 刻度尺上的位置百分比 */
const warnPosPct = ((BATTERY.lowWarn - BATTERY.min) / (BATTERY.max - BATTERY.min)) * 100

/** 当前电压游标在真实电压刻度尺上的位置（不虚标电量百分比，仅表示电压坐标） */
const markerPosPct = computed(() => {
  if (props.voltage === null) return null
  const ratio = (props.voltage - BATTERY.min) / (BATTERY.max - BATTERY.min)
  return Math.max(0, Math.min(100, ratio * 100))
})

const healthText = computed(() => {
  switch (props.health) {
    case 'live':
      return '更新中'
    case 'stale':
      return '已过期'
    case 'missing':
      return '无话题'
    default:
      return '等待'
  }
})
</script>

<template>
  <section class="panel" :class="{ 'panel--low': low }">
    <header class="panel__head">
      <h2 class="panel__title">电池电压</h2>
      <div class="head__right">
        <span class="panel__meta">/battery</span>
        <span class="chip" :class="`chip--${health}`">{{ healthText }}</span>
      </div>
    </header>

    <div class="panel__body">
      <div class="top-row">
        <p v-if="hasValue" class="value tabular" :class="{ 'value--low': low }">
          <span class="value__num">{{ voltage!.toFixed(2) }}</span>
          <span class="value__unit">V</span>
        </p>
        <p v-else class="value value--empty tabular">
          <span class="value__num">--</span>
          <span class="value__unit">V</span>
        </p>

        <span v-if="age" class="age tabular">{{ age }}</span>
      </div>

      <!-- 真实电压刻度标尺：9.6V — 10.3V(告警线) — 12.0V -->
      <div class="gauge" role="img" aria-label="9.6V 至 12.0V 真实电压刻度标尺">
        <div class="gauge__track">
          <div class="gauge__warn-zone" :style="{ width: `${warnPosPct}%` }"></div>
          <div class="gauge__safe-zone" :style="{ left: `${warnPosPct}%`, width: `${100 - warnPosPct}%` }"></div>
          <span class="gauge__threshold" :style="{ left: `${warnPosPct}%` }"></span>
          <span
            v-if="markerPosPct !== null"
            class="gauge__marker"
            :class="{ 'gauge__marker--low': low }"
            :style="{ left: `${markerPosPct}%` }"
          ></span>
        </div>
        <div class="gauge__ticks tabular">
          <span>{{ BATTERY.min }}V</span>
          <span class="tick-warn" :style="{ left: `${warnPosPct}%` }">{{ BATTERY.lowWarn }}V 告警</span>
          <span>{{ BATTERY.max }}V</span>
        </div>
      </div>

      <p v-if="low" class="warn">电压低于 {{ BATTERY.lowWarn }}V，请及时充电避免过放</p>
      <p v-else class="note">仅按真实电压刻度展示（锂电池电压与电量非线性，不虚标百分比）</p>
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
}

.panel--low {
  border-color: var(--status-fault);
  box-shadow: 0 0 0 1px var(--status-fault), 0 0 12px var(--danger-glow);
}

.panel__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: 6px var(--space-3);
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.head__right {
  display: flex;
  align-items: center;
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

.panel__body {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: var(--space-2) var(--space-3);
}

.top-row {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
}

.value {
  display: flex;
  align-items: baseline;
  gap: 4px;
  margin: 0;
  font-family: var(--font-mono);
}

.value__num {
  font-size: var(--text-xl);
  font-weight: 600;
  line-height: var(--leading-tight);
}

.value__unit {
  font-size: var(--text-sm);
  color: var(--text-secondary);
}

.value--low .value__num {
  color: var(--status-fault);
}

.value--empty .value__num {
  color: var(--text-muted);
}

.age {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}

.gauge {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.gauge__track {
  position: relative;
  height: 10px;
  border-radius: 2px;
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
}

.gauge__warn-zone {
  position: absolute;
  top: 0;
  bottom: 0;
  left: 0;
  background: var(--status-fault);
  opacity: 0.25;
}

.gauge__safe-zone {
  position: absolute;
  top: 0;
  bottom: 0;
  background: var(--status-live);
  opacity: 0.22;
}

.gauge__threshold {
  position: absolute;
  top: -2px;
  bottom: -2px;
  width: 1.5px;
  background: var(--status-warn);
}

.gauge__marker {
  position: absolute;
  top: -3px;
  bottom: -3px;
  width: 4px;
  margin-left: -2px;
  border-radius: 1px;
  background: var(--status-live);
  transition: left var(--dur-state) var(--ease-out);
}

.gauge__marker--low {
  background: var(--status-fault);
}

.gauge__ticks {
  position: relative;
  display: flex;
  justify-content: space-between;
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}

.tick-warn {
  position: absolute;
  transform: translateX(-50%);
  color: var(--status-warn);
}

.note {
  margin: 0;
  font-size: 11px;
  color: var(--text-muted);
}

.warn {
  margin: 0;
  font-size: var(--text-xs);
  color: var(--status-fault);
  font-weight: 600;
}

.chip {
  padding: 1px 6px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  font-size: 10px;
  color: var(--text-secondary);
}

.chip--live {
  border-color: var(--status-live);
  color: var(--status-live);
}

.chip--stale {
  border-color: var(--status-warn);
  color: var(--status-warn);
}

.chip--missing {
  border-color: var(--status-fault);
  color: var(--status-fault);
}
</style>
