<script setup lang="ts">
import { computed } from 'vue'
import type { TopicHealth } from '@/composables/useRosBridge'
import type { PoseSource } from '@/config/topics'
import { speedMagnitude } from '@/utils/kinematics'

const props = defineProps<{
  x: number | null
  y: number | null
  yaw: number | null
  vx: number | null
  vy: number | null
  wz: number | null
  distance: number
  source: PoseSource
  receivedAt: number | null
  now: number
  health: TopicHealth
}>()

const yawDegNum = computed(() => (props.yaw === null ? 0 : (props.yaw * 180) / Math.PI))
const yawDeg = computed(() => (props.yaw === null ? '--' : yawDegNum.value.toFixed(1)))

const totalSpeed = computed(() => speedMagnitude(props.vx, props.vy))

const sourceText = computed(() => {
  switch (props.source) {
    case 'odom':
      return '/odom'
    case 'odom_raw':
      return '/odom_raw'
    case 'integrate':
      return '速度积分'
    default:
      return '未就绪'
  }
})

const age = computed(() => {
  if (props.receivedAt === null) return ''
  const seconds = (props.now - props.receivedAt) / 1000
  return seconds < 1 ? '刚刚' : `${seconds.toFixed(1)}s 前`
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

function fmt(value: number | null, digits = 2): string {
  return value === null ? '--' : value.toFixed(digits)
}
</script>

<template>
  <section class="panel">
    <header class="panel__head">
      <h2 class="panel__title">位姿与航向</h2>
      <div class="head__right">
        <span class="panel__meta">{{ sourceText }}</span>
        <span class="chip" :class="`chip--${health}`">{{ healthText }}</span>
      </div>
    </header>

    <div class="panel__body">
      <div class="pose-row">
        <!-- 迷你 SVG 航向罗盘：+X 向右、+Y 向上，与 2D 地图坐标系严格对齐 -->
        <div class="compass" aria-label="航向罗盘">
          <svg viewBox="0 0 80 80" class="compass__svg">
            <circle cx="40" cy="40" r="34" class="c-ring" />
            <circle cx="40" cy="40" r="22" class="c-inner" />
            <line x1="40" y1="6" x2="40" y2="12" class="c-tick" />
            <line x1="40" y1="68" x2="40" y2="74" class="c-tick" />
            <line x1="6" y1="40" x2="12" y2="40" class="c-tick" />
            <line x1="68" y1="40" x2="74" y2="40" class="c-tick" />
            <text x="64" y="43" class="c-lbl">+X</text>
            <text x="34" y="18" class="c-lbl">+Y</text>
            <g :transform="`rotate(${-yawDegNum} 40 40)`" :opacity="yaw === null ? 0.25 : 1">
              <polygon points="62,40 34,34 39,40 34,46" class="c-needle" />
              <circle cx="40" cy="40" r="3" class="c-hub" />
            </g>
          </svg>
          <span class="compass__deg tabular">{{ yawDeg }}°</span>
        </div>

        <dl class="grid">
          <div class="cell">
            <dt>X</dt>
            <dd class="tabular">{{ fmt(x, 3) }}<span>m</span></dd>
          </div>
          <div class="cell">
            <dt>Y</dt>
            <dd class="tabular">{{ fmt(y, 3) }}<span>m</span></dd>
          </div>
          <div class="cell">
            <dt>里程</dt>
            <dd class="tabular">{{ distance.toFixed(2) }}<span>m</span></dd>
          </div>
          <div class="cell">
            <dt>vx</dt>
            <dd class="tabular">{{ fmt(vx) }}<span>m/s</span></dd>
          </div>
          <div class="cell">
            <dt>vy</dt>
            <dd class="tabular">{{ fmt(vy) }}<span>m/s</span></dd>
          </div>
          <div class="cell">
            <dt>|v| / wz</dt>
            <dd class="tabular">{{ fmt(totalSpeed) }}<span>/ {{ fmt(wz) }}</span></dd>
          </div>
        </dl>
      </div>

      <p v-if="age" class="age tabular">最近帧：{{ age }}</p>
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
  gap: 6px;
  padding: var(--space-2) var(--space-3);
}

.pose-row {
  display: flex;
  align-items: center;
  gap: var(--space-2);
}

.compass {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 2px;
  width: 82px;
  flex: none;
}

.compass__svg {
  width: 78px;
  height: 78px;
}

.c-ring {
  fill: var(--surface-inset);
  stroke: var(--border-strong);
  stroke-width: 1.5;
}

.c-inner {
  fill: none;
  stroke: var(--border-subtle);
  stroke-width: 1;
  stroke-dasharray: 2 3;
}

.c-tick {
  stroke: var(--text-muted);
  stroke-width: 1.2;
}

.c-lbl {
  fill: var(--text-muted);
  font-size: 7.5px;
  font-family: var(--font-mono);
}

.c-needle {
  fill: var(--series-angular);
}

.c-hub {
  fill: var(--series-linear);
}

.compass__deg {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  font-weight: 600;
  color: var(--text-primary);
}

.grid {
  flex: 1;
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
  margin: 0;
}

.cell {
  padding: 5px 7px;
  background: var(--surface-inset);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
}

.cell dt {
  font-size: 10px;
  color: var(--text-muted);
}

.cell dd {
  margin: 1px 0 0;
  font-family: var(--font-mono);
  font-size: var(--text-sm);
  font-weight: 600;
  white-space: nowrap;
}

.cell dd span {
  margin-left: 2px;
  font-size: 10px;
  font-weight: 400;
  color: var(--text-muted);
}

.age {
  margin: 0;
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
  text-align: right;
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
