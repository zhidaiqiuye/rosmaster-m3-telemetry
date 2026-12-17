<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import * as echarts from 'echarts'
import type { SpeedSample } from '@/composables/useRosBridge'
import { useTheme } from '@/composables/useTheme'

const props = defineProps<{
  samples: SpeedSample[]
  connected: boolean
}>()

const { theme } = useTheme()

const container = ref<HTMLDivElement | null>(null)
let chart: echarts.ECharts | null = null
let observer: ResizeObserver | null = null

function token(name: string): string {
  if (!container.value) return ''
  return getComputedStyle(container.value).getPropertyValue(name).trim()
}

const hasData = computed(() => props.samples.length > 0)

const latest = computed(() => {
  const last = props.samples[props.samples.length - 1]
  return last ?? null
})

function buildOption(): echarts.EChartsOption {
  const line = token('--border-subtle')
  const lineStrong = token('--border-strong')
  const textPrimary = token('--text-primary')
  const textMuted = token('--text-muted')
  const surfaceInset = token('--surface-inset')
  const linearColor = token('--series-linear')
  const strafeColor = token('--series-strafe')
  const angularColor = token('--series-angular')

  return {
    animation: false,
    backgroundColor: 'transparent',
    grid: { top: 10, right: 14, bottom: 24, left: 46 },
    tooltip: {
      trigger: 'axis',
      backgroundColor: surfaceInset,
      borderColor: lineStrong,
      textStyle: { color: textPrimary, fontSize: 12, fontFamily: 'Consolas, monospace' },
      valueFormatter: (value) => (typeof value === 'number' ? value.toFixed(3) : String(value))
    },
    xAxis: {
      type: 'time',
      axisLine: { lineStyle: { color: line } },
      axisLabel: {
        color: textMuted,
        fontSize: 10,
        fontFamily: 'Consolas, monospace',
        hideOverlap: true
      },
      splitLine: { show: false }
    },
    yAxis: {
      type: 'value',
      min: (val) => Math.min(-0.15, Number(val.min.toFixed(2))),
      max: (val) => Math.max(0.15, Number(val.max.toFixed(2))),
      axisLine: { show: false },
      axisLabel: { color: textMuted, fontSize: 10, fontFamily: 'Consolas, monospace' },
      splitLine: { lineStyle: { color: line, type: 'dashed' } }
    },
    series: [
      {
        name: '前进 vx (m/s)',
        type: 'line',
        showSymbol: false,
        lineStyle: { width: 2, color: linearColor },
        itemStyle: { color: linearColor },
        areaStyle: { color: linearColor, opacity: 0.08 },
        markLine: {
          silent: true,
          symbol: 'none',
          label: { show: false },
          lineStyle: { color: lineStrong, width: 1, type: 'solid' },
          data: [{ yAxis: 0 }]
        },
        data: props.samples.map((s) => [s.t, s.vx])
      },
      {
        name: '横移 vy (m/s)',
        type: 'line',
        showSymbol: false,
        lineStyle: { width: 2, color: strafeColor },
        itemStyle: { color: strafeColor },
        areaStyle: { color: strafeColor, opacity: 0.07 },
        data: props.samples.map((s) => [s.t, s.vy])
      },
      {
        name: '角速度 wz (rad/s)',
        type: 'line',
        showSymbol: false,
        lineStyle: { width: 2, color: angularColor },
        itemStyle: { color: angularColor },
        data: props.samples.map((s) => [s.t, s.wz])
      }
    ]
  }
}

function render(): void {
  if (!chart) return
  chart.setOption(buildOption(), { notMerge: true })
}

onMounted(() => {
  if (!container.value) return
  chart = echarts.init(container.value)
  render()
  observer = new ResizeObserver(() => chart?.resize())
  observer.observe(container.value)
})

watch(
  () => props.samples,
  () => render(),
  { deep: false }
)

watch(theme, () => {
  void nextTick(() => render())
})

onBeforeUnmount(() => {
  observer?.disconnect()
  chart?.dispose()
  chart = null
})
</script>

<template>
  <section class="panel">
    <header class="panel__head">
      <div class="head__left">
        <h2 class="panel__title">全向速度曲线</h2>
        <span class="panel__meta">vx / vy / wz</span>
      </div>

      <div class="legend tabular">
        <span class="legend__item">
          <i class="swatch swatch--linear" aria-hidden="true"></i>
          vx <b>{{ hasData ? latest?.vx.toFixed(2) : '--' }}</b>
        </span>
        <span class="legend__item">
          <i class="swatch swatch--strafe" aria-hidden="true"></i>
          vy <b>{{ hasData ? latest?.vy.toFixed(2) : '--' }}</b>
        </span>
        <span class="legend__item">
          <i class="swatch swatch--angular" aria-hidden="true"></i>
          wz <b>{{ hasData ? latest?.wz.toFixed(2) : '--' }}</b>
        </span>
      </div>
    </header>

    <div class="panel__body">
      <div ref="container" class="chart" role="img" aria-label="前进、横移与角速度随时间变化曲线"></div>

      <div v-if="!hasData" class="empty">
        <p class="empty__title">无速度数据</p>
        <p class="empty__hint">
          {{ connected ? '等待里程计第一帧消息' : '未连接小车' }}
        </p>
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
  min-height: 180px;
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

.panel__body {
  position: relative;
  flex: 1;
  min-height: 130px;
}

.chart {
  position: absolute;
  inset: 0;
}

.empty {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 2px;
  background: var(--surface-panel);
  text-align: center;
}

.empty__title {
  margin: 0;
  font-size: var(--text-sm);
  color: var(--text-secondary);
}

.empty__hint {
  margin: 0;
  font-size: var(--text-xs);
  color: var(--text-muted);
}

.legend {
  display: flex;
  flex-wrap: wrap;
  gap: var(--space-3);
  font-family: var(--font-mono);
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.legend__item {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}

.legend__item b {
  color: var(--text-primary);
  font-weight: 600;
}

.swatch {
  display: inline-block;
  width: 10px;
  height: 2px;
}

.swatch--linear {
  background: var(--series-linear);
}

.swatch--strafe {
  background: var(--series-strafe);
}

.swatch--angular {
  background: var(--series-angular);
}
</style>
