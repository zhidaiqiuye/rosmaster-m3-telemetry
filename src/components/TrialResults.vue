<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import type { Run, Waypoint } from '@/services/gatewayService'
const props = defineProps<{ run?: Run | null; robot?: string; ready: boolean }>()
const open = defineModel<boolean>({ required: true })
defineEmits<{ replay: [run: Run]; stop: [] }>()
const key = 'm3.trials.v1'
const warning = ref(false)
const history = ref<Run[]>([])
try {
  const saved = JSON.parse(localStorage.getItem(key) || '[]')
  if (Array.isArray(saved)) history.value = saved
} catch { warning.value = true }
const selected = ref('')
watch(() => props.run?.runId + '/' + props.run?.outcome, () => {
  const r = props.run
  if (!r?.runId || r.active || history.value.some(h => h.runId === r.runId)) return
  history.value = [r, ...history.value].slice(0, 60)
  try { localStorage.setItem(key, JSON.stringify(history.value)) }
  catch { warning.value = true }
}, { immediate: true })
watch([open, () => props.robot], () => { selected.value = '' })
const runs = computed(() => history.value.filter(h => h.robotId === props.robot))
const focus = computed(() => runs.value.find(h => h.runId === selected.value) ?? props.run ?? runs.value[0])
function sameRoute(a: Run, b: Run) {
  return !!a.avoidance === !!b.avoidance && a.source === b.source && a.origin.x === b.origin.x && a.origin.y === b.origin.y &&
    a.points.length === b.points.length && a.points.every((p,i) => p.x === b.points[i].x && p.y === b.points[i].y)
}
const group = computed(() => runs.value.filter(r => focus.value && sameRoute(r, focus.value)))
const cm = (m?: number) => m == null ? '—' : (m * 100).toFixed(2)
const sec = (t?: number) => t == null ? '—' : t.toFixed(3)
const xy = (p?: Waypoint) => p ? p.x.toFixed(3) + ', ' + p.y.toFixed(3) : '—'
const end = (r: Run) => r.arrivals[r.points.length - 1]
function exportRows() {
  const rows: (string | number)[][] = [['运行ID','模式','避障','重规划次数','限速m/s','结果','点号','计划X','计划Y','实测X','实测Y','到点误差cm','计划秒','实际秒','延迟秒','全程RMSEcm','最大偏差cm','起点X','起点Y','实际起点X','实际起点Y']]
  for (const r of group.value) r.points.forEach((p, i) => {
    const a = r.arrivals[i]
    rows.push([r.runId,r.source,r.avoidance ? "雷达" : "直达",r.replans ?? 0,r.speed,r.message,i+1,p.x,p.y,a?.actual.x ?? '',a?.actual.y ?? '',cm(a?.error),
      sec(r.schedule[i]),sec(a?.time),sec(a?.delay),cm(r.rmse),cm(r.peak),r.origin.x,r.origin.y,r.actualStart.x,r.actualStart.y])
  })
  const link = document.createElement('a')
  link.href = URL.createObjectURL(new Blob(['\uFEFF' + rows.map(row => row.join(',')).join('\r\n')], {type:'text/csv;charset=utf-8'}))
  link.download = 'm3-trials.csv'
  link.click()
  setTimeout(() => URL.revokeObjectURL(link.href), 1000)
}
</script>

<template>
  <el-dialog v-model="open" title="导航实验对比" width="min(940px, 96vw)" top="6vh" append-to-body>
    <div class="results">
      <div class="line">
        <strong>{{ robot }}</strong>
        <button v-if="run?.active" class="alert" @click="$emit('stop')">停止导航</button>
        <button v-if="focus && ready" @click="$emit('replay',focus)">复用此路线</button>
        <button :disabled="!group.length" @click="exportRows">导出同路线 CSV</button>
      </div>
      <p v-if="warning">浏览器存储不可用，请及时导出。</p>
      <p v-if="!focus">暂无记录。先在地图选点运行一次，再复用路线、调整限速后运行第二次。</p>
      <template v-else>
        <p>{{ focus.source === 'mock' ? '模拟车' : focus.source }} · 计划起点 ({{ xy(focus.origin) }}) m · 实际起点 ({{ xy(focus.actualStart) }}) m</p>
        <div v-if="focus.outcome === 'fault'" class="alert">{{ focus.message }} · 已终止导航，触发零速保护。检查故障后手动重启。</div>
        <h3>同路线结果 · {{ group.length }} 次</h3>
        <div class="scroll"><table>
          <thead><tr><th>限速 m/s</th><th>均方根偏差 cm</th><th>最大偏差 cm</th><th>终点误差 cm</th><th>实际用时 s</th><th>终点延迟 s</th><th>结果</th></tr></thead>
          <tbody><tr v-for="r in group" :key="r.runId" :class="{chosen:r.runId===focus.runId}">
            <td><button @click="selected=r.runId">{{ r.speed.toFixed(2) }} ›</button></td>
            <td>{{ cm(r.rmse) }}</td><td>{{ cm(r.peak) }}</td><td>{{ cm(end(r)?.error) }}</td>
            <td>{{ sec(end(r)?.time) }}</td><td>{{ sec(end(r)?.delay) }}</td><td>{{ r.message }}</td>
          </tr></tbody>
        </table></div>
        <h3>逐点明细 · {{ focus.speed.toFixed(2) }} m/s · {{ focus.message }}</h3>
        <p>仿真 {{ sec(focus.elapsed) }} s　计划 ({{ xy(focus.planned) }}) m　实测 ({{ xy(focus.actual) }}) m　偏差 {{ cm(focus.deviation) }} cm</p>
        <div class="scroll"><table>
          <thead><tr><th>点号</th><th>目标 X,Y m</th><th>实测 X,Y m</th><th>到点误差 cm</th><th>计划 s</th><th>实际 s</th><th>延迟 s</th></tr></thead>
          <tbody><tr v-for="(p,i) in focus.points" :key="i"><td>{{ i+1 }}</td><td>{{ xy(p) }}</td><td>{{ xy(focus.arrivals[i]?.actual) }}</td>
            <td>{{ cm(focus.arrivals[i]?.error) }}</td><td>{{ sec(focus.schedule[i]) }}</td><td>{{ sec(focus.arrivals[i]?.time) }}</td><td>{{ sec(focus.arrivals[i]?.delay) }}</td></tr></tbody>
        </table></div>
        <p>计划按限速匀速插值，偏差按平台接收里程计时的同刻位置计算。延迟为实际减计划，负数表示提前。途经点以进入 5 cm 为准，终点含 0.25 s 停稳确认。</p>
      </template>
      <h3>历史记录 · 本浏览器最近 60 次中的本车记录</h3>
      <div class="line"><button v-for="(r,i) in runs" :key="r.runId" @click="selected=r.runId">#{{ runs.length-i }} · {{ r.speed }} m/s · {{ r.points.length }} 点 · {{ r.message }}</button></div>
    </div>
  </el-dialog>
</template>

<style scoped>
.results { max-height:73vh; overflow:auto; font-size:13px; line-height:1.6; }
.line { display:flex; align-items:center; flex-wrap:wrap; gap:8px; }
h3 { font-size:14px; margin:14px 0 6px; }
p { margin:8px 0; color:var(--text-secondary); }
.scroll { overflow:auto; max-height:22vh; }
table { width:100%; border-collapse:collapse; font-variant-numeric:tabular-nums; white-space:nowrap; }
td,th { text-align:right; padding:6px 8px; border-bottom:1px solid var(--border-subtle); }
th { position:sticky; top:0; background:var(--surface-inset); }
.chosen { background:rgba(26,174,166,.14); }
button { cursor:pointer; padding:5px 10px; color:var(--text-primary); background:var(--surface-inset); border:1px solid var(--border-strong); border-radius:5px; }
button:hover { border-color:#19ad9f; }
.alert { background:#9d3039; color:white; padding:6px 10px; }
</style>
