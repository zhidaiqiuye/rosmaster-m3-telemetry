<script setup lang="ts">
import type { TopicRuntime } from '@/services/rosService'
import type { TopicHealth } from '@/composables/useRosBridge'

defineProps<{
  topics: TopicRuntime[]
  now: number
  healthOf: (key: string) => TopicHealth
}>()

const HEALTH_TEXT: Record<TopicHealth, string> = {
  live: '更新中',
  stale: '已过期',
  waiting: '等待数据',
  missing: '车端无此话题'
}

function ageOf(runtime: TopicRuntime, now: number): string {
  if (runtime.lastMessageAt === null) return '--'
  const seconds = (now - runtime.lastMessageAt) / 1000
  return seconds < 1 ? '刚刚' : `${seconds.toFixed(1)}s 前`
}
</script>

<template>
  <section class="panel">
    <header class="panel__head">
      <h2 class="panel__title">话题状态</h2>
      <span class="panel__meta">{{ topics.length }} 条订阅</span>
    </header>

    <div class="panel__body">
      <table class="table">
        <thead>
          <tr>
            <th scope="col">话题</th>
            <th scope="col">状态</th>
            <th scope="col">最后更新</th>
            <th scope="col" class="num">帧数</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="topic in topics" :key="topic.key">
            <td>
              <span class="mono name">{{ topic.name }}</span>
              <span class="mono muted type">{{ topic.messageType }}</span>
            </td>
            <td>
              <span class="chip" :class="`chip--${healthOf(topic.key)}`">
                {{ HEALTH_TEXT[healthOf(topic.key)] }}
              </span>
              <span v-if="topic.error" class="err">{{ topic.error }}</span>
            </td>
            <td class="mono muted">{{ ageOf(topic, now) }}</td>
            <td class="mono num">{{ topic.messageCount }}</td>
          </tr>
        </tbody>
      </table>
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
}

.panel__head {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: var(--space-2);
  padding: var(--space-2) var(--space-3);
  border-bottom: var(--border-w) solid var(--border-subtle);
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
  padding: var(--space-2) var(--space-3) var(--space-3);
  overflow-x: auto;
}

.table {
  width: 100%;
  table-layout: fixed;
  border-collapse: collapse;
  font-size: var(--text-sm);
}

.table th {
  padding: var(--space-2);
  text-align: left;
  font-weight: 500;
  color: var(--text-secondary);
  border-bottom: var(--border-w) solid var(--border-subtle);
  white-space: nowrap;
}

.table th:nth-child(1) {
  width: 46%;
}

.table th:nth-child(2) {
  width: 24%;
}

.table th:nth-child(3) {
  width: 18%;
}

.table th:nth-child(4) {
  width: 12%;
}

.table td {
  padding: var(--space-2);
  border-bottom: var(--border-w) solid var(--border-subtle);
  vertical-align: middle;
}

.table td:first-child {
  overflow: hidden;
}

.name,
.type {
  overflow: hidden;
  text-overflow: ellipsis;
}

.table tbody tr:last-child td {
  border-bottom: none;
}

.mono {
  font-family: var(--font-mono);
  font-size: var(--text-xs);
}

.name,
.type {
  display: block;
  white-space: nowrap;
}

.type {
  margin-top: 2px;
}

.muted {
  color: var(--text-muted);
}

.num {
  text-align: right;
  white-space: nowrap;
}

.err {
  display: block;
  margin-top: 2px;
  font-size: var(--text-xs);
  color: var(--status-warn);
}

.chip {
  display: inline-block;
  padding: 2px var(--space-2);
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  font-size: var(--text-xs);
  color: var(--text-secondary);
  white-space: nowrap;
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
