<script setup lang="ts">
import { computed, ref } from 'vue'
import type { TopicHealth } from '@/composables/useRosBridge'

const props = defineProps<{
  src: string | null
  format: string
  fps: number
  receivedAt: number | null
  now: number
  connected: boolean
  health: TopicHealth
  topicName: string
}>()

const emit = defineEmits<{
  (e: 'close'): void
}>()

const large = ref(false)

const hasFrame = computed(() => props.src !== null)

const hint = computed(() => {
  if (!props.connected) return '未连接'
  if (props.health === 'missing') return '车端未发布相机话题'
  return '等待图像帧'
})
</script>

<template>
  <section class="pip" :class="{ 'pip--large': large }" aria-label="摄像头画中画预览">
    <header class="pip__head">
      <div class="pip__title-wrap">
        <span class="pip__title">相机预览</span>
        <span v-if="hasFrame" class="pip__fps tabular">{{ fps }} fps</span>
      </div>
      <div class="pip__actions">
        <button type="button" class="pip__btn" @click="large = !large">
          {{ large ? '缩小' : '放大' }}
        </button>
        <button type="button" class="pip__btn" aria-label="收起相机预览" @click="emit('close')">
          ×
        </button>
      </div>
    </header>

    <div class="pip__frame">
      <img v-if="hasFrame" class="pip__img" :src="src ?? ''" alt="小车摄像头实时画面" />
      <div v-else class="pip__empty">
        <span class="pip__empty-title">无视频信号</span>
        <span class="pip__empty-hint">{{ hint }}</span>
      </div>
      <span v-if="hasFrame && format" class="pip__badge">{{ format }}</span>
    </div>
  </section>
</template>

<style scoped>
.pip {
  width: 268px;
  display: flex;
  flex-direction: column;
  background: var(--surface-elevated);
  backdrop-filter: blur(8px);
  border: var(--border-w) solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: 0 8px 24px rgba(0, 0, 0, 0.28);
  overflow: hidden;
  transition: width var(--dur-panel) var(--ease-out);
}

.pip--large {
  width: 420px;
}

.pip__head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: var(--space-2);
  padding: 4px 8px;
  border-bottom: var(--border-w) solid var(--border-subtle);
}

.pip__title-wrap {
  display: flex;
  align-items: center;
  gap: 6px;
}

.pip__title {
  font-size: var(--text-xs);
  font-weight: 600;
  color: var(--text-primary);
}

.pip__fps {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--status-live);
}

.pip__actions {
  display: flex;
  gap: 4px;
}

.pip__btn {
  height: 20px;
  padding: 0 6px;
  border: var(--border-w) solid var(--border-subtle);
  border-radius: var(--radius);
  background: var(--surface-inset);
  color: var(--text-secondary);
  font-family: var(--font-sans);
  font-size: 10px;
  cursor: pointer;
}

.pip__frame {
  position: relative;
  aspect-ratio: 16 / 10;
  background: var(--surface-page);
}

.pip__img {
  display: block;
  width: 100%;
  height: 100%;
  object-fit: contain;
}

.pip__empty {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 2px;
  text-align: center;
  padding: var(--space-2);
}

.pip__empty-title {
  font-size: var(--text-xs);
  color: var(--text-secondary);
}

.pip__empty-hint {
  font-size: 10px;
  color: var(--text-muted);
}

.pip__badge {
  position: absolute;
  right: 6px;
  bottom: 6px;
  padding: 1px 5px;
  border-radius: var(--radius);
  background: var(--surface-elevated);
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-secondary);
}
</style>
