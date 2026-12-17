/**
 * useTheme —— 可扩展工作台多主题引擎（暗黑调试台 / 浅色实验室 / 航电高对比）。
 *
 * 同步更新：
 *   1. document.documentElement.dataset.theme（驱动 design-tokens.css 语义令牌）；
 *   2. document.documentElement.classList.toggle('dark', isDark)（驱动 Element Plus 深/浅变量）；
 *   3. localStorage 持久化偏好；
 *   4. 响应式 theme ref（供 ECharts 与 Canvas 2D 地图即时重采样配色）。
 */
import { computed, ref } from 'vue'

export type ThemeId = 'dark' | 'light' | 'hud'

export interface ThemeMeta {
  id: ThemeId
  label: string
  shortLabel: string
  isDark: boolean
}

export const THEMES: readonly ThemeMeta[] = [
  { id: 'dark', label: '暗黑调试台', shortLabel: '暗黑', isDark: true },
  { id: 'light', label: '浅色实验室', shortLabel: '浅色', isDark: false },
  { id: 'hud', label: '航电高对比', shortLabel: '航电', isDark: true }
] as const

const STORAGE_KEY = 'm3-ros-console:theme:v1'

function isValidTheme(value: unknown): value is ThemeId {
  return value === 'dark' || value === 'light' || value === 'hud'
}

function readStoredTheme(): ThemeId {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY)
    if (isValidTheme(raw)) return raw
  } catch {
    /* 忽略无痕模式或存储受限 */
  }
  return 'dark'
}

const currentTheme = ref<ThemeId>(readStoredTheme())

export function applyThemeToDom(id: ThemeId): void {
  const meta = THEMES.find((item) => item.id === id) ?? THEMES[0]
  const root = globalThis.document?.documentElement
  if (!root) return
  root.dataset.theme = meta.id
  root.classList.toggle('dark', meta.isDark)
}

export function initTheme(): ThemeId {
  const initial = readStoredTheme()
  currentTheme.value = initial
  applyThemeToDom(initial)
  return initial
}

export function setTheme(id: ThemeId): void {
  const next: ThemeId = isValidTheme(id) ? id : 'dark'
  currentTheme.value = next
  applyThemeToDom(next)
  try {
    globalThis.localStorage?.setItem(STORAGE_KEY, next)
  } catch {
    /* 静默忽略 */
  }
}

export function cycleTheme(): ThemeId {
  const idx = THEMES.findIndex((item) => item.id === currentTheme.value)
  const next = THEMES[(idx + 1) % THEMES.length]
  setTheme(next.id)
  return next.id
}

export function useTheme() {
  const meta = computed(() => THEMES.find((item) => item.id === currentTheme.value) ?? THEMES[0])
  const isDark = computed(() => meta.value.isDark)

  return {
    theme: currentTheme,
    themes: THEMES,
    meta,
    isDark,
    setTheme,
    cycleTheme
  }
}
