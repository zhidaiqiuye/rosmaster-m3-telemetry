import { beforeEach, describe, expect, it } from 'vitest'
import { cycleTheme, initTheme, setTheme, useTheme } from '@/composables/useTheme'

describe('useTheme multi-theme engine', () => {
  beforeEach(() => {
    localStorage.clear()
    document.documentElement.removeAttribute('data-theme')
    document.documentElement.classList.remove('dark')
    initTheme()
  })

  it('initializes with dark theme by default and sets DOM attributes', () => {
    const { theme, isDark } = useTheme()
    expect(theme.value).toBe('dark')
    expect(isDark.value).toBe(true)
    expect(document.documentElement.dataset.theme).toBe('dark')
    expect(document.documentElement.classList.contains('dark')).toBe(true)
  })

  it('switches to light and hud themes, syncing html.dark and localStorage', () => {
    const { theme, isDark } = useTheme()

    setTheme('light')
    expect(theme.value).toBe('light')
    expect(isDark.value).toBe(false)
    expect(document.documentElement.dataset.theme).toBe('light')
    expect(document.documentElement.classList.contains('dark')).toBe(false)

    // 重新初始化应恢复持久化的 light 主题
    expect(initTheme()).toBe('light')

    setTheme('hud')
    expect(theme.value).toBe('hud')
    expect(isDark.value).toBe(true)
    expect(document.documentElement.dataset.theme).toBe('hud')
    expect(document.documentElement.classList.contains('dark')).toBe(true)
  })

  it('cycles through dark -> light -> hud -> dark', () => {
    expect(cycleTheme()).toBe('light')
    expect(cycleTheme()).toBe('hud')
    expect(cycleTheme()).toBe('dark')
  })
})
