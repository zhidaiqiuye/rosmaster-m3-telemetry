import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { GatewayService, buildGatewayUrls } from '@/services/gatewayService'
import {
  DEFAULT_CONNECTION_PROFILE,
  loadConnectionProfile,
  saveConnectionProfile
} from '@/config/topics'

class FakeWebSocket {
  static OPEN = 1
  static CONNECTING = 0
  static CLOSED = 3
  static instances: FakeWebSocket[] = []

  url: string
  readyState = FakeWebSocket.CONNECTING
  sent: string[] = []
  onopen: (() => void) | null = null
  onmessage: ((ev: { data: string }) => void) | null = null
  onerror: (() => void) | null = null
  onclose: (() => void) | null = null

  constructor(url: string) {
    this.url = url
    FakeWebSocket.instances.push(this)
  }

  send(data: string): void {
    this.sent.push(data)
  }

  close(): void {
    this.readyState = FakeWebSocket.CLOSED
    this.onclose?.()
  }

  triggerOpen(): void {
    this.readyState = FakeWebSocket.OPEN
    this.onopen?.()
  }
}

describe('GatewayService & connection profile persistence', () => {
  const OriginalWS = globalThis.WebSocket

  beforeEach(() => {
    vi.useFakeTimers()
    FakeWebSocket.instances = []
    globalThis.WebSocket = FakeWebSocket as unknown as typeof WebSocket
    localStorage.clear()
  })

  afterEach(() => {
    globalThis.WebSocket = OriginalWS
    vi.useRealTimers()
  })

  it('builds http and ws URLs from explicit origin', () => {
    expect(buildGatewayUrls('http://127.0.0.1:8000/')).toEqual({
      httpBase: 'http://127.0.0.1:8000',
      wsUrl: 'ws://127.0.0.1:8000/ws'
    })
  })

  it('reconnects with exponential backoff on unexpected close', () => {
    const svc = new GatewayService({
      origin: 'http://127.0.0.1:8000',
      retryBaseMs: 1000,
      retryMaxMs: 4000
    })
    svc.connect()
    expect(FakeWebSocket.instances).toHaveLength(1)

    // 首次异常关闭 -> 1s 后重连
    FakeWebSocket.instances[0].close()
    expect(svc.getState().status).toBe('reconnecting')
    expect(svc.getState().attempt).toBe(1)

    vi.advanceTimersByTime(1000)
    expect(FakeWebSocket.instances).toHaveLength(2)

    // 再次关闭 -> 2s 后重连
    FakeWebSocket.instances[1].close()
    expect(svc.getState().attempt).toBe(2)
    vi.advanceTimersByTime(1999)
    expect(FakeWebSocket.instances).toHaveLength(2)
    vi.advanceTimersByTime(1)
    expect(FakeWebSocket.instances).toHaveLength(3)

    // 成功连上后清零 attempt 并允许下发 cmd_vel
    FakeWebSocket.instances[2].triggerOpen()
    expect(svc.getState().status).toBe('connected')
    expect(svc.getState().attempt).toBe(0)

    svc.publishCmdVel('m3-01', 0.4, -0.2, 0.5)
    expect(JSON.parse(FakeWebSocket.instances[2].sent[0])).toEqual({
      type: 'cmd_vel',
      robotId: 'm3-01',
      vx: 0.4,
      vy: -0.2,
      wz: 0.5
    })

    svc.disconnect()
  })

  it('persists and reloads connection profile in localStorage', () => {
    const custom = {
      ...DEFAULT_CONNECTION_PROFILE,
      upstreamSource: 'udp_bridge' as const,
      carHost: '192.168.8.88',
      udpPort: 9100
    }
    saveConnectionProfile(custom)
    expect(loadConnectionProfile()).toEqual(custom)
  })
})
