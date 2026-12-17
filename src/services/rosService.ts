/**
 * rosService.ts —— rosbridge 连接、订阅、发布与断线重连的唯一入口。
 *
 * 组件不直接碰 ROSLIB：这里负责
 *   1. 建立 / 关闭 WebSocket 连接，并把连接状态广播出去；
 *   2. 登记订阅，连接建立后统一订阅，断线重连后自动恢复；
 *   3. 指数退避重连（不无限快速重试）；
 *   4. 发布消息（停车指令）；
 *   5. 通过 rosapi 查车端真实话题列表，判断配置的话题是否存在。
 */
import { Ros, Topic } from 'roslib'
import type { TopicSpec } from '@/config/topics'

export type ConnectionStatus =
  | 'idle'
  | 'connecting'
  | 'connected'
  | 'reconnecting'
  | 'closed'

export interface ConnectionState {
  status: ConnectionStatus
  url: string
  /** 当前是第几次重连尝试，0 表示首次连接 */
  attempt: number
  /** 下次重连的时间戳（毫秒），未排期时为 null */
  nextRetryAt: number | null
  lastError: string | null
  connectedAt: number | null
}

export interface TopicRuntime {
  key: string
  label: string
  name: string
  messageType: string
  /** 车端当前是否存在这个话题（来自 rosapi 话题列表） */
  available: boolean | null
  lastMessageAt: number | null
  messageCount: number
  error: string | null
}

export interface RosServiceOptions {
  url: string
  /** 首次重连等待（毫秒） */
  retryBaseMs?: number
  /** 重连等待上限（毫秒） */
  retryMaxMs?: number
  /** 最大重连次数，0 表示不限 */
  maxRetries?: number
}

type MessageHandler = (message: unknown) => void

interface Subscription {
  spec: TopicSpec
  handler: MessageHandler
  topic: Topic<unknown> | null
}

type StateListener = (state: ConnectionState) => void
type TopicListener = (runtime: TopicRuntime) => void

export class RosService {
  private readonly url: string
  private readonly retryBaseMs: number
  private readonly retryMaxMs: number
  private readonly maxRetries: number

  private ros: Ros | null = null
  private retryTimer: ReturnType<typeof setTimeout> | null = null
  private manualClose = false
  private connecting = false

  private readonly subscriptions = new Map<string, Subscription>()
  private readonly runtimes = new Map<string, TopicRuntime>()
  private readonly publishers = new Map<string, Topic<unknown>>()
  private readonly stateListeners = new Set<StateListener>()
  private readonly topicListeners = new Set<TopicListener>()

  private state: ConnectionState

  constructor(options: RosServiceOptions) {
    this.url = options.url
    this.retryBaseMs = options.retryBaseMs ?? 1000
    this.retryMaxMs = options.retryMaxMs ?? 15000
    this.maxRetries = options.maxRetries ?? 0
    this.state = {
      status: 'idle',
      url: this.url,
      attempt: 0,
      nextRetryAt: null,
      lastError: null,
      connectedAt: null
    }
  }

  /* ---------------------------------------------------------------- 状态 */

  getState(): ConnectionState {
    return { ...this.state }
  }

  get isConnected(): boolean {
    return this.state.status === 'connected'
  }

  onState(listener: StateListener): () => void {
    this.stateListeners.add(listener)
    listener(this.getState())
    return () => this.stateListeners.delete(listener)
  }

  onTopic(listener: TopicListener): () => void {
    this.topicListeners.add(listener)
    return () => this.topicListeners.delete(listener)
  }

  private patchState(patch: Partial<ConnectionState>): void {
    this.state = { ...this.state, ...patch }
    const snapshot = this.getState()
    this.stateListeners.forEach((fn) => fn(snapshot))
  }

  private emitTopic(key: string, patch: Partial<TopicRuntime>): void {
    const sub = this.subscriptions.get(key)
    if (!sub) return
    const current = this.runtimeOf(key)
    const next: TopicRuntime = { ...current, ...patch, name: sub.spec.name, messageType: sub.spec.messageType }
    this.runtimes.set(key, next)
    this.topicListeners.forEach((fn) => fn({ ...next }))
  }

  private runtimeOf(key: string): TopicRuntime {
    const existing = this.runtimes.get(key)
    if (existing) return existing
    const sub = this.subscriptions.get(key)
    return {
      key,
      label: sub?.spec.label ?? key,
      name: sub?.spec.name ?? '',
      messageType: sub?.spec.messageType ?? '',
      available: null,
      lastMessageAt: null,
      messageCount: 0,
      error: null
    }
  }

  /** 当前所有已登记话题的运行状态快照。 */
  getTopicRuntimes(): TopicRuntime[] {
    return Array.from(this.subscriptions.keys()).map((key) => ({ ...this.runtimeOf(key) }))
  }

  /* ---------------------------------------------------------------- 连接 */

  /** 建立连接。失败不会抛错，而是进入重连流程。 */
  async connect(): Promise<void> {
    if (this.connecting || this.isConnected) return
    this.manualClose = false
    this.clearRetryTimer()
    this.connecting = true
    this.patchState({
      status: this.state.attempt > 0 ? 'reconnecting' : 'connecting',
      nextRetryAt: null
    })

    const ros = new Ros({})
    this.ros = ros

    ros.on('connection', () => this.handleConnected())
    ros.on('error', (event) => this.handleError(event))
    ros.on('close', () => this.handleClose())

    try {
      await ros.connect(this.url)
    } catch (error) {
      this.handleError(error)
      this.handleClose()
    } finally {
      this.connecting = false
    }
  }

  /** 主动断开，不再自动重连。 */
  disconnect(): void {
    this.manualClose = true
    this.clearRetryTimer()
    this.teardownConnection()
    this.patchState({
      status: 'closed',
      nextRetryAt: null,
      connectedAt: null
    })
  }

  private handleConnected(): void {
    this.patchState({
      status: 'connected',
      attempt: 0,
      nextRetryAt: null,
      lastError: null,
      connectedAt: Date.now()
    })
    this.subscribeAll()
    void this.refreshTopicAvailability()
  }

  private handleError(event: unknown): void {
    const message = this.describeError(event)
    if (this.state.lastError !== message) {
      this.patchState({ lastError: message })
    }
  }

  private handleClose(): void {
    if (this.manualClose) return
    // 连接已断：清掉订阅端对象，等重连后重建
    this.subscriptions.forEach((sub) => {
      sub.topic = null
    })
    this.publishers.clear()
    this.patchState({ status: 'reconnecting', connectedAt: null })
    this.scheduleReconnect()
  }

  private scheduleReconnect(): void {
    if (this.manualClose) return
    if (this.maxRetries > 0 && this.state.attempt >= this.maxRetries) {
      this.patchState({
        status: 'closed',
        nextRetryAt: null,
        lastError: `重连已超过 ${this.maxRetries} 次上限`
      })
      return
    }
    this.clearRetryTimer()
    const attempt = this.state.attempt + 1
    const delay = Math.min(this.retryBaseMs * 2 ** (attempt - 1), this.retryMaxMs)
    this.patchState({
      status: 'reconnecting',
      attempt,
      nextRetryAt: Date.now() + delay
    })
    this.retryTimer = setTimeout(() => {
      this.retryTimer = null
      void this.connect()
    }, delay)
  }

  private clearRetryTimer(): void {
    if (this.retryTimer) {
      clearTimeout(this.retryTimer)
      this.retryTimer = null
    }
  }

  private teardownConnection(): void {
    this.subscriptions.forEach((sub) => {
      if (sub.topic) {
        try {
          sub.topic.unsubscribe()
        } catch {
          /* 连接已断，忽略 */
        }
        sub.topic = null
      }
    })
    this.publishers.clear()
    if (this.ros) {
      try {
        this.ros.close()
      } catch {
        /* 已关闭 */
      }
      this.ros = null
    }
  }

  private describeError(event: unknown): string {
    if (!event) return '连接失败'
    if (typeof event === 'string') return event
    const anyEvent = event as { message?: string; target?: { url?: string } }
    if (anyEvent.message) return anyEvent.message
    if (anyEvent.target?.url) return `无法连接 ${anyEvent.target.url}`
    return '连接失败'
  }

  /* ---------------------------------------------------------------- 订阅 */

  /**
   * 登记订阅。连接已建立时立即订阅，否则等连接成功后自动订阅。
   * 返回取消订阅函数。
   */
  subscribe<T>(spec: TopicSpec, handler: (message: T) => void): () => void {
    this.subscriptions.set(spec.key, {
      spec,
      handler: handler as MessageHandler,
      topic: null
    })
    this.runtimes.set(spec.key, {
      key: spec.key,
      label: spec.label,
      name: spec.name,
      messageType: spec.messageType,
      available: null,
      lastMessageAt: null,
      messageCount: 0,
      error: null
    })
    if (this.isConnected) {
      this.subscribeOne(spec.key)
    }
    return () => this.unsubscribe(spec.key)
  }

  /** 替换已登记话题的名字或类型（用于摄像头话题自动发现）。 */
  retarget(key: string, name: string, messageType: string): void {
    const sub = this.subscriptions.get(key)
    if (!sub || (sub.spec.name === name && sub.spec.messageType === messageType)) return
    if (sub.topic) {
      try {
        sub.topic.unsubscribe()
      } catch {
        /* 忽略 */
      }
      sub.topic = null
    }
    sub.spec = { ...sub.spec, name, messageType }
    if (this.isConnected) this.subscribeOne(key)
  }

  private subscribeAll(): void {
    this.subscriptions.forEach((_sub, key) => this.subscribeOne(key))
  }

  private subscribeOne(key: string): void {
    const sub = this.subscriptions.get(key)
    if (!sub || !this.ros) return

    const topic = new Topic<unknown>({
      ros: this.ros,
      name: sub.spec.name,
      messageType: sub.spec.messageType,
      throttle_rate: sub.spec.throttleRate ?? 0,
      queue_length: sub.spec.queueLength ?? 0,
      reconnect_on_close: false
    })

    topic.subscribe((message) => {
      const before = this.runtimeOf(key)
      sub.handler(message)
      this.emitTopic(key, {
        lastMessageAt: Date.now(),
        messageCount: before.messageCount + 1,
        error: null
      })
    })

    sub.topic = topic
  }

  private unsubscribe(key: string): void {
    const sub = this.subscriptions.get(key)
    if (!sub) return
    if (sub.topic) {
      try {
        sub.topic.unsubscribe()
      } catch {
        /* 忽略 */
      }
    }
    this.subscriptions.delete(key)
    this.runtimes.delete(key)
  }

  /* ---------------------------------------------------------------- 发布 */

  /** 发布一帧消息。未连接时抛错，由调用方提示用户。 */
  publish<T>(name: string, messageType: string, message: T): void {
    if (!this.ros || !this.isConnected) {
      throw new Error('未连接到小车，无法发布指令')
    }
    const key = `${name}::${messageType}`
    let topic = this.publishers.get(key)
    if (!topic) {
      topic = new Topic<unknown>({
        ros: this.ros,
        name,
        messageType,
        queue_size: 1,
        reconnect_on_close: false
      })
      topic.advertise()
      this.publishers.set(key, topic)
    }
    topic.publish(message)
  }

  /* ---------------------------------------------------------------- rosapi */

  /** 读取车端真实话题与类型列表。 */
  async listTopics(): Promise<{ topics: string[]; types: string[] }> {
    if (!this.ros || !this.isConnected) {
      throw new Error('未连接到小车')
    }
    return new Promise((resolve, reject) => {
      this.ros!.getTopics(
        (result) => resolve({ topics: result.topics ?? [], types: result.types ?? [] }),
        (error) => reject(new Error(error))
      )
    })
  }

  /** 某个话题当前有多少发布者。只有发布者才算「车端真的在发」。 */
  async publishersOf(name: string, messageType: string): Promise<string[]> {
    if (!this.ros || !this.isConnected) {
      throw new Error('未连接到小车')
    }
    const ros = this.ros
    return new Promise((resolve, reject) => {
      const probe = new Topic<unknown>({ ros, name, messageType, reconnect_on_close: false })
      probe.getPublishers(
        (publishers) => resolve(publishers ?? []),
        (error) => reject(new Error(error))
      )
    })
  }

  /** 按类型找一个真正有发布者的话题（用于摄像头这类随硬件变化的话题）。 */
  async findPublishedTopicByType(messageType: string): Promise<string | null> {
    const { topics, types } = await this.listTopics()
    const candidates = topics.filter((_name, index) => types[index] === messageType)
    for (const name of candidates) {
      try {
        const publishers = await this.publishersOf(name, messageType)
        if (publishers.length > 0) return name
      } catch {
        /* 单个话题查不到就跳过 */
      }
    }
    return null
  }

  /** 按发布者核对每条订阅：没有发布者就标为「车端无此话题」。 */
  private async refreshTopicAvailability(): Promise<void> {
    const entries = Array.from(this.subscriptions.entries())
    for (const [key, sub] of entries) {
      try {
        const publishers = await this.publishersOf(sub.spec.name, sub.spec.messageType)
        this.emitTopic(key, {
          available: publishers.length > 0,
          error: publishers.length > 0 ? null : '车端没有发布者'
        })
      } catch {
        // rosapi 不可用时不做存在性判断，不影响订阅本身
      }
    }
  }
}
