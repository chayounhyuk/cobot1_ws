import { createContext, useContext, useEffect, useSyncExternalStore, type ReactNode } from 'react'
import { acceptOrder, advance, applyCommand, type Command } from './domain/controls'
import { initialSnapshot, type OrderLine, type Snapshot } from './domain/simulation'
import type { JointAngles } from './domain/m0609'

interface Connection {
  storage: 'sqlite' | 'browser' | 'memory'
  online: boolean
  receivedAt: string | null
  error?: string
}

export interface KitchenAdapter {
  getSnapshot(): Snapshot
  getConnection(): Connection
  subscribe(listener: () => void): () => void
  connect(): () => void
  submit(lines: OrderLine[], requestKey: string): Promise<string>
  command(command: Command): Promise<void>
  virtualRobot?: {
    read(signal: AbortSignal): Promise<VirtualRobotStatus>
    test(action: VirtualRobotAction, payload?: { joints?: number[]; speed?: number }): Promise<void>
  }
  realRobotStop?: {
    status(signal: AbortSignal): Promise<RealStatus>
    request(id: string): Promise<RealStopResult>
    control(token: string, action: EquipmentAction, value?: number | number[] | null): Promise<string>
  }
}

export type EquipmentAction = 'step' | 'home_lift' | 'auto' | 'manual' | 'pause' | 'resume' | 'speed' | 'jog' | 'jog_keep' | 'jog_stop' | 'grip' | 'recover'
export interface RealStatus {
  equipment?: { task?: string; progress?: number; token?: string; paused?: boolean; target?: number[] | null; speed?: number | null; reason?: string; homeLiftMm?: number; homeMode?: 'lift' | 'joint'; homeSpeed?: number; homeError?: string | null; lifting?: boolean; jog?: number | null; jogSpeed?: number }
  pcAuthority?: boolean | null
  gripperStopReady?: boolean
  // OnRobot Compute Box reading through the bridge; null when the box does not answer
  gripper?: { width: number; grip: boolean; busy: boolean; safety: boolean; maxWidth: number; offset: number; age: number } | null
  telemetry?: {
    values: { state?: number; mode?: number; speedMode?: number; velocity?: number[]; tcp?: number[]; wrench?: number[] }
    errors: { time: string; level: number; group: number; code: number }[]
  }
  ready: boolean
  modeAge: number | null
  joints: number[] | null
  restarted: string | null
  disconnected: boolean
}

export type RealStopResult = 'forbidden' | 'busy' | 'unavailable' | 'unconfirmed' | 'rejected' | 'stopped'
export type VirtualRobotAction = 'move' | 'home' | 'open' | 'close' | 'stop'

export interface VirtualRobotStatus {
  state: number | null
  moving: boolean
  joints: JointAngles | null
  finger: number | null
  canMove: boolean
  canGrip: boolean
}

function createStore(storage: Connection['storage']) {
  let snapshot = initialSnapshot()
  let connection: Connection = { storage, online: false, receivedAt: null }
  const listeners = new Set<() => void>()
  const notify = () => listeners.forEach(listener => listener())

  return {
    getSnapshot: () => snapshot,
    getConnection: () => connection,
    subscribe(listener: () => void) {
      listeners.add(listener)
      return () => { listeners.delete(listener) }
    },
    publish(next: Snapshot, storageType = storage, clearError = false) {
      if (next.revision > snapshot.revision || (next.revision === snapshot.revision && !connection.receivedAt)) snapshot = next
      const error = connection.online && !clearError ? connection.error : undefined
      connection = { storage: storageType, online: true, receivedAt: new Date().toISOString(), error }
      notify()
    },
    report(error: unknown, online = connection.online) {
      connection = { ...connection, online, error: error instanceof Error ? error.message : '데모 요청에 실패했어요.' }
      notify()
    },
  }
}

const storageKey = 'robot-kitchen-tako-v3'

function createLocalAdapter(): KitchenAdapter {
  const store = createStore('browser')

  function readStored() {
    try {
      const raw = localStorage.getItem(storageKey)
      if (raw) {
        const { snapshot, lastTick } = JSON.parse(raw)
        if (snapshot && Number.isInteger(snapshot.revision) && Array.isArray(snapshot.alarms)) return { snapshot: snapshot as Snapshot, lastTick: Number(lastTick) || 0 }
      }
    } catch { /* The standalone preview can continue in memory. */ }
    return { snapshot: store.getSnapshot(), lastTick: 0 }
  }

  function persist(snapshot: Snapshot, lastTick: number, clearError = false) {
    try {
      localStorage.setItem(storageKey, JSON.stringify({ snapshot, lastTick }))
      store.publish(snapshot, 'browser', clearError)
    } catch {
      store.publish(snapshot, 'memory', clearError)
    }
  }

  function exclusive<T>(work: () => T): Promise<T> {
    return navigator.locks ? navigator.locks.request(storageKey, work) : Promise.resolve().then(work)
  }

  function change<T>(update: (next: Snapshot) => { state: Snapshot; value: T }) {
    return exclusive(() => {
      const { snapshot, lastTick } = readStored()
      const result = update(structuredClone(snapshot))
      result.state.revision = snapshot.revision + 1
      persist(result.state, lastTick, true)
      return result.value
    })
  }

  return {
    ...store,
    connect() {
      void exclusive(() => {
        const { snapshot, lastTick } = readStored()
        persist(snapshot, lastTick)
      }).catch(store.report)
      const refresh = (event: StorageEvent) => {
        if (event.key === storageKey) store.publish(readStored().snapshot)
      }
      window.addEventListener('storage', refresh)
      const timer = window.setInterval(() => {
        void exclusive(() => {
          const { snapshot, lastTick } = readStored()
          const now = Date.now()
          if (now - lastTick < 950) return
          const next = advance(snapshot)
          if (next !== snapshot) {
            next.revision = snapshot.revision + 1
            persist(next, now)
          }
        }).catch(store.report)
      }, 1000)
      return () => {
        window.removeEventListener('storage', refresh)
        window.clearInterval(timer)
      }
    },
    submit: (lines, requestKey) => change(state => ({ state, value: acceptOrder(state, lines, requestKey).id })),
    async command(command) {
      try {
        await change(state => ({ state: applyCommand(state, command), value: undefined }))
      } catch (error) { store.report(error) }
    },
  }
}

function createServerAdapter(): KitchenAdapter {
  const store = createStore('sqlite')
  let pending = false

  async function request(body?: object, signal?: AbortSignal) {
    const response = await fetch('/api/kitchen', body
      ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body), signal }
      : { cache: 'no-store', signal },
    )
    if (!response.headers.get('content-type')?.includes('application/json')) throw new Error('데모 서버에서 주문 상태를 받을 수 없어요.')
    const result: { snapshot?: Snapshot; id?: string; error?: string } = await response.json()
    if (!response.ok || !result.snapshot) {
      if (response.status >= 500) store.report(new Error(result.error), false)
      throw new Error(result.error ?? '데모 서버 요청에 실패했어요.')
    }
    store.publish(result.snapshot, 'sqlite', !!body)
    return result.id
  }

  const virtualRobot = import.meta.env.VITE_DOOSAN_VIRTUAL === '1' ? {
    async read(signal: AbortSignal) {
      const response = await fetch('/api/doosan-virtual/status', { signal, cache: 'no-store' })
      if (!response.ok) throw new Error('가상 컨트롤러 연결이 끊겼어요.')
      return response.json() as Promise<VirtualRobotStatus>
    },
    async test(action: VirtualRobotAction, payload?: { joints?: number[]; speed?: number }) {
      const response = await fetch('/api/doosan-virtual/' + action, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: payload ? JSON.stringify(payload) : undefined,
      })
      if (!response.ok) {
        const data = await response.json().catch(() => null) as { error?: string } | null
        throw new Error(data?.error ?? '동작을 확인할 수 없어요. 가상 컨트롤러 상태를 확인해 주세요.')
      }
    },
  } : undefined

  return {
    ...store,
    virtualRobot,
    realRobotStop: import.meta.env.VITE_DOOSAN_REAL_STOP === '1' ? {
      async status(signal) {
        const response = await fetch('/api/doosan-real-stop/status', {
          cache: 'no-store', signal: AbortSignal.any([signal, AbortSignal.timeout(1500)]),
        })
        if (!response.ok) throw new Error('실기 브리지 응답 오류')
        return response.json()
      },
      async control(token, action, value) {
        const response = await fetch('/api/doosan-real-stop/equipment', {
          method: 'POST', headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ token, action, value }), signal: AbortSignal.timeout(3500),
        })
        if (!response.ok) return 'unconfirmed'
        return (await response.json()).result
      },
      async request(id) {
        const response = await fetch('/api/doosan-real-stop/stop', {
          method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Request-ID': id }, signal: AbortSignal.timeout(6500),
        })
        if (response.status === 403) return 'forbidden'
        if (!response.ok) return 'unconfirmed'
        const data: { result?: RealStopResult } = await response.json()
        return data.result ?? 'unconfirmed'
      },
    } : undefined,
    connect() {
      const abort = new AbortController()
      async function poll() {
        if (pending) return
        pending = true
        try { await request(undefined, abort.signal) }
        catch (error) { if (!abort.signal.aborted) store.report(error, false) }
        finally { pending = false }
      }
      void poll()
      const timer = window.setInterval(poll, 700)
      return () => {
        abort.abort()
        window.clearInterval(timer)
      }
    },
    async submit(lines, requestKey) {
      const id = await request({ action: 'submit', lines, requestKey })
      if (!id) throw new Error('주문번호를 받을 수 없어요.')
      return id
    },
    async command(command) {
      try {
        if (command.type === 'emergency' && command.enabled && virtualRobot) {
          await Promise.allSettled([
            virtualRobot.test('stop'),
            request({ action: 'command', command }),
          ])
          return
        }
        await request({ action: 'command', command })
      }
      catch (error) { store.report(error) }
    },
  }
}

export function createKitchenAdapter(): KitchenAdapter {
  return window.location.protocol === 'file:' ? createLocalAdapter() : createServerAdapter()
}

const KitchenContext = createContext<KitchenAdapter | null>(null)

export function KitchenProvider({ adapter, children }: { adapter: KitchenAdapter; children: ReactNode }) {
  useEffect(() => adapter.connect(), [adapter])
  return <KitchenContext.Provider value={adapter}>{children}</KitchenContext.Provider>
}

export function useKitchen() {
  const adapter = useContext(KitchenContext)
  if (!adapter) throw new Error('KitchenProvider is required')
  const snapshot = useSyncExternalStore(adapter.subscribe, adapter.getSnapshot)
  const connection = useSyncExternalStore(adapter.subscribe, adapter.getConnection)
  return { adapter, snapshot, connection }
}
