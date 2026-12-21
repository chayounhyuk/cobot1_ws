import { createContext, useContext, useEffect, useSyncExternalStore, type ReactNode } from 'react'
import { initialSnapshot, type OrderLine, type Snapshot } from './domain/simulation'

interface Connection {
  online: boolean
  receivedAt: string | null
  error?: string
}

export interface KitchenAdapter {
  /** 마지막으로 반영한 주문 및 공정 상태를 반환한다. */
  getSnapshot(): Snapshot
  /** 연결 여부와 마지막 수신 시각, 오류 메시지를 반환한다. */
  getConnection(): Connection
  /** 상태 변경을 구독하고, 화면이 사라질 때 사용할 구독 해제 함수를 반환한다. */
  subscribe(listener: () => void): () => void
  /** 상태를 즉시 조회한 뒤 700ms마다 갱신한다. 연결 해제 시 타이머와 진행 중인 조회를 취소한다. */
  connect(): () => void
  /** 주문 내역과 중복 방지 키를 전송하고 상세 화면에서 사용할 주문번호를 반환한다. */
  submit(lines: OrderLine[], requestKey: string): Promise<string>
}

/** 주문 데이터와 서버 연결 상태를 보관하고 변경 사항을 구독 중인 화면에 알린다. */
function createStore() {
  let snapshot = initialSnapshot()
  let connection: Connection = { online: false, receivedAt: null }
  const listeners = new Set<() => void>()
  // 주문 데이터와 연결 상태를 갱신한 뒤 모든 구독자에게 변경을 알린다.
  const notify = () => listeners.forEach(listener => listener())

  return {
    getSnapshot: () => snapshot,
    getConnection: () => connection,
    subscribe(listener: () => void) {
      listeners.add(listener)
      return () => { listeners.delete(listener) }
    },
    /** 늦게 도착한 응답이 최신 주문을 덮어쓰지 않도록 서버의 변경 번호를 비교한다. */
    publish(next: Snapshot, clearError = false) {
      if (next.revision > snapshot.revision || (next.revision === snapshot.revision && !connection.receivedAt)) snapshot = next
      const error = connection.online && !clearError ? connection.error : undefined
      connection = { online: true, receivedAt: new Date().toISOString(), error }
      notify()
    },
    /** 마지막 주문 데이터는 유지한 채 통신 오류와 연결 상태를 갱신한다. */
    report(error: unknown, online = connection.online) {
      connection = { ...connection, online, error: error instanceof Error ? error.message : '주문 요청에 실패했어요.' }
      notify()
    },
  }
}

/** 주문 접수와 주기적인 상태 조회가 같은 저장소를 사용하도록 연결한다. */
export function createKitchenAdapter(): KitchenAdapter {
  const store = createStore()
  let pending = false

  /** 본문이 있으면 주문을 전송하고 없으면 상태를 조회한다. 성공한 응답으로 저장소를 갱신한다. */
  async function request(body?: object, signal?: AbortSignal) {
    const response = await fetch('/api/kitchen', body
      ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body), signal }
      : { cache: 'no-store', signal },
    )
    if (!response.headers.get('content-type')?.includes('application/json')) throw new Error('주문 상태를 불러올 수 없어요.')
    const result: { snapshot?: Snapshot; id?: string; error?: string } = await response.json()
    if (!response.ok || !result.snapshot) {
      if (response.status >= 500) store.report(new Error(result.error), false)
      throw new Error(result.error ?? '주문 서버에 요청을 보내지 못했어요.')
    }
    store.publish(result.snapshot, !!body)
    return result.id
  }

  return {
    ...store,
    connect() {
      const abort = new AbortController()
      /** 이전 조회가 끝나지 않았으면 건너뛰고, 화면 종료로 취소된 요청은 오류로 표시하지 않는다. */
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
  }
}

const KitchenContext = createContext<KitchenAdapter | null>(null)

/** 하위 화면이 같은 주문 연결을 공유하도록 하고, 컴포넌트가 제거되면 연결을 정리한다. */
export function KitchenProvider({ adapter, children }: { adapter: KitchenAdapter; children: ReactNode }) {
  useEffect(() => adapter.connect(), [adapter])
  return <KitchenContext.Provider value={adapter}>{children}</KitchenContext.Provider>
}

/** 주문 데이터와 연결 상태를 구독하고 화면에서 주문을 접수할 수 있도록 어댑터를 제공한다. */
export function useKitchen() {
  const adapter = useContext(KitchenContext)
  if (!adapter) throw new Error('KitchenProvider is required')
  const snapshot = useSyncExternalStore(adapter.subscribe, adapter.getSnapshot)
  const connection = useSyncExternalStore(adapter.subscribe, adapter.getConnection)
  return { adapter, snapshot, connection }
}
