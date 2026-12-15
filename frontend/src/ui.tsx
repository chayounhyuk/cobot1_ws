import { AlertOctagon, ArrowRight, Check, ChevronRight, Grid2X2, Menu, Radio, Ticket, Wrench, type LucideIcon } from 'lucide-react'
import { useEffect, useRef, useState, type ButtonHTMLAttributes, type ReactNode } from 'react'
import { Link, NavLink, Outlet, useLocation } from 'react-router-dom'
import { useKitchen, type KitchenAdapter, type RealStopResult, type RealStatus } from './adapter'
import { clock, robotStatus, type Snapshot } from './domain/simulation'

interface ButtonProps extends ButtonHTMLAttributes<HTMLButtonElement> {
  variant?: string
  icon?: LucideIcon
}

export function Button({ variant = 'outline', className = '', icon: Icon, children, ...props }: ButtonProps) {
  return <button type="button" className={'btn ' + variant + ' ' + className} {...props}>
    {Icon && <Icon size={18} aria-hidden="true" />}{children}
  </button>
}

export function ActionLink({ to, children, icon: Icon = ArrowRight, variant = 'outline' }: {
  to: string
  children: ReactNode
  icon?: LucideIcon
  variant?: string
}) {
  return <Link to={to} className={'btn ' + variant}><Icon size={18} aria-hidden="true" />{children}</Link>
}

export function Flag({ children, kind = 'info' }: {
  children: ReactNode
  kind?: 'info' | 'warn' | 'done' | 'error'
}) {
  return <span className={'flag ' + kind}><i aria-hidden="true" />{children}</span>
}

export function StatusFlag({ snapshot }: { snapshot: Snapshot }) {
  const kind = snapshot.fault || snapshot.emergencyStop || snapshot.collision || snapshot.mode === 'stopped' ? 'error' : snapshot.mode === 'paused' ? 'warn' : 'done'
  return <Flag kind={kind}>{robotStatus(snapshot)}</Flag>
}

export function Progress({ value, label }: { value: number; label: string }) {
  return <div className="progress" role="progressbar" aria-label={label} aria-valuenow={value} aria-valuemin={0} aria-valuemax={100}>
    <div style={{ width: value + '%' }} />
  </div>
}

export function Heading({ title, subtitle, action }: { title: string; subtitle?: string; action?: ReactNode }) {
  return <div className="heading">
    <div><h1 tabIndex={-1}>{title}</h1>{subtitle && <p>{subtitle}</p>}</div>
    {action}
  </div>
}

export function EmptyView({ title, children, actions }: { title: string; children: ReactNode; actions: ReactNode }) {
  return <section className="paper empty-view">
    <div className="title-icon"><Ticket size={24} aria-hidden="true" /></div>
    <h2>{title}</h2><p>{children}</p><div className="actions">{actions}</div>
  </section>
}

export function Events({ snapshot, limit = 10 }: { snapshot: Snapshot; limit?: number }) {
  return <ol className="events">
    {snapshot.logs.slice(0, limit).map(event => <li key={event.id}>
      <time>{clock(event.at)}</time><span className={'event-dot ' + event.kind} aria-hidden="true" /><span>{event.text}</span>
    </li>)}
  </ol>
}

const customerNav = [
  { url: '/kiosk', label: '메뉴 주문', icon: Menu },
  { url: '/orders', label: '주문 현황', icon: Ticket },
]
const adminNav = [
  { url: '/admin', label: '통합 관제', icon: Grid2X2 },
  { url: '/admin/monitor', label: '장비·제어', icon: Radio },
  { url: '/admin/history', label: '알람·이력', icon: Ticket },
  { url: '/admin/settings', label: '시스템 설정', icon: Wrench },
]

export type RealReading = (RealStatus & { time: string }) | null
type Report = (reading: RealReading) => void

function OperatorSafety({ report }: { report: Report }) {
  const { adapter, snapshot, connection } = useKitchen()
  if (adapter.realRobotStop) return <RealRobotStop report={report} controller={adapter.realRobotStop} />
  return <Button variant="danger" icon={AlertOctagon} aria-pressed={snapshot.emergencyStop}
    disabled={snapshot.emergencyStop || !connection.online}
    onClick={() => adapter.command({ type: 'emergency', enabled: true })}>
    {snapshot.emergencyStop ? '모의 비상정지 활성' : '모의 비상정지'}
  </Button>
}

const stopMessages: Record<RealStopResult, string> = {
  forbidden: '접근 거부 · 접속 주소 확인',
  stopped: '요청 후 정지값 관측',
  rejected: '정지 요청 거부됨',
  unconfirmed: '정지 미확인 · 현장 확인',
  unavailable: '미전송 · 실기 대상 미확인',
  busy: '이번 요청 미전송 · 이전 요청 처리 중',
}

function RealRobotStop({ controller, report }: { report: Report; controller: NonNullable<KitchenAdapter['realRobotStop']> }) {
  const [trace, setTrace] = useState('')
  const [status, setStatus] = useState<RealStatus | null>(null)
  const latest = useRef('')
  const [requestId, setRequestId] = useState('')
  const [result, setResult] = useState<RealStopResult | 'pending' | null>(null)

  useEffect(() => {
    const abort = new AbortController()
    let timer: number
    async function refresh() {
      try {
        const connected = await controller.status(abort.signal)
        if (!abort.signal.aborted) {
          setStatus(connected)
          report({ ...connected, time: new Date().toTimeString().slice(0, 8) })
        }
      } catch {
        if (!abort.signal.aborted) { setStatus(null); report(null) }
      } finally {
        if (!abort.signal.aborted) timer = window.setTimeout(refresh, 300)
      }
    }
    void refresh()
    return () => {
      abort.abort()
      window.clearTimeout(timer)
    }
  }, [controller, report])

  async function requestStop() {
    const id = crypto.randomUUID()
    const clickedAt = new Date().toISOString()
    function remember(outcome: string) {
      try {
        sessionStorage.setItem('lastRealStop', JSON.stringify({ id, clickedAt, outcome }))
      } catch { /* Storage restrictions must not prevent a stop request. */ }
    }
    latest.current = id
    setRequestId(id)
    setTrace(new Date().toTimeString().slice(0, 8) + ' · ' + id.slice(0, 8))
    setResult('pending')
    let outcome: RealStopResult = 'unconfirmed'
    try {
      const response = controller.request(id)
      remember('pending')
      outcome = await response
    } catch { /* No reliable acknowledgement. */ }
    if (latest.current !== id) return
    remember(outcome)
    setResult(outcome)
  }

  const pending = result === 'pending'
  const resumed = status?.restarted && status.restarted === requestId
  const label = !status ? '브리지 미확인' : status.disconnected ? '실기 연결 끊김'
    : !status.ready ? '실기 대상 미확인' : (status.modeAge ?? Infinity) > 2 ? '실기 조회 지연' : '실기 ROS 응답'
  return <div className="real-robot-stop">
    <Button variant="emergency" onClick={() => void requestStop()}>EMERGENCY STOP</Button>
    <span className="driver-time">{label}</span>
    {result && <span role="status">{pending ? '정지 요청 중' : resumed ? '정지 후 움직임 감지' : stopMessages[result]}<br/>{trace}</span>}
  </div>
}

const robotStates: Record<number, string> = {
  0: '초기화', 1: '대기', 2: '이동 중', 3: '서보 OFF', 4: '직접 교시', 5: '안전 정지',
  6: '비상정지', 7: '홈 복귀', 8: '복구', 9: '안전 정지 2', 10: '서보 OFF 2', 15: '준비 안 됨',
}

function RealStatePanel({ reading }: { reading: RealReading }) {
  const live = reading?.ready && !reading.disconnected
  const values = live ? reading.telemetry?.values : undefined
  const authority = live ? reading.pcAuthority : null
  const authorityLabel = authority === true ? 'PC 보유' : authority === false ? 'PC 미보유' : '미확인'
  const state = values?.state
  const label = state == null ? '미확인' : robotStates[state] ?? `코드 ${state}`
  const mode = values?.mode === 1 ? '자동' : values?.mode === 0 ? '수동' : '미확인'
  const speed = values?.speedMode === 1 ? '감속' : values?.speedMode === 0 ? '일반' : '미확인'
  const lastError = reading?.telemetry?.errors?.filter(
    entry => entry.level >= 3 || [9011, 7060, 7067].includes(entry.code),
  ).at(-1)
  return <>
    {(!live || state == null || [3, 5, 6, 9, 10, 15].includes(state)) &&
      <div className="operator-notice" role="alert">{live ? '실기 상태 ' + label : '실기 정지 경로 미확인'}</div>}
    {authority === false && <div className="operator-notice" role="alert">PC 제어권 없음 · 현장 확인 필요</div>}
    {lastError && <div className="operator-notice" role="alert">
      최근 오류 수신 · {new Date(lastError.time).toLocaleString('ko-KR')} · {lastError.group}/{lastError.code}
    </div>}
    <div className="real-state-panel">
      <strong>실기 상태 {label}</strong><span>운전 {mode}</span><span>속도 모드 {speed}</span>
      <span>제어권 {authorityLabel}</span>
      <span>RG2 정지 서비스 {reading?.gripperStopReady ? '연결' : '미확인'}</span>
    </div>
  </>
}

function OperatorNotice() {
  const { snapshot, connection } = useKitchen()
  if (!snapshot.emergencyStop && !snapshot.collision && !connection.error) return null
  const text = snapshot.emergencyStop ? '모의 비상정지 활성 · 설정에서 해제 후 작업을 재개하세요.'
    : snapshot.collision ? '가상 충돌 감지 · 설정에서 해제 후 작업을 재개하세요.'
    : connection.error
  return <div className="operator-notice" role="alert"><AlertOctagon size={18} aria-hidden="true" />{text}</div>
}

export function Layout({ operator = false }: { operator?: boolean }) {
  const { adapter } = useKitchen()
  const [realStatus, report] = useState<RealReading>(null)
  const { pathname } = useLocation()
  const app = useRef<HTMLDivElement>(null)
  const initialPath = useRef(pathname)
  const home = operator ? '/admin' : '/kiosk'

  useEffect(() => {
    if (initialPath.current === pathname) return
    initialPath.current = pathname
    window.scrollTo(0, 0)
    app.current?.querySelector('h1')?.focus({ preventScroll: true })
  }, [pathname])

  return <div ref={app} className={'app ' + (operator ? 'operator' : 'customer')}>
    <header className="header"><div className="top">
      <Link className="brand" to={home} aria-label="ROBOT KITCHEN 홈">
        <span className="brandmark" aria-hidden="true">{operator ? <Wrench size={23} /> : '🐙'}</span>
        <span><strong>ROBOT KITCHEN</strong><small>{operator ? adapter.realRobotStop ? 'M0609 · REAL' : adapter.virtualRobot ? 'M0609 · VIRTUAL' : 'M0609 · MOCK' : 'ロボットキッチン'}</small></span>
      </Link>
      <nav className="tabs" aria-label={operator ? '관리자 메뉴' : '고객 메뉴'}>
        {(operator ? adminNav : customerNav).map(({ url, label, icon: Icon }) =>
          <NavLink key={url} to={url} end={url === '/admin'} className={({ isActive }) => 'nav-item' + (isActive ? ' on' : '')}>
            <Icon size={17} aria-hidden="true" />{label}
          </NavLink>,
        )}
      </nav>
      {operator ? <div className="operator-shortcuts">
        <OperatorSafety report={report} />
        <Link className="mode" to="/kiosk"><span>고객 화면</span><ChevronRight size={15} aria-hidden="true" /></Link>
      </div> : <Link className="mode" to="/admin">
        <Grid2X2 size={16} aria-hidden="true" /><span>관리자 화면</span><ChevronRight size={15} aria-hidden="true" />
      </Link>}
    </div></header>
    {operator && adapter.realRobotStop && <>
      <RealStatePanel reading={realStatus} />
      {realStatus?.restarted && <div className="operator-notice" role="alert">정지 관측 후 관절 변화 감지 · 요청 {realStatus.restarted.slice(0, 8)} · 외부 작업 상태 확인</div>}
      <div className="real-source">
        <strong>실기 관절각 {realStatus?.joints ? realStatus.time : '수신 대기'}</strong>
        {realStatus?.joints?.map((value, i) => <span key={i}> J{i+1} {value.toFixed(2)}° </span>)}
        <div>상단은 실기 정지 요청 · 외부 프로그램의 후속 명령은 차단되지 않음 · 주문과 공정은 모의 데이터</div>
      </div>
        </>}
    {operator && <OperatorNotice />}
    <Outlet context={realStatus} />
    <footer className="footer"><span>ROBOT KITCHEN</span><span>{operator && 'M0609 · '}더미데이터 시뮬레이션</span></footer>
  </div>
}

export function CheckIcon({ size = 17 }: { size?: number }) {
  return <Check size={size} aria-hidden="true" />
}

