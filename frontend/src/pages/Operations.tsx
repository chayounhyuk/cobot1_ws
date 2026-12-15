import { AlertOctagon, Check, Radio, TriangleAlert } from 'lucide-react'
import { lazy, Suspense, useState, type ReactNode } from 'react'
import { useSearchParams } from 'react-router-dom'
import { useKitchen } from '../adapter'
import { telemetry } from '../domain/controls'
import { activeOrders, menus, money, motionBlocked, orderStatus, robotStatus, robotTask, statusLabels, type Snapshot } from '../domain/simulation'
import { ActionLink, Button, Flag, Heading } from '../ui'
import { EquipmentControls } from './EquipmentControls'
import { AdminControls } from './OperatorControls'

const RealRobotMonitor = lazy(async () => ({ default: (await import('./RealRobotMonitor')).RealRobotMonitor }))
const RobotWorkspace = lazy(async () => ({ default: (await import('./RobotWorkspace')).RobotWorkspace }))

export function eventTime(value: string | null) {
  return value ? new Date(value).toLocaleTimeString('ko-KR', {
    hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false,
  }) : '—'
}

function Metrics({ values }: { values: [string, ReactNode][] }) {
  return <dl className="hmi-metrics">
    {values.map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
  </dl>
}

function MetricPanel({ title, children }: { title: string; children: ReactNode }) {
  return <section className="paper hmi-panel"><h2>{title}</h2>{children}</section>
}

export function ModeStatus({ snapshot }: { snapshot: Snapshot }) {
  return <>
    <Flag kind={motionBlocked(snapshot) ? 'error' : 'info'}>
      {motionBlocked(snapshot) ? 'ERROR' : snapshot.operatingMode === 'manual' ? 'MANUAL' : snapshot.mode === 'running' && activeOrders(snapshot).length ? 'AUTO' : 'IDLE'}
    </Flag>
    <span>{robotStatus(snapshot)}</span>
  </>
}

export function AlarmSummary({ snapshot }: { snapshot: Snapshot }) {
  if (snapshot.emergencyStop || snapshot.collision) return null
  const active = snapshot.alarms.filter(item => !item.clearedAt)
  const highest = active.find(item => item.key === snapshot.fault) ??
    active.find(item => item.level === 'error') ?? active[0]
  if (!highest) return null

  return <section className={'hmi-alarm-strip ' + highest.level} role="status">
    <TriangleAlert aria-hidden="true" size={19} />
    <div><strong>{highest.text}</strong><small>{highest.orderId ?? '장비 전체'} · {eventTime(highest.openedAt)} · 활성 {active.length}건</small></div>
    <ActionLink to={highest.orderId ? '/admin/history?order=' + highest.orderId : '/admin/history'}>알람·이력</ActionLink>
  </section>
}

export function Monitor() {
  const { adapter, snapshot, connection } = useKitchen()
  if (adapter.realRobotStop) return <main className="admin-content">
    <Heading title="장비 제어" subtitle="M0609 · 실기 로봇" />
    <EquipmentControls />
    <MetricPanel title="모의 주문 공정"><AdminControls /></MetricPanel>
    <Suspense fallback={<p className="paper hmi-panel">실기 모니터링 화면을 불러오는 중이에요.</p>}>
      <RealRobotMonitor />
    </Suspense>
  </main>

  const task = robotTask(snapshot)
  const signal = telemetry(snapshot)
  const latencySamples = Array.from({ length: 12 }, (_, index) => 12 + Math.max(0, snapshot.sec - 11 + index) % 9)

  return <main className="admin-content">
    <Heading title="장비 모니터링 및 제어" subtitle="M0609 · 모든 장비 상태와 동작은 시뮬레이션입니다." />
    <AlarmSummary snapshot={snapshot} />
    <Suspense fallback={<p className="paper hmi-panel">수동 조작 화면을 불러오는 중이에요.</p>}>
      <RobotWorkspace />
    </Suspense>
    <div className="hmi-grid">
      <div className="settings-controls">
        <MetricPanel title="로봇 상태">
          <Metrics values={[
            ['운전 모드', <ModeStatus snapshot={snapshot} />],
            ['현재 작업', task ? task.order.id + ' · ' + task.step.name : '대기'],
            ['동작 속도', signal.linear + ' mm/s · ' + signal.angular + ' °/s'],
            ['주변 장치', signal.link ? '가상 PLC·가열부 연결' : '가상 PLC·가열부 통신 지연'],
          ]} />
        </MetricPanel>
        <MetricPanel title="공정 운전"><AdminControls /></MetricPanel>
      </div>
      <div className="settings-controls">
        <MetricPanel title="통신 상태">
          <Metrics values={[
            ['주문 저장소', connection.storage === 'sqlite' ? 'SQLite · 공유 데모' : connection.storage === 'browser' ? '브라우저 · 독립 데모' : '메모리 · 이번 실행'],
            ['웹 데이터 채널', connection.online ? '연결 · ' + eventTime(connection.receivedAt) : '연결 끊김 · ' + eventTime(connection.receivedAt)],
            ['가상 TCP · 지연 · 손실', signal.link ? signal.latency + ' ms · ' + signal.loss + '%' : '끊김 · — ms · 100%'],
            ['실제 ROS 2 Topic · Serial', '미연동 · 미구성'],
          ]} />
          <div className="hmi-samples" aria-label={signal.link ? '모의 지연 샘플 ' + latencySamples.join(', ') + ' ms' : '모의 지연 데이터 없음'} role="img">
            {signal.link && latencySamples.map((sample, i) => <span key={i} style={{ height: sample / 25 * 100 + '%' }} aria-hidden="true" />)}
            {!signal.link && <span className="muted">모의 데이터 수신 대기</span>}
          </div>
        </MetricPanel>
        <MetricPanel title="센서 데이터 · 모의">
          <Metrics values={[
            ['접촉력', signal.force.toFixed(1) + ' N'],
            ['거리', signal.distance + ' mm'],
            ['충돌 감지', snapshot.collision ? <Flag kind="error">감지</Flag> : <Flag kind="done">감지 없음</Flag>],
          ]} />
          <div className="hmi-sensor-meter">
            <label htmlFor="demo-force">모의 접촉력</label>
            <meter id="demo-force" min={0} max={40} value={signal.force}>{signal.force.toFixed(1)} N</meter>
          </div>
          <Button icon={Radio} disabled={!connection.online} onClick={() => adapter.command({ type: 'sample' })}>현재 센서값 기록</Button>
        </MetricPanel>
        <MetricPanel title="안전 상태 · 모의">
          <Metrics values={[
            ['비상정지', snapshot.emergencyStop ? <Flag kind="error">모의 정지 활성</Flag> : '모의 신호 정상'],
            ['속도 제한', snapshot.speedLimited ? '활성 · 최대 50%' : '비활성'],
            ['실제 안전 회로', '미연동'],
          ]} />
          <ActionLink to="/admin/settings">모의 안전 입력 설정</ActionLink>
        </MetricPanel>
      </div>
    </div>
  </main>
}

const scopeNames = { order: '주문', process: '공정', command: '명령', sensor: '센서', system: '시스템' }
const severityNames = { info: 'INFO', warn: 'WARN', error: 'ERROR', done: '완료' }

export function History() {
  const { adapter, snapshot, connection } = useKitchen()
  const [params, setParams] = useSearchParams()
  const [level, setLevel] = useState('all')
  const [scope, setScope] = useState('all')
  const orderId = params.get('order') ?? ''
  const order = snapshot.orders.find(item => item.id === orderId)
  const alarms = snapshot.alarms.filter(item => !orderId || item.orderId === orderId)
  const events = snapshot.logs.filter(item => (!orderId || item.orderId === orderId) &&
    (level === 'all' || item.kind === level) && (scope === 'all' || item.scope === scope))

  return <main className="admin-content">
    <Heading title="알람 및 작업 이력" subtitle="발생, 운영자 확인, 해제 시각을 조회합니다." />
    <div className="paper hmi-panel hmi-history-filter">
      <label>주문 조회 <select value={orderId} onChange={event => setParams(event.target.value ? { order: event.target.value } : {})}>
        <option value="">전체 주문</option>
        {orderId && !order && <option value={orderId}>{orderId} · 확인 중</option>}
        {[...snapshot.orders].reverse().map(item => <option key={item.id} value={item.id}>{item.id}</option>)}
      </select></label>
      {order && <span>{order.lines.map(line => menus[line.menu].name + ' / ' + line.option + ' ×' + line.qty).join(' · ')}
        {' · ' + money(order.amount) + ' · 접수 ' + eventTime(order.acceptedAt) + ' · ' + statusLabels[orderStatus(order)]}</span>}
    </div>
    <div className="hmi-grid">
      <MetricPanel title="알람">
        <div className="hmi-history-scroll scrollable" role="region" aria-label="알람 기록" tabIndex={0}>
          {alarms.length ? <ul className="hmi-alarms">
            {alarms.map(item => <li key={item.id} className={item.level}>
              <div><Flag kind={item.clearedAt ? 'done' : item.level}>{item.clearedAt ? '해제' : severityNames[item.level]}</Flag>
                <strong>{item.text}</strong></div>
              <small>{item.orderId ?? '장비 전체'} · 발생 {eventTime(item.openedAt)} · 확인 {eventTime(item.acknowledgedAt)} · 해제 {eventTime(item.clearedAt)}</small>
              {!item.acknowledgedAt && <Button icon={Check} disabled={!connection.online} onClick={() => adapter.command({ type: 'ack', id: item.id })}>알람 확인</Button>}
            </li>)}
          </ul> : <p className="muted empty-line"><AlertOctagon size={16} aria-hidden="true" /> 알람 기록이 없어요.</p>}
        </div>
      </MetricPanel>
      <MetricPanel title="이벤트·명령·센서 이력">
        <div className="hmi-history-filter">
          <label>심각도 <select value={level} onChange={event => setLevel(event.target.value)}>
            <option value="all">전체</option>
            {Object.entries(severityNames).map(([key, label]) => <option key={key} value={key}>{label}</option>)}
          </select></label>
          <label>분류 <select value={scope} onChange={event => setScope(event.target.value)}>
            <option value="all">전체</option>
            {Object.entries(scopeNames).map(([key, label]) => <option key={key} value={key}>{label}</option>)}
          </select></label>
        </div>
        <div className="hmi-history-scroll scrollable" role="region" aria-label="이벤트 이력" tabIndex={0}>
          {events.length ? <ol className="hmi-event-list">
            {events.map(event => <li key={event.id}>
              <time dateTime={event.time}>{eventTime(event.time)}</time>
              <Flag kind={event.kind}>{severityNames[event.kind]}</Flag>
              <div><strong>{event.text}</strong><small>{scopeNames[event.scope]}{event.orderId ? ' · ' + event.orderId : ''}</small></div>
            </li>)}
          </ol> : <p className="muted empty-line">조건에 맞는 이벤트가 없어요.</p>}
        </div>
      </MetricPanel>
    </div>
  </main>
}

