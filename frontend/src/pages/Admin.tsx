import { Activity, Check, Clock3, RotateCcw, Ticket, TriangleAlert, Wifi, Wrench, type LucideIcon } from 'lucide-react'
import { useState } from 'react'
import { Link, useOutletContext } from 'react-router-dom'
import { useKitchen } from '../adapter'
import {
  clock, currentSteps, jobLabel, menus, orderStatus, progress, project, risks, robotStatus,
  robotTask, statusLabels, type Snapshot, type Speed, type Step,
} from '../domain/simulation'
import { type RealReading, Button, Events, Flag, Heading, Progress, StatusFlag } from '../ui'
import { telemetry } from '../domain/controls'
import { AlarmSummary, ModeStatus } from './Operations'

function Stat({ label, value, detail, icon: Icon, color }: {
  label: string
  value: number | string
  detail: string
  icon: LucideIcon
  color: 'blue' | 'amber' | 'green'
}) {
  return <article className="tile">
    <div><span className={'tile-icon ' + color}><Icon size={20} aria-hidden="true" /></span><h2>{label}</h2></div>
    <strong>{value}</strong><p>{detail}</p>
  </article>
}

function OrderQueue({ snapshot }: { snapshot: Snapshot }) {
  return <section className="paper queue">
    <div className="panel-title"><h2>주문 대기열</h2></div>
    {snapshot.orders.length ? <div className="scrollable" role="region" aria-label="주문 대기열 표" tabIndex={0}>
      <table>
        <thead><tr><th>주문번호</th><th>메뉴</th><th>상태</th><th>진행률</th></tr></thead>
        <tbody>{[...snapshot.orders].reverse().map(order => {
          const status = orderStatus(order)
          const value = progress(order)
          return <tr key={order.id}>
            <td><Link className="text-button" to={'/admin/history?order=' + order.id}>{order.id}</Link></td>
            <td>{order.lines.map(line => menus[line.menu].name + ' ×' + line.qty).join(' · ')}</td>
            <td><Flag kind={status === 'done' ? 'done' : status === 'stop' ? 'error' : 'info'}>{statusLabels[status]}</Flag></td>
            <td><div className="cell-progress"><Progress value={value} label={order.id + ' 조리 진행률'} /><span>{value}%</span></div></td>
          </tr>
        })}</tbody>
      </table>
    </div> : <p className="muted empty-line">키오스크에서 접수한 주문이 여기에 표시됩니다.</p>}
  </section>
}

export function Dashboard() {
  const { snapshot, adapter } = useKitchen()
  const reading = useOutletContext<RealReading>()
  const real = !!adapter.realRobotStop
  const values = reading?.ready && !reading.disconnected ? reading.telemetry?.values : undefined
  const equipment = values && reading?.equipment
  const state = values?.state
  const mode = state != null && [3,5,6,9,10,15].includes(state) ? 'ERROR'
    : state == null || ![0,1,2,4,7,8].includes(state) || values?.mode == null ? '미확인'
    : values.mode === 0 ? 'MANUAL' : values.mode !== 1 ? '미확인' : state === 1 ? 'IDLE' : 'AUTO'
  const velocity = values?.velocity?.length === 6 ? values.velocity : undefined
  const sensor = telemetry(snapshot)
  const linear = real ? velocity ? Math.hypot(...velocity.slice(0,3)).toFixed(1) : '—' : sensor.linear
  const angular = real ? velocity ? Math.hypot(...velocity.slice(3)).toFixed(1) : '—' : sensor.angular
  const task = robotTask(snapshot)
  const taskLabel = task ? task.order.id + ' · ' + task.step.name : '현재 배정된 로봇팔 작업이 없습니다.'
  const statuses = snapshot.orders.map(orderStatus)

  return <main className="admin-content">
    <Heading title="통합 관제" subtitle={real ? 'M0609 실기 상태 · 주문과 간트차트는 모의 공정' : '두산 M0609 · 모의 주문 및 장비 상태'} />
    <AlarmSummary snapshot={snapshot} />
    <section className="stat-grid" aria-label="주문 현황">
      <Stat label="대기 주문" value={statuses.filter(s => s === 'queue').length} detail="접수 후 조리 대기" icon={Ticket} color="blue" />
      <Stat label="조리 중" value={statuses.filter(s => s === 'cook').length} detail="현재 진행 중인 주문" icon={Activity} color="amber" />
      <Stat label="조리 완료" value={statuses.filter(s => s === 'done').length} detail="픽업 가능한 주문" icon={Check} color="green" />
      <Stat label="가상 로봇" value={robotStatus(snapshot)} detail={task ? taskLabel : 'M0609 · 1대'} icon={Wrench} color="blue" />
    </section>
    <div className="dashboard-grid">
      <div>
        <section className="paper device">
          <div className="panel-title">
            <h2>M0609 {real ? '실기' : '모의'} 상태</h2>
            {real ? <Flag kind={mode === 'ERROR' ? 'error' : 'info'}>{mode}</Flag> : <ModeStatus snapshot={snapshot} />}
          </div>
          <p>LINEAR {linear} mm/s　·　ANGULAR {angular} °/s</p>
          {real && <p>실기 HMI 이동　{equipment?.task
            ? equipment.task + ' · 관절각 기준 ' + equipment.progress + '%' + (equipment.paused ? ' · 일시정지 승인' : '')
            : equipment?.token ? '기록 없음' : '미확인'}</p>}
          <p>모의 작업　{taskLabel}</p>
        </section>
        <OrderQueue snapshot={snapshot} />
      </div>
      <section className="paper log"><div className="panel-title"><h2>최근 이벤트</h2><small>데모 경과 시간</small></div><Events snapshot={snapshot} /></section>
    </div>
    <Schedule />
  </main>
}

const windowSeconds = 90
const gridSeconds = 15

function TimelineStep({ step, forecast, now, start }: { step: Step; forecast: Step; now: number; start: number }) {
  const spans = [
    ...step.spans.map(span => ({ ...span, planned: false })),
    ...forecast.spans.filter(span => span.end > now).map(span => ({ start: Math.max(span.start, now), end: span.end, planned: true })),
  ]

  return <>{spans.map(span => {
    const visibleStart = Math.max(span.start, start)
    const visibleEnd = Math.min(span.end, start + windowSeconds)
    if (visibleStart >= visibleEnd) return null

    const width = (visibleEnd - visibleStart) * 100 / windowSeconds
    const left = (visibleStart - start) * 100 / windowSeconds
    const title = step.name + ' · ' + clock(span.start) + '–' + clock(span.end) + (span.planned ? ' · 예정' : '')
    return <span key={span.start + ':' + span.planned} className={'gantt ' + step.type + (span.planned ? ' plan' : '')}
      style={{ left: left + '%', width: width + '%' }} title={title} aria-label={title}
      data-start={span.start} data-end={span.end}>
      {width >= 6 ? step.name : ''}
    </span>
  })}</>
}

function Timeline({ snapshot }: { snapshot: Snapshot }) {
  if (!snapshot.orders.length) return <p className="empty-line muted">키오스크에서 주문하면 로봇 동작과 조리 대기를 시간대별로 표시합니다.</p>

  const start = Math.max(0, Math.floor(snapshot.sec / gridSeconds) * gridSeconds - 45)
  const future = project(snapshot, windowSeconds)
  const rows = snapshot.orders.filter(order => (order.finished ?? order.stoppedAt ?? Infinity) >= start)
  const now = (snapshot.sec - start) * 100 / windowSeconds

  return <div className="scrollable" role="region" aria-label="작업 간트차트 타임라인" tabIndex={0}><div className="timeline">
    <div className="timeline-row">
      <div className="axis-name">주문 / 조리 순번</div>
      <div className="ticks">{Array.from({ length: windowSeconds / gridSeconds + 1 }, (_, i) => (
        <span key={i} style={{ left: (i * gridSeconds * 100 / windowSeconds) + '%' }}>{clock(start + i * gridSeconds)}</span>
      ))}</div>
    </div>
    {rows.map(order => {
      const forecast = future.orders.find(item => item.id === order.id) ?? order
      return order.jobs.map((job, i) => (
        <div className="timeline-row" key={order.id + ':' + i}>
          <div className="row-name">
            <strong>{jobLabel(order, i)}</strong>
            <small>{job.option}{order.stoppedAt !== null && ' · 중지'}</small>
          </div>
          <div className="track"><div className="now" style={{ left: now + '%' }} aria-hidden="true" />
            {job.steps.map((step, j) => <TimelineStep key={step.name} step={step} forecast={forecast.jobs[i].steps[j]} now={snapshot.sec} start={start} />)}
          </div>
        </div>
      ))
    })}
  </div></div>
}

function Schedule() {
  const { snapshot } = useKitchen()
  const task = robotTask(snapshot)
  const heat = currentSteps(snapshot).filter(({ step }) => step.type === 'heat' && step.used > 0)
  const warnings = risks(snapshot)

  return <>
    <section className="paper device">
      <div className="panel-title">
        <div><h2>{task ? task.order.id + ' · ' + task.step.name : '로봇팔 대기'}</h2>
          <p>{heat.length ? heat.map(({ order, step }) => order.id + ' ' + step.name + ' ' + clock(step.duration - step.used)).join(' · ') : '진행 중인 가열 작업 없음'}</p></div>
        <StatusFlag snapshot={snapshot} />
      </div>
      <div className="split">
        <div className="clock-demo"><Clock3 size={18} aria-hidden="true" /><strong>{clock(snapshot.sec)}</strong><span>데모 경과 · {snapshot.speed}×</span></div>
      </div>
    </section>
    {warnings.length > 0 && <section className="warning" role="status">
      <TriangleAlert size={20} aria-hidden="true" /><div><strong>조리시간 초과 위험</strong>
        {warnings.map(({ order, step, due }, i) => <p key={order.id + ':' + i}>
          {order.id} · {step.name} · {due !== null && due < snapshot.sec ? '허용 시간 초과' : clock((due ?? snapshot.sec) - snapshot.sec) + ' 이내 작업 필요'}
        </p>)}
      </div>
    </section>}
    <section className="paper schedule-board">
      <div className="panel-title"><h2>작업 간트차트</h2><div className="legend">
        <span><i className="arm-dot" />로봇 동작</span><span><i className="heat-dot" />가열</span><span><i className="plan-dot" />작업 예정</span>
      </div></div>
      <Timeline snapshot={snapshot} />
    </section>
  </>
}

const speeds: Speed[] = [1, 2, 4]

export function Settings() {
  const { adapter, snapshot, connection } = useKitchen()
  const [confirmReset, setConfirmReset] = useState(false)

  return <main className="admin-content">
    <Heading title="시스템 설정 및 오류 관리" subtitle="가상 오류와 통신 장애를 주입하고 관제 화면의 상태를 확인합니다." />
    <div className="settings-grid">
      <div className="settings-controls">
        <section className="paper setting">
          <div className="panel-title"><h2>가상 장애 테스트</h2><StatusFlag snapshot={snapshot} /></div>
          <p>장애가 발생하면 로봇팔 작업이 멈추며 굽기 타이머는 계속 진행합니다.</p>
          <div className="actions">
            <Button variant="danger" icon={TriangleAlert} disabled={snapshot.fault === 'error'} onClick={() => adapter.command({ type: 'fault', fault: 'error' })}>로봇 오류 발생</Button>
            <Button icon={Wifi} disabled={snapshot.fault === 'offline'} onClick={() => adapter.command({ type: 'fault', fault: 'offline' })}>통신 끊기</Button>
            <Button icon={Check} disabled={!snapshot.fault} onClick={() => adapter.command({ type: 'fault', fault: null })}>장애 복구</Button>
          </div>
        </section>
        <section className="paper setting">
          <div className="panel-title"><h2>가상 안전 입력</h2></div>
          <p>비상정지는 상단에서 모의 실행하고 여기서 해제해요. 해제 후 작업은 직접 재개해야 해요.</p>
          <div className="actions">
            <Button disabled={!snapshot.emergencyStop || !connection.online} onClick={() => adapter.command({ type: 'emergency', enabled: false })}>모의 비상정지 해제</Button>
            <Button variant={snapshot.collision ? 'danger' : 'outline'} aria-pressed={snapshot.collision} disabled={!connection.online} onClick={() => adapter.command({ type: 'collision', enabled: !snapshot.collision })}>가상 충돌 {snapshot.collision ? '해제' : '발생'}</Button>
            <Button aria-pressed={snapshot.speedLimited} disabled={!connection.online} onClick={() => adapter.command({ type: 'limit', enabled: !snapshot.speedLimited })}>모의 속도 제한 {snapshot.speedLimited ? '해제' : '적용'}</Button>
          </div>
        </section>
        <section className="paper setting">
          <div className="panel-title"><h2>시뮬레이션 제어</h2></div>
          <p>모의 시간 배속을 조정합니다. 일시정지와 재개는 장비 제어에서 할 수 있습니다.</p>
          <div className="chips">
            {speeds.map(speed => <Button key={speed} variant={speed === snapshot.speed ? 'chip chosen' : 'chip'} aria-pressed={speed === snapshot.speed} onClick={() => adapter.command({ type: 'speed', speed })}>{speed}×</Button>)}
          </div>
        </section>
        <section className="paper setting">
          <div className="panel-title"><h2>데모 초기화</h2></div>
          <p>저장된 데모 주문·알람·이력과 타이머를 초기화합니다.</p>
          {confirmReset ? <div className="actions">
            <Button variant="danger" icon={RotateCcw} onClick={() => { adapter.command({ type: 'reset' }); setConfirmReset(false) }}>초기화 확인</Button>
            <Button onClick={() => setConfirmReset(false)}>취소</Button>
          </div> : <Button icon={RotateCcw} onClick={() => setConfirmReset(true)}>데모 초기화</Button>}
        </section>
      </div>
      <section className="paper log"><div className="panel-title"><h2>시스템 이벤트</h2><small>최근 12건</small></div><Events snapshot={snapshot} limit={12} /></section>
    </div>
  </main>
}

