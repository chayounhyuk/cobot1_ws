import { Check, Clock3, Menu, Square } from 'lucide-react'
import { useState } from 'react'
import { Link, useNavigate, useParams } from 'react-router-dom'
import { useKitchen } from '../adapter'
import { clock, menus, money, orderStatus, progress, project, statusLabels, type Order, type Snapshot } from '../domain/simulation'
import { ActionLink, CheckIcon, EmptyView, Flag, Heading, Progress } from '../ui'

function OrderSummary({ order, snapshot, online }: { order: Order; snapshot: Snapshot; online: boolean }) {
  const status = orderStatus(order)
  const complete = status === 'done'
  const cancelled = status === 'stop'
  const eta = online ? project(snapshot).orders.find(item => item.id === order.id)?.finished : null
  const pct = progress(order)
  const message = complete ? '픽업대로 와 주세요'
    : cancelled ? '주문이 중지되었어요. 직원에게 문의해 주세요.'
    : !online ? '최신 상태를 확인하는 중이에요'
    : snapshot.fault || snapshot.emergencyStop || snapshot.collision ? '조리가 지연되고 있어요'
    : snapshot.mode === 'paused' ? '조리가 일시정지되었어요'
    : status === 'queue' ? '조리를 기다리고 있어요'
    : '맛있게 조리하고 있어요'
  const Icon = complete ? Check : cancelled ? Square : Clock3

  return <section className="paper order-hero">
    <div className="order-id">
      <div><small>주문 번호</small><strong>{order.id}</strong></div>
      <Flag kind={complete ? 'done' : cancelled ? 'error' : 'warn'}>{statusLabels[status]}</Flag>
    </div>
    <div className="order-main">
      <span className="order-symbol"><Icon size={39} aria-hidden="true" /></span>
      <h2>{message}</h2><p>{order.lines.map(line => menus[line.menu].name + ' ×' + line.qty).join(' · ')}</p>
      <p>주문 금액 {money(order.amount)}</p>
      {(!online || snapshot.fault || snapshot.emergencyStop || snapshot.collision) && !complete && !cancelled &&
        <p role="status">주문번호를 보관해 주세요. 안내가 필요하면 직원에게 문의해 주세요.</p>}
    </div>
    <div className="order-progress">
      <div><strong>조리 진행률</strong><b>{pct}%</b></div><Progress value={pct} label="조리 진행률" />
    </div>
    <div className="remaining">
      <span><Clock3 size={18} aria-hidden="true" /> 예상 남은 시간</span>
      <strong>{complete ? '00:00' : clock(eta == null ? null : Math.max(0, eta - snapshot.sec))}</strong>
    </div>
  </section>
}

function OrderSteps({ order }: { order: Order }) {
  const cancelled = order.stoppedAt !== null

  return <section className="paper steps">
    <h2>조리 단계</h2>
    {order.jobs.map((job, jobIndex) => <div className="job-steps" key={jobIndex}>
      <h3>{menus[job.menu].name}{order.jobs.length > 1 && ' ' + (jobIndex + 1)} <small>{job.option}</small></h3>
      <ol>{job.steps.map((step, i) => {
        const finished = step.end !== null
        const active = !finished && step.used > 0 && !cancelled
        const label = finished ? '완료' : cancelled ? '중지' : active ? clock(step.duration - step.used) : '대기'
        return <li key={step.name} className={finished ? 'finished' : active ? 'current' : ''}>
          <span className="stepnum">{finished ? <CheckIcon size={14} /> : i + 1}</span><strong>{step.name}</strong><small>{label}</small>
        </li>
      })}</ol>
    </div>)}
  </section>
}

export function Orders() {
  const { snapshot, connection } = useKitchen()
  const { id } = useParams()
  const navigate = useNavigate()
  const [lookup, setLookup] = useState('')
  const lookupId = lookup.trim().toUpperCase()
  const order = id ? snapshot.orders.find(item => item.id === id) : undefined

  return <main className="customer-content order-content">
    <Heading title="주문 진행 현황" action={<ActionLink to="/kiosk" icon={Menu}>메뉴로 돌아가기</ActionLink>} />
    <form className="paper order-lookup" onSubmit={event => { event.preventDefault(); if (/^A-\d{3,}$/.test(lookupId)) navigate('/orders/' + lookupId) }}>
      <label htmlFor="order-lookup">주문번호 조회</label>
      <input id="order-lookup" placeholder="A-001" value={lookup} maxLength={24} onChange={event => setLookup(event.target.value)} />
      <button className="btn primary" type="submit" disabled={!/^A-\d{3,}$/.test(lookupId)}>조회</button>
    </form>
    {order ? <div className="order-grid"><OrderSummary order={order} snapshot={snapshot} online={connection.online} /><OrderSteps order={order} /></div>
      : id && !connection.online ? <p className="paper empty-view" role="status">{connection.error || '주문 정보를 불러오는 중이에요.'}</p>
      : <EmptyView title={id ? id + ' 주문을 찾을 수 없어요.' : '주문번호를 입력해 주세요.'}
        actions={<ActionLink to="/kiosk" icon={Menu} variant="primary">메뉴 주문</ActionLink>}>
        접수 화면에 표시된 주문번호로 조리 진행 상황을 확인할 수 있어요.
      </EmptyView>}
  </main>
}

