// Process progress reported by the robot program (step1~step5 start/done/fail) instead of the clock.
// The relay (scripts/kitchen_order_relay.py) posts each report; mock/robot-steps.json maps team step names
// to the recipe steps shown in the kiosk and the Gantt chart.
import table from '../../mock/robot-steps.json'
import { activeOrders, closeAlarm, log, menus, openAlarm, type Order, type Snapshot, type Step } from './simulation'

// wait: the step code is waiting for the operator (grip failed / dropped), only logged
export type RobotEventKind = 'start' | 'done' | 'fail' | 'wait'
export interface RobotEvent {
  order: string
  step: string
  event: RobotEventKind
  reason?: string
}

export const robotSteps = table.steps as Record<string, string[]>

/** 로봇의 단계 이름을 화면에 표시할 레시피 단계 목록으로 변환한다. */
export function stepNames(step: string) {
  return robotSteps[step] ?? [step]
}

/** 주문번호와 공정 이름, 이벤트 종류를 검증하고 사유의 길이를 제한한다. */
export function parseRobotEvent(input: unknown): RobotEvent {
  const value = input as Partial<RobotEvent> | null
  // order '' = seen on the ROS graph without an order id: the active order, or a manual run (watchSteps in the bridge)
  if (!value || typeof value.order !== 'string' || typeof value.step !== 'string' || value.order.length > 32 ||
      value.step.length > 64 || !['start', 'done', 'fail', 'wait'].includes(String(value.event))) {
    throw new Error('로봇 보고 형식: {order, step, event: start|done|fail|wait}')
  }
  const reason = typeof value.reason === 'string' ? value.reason.slice(0, 200) : undefined
  return { order: value.order, step: value.step, event: value.event as RobotEventKind, reason }
}

/** 공정의 마지막 실행 구간과 단계 종료 시각을 기록한다. */
function finish(state: Snapshot, step: Step) {
  const span = step.spans.at(-1)
  if (span) span.end = Math.max(span.end, state.sec)
  step.end = state.sec
}

/** 로봇 보고를 주문에 연결한다. 시간 기반 주문은 보고를 기록하고 로봇 기반 주문은 진행 상태도 갱신한다. */
export function applyRobotEvent(state: Snapshot, event: RobotEvent) {
  const order = event.order ? state.orders.find(item => item.id === event.order) : activeOrders(state)[0]
    ?? (event.event === 'start' ? manualRun(state) : undefined)
  if (order && event.event === 'wait') {
    log(state, order.id + ' · ' + event.step + ' 대기 · ' + (event.reason ?? '작업자 확인 필요'), 'warn', 'process', order.id)
    return
  }
  if (order && !event.order && order.runnerReports) return  // the runner's own reports are exact; skip the guess
  if (order && event.order) order.runnerReports = true
  if (!order) {
    if (!event.order) {
      log(state, '로봇 보고(진행 중 주문 없음) · ' + event.step + ' ' + event.event + (event.reason ? ' · ' + event.reason : ''),
        event.event === 'wait' ? 'warn' : 'info', 'process')
      return
    }
    throw new Error(event.order + ' 주문이 없어요.')
  }
  const label = order.id + ' · ' + event.step + ' ' + { start: '시작', done: '완료', fail: '실패', wait: '대기' }[event.event]
    + (event.reason ? ' · ' + event.reason : '')
  if (state.progressSource !== 'robot' && !order.robot) {
    log(state, '로봇 보고(시간 모드라 진행에 반영 안 함) · ' + label, 'info', 'process', order.id)
    return
  }
  if (order.finished !== null || order.stoppedAt !== null) {
    log(state, '로봇 보고 무시(이미 끝난 주문) · ' + label, 'warn', 'process', order.id)
    return
  }
  const names = stepNames(event.step)
  for (const job of order.jobs) {
    const targets = job.steps.filter(step => names.includes(step.name))
    if (!targets.length) throw new Error(event.step + ' 은 공정 이름에 없어요 (mock/robot-steps.json 확인).')
    if (event.event === 'fail') continue
    const first = job.steps.indexOf(targets[0])
    // Earlier steps the robot never reported are closed now: the robot is already past them.
    for (const step of job.steps.slice(0, first)) if (step.end === null) finish(state, step)
    if (event.event === 'start') {
      const step = targets.find(item => item.end === null)
      if (step && !step.spans.length) step.spans.push({ start: state.sec, end: state.sec })
    } else {
      for (const step of targets) if (step.end === null) finish(state, step)
    }
  }
  if (event.event === 'fail') {
    order.stoppedAt = state.sec
    openAlarm(state, 'robot:' + order.id, label, 'error', order.id)
    return
  }
  log(state, label, event.event === 'done' ? 'done' : 'info', 'process', order.id)
  if (event.event === 'start' && state.operatingMode === 'auto') state.mode = 'running'
  /** 모든 작업의 마지막 단계까지 종료되면 주문을 완료하고 관련 로봇 알람을 해제한다. */
  finishOrder(state, order)
}

/** 주문 없이 시작된 수동 작업에 매출과 구별되는 M 번호를 부여해 간트 차트에 표시한다. */
function manualRun(state: Snapshot): Order {
  const id = 'M-' + String(state.nextManual = (state.nextManual ?? 0) + 1).padStart(3, '0')
  const order: Order = {
    id, jobs: [{ menu: 'tako', option: '오리지널', steps: menus.tako.recipe.map(step => ({ ...step, used: 0, spans: [], end: null })) }],
    lines: [], amount: 0, acceptedAt: new Date().toISOString(), created: state.sec, finished: null, stoppedAt: null,
    robot: true, manual: true,
  }
  state.orders.push(order)
  log(state, id + ' 수동 실행 감지 · 주문 없이 로봇 공정 시작 (로봇팀 직접 실행)', 'info', 'order', id)
  return order
}

function finishOrder(state: Snapshot, order: Order) {
  if (!order.jobs.every(job => job.steps.every(step => step.end !== null))) return
  order.finished = state.sec
  closeAlarm(state, 'robot:' + order.id)
  log(state, order.id + ' 조리 완료 · 픽업 대기', 'done', 'order', order.id)
}

/** 로봇이 시작을 보고한 단계의 경과 시간만 한 초 늘린다. 전체 공정 시계는 호출자가 갱신한다. */
export function robotTick(state: Snapshot) {
  for (const order of state.orders) {
    if (order.finished !== null || order.stoppedAt !== null) continue
    if (state.progressSource !== 'robot' && !order.robot) continue
    for (const job of order.jobs) {
      const step = job.steps.find(item => item.end === null && item.spans.length)
      if (!step) continue
      const span = step.spans.at(-1)!
      span.end = state.sec + 1
      step.used++
      if (step.used === step.duration * 3 + 30 && step.warnedAt === undefined) {
        step.warnedAt = state.sec
        log(state, order.id + ' · ' + step.name + ' 예상보다 오래 걸림 (로봇 완료 보고 대기)', 'warn', 'process', order.id)
      }
    }
  }
}
