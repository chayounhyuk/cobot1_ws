import demo from '../../mock/demo.json'
import type { ManualArm } from './manualArm'
import { robotTick } from './robotProgress'

export type MenuId = keyof typeof demo.menus
export type Speed = 1 | 2 | 4
export type Mode = 'idle' | 'running' | 'paused'
export type Fault = 'offline' | 'error'
export type LogKind = 'info' | 'warn' | 'error' | 'done'
export type EventScope = 'order' | 'process' | 'command' | 'sensor' | 'system'
export type OrderStatus = 'queue' | 'cook' | 'done' | 'stop'

interface RecipeStep {
  name: string
  duration: number
  type: 'arm' | 'heat'
  grace?: number
}

interface Menu {
  name: string
  jp: string
  price: number
  detail: string
  options: string[]
  recipe: RecipeStep[]
}

export const menus = demo.menus as Record<MenuId, Menu>
export const MAX_ORDER_ITEMS = 4  // takoyaki balls per order: one pan batch (2026-12-16 per-ball pricing)

export const statusLabels: Record<OrderStatus, string> = {
  queue: '대기',
  cook: '조리 중',
  done: '완료',
  stop: '중지',
}

export interface OrderLine {
  menu: MenuId
  option: string
  qty: number
}

interface Interval {
  start: number
  end: number
}

export interface Step extends RecipeStep {
  used: number
  spans: Interval[]
  end: number | null
  warnedAt?: number
  overdueAt?: number
}

interface Job {
  menu: MenuId
  option: string
  steps: Step[]
  balls?: number  // takoyaki balls cooked together in this job; older orders have none (one portion each)
}

export interface Order {
  id: string
  requestKey?: string
  jobs: Job[]
  lines: OrderLine[]
  amount: number
  acceptedAt: string
  created: number
  finished: number | null
  stoppedAt: number | null
  robot?: boolean   // steps move only on robot reports, whatever the server's progress mode
  manual?: boolean  // a run the robot team started without a kiosk order (seen on the ROS graph)
  runnerReports?: boolean  // the order runner reports this order by id: graph sightings (order '') are not needed
}

export interface Event {
  id: number
  at: number
  time: string
  kind: LogKind
  scope: EventScope
  orderId?: string
  text: string
}

export interface Alarm {
  id: number
  key: string
  level: 'info' | 'warn' | 'error'
  text: string
  orderId?: string
  openedAt: string
  acknowledgedAt: string | null
  clearedAt: string | null
}

export interface Snapshot {
  revision: number
  sec: number
  speed: Speed
  mode: Mode
  fault: Fault | null
  nextOrder: number
  nextEvent: number
  orders: Order[]
  logs: Event[]
  alarms: Alarm[]
  operatingMode: 'auto' | 'manual'
  emergencyStop: boolean
  collision: boolean
  motionSpeed: number
  speedLimited: boolean
  manualArm?: ManualArm
  progressSource?: 'time' | 'robot'  // robot: steps start/end only on robot reports (robotProgress.ts)
  nextManual?: number
}

/** 새 주문 저장소와 첫 서버 응답 전 화면에 사용할 초기 상태를 만든다. */
export function initialSnapshot(): Snapshot {
  return {
    revision: 0,
    sec: 0,
    speed: demo.defaultSpeed as Speed,
    mode: 'idle',
    fault: null,
    nextOrder: 1,
    nextEvent: 1,
    orders: [],
    logs: [{ id: 0, at: 0, time: new Date().toISOString(), kind: 'info', scope: 'system', text: '시뮬레이터 준비 완료' }],
    alarms: [],
    operatingMode: 'auto',
    emergencyStop: false,
    collision: false,
    motionSpeed: 70,
    speedLimited: false,
  }
}

/** 공정 경과 시간과 실제 발생 시각을 기록하고 최신 이벤트를 목록 앞에 추가한다. */
export function log(state: Snapshot, text: string, kind: LogKind = 'info', scope: EventScope = 'system', orderId?: string) {
  const event = { id: state.nextEvent++, at: state.sec, time: new Date().toISOString(), kind, scope, orderId, text }
  state.logs.unshift(event)
  return event
}

/** 같은 키의 미해제 알람이 있을 때 중복 등록을 막는다. */
export function openAlarm(state: Snapshot, key: string, text: string, level: Alarm['level'], orderId?: string) {
  if (state.alarms.some(alarm => alarm.key === key && !alarm.clearedAt)) return
  const event = log(state, text, level, 'system', orderId)
  state.alarms.unshift({
    id: event.id, key, text, level, orderId, openedAt: event.time, acknowledgedAt: null, clearedAt: null,
  })
}

/** 해당 알람에 해제 시각을 남겨 처리 이력을 보존한다. */
export function closeAlarm(state: Snapshot, key: string) {
  const alarm = state.alarms.find(item => item.key === key && !item.clearedAt)
  if (!alarm) return
  alarm.clearedAt = log(state, '해제 · ' + alarm.text, 'done', 'system', alarm.orderId).time
}

/** 비상정지, 충돌 또는 장애로 모의 동작을 진행할 수 없는지 검사한다. */
export function motionBlocked(state: Snapshot) {
  return state.emergencyStop || state.collision || state.fault !== null
}

/** 검증된 주문에 번호를 부여하고 레시피를 바탕으로 조리 작업을 생성한다. */
export function submit(state: Snapshot, lines: OrderLine[], requestKey: string): Order {
  const wasEmpty = !activeOrders(state).length
  const id = 'A-' + String(state.nextOrder++).padStart(3, '0')
  // Sold per ball: one line of N balls is one pan batch, so one run of the recipe, not N runs.
  const jobs = lines.map(({ menu, option, qty }) => ({
    menu,
    option,
    balls: qty,
    steps: menus[menu].recipe.map(step => ({ ...step, used: 0, spans: [], end: null })),
  }))

  const order = {
    id,
    requestKey,
    jobs,
    lines: structuredClone(lines),
    amount: lines.reduce((sum, line) => sum + line.qty * menus[line.menu].price, 0),
    acceptedAt: new Date().toISOString(),
    created: state.sec,
    finished: null,
    stoppedAt: null,
  }

  state.orders.push(order)
  if ((wasEmpty || state.mode === 'idle') && state.operatingMode === 'auto' && !motionBlocked(state)) state.mode = 'running'
  log(state, id + ' 주문 접수 · ' + lines.map(line => menus[line.menu].name + ' ' + line.qty + '알').join(', '), 'info', 'order', id)
  return order
}

/** 간트 차트에서 한 주문의 여러 작업을 구별할 수 있도록 작업 순서를 덧붙인다. */
export function jobLabel(order: Order, index: number) {
  const count = order.jobs.length
  const portion = count > 1 ? ' ' + (index + 1) + '/' + count : ''
  return order.id + ' · ' + menus[order.jobs[index].menu].name + portion
}

/** 중지와 완료를 우선 확인하고 첫 단계의 실행 기록으로 조리 중과 대기를 구분한다. */
export function orderStatus(order: Order): OrderStatus {
  if (order.stoppedAt !== null) return 'stop'
  if (order.finished !== null) return 'done'
  // A step closed by a later robot report has no time used but is still past: the order is cooking.
  return order.jobs.some(job => job.steps[0].used > 0 || job.steps[0].end !== null || job.steps[0].spans.length) ? 'cook' : 'queue'
}

/** 조리가 완료되거나 중지된 주문을 제외한다. */
export function activeOrders(state: Snapshot) {
  return state.orders.filter(order => order.finished === null && order.stoppedAt === null)
}

/** 작업별로 첫 미완료 단계와 이전 단계 종료 후 허용된 시작 기한을 계산한다. */
export function currentSteps(state: Snapshot) {
  return activeOrders(state).flatMap(order =>
    order.jobs.flatMap(job => {
      const index = job.steps.findIndex(step => step.end === null)
      if (index === -1) return []

      const step = job.steps[index]
      const previousEnd = job.steps[index - 1]?.end
      const due = step.grace !== undefined && previousEnd != null ? previousEnd + step.grace : null
      return [{ order, job, step, due }]
    }),
  )
}

/** 로봇팔을 사용하는 단계 중 이미 진행 중인 작업을 찾는다. */
export function robotTask(state: Snapshot) {
  return currentSteps(state).find(({ step }) => step.type === 'arm' && step.used > 0)
}

/** 시작 기한이 5초 이내로 남았거나 이미 지난 미시작 단계를 찾는다. */
export function risks(state: Snapshot) {
  return currentSteps(state).filter(({ step, due }) => due !== null && !step.used && due - state.sec <= 5)
}

/** 공정 시간을 한 초 진행한다. 로봇 보고 모드에서는 단계 전환을 로봇 이벤트에 맡긴다. */
export function tick(state: Snapshot, forecast = false) {
  if (state.mode !== 'running' || state.emergencyStop || state.collision || state.operatingMode !== 'auto') return
  if (state.progressSource === 'robot') {
    robotTick(state)
    state.sec++
    return
  }
  robotTick(state)  // orders flagged robot (manual runs) move on reports even in time mode

  const work = currentSteps(state).filter(({ order }) => !order.robot)
  const armTasks = work.filter(({ step }) => step.type === 'arm')
  const activeArm = armTasks.find(({ step }) => step.used > 0)
  const nextArm = state.fault
    ? undefined
    : activeArm ?? armTasks.sort((a, b) =>
      (a.due ?? Number.MAX_SAFE_INTEGER) - (b.due ?? Number.MAX_SAFE_INTEGER) ||
      Number(b.job.steps[0].used > 0) - Number(a.job.steps[0].used > 0) ||
      a.order.created - b.order.created,
    )[0]

  const active = work.filter(({ step }) => step.type === 'heat')
  if (nextArm) active.push(nextArm)

  for (const { order, job, step } of active) {
    if (!step.used && !forecast) {
      closeAlarm(state, delayKey(order, job, step))
      log(state, order.id + ' · ' + step.name + ' 시작', 'info', 'process', order.id)
    }

    const span = step.spans.at(-1)
    if (span?.end === state.sec) span.end = state.sec + 1
    else step.spans.push({ start: state.sec, end: state.sec + 1 })

    step.used++
    if (step.used >= step.duration) step.end = state.sec + 1
  }

  state.sec++
  if (!forecast) {
    for (const { order, step } of active) {
      if (step.end === state.sec) log(state, order.id + ' · ' + step.name + ' 완료', 'done', 'process', order.id)
    }
  }
  for (const order of activeOrders(state)) {
    if (order.jobs.every(job => job.steps.every(step => step.end !== null))) {
      order.finished = state.sec
      if (!forecast) log(state, order.id + ' 조리 완료 · 픽업 대기', 'done', 'order', order.id)
    }
  }
  if (!activeOrders(state).length) state.mode = 'idle'

  if (!forecast) {
    for (const { order, job, step, due } of risks(state)) {
      if (step.warnedAt === undefined) {
        step.warnedAt = state.sec
        log(state, order.id + ' · ' + step.name + ' 작업 지연 위험', 'warn', 'process', order.id)
      }
      if (due !== null && state.sec > due && step.overdueAt === undefined) {
        step.overdueAt = state.sec
        openAlarm(state, delayKey(order, job, step), order.id + ' · ' + step.name + ' 허용 대기시간 초과', 'error', order.id)
      }
    }
  }
}

/** 같은 주문 안에서도 작업과 단계별로 지연 알람을 구별한다. */
function delayKey(order: Order, job: Job, step: Step) {
  return 'delay:' + order.id + ':' + order.jobs.indexOf(job) + ':' + step.name
}

/** 현재 상태의 복사본에 레시피 시간을 적용해 간트 차트와 남은 시간을 예측한다. */
export function project(state: Snapshot, seconds = 180) {
  if (motionBlocked(state) || state.mode !== 'running' || !activeOrders(state).length) return state
  const future = structuredClone(state)
  future.progressSource = 'time'  // forecast the rest with recipe durations, also in robot mode
  for (let count = 0; count < seconds && activeOrders(future).length; count++) tick(future, true)
  return future
}

/** 전체 단계의 소요 시간으로 진행률을 계산하되 완료가 확인되기 전에는 99%로 제한한다. */
export function progress(order: Order) {
  const steps = order.jobs.flatMap(job => job.steps)
  const elapsed = steps.reduce((sum, step) => sum + step.used, 0)
  const duration = steps.reduce((sum, step) => sum + step.duration, 0)
  return order.finished !== null ? 100 : Math.min(99, Math.round(100 * elapsed / duration))
}

/** 키오스크의 단가와 합계에 천 단위 구분 기호와 원 단위를 붙인다. */
export function money(amount: number) {
  return new Intl.NumberFormat('ko-KR').format(amount) + '원'
}

/** 장애와 정지 상태를 우선 반영해 운영자 화면의 상태 문구를 결정한다. */
export function robotStatus(state: Snapshot) {
  if (state.emergencyStop) return '모의 비상정지'
  if (state.collision) return '가상 충돌 감지'
  if (state.fault === 'offline') return '통신 끊김'
  if (state.fault === 'error') return '로봇 오류'
  if (state.operatingMode === 'manual') return '수동 대기'
  if (state.mode === 'paused') return '일시정지'
  return robotTask(state) ? '로봇 동작 중' : '로봇 대기'
}

