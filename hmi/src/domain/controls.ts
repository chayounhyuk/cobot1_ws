import {
  activeOrders, closeAlarm, initialSnapshot, log, MAX_ORDER_ITEMS, menus, motionBlocked, openAlarm, robotTask, stop, submit, tick,
  type Fault, type OrderLine, type Snapshot, type Speed,
} from './simulation'
import { applyArm, currentArmRates, freezeArm, rescaleArm, settleArm, type ManualCommand } from './manualArm'
import { motionRates } from './m0609'

export type Command =
  | { type: 'start' | 'pause' | 'resume' | 'stop' | 'reset' | 'sample' }
  | { type: 'speed'; speed: Speed }
  | { type: 'fault'; fault: Fault | null }
  | { type: 'emergency' | 'collision' | 'limit'; enabled: boolean }
  | { type: 'operating-mode'; mode: Snapshot['operatingMode'] }
  | { type: 'motion-speed'; percent: number }
  | ManualCommand
  | { type: 'ack'; id: number }
  | { type: 'stop-note'; key: string }  // real EMERGENCY STOP pressed in the PyQt HMI: an INFO alarm (2026-12-17)

export function acceptOrder(state: Snapshot, lines: OrderLine[], requestKey: string) {
  if (!Array.isArray(lines) || !lines.length || typeof requestKey !== 'string' || requestKey.length > 128 || !requestKey ||
      !lines.every(line => line && Object.hasOwn(menus, line.menu) && menus[line.menu].options.includes(line.option) &&
        Number.isInteger(line.qty) && line.qty > 0) || lines.reduce((sum, line) => sum + line.qty, 0) > MAX_ORDER_ITEMS) {
    throw new Error('메뉴와 수량을 확인해 주세요.')
  }

  const existing = state.orders.find(order => order.requestKey === requestKey)
  if (existing) {
    const match = existing.lines.length === lines.length && existing.lines.every((line, i) =>
      line.menu === lines[i].menu && line.qty === lines[i].qty && line.option === lines[i].option,
    )
    if (!match) throw new Error('같은 요청 번호에 다른 주문 내역이 들어왔어요.')
    return existing
  }
  return submit(state, lines, requestKey)
}

export function canJog(state: Snapshot) {
  return state.operatingMode === 'manual' && !motionBlocked(state) &&
    !activeOrders(state).some(order => order.jobs.some(job => job.steps.some(step => step.used > 0)))
}

export function advance(state: Snapshot) {
  const arm = settleArm(state.manualArm, Date.now())
  if (arm !== state.manualArm) {
    const next = { ...state, manualArm: arm, logs: [...state.logs] }
    log(next, state.manualArm?.motion?.jog ? '모의 조그 종료 · 입력 대기' : '모의 수동 이동 완료', 'done', 'command')
    return next
  }
  if (state.mode !== 'running' || state.operatingMode !== 'auto' || state.emergencyStop || state.collision || !activeOrders(state).length) return state
  const next = structuredClone(state)
  // robot reports run in real seconds
  const ticks = next.progressSource === 'robot' || activeOrders(next).some(order => order.robot) ? 1 : next.speed
  for (let i = 0; i < ticks && activeOrders(next).length; i++) tick(next)
  return next
}

export function telemetry(state: Snapshot) {
  const moving = state.mode === 'running' && !motionBlocked(state) && !!robotTask(state)
  const arm = currentArmRates(state.manualArm, Date.now())
  const rates = arm ? motionRates(arm.previous, arm.current, arm.seconds) : null
  const speed = state.speedLimited ? Math.min(state.motionSpeed, 50) : state.motionSpeed
  const link = state.fault !== 'offline'
  const force = state.collision ? 32 : moving ? 4 + (state.sec % 8) * 0.6 : 0
  const distance = state.collision ? 0 : moving ? 130 - (state.sec % 11) * 4 : 140
  return {
    link,
    latency: link ? 12 + state.sec % 9 : null,
    loss: link ? 0 : 100,
    force,
    distance,
    speed,
    linear: Math.round(rates?.linear ?? (moving ? speed * 1.4 : 0)),
    angular: Math.round(rates?.angular ?? (moving ? speed * 0.35 : 0)),
  }
}

export function applyCommand(previous: Snapshot, command: Command): Snapshot {
  if (!command || typeof command !== 'object') throw new Error('명령 형식을 확인해 주세요.')
  if (command.type === 'reset') return initialSnapshot()

  const state = structuredClone(previous)
  const now = Date.now()
  const task = robotTask(state)
  const affected = task?.order.id ?? activeOrders(state)[0]?.id
  const record = (text: string) => log(state, text, 'info', 'command', affected)
  const pauseForSafety = () => {
    if (state.mode === 'running' && activeOrders(state).length) state.mode = 'paused'
  }

  switch (command.type) {
    case 'start':
    case 'resume':
      if (motionBlocked(state) || state.operatingMode !== 'auto' || !activeOrders(state).length) throw new Error('자동 운전 모드, 안전 상태와 대기 주문을 확인해 주세요.')
      state.mode = 'running'
      record(command.type === 'resume' ? '작업 재개 적용' : '자동 작업 시작 적용')
      break
    case 'pause':
      if (state.mode !== 'running' || !activeOrders(state).length) throw new Error('실행 중인 작업이 없어요.')
      state.mode = 'paused'
      record('작업 일시정지 적용')
      break
    case 'stop':
      if (!activeOrders(state).length) throw new Error('중지할 작업이 없어요.')
      record('작업 중지 요청 수락')
      state.manualArm = freezeArm(state.manualArm, now)
      stop(state)
      break
    case 'speed':
      if (![1, 2, 4].includes(command.speed)) throw new Error('지원하는 데모 배속을 선택해 주세요.')
      state.speed = command.speed
      record('데모 배속 ' + command.speed + '× 적용')
      break
    case 'fault': {
      if (command.fault !== 'offline' && command.fault !== 'error' && command.fault !== null) throw new Error('모의 장애 종류를 확인해 주세요.')
      if (state.fault === command.fault) return previous
      if (state.fault) closeAlarm(state, state.fault)
      state.fault = command.fault
      if (command.fault) state.manualArm = freezeArm(state.manualArm, now)
      record(command.fault ? '가상 장애 주입' : '가상 장비 상태 복구')
      if (command.fault) openAlarm(state, command.fault, command.fault === 'offline' ? '가상 통신 장애 발생' : '가상 로봇 오류 발생', 'error', affected)
      break
    }
    case 'emergency':
    case 'collision': {
      if (typeof command.enabled !== 'boolean') throw new Error('안전 신호 값을 확인해 주세요.')
      if (command.type === 'emergency') state.emergencyStop = command.enabled
      else state.collision = command.enabled
      const label = command.type === 'emergency' ? '모의 비상정지' : '가상 충돌 감지'
      record(label + (command.enabled ? ' 적용' : ' 해제'))
      if (command.enabled) {
        state.manualArm = freezeArm(state.manualArm, now)
        pauseForSafety()
        openAlarm(state, command.type, label, 'error', affected)
      } else closeAlarm(state, command.type)
      break
    }
    case 'limit':
      if (typeof command.enabled !== 'boolean') throw new Error('속도 제한 설정값을 확인해 주세요.')
      state.speedLimited = command.enabled
      state.manualArm = rescaleArm(state.manualArm, now, telemetry(state).speed)
      record(command.enabled ? '모의 속도 제한 50% 적용' : '모의 속도 제한 해제')
      if (command.enabled) openAlarm(state, 'limit', '모의 속도 제한 활성', 'warn', affected)
      else closeAlarm(state, 'limit')
      break
    case 'operating-mode':
      if (command.mode !== 'auto' && command.mode !== 'manual') throw new Error('운전 모드를 확인해 주세요.')
      if (command.mode === 'manual' && activeOrders(state).some(order => order.jobs.some(job => job.steps.some(step => step.used > 0)))) {
        throw new Error('공정이 진행된 주문이 남아 있어요. 작업을 완료하거나 중지한 뒤 수동 모드로 전환해 주세요.')
      }
      if (state.operatingMode === command.mode) return previous
      if (command.mode === 'manual') pauseForSafety()
      else state.manualArm = freezeArm(state.manualArm, now)
      state.operatingMode = command.mode
      record(command.mode === 'auto' ? '자동 모드 선택' : '모의 수동 모드 선택')
      break
    case 'motion-speed':
      if (!Number.isInteger(command.percent) || command.percent < 10 || command.percent > 100) throw new Error('속도 설정은 10~100% 범위예요.')
      if (state.motionSpeed === command.percent) return previous
      state.motionSpeed = command.percent
      state.manualArm = rescaleArm(state.manualArm, now, telemetry(state).speed)
      record('모의 로봇 속도 ' + command.percent + '% 설정')
      break
    case 'arm-jog':
    case 'arm-keep':
    case 'arm-release':
    case 'arm-stop':
    case 'arm-home':
    case 'arm-move':
    case 'arm-joints': {
      const result = applyArm(state.manualArm, command, now, telemetry(state).speed, canJog(state))
      if (result.arm === state.manualArm) return previous
      state.manualArm = result.arm
      if (result.message) record(result.message)
      break
    }
    case 'stop-note': {
      if (typeof command.key !== 'string' || !/^[0-9a-f-]{8,36}$/.test(command.key)) throw new Error('정지 요청 번호를 확인해 주세요.')
      openAlarm(state, 'estop:' + command.key, 'EMERGENCY STOP · 비상정지 버튼 눌림 · ' + command.key.slice(0, 8), 'info', affected)
      break
    }
    case 'ack': {
      const alarm = state.alarms.find(item => item.id === command.id)
      if (!alarm || alarm.acknowledgedAt) return previous
      alarm.acknowledgedAt = log(state, '운영자 확인 · ' + alarm.text, 'info', 'command', alarm.orderId).time
      break
    }
    case 'sample': {
      const sensor = telemetry(state)
      log(state, '모의 센서 기록 · 힘 ' + sensor.force.toFixed(1) + ' N · 거리 ' + sensor.distance + ' mm', state.collision ? 'error' : 'info', 'sensor', affected)
      break
    }
    default:
      throw new Error('지원하지 않는 명령이에요.')
  }
  return state
}

