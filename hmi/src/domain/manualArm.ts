import { MathUtils } from 'three/src/math/MathUtils.js'
import {
  forward, homeJoints, inverse, jogGoal, motionDuration, taskAxes, transformOf,
  type JogAxis, type JogFrame, type JointAngles, type Pose,
} from './m0609'

interface Jog {
  token: string
  axis: JogAxis
  direction: -1 | 1
  frame: JogFrame
  expiresAt: number
}

interface Motion {
  from: JointAngles
  to: JointAngles
  startedAt: number
  durationMs: number
  jog?: Jog
}

export interface ManualArm {
  joints: JointAngles
  motion?: Motion
}

export type ManualCommand =
  | { type: 'arm-move'; target: Pose }
  | { type: 'arm-home' }
  | { type: 'arm-jog'; token: string; axis: JogAxis; direction: -1 | 1; frame: JogFrame }
  | { type: 'arm-keep' | 'arm-release'; token: string }
  | { type: 'arm-stop' }

const holdLease = 550

/** 이동 시작점과 목표점을 보간해 현재 관절각을 구한다. 조그 입력이 만료되면 그 시점에서 멈춘다. */
export function armJoints(arm: ManualArm | undefined, now = Date.now()): JointAngles {
  const motion = arm?.motion
  if (!motion) return arm?.joints ?? homeJoints
  const time = Math.min(now, motion.jog?.expiresAt ?? now)
  const fraction = MathUtils.clamp((time - motion.startedAt) / motion.durationMs, 0, 1)
  return motion.from.map((angle, i) => MathUtils.lerp(angle, motion.to[i], fraction)) as JointAngles
}

/** 목표 도착 시각과 조그 입력 만료 시각을 기준으로 이동 중인지 확인한다. */
export function hasArmMotion(arm: ManualArm | undefined, now: number) {
  const motion = arm?.motion
  return !!motion && now < Math.min(motion.startedAt + motion.durationMs, motion.jog?.expiresAt ?? Infinity)
}

/** 현재 관절각을 유지하고 진행 중인 모의 이동 계획을 제거한다. */
export function freezeArm(arm: ManualArm | undefined, now: number): ManualArm | undefined {
  return arm?.motion ? { joints: armJoints(arm, now) } : arm
}

/** 이동이 끝나거나 조그 입력이 만료되면 마지막 자세를 확정한다. */
export function settleArm(arm: ManualArm | undefined, now: number) {
  const motion = arm?.motion
  if (!motion) return arm
  const endsAt = motion.jog?.expiresAt ?? motion.startedAt + motion.durationMs
  return now >= endsAt ? freezeArm(arm, now) : arm
}

/** 출발각, 목표각, 속도로 모의 이동에 필요한 시간과 시작 시각을 기록한다. */
function plan(from: JointAngles, to: JointAngles, now: number, speed: number, jog?: Jog): ManualArm {
  return { joints: from, motion: { from, to, startedAt: now, durationMs: motionDuration(from, to, speed), jog } }
}

/** 속도가 바뀌면 현재 자세부터 기존 목표까지의 이동 시간을 다시 계산한다. */
export function rescaleArm(arm: ManualArm | undefined, now: number, speed: number) {
  const motion = arm?.motion
  if (!motion || !hasArmMotion(arm, now)) return settleArm(arm, now)
  return plan(armJoints(arm, now), motion.to, now, speed, motion.jog)
}

/** 조그 입력이 여섯 관절 중 하나이거나 지원하는 작업 좌표축인지 확인한다. */
function isJogAxis(axis: JogAxis) {
  return typeof axis === 'number' ? Number.isInteger(axis) && axis >= 0 && axis < 6 : taskAxes.includes(axis)
}

/** 수동 입력을 모의 이동 계획에 반영하고 조그 토큰으로 이전 입력과 현재 입력을 구분한다. */
export function applyArm(
  arm: ManualArm | undefined,
  command: ManualCommand,
  now: number,
  speed: number,
  permitted: boolean,
): { arm: ManualArm | undefined; message?: string } {
  const joints = armJoints(arm, now)
  const motion = arm?.motion
  const jog = motion?.jog

  if (command.type === 'arm-release' || command.type === 'arm-stop') {
    if (!motion || (command.type === 'arm-release' && jog?.token !== command.token)) return { arm }
    return { arm: { joints }, message: command.type === 'arm-stop' ? '모의 수동 이동 중지' : '모의 조그 종료' }
  }
  if (command.type === 'arm-keep') {
    if (!permitted || !motion || !jog || jog.token !== command.token || now >= jog.expiresAt) return { arm }
    const renewed = { ...jog, expiresAt: now + holdLease }
    if (now < motion.startedAt + motion.durationMs) return { arm: { joints: motion.from, motion: { ...motion, jog: renewed } } }
    const target = jogGoal(joints, jog.axis, jog.direction, jog.frame)
    return target ? { arm: plan(joints, target, now, speed, renewed) } :
      { arm: { joints }, message: '모의 조그 종료 · 더 이동할 수 없는 위치' }
  }
  if (!permitted) throw new Error('수동 운전 모드와 안전 상태를 확인해 주세요.')

  switch (command.type) {
    case 'arm-jog': {
      if (typeof command.token !== 'string' || !command.token || command.token.length > 100 ||
          !isJogAxis(command.axis) || (command.direction !== 1 && command.direction !== -1) ||
          (command.frame !== 'base' && command.frame !== 'tool')) throw new Error('조그 축과 방향을 확인해 주세요.')
      const target = jogGoal(joints, command.axis, command.direction, command.frame)
      if (!target) throw new Error('선택한 방향으로 더 이동할 수 없는 위치예요.')
      const axis = typeof command.axis === 'number' ? 'J' + (command.axis + 1) : command.axis.toUpperCase()
      return {
        arm: plan(joints, target, now, speed, { ...command, expiresAt: now + holdLease }),
        message: '모의 조그 시작 · ' + axis + (command.direction > 0 ? '+' : '−'),
      }
    }
    case 'arm-move': {
      const target = command.target
      if (!target || !taskAxes.every((axis, index) => Number.isFinite(target[axis]) &&
          Math.abs(target[axis]) <= (index < 3 ? 1220 : 360))) throw new Error('XYZ(mm)와 RX·RY·RZ(°)를 확인해 주세요.')
      const transform = transformOf(target)
      const goal = inverse(transform, joints) ?? inverse(transform, homeJoints)
      if (!goal) throw new Error('입력한 TCP 좌표에 도달할 수 없어요. 가까운 목표로 다시 시도해 주세요.')
      return { arm: plan(joints, goal, now, speed), message: '모의 TCP 이동 시작' }
    }
    case 'arm-home':
      return { arm: plan(joints, homeJoints, now, speed), message: '모의 홈 복귀 시작' }
    default:
      return { arm }
  }
}

/** 속도 계산을 위해 현재와 50ms 전의 도구 끝점 자세를 반환한다. */
export function currentArmRates(arm: ManualArm | undefined, now: number) {
  if (!hasArmMotion(arm, now)) return null
  const previous = forward(armJoints(arm, now - 50)).tcp
  const current = forward(armJoints(arm, now)).tcp
  return { previous, current, seconds: .05 }
}

