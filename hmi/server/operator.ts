import { telemetry, canJog } from '../src/domain/controls'
import { armJoints } from '../src/domain/manualArm'
import { forward, poseOf, inverse, transformOf, taskAxes, homeJoints, type Pose, type JointAngles } from '../src/domain/m0609'
import { project, progress, currentSteps, jobLabel, orderStatus, menus, robotStatus, type Snapshot } from '../src/domain/simulation'
import { sceneSteps } from '../src/domain/kitchenScene'

export function operatorData(state: Snapshot) {
  const joints = armJoints(state.manualArm)
  const forecast = project(state, 180)
  const current = currentSteps(state)
  const orders = state.orders.map((order, index) => {
    const predicted = forecast.orders[index]
    const stages = new Map<string, number>()
    for (const item of current) {
      if (item.order !== order) continue
      const name = item.step.name
      stages.set(name, (stages.get(name) ?? 0) + 1)
    }
    return {
      id: order.id, amount: order.amount, state: orderStatus(order), percent: progress(order),
      menu: order.manual ? '수동 실행 (로봇팀 직접 · 주문 없음)'
        : order.lines.map(line => menus[line.menu].name + ' · ' + line.option + ' ' + line.qty + '알').join(', '),
      stage: Array.from(stages, ([name, count]) => count > 1 ? name + ' ×' + count : name).join(' / '),
      remaining: predicted.finished == null ? null : Math.max(0, predicted.finished - state.sec),
    }
  })
  const tracks = forecast.orders.flatMap(order => order.jobs.map((job, index) => ({
    label: order.manual ? order.id + ' · 수동 실행' : jobLabel(order, index),
    spans: job.steps.flatMap(step => step.spans.map(span => ({ ...span, name: step.name, type: step.type }))),
  })))
  return {
    state, orders, tracks, scene: sceneSteps(state), sensor: telemetry(state), canJog: canJog(state), status: robotStatus(state),
    joints: joints.map(value => value * 180 / Math.PI), pose: poseOf(forward(joints).tcp),
  }
}

// Shared model calculations only. ROS commands stay in the virtual bridge.
export function virtualPose(input: unknown) {
  const { joints, target } = (input ?? {}) as { joints?: number[]; target?: Pose }
  if (!Array.isArray(joints) || joints.length !== 6 || !joints.every(Number.isFinite)) {
    throw new Error('관절 데이터 확인 필요')
  }
  const current = joints as JointAngles
  const pose = poseOf(forward(current).tcp)
  if (!target) return { pose }
  if (!taskAxes.every(axis => Number.isFinite(target[axis]))) throw new Error('목표 좌표 확인 필요')
  const result = inverse(transformOf(target), current) ?? inverse(transformOf(target), homeJoints)
  if (!result) throw new Error('가상 로봇의 도달 범위를 확인해 주세요.')
  return { pose, goal: result.map(angle => angle * 180 / Math.PI) }
}
