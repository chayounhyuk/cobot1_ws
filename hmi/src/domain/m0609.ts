import { Euler } from 'three/src/math/Euler.js'
import { MathUtils } from 'three/src/math/MathUtils.js'
import { Quaternion } from 'three/src/math/Quaternion.js'
import { Vector3 } from 'three/src/math/Vector3.js'

export const taskAxes = ['x', 'y', 'z', 'rx', 'ry', 'rz'] as const
export type TaskAxis = typeof taskAxes[number]
export type JointAxis = 0 | 1 | 2 | 3 | 4 | 5
export type JogAxis = TaskAxis | JointAxis
export type JointAngles = [number, number, number, number, number, number]
export type Pose = Record<TaskAxis, number>
export type JogFrame = 'base' | 'tool'

// Transforms are from Doosan's m0609.white.urdf, in metres and radians.
export const jointOrigins = [
  { xyz: [0, 0, .1345], rpy: [0, 0, 0] },
  { xyz: [0, .0062, 0], rpy: [0, -1.571, -1.571] },
  { xyz: [.411, 0, 0], rpy: [0, 0, 1.571] },
  { xyz: [0, -.368, 0], rpy: [1.571, 0, 0] },
  { xyz: [0, 0, 0], rpy: [-1.571, 0, 0] },
  { xyz: [0, -.121, 0], rpy: [1.571, 0, 0] },
] as const

export const jointLimits: JointAngles = [6.2832, 6.2832, 2.618, 6.2832, 6.2832, 6.2832]
export const homeJoints: JointAngles = [15, -25, 100, 10, 85, 20].map(MathUtils.degToRad) as JointAngles
export const toolLength = .2084 // team TCP GripperDA_v1 (RG2 finger centre)
const zAxis = new Vector3(0, 0, 1)
const translationAxes = [new Vector3(1, 0, 0), new Vector3(0, 1, 0), zAxis]
const offsets = jointOrigins.map(({ xyz, rpy }) => ({
  point: new Vector3(...xyz),
  orientation: new Quaternion().setFromEuler(new Euler(rpy[0], rpy[1], rpy[2], 'ZYX')),
}))

export interface Transform {
  point: Vector3
  orientation: Quaternion
}

/** 여섯 관절각으로 각 링크와 도구 끝점의 위치 및 방향을 계산한다. */
export function forward(joints: JointAngles) {
  const points: Vector3[] = []
  const axes: Vector3[] = []
  const links: Transform[] = []
  const point = new Vector3()
  const orientation = new Quaternion()
  for (let i = 0; i < offsets.length; i++) {
    const offset = offsets[i]
    point.add(offset.point.clone().applyQuaternion(orientation))
    orientation.multiply(offset.orientation)
    points.push(point.clone())
    axes.push(zAxis.clone().applyQuaternion(orientation))
    orientation.multiply(new Quaternion().setFromAxisAngle(zAxis, joints[i]))
    links.push({ point: point.clone(), orientation: orientation.clone() })
  }
  point.add(zAxis.clone().multiplyScalar(toolLength).applyQuaternion(orientation))
  return { tcp: { point, orientation }, points, axes, links }
}

/** 내부 좌표와 회전을 화면에서 사용하는 밀리미터와 도 단위로 변환한다. */
export function poseOf({ point, orientation }: Transform): Pose {
  const { x, y, z } = new Euler().setFromQuaternion(orientation, 'ZYX')
  return { x: point.x * 1000, y: point.y * 1000, z: point.z * 1000, rx: MathUtils.radToDeg(x), ry: MathUtils.radToDeg(y), rz: MathUtils.radToDeg(z) }
}

/** 화면에서 입력한 위치와 각도를 미터 단위 위치와 회전 쿼터니언으로 변환한다. */
export function transformOf(pose: Pose): Transform {
  return {
    point: new Vector3(pose.x, pose.y, pose.z).multiplyScalar(.001),
    orientation: new Quaternion().setFromEuler(new Euler(
      MathUtils.degToRad(pose.rx), MathUtils.degToRad(pose.ry), MathUtils.degToRad(pose.rz), 'ZYX',
    )),
  }
}

/** 현재 방향에서 목표 방향까지의 회전 차이를 축과 각도를 결합한 벡터로 표현한다. */
function rotationVector(target: Quaternion, current: Quaternion) {
  const delta = target.clone().multiply(current.clone().invert()).normalize()
  const sign = delta.w >= 0 ? 1 : -1
  const vector = new Vector3(delta.x, delta.y, delta.z).multiplyScalar(sign)
  const length = vector.length()
  return length < 1e-8 ? vector.multiplyScalar(2) : vector.multiplyScalar(2 * Math.atan2(length, Math.abs(delta.w)) / length)
}

/** 역기구학 계산에 필요한 선형 연립방정식을 소거법으로 푼다. */
function solveLinear(matrix: number[][], rhs: number[]) {
  const size = rhs.length
  const rows = matrix.map((row, i) => [...row, rhs[i]])
  for (let col = 0; col < size; col++) {
    let pivot = col
    for (let row = col + 1; row < size; row++) if (Math.abs(rows[row][col]) > Math.abs(rows[pivot][col])) pivot = row
    if (Math.abs(rows[pivot][col]) < 1e-10) return null
    ;[rows[col], rows[pivot]] = [rows[pivot], rows[col]]
    const divisor = rows[col][col]
    for (let j = col; j <= size; j++) rows[col][j] /= divisor
    for (let row = 0; row < size; row++) {
      if (row === col) continue
      const factor = rows[row][col]
      for (let j = col; j <= size; j++) rows[row][j] -= factor * rows[col][j]
    }
  }
  return rows.map(row => row[size])
}

/** 초기 관절각에서 목표 자세를 향해 반복 계산하고 해를 찾지 못하면 null을 반환한다. */
export function inverse(target: Transform, seed: JointAngles): JointAngles | null {
  if (!target.point.toArray().every(Number.isFinite) || target.point.z < .08 || target.point.length() > 1.22) return null
  const joints = [...seed] as JointAngles
  const orientationWeight = .23
  for (let i = 0; i < 80; i++) {
    const arm = forward(joints)
    const translation = target.point.clone().sub(arm.tcp.point)
    const rotation = rotationVector(target.orientation, arm.tcp.orientation)
    if (translation.length() < .00012 && rotation.length() < .0014) return joints
    const error = [...translation.toArray(), ...rotation.multiplyScalar(orientationWeight).toArray()]
    const columns = arm.axes.map((axis, index) => [
      ...axis.clone().cross(arm.tcp.point.clone().sub(arm.points[index])).toArray(),
      ...axis.clone().multiplyScalar(orientationWeight).toArray(),
    ])
    const dot = (a: number[], b: number[]) => a.reduce((sum, value, index) => sum + value * b[index], 0)
    const normal = columns.map((a, row) => columns.map((b, col) => dot(a, b) + (row === col ? .0005 : 0)))
    const delta = solveLinear(normal, columns.map(col => dot(col, error)))
    if (!delta) return null
    for (let j = 0; j < joints.length; j++) {
      joints[j] = MathUtils.clamp(joints[j] + MathUtils.clamp(delta[j], -.22, .22), -jointLimits[j], jointLimits[j])
    }
  }
  return null
}

/** 선택한 관절 또는 작업 좌표축을 따라 한 번 이동할 모의 목표 관절각을 계산한다. */
export function jogGoal(joints: JointAngles, axis: JogAxis, direction: -1 | 1, frame: JogFrame): JointAngles | null {
  if (typeof axis === 'number') {
    const target = [...joints] as JointAngles
    target[axis] = MathUtils.clamp(target[axis] + direction * MathUtils.degToRad(16), -jointLimits[axis], jointLimits[axis])
    return Math.abs(target[axis] - joints[axis]) > 1e-6 ? target : null
  }
  const tcp = forward(joints).tcp
  const index = taskAxes.indexOf(axis)
  const directionAxis = translationAxes[index % 3].clone()
  if (frame === 'tool') directionAxis.applyQuaternion(tcp.orientation)
  for (const fraction of [1, .5, .25, .125]) {
    const target = { point: tcp.point.clone(), orientation: tcp.orientation.clone() }
    if (index < 3) target.point.addScaledVector(directionAxis, direction * .055 * fraction)
    else target.orientation.premultiply(new Quaternion().setFromAxisAngle(directionAxis, direction * .28 * fraction))
    const goal = inverse(target, joints)
    if (goal) return goal
  }
  return null
}

/** 관절 회전량과 도구 이동 거리, 설정 속도로 모의 이동 시간(ms)을 추정한다. */
export function motionDuration(from: JointAngles, to: JointAngles, percent: number) {
  const angle = Math.max(...to.map((joint, i) => Math.abs(joint - from[i])))
  const distance = forward(from).tcp.point.distanceTo(forward(to).tcp.point)
  return Math.max(80, Math.max(angle / 1.15, distance / .18) * 1000 / (percent / 100))
}

/** 두 자세의 차이를 경과 시간으로 나눠 선속도(mm/s)와 각속도(도/s)를 계산한다. */
export function motionRates(previous: Transform, current: Transform, seconds: number) {
  if (seconds <= 0) return { linear: 0, angular: 0 }
  return {
    linear: previous.point.distanceTo(current.point) * 1000 / seconds,
    angular: MathUtils.radToDeg(rotationVector(current.orientation, previous.orientation).length()) / seconds,
  }
}
