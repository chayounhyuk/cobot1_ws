// Takoyaki props beside the robot, driven by the order's step progress (planned time, not sensors).
// Same rules as desktop/kitchen_scene.py. Positions are the team's taught TCP points in the robot
// base frame, in mm (cobot1_ws step2 takoyaki_taught_poses.json, step6 gas_knob.py). The ball centre
// sits on the taught TCP point. The plate position was not taught and is an assumption.
import { currentSteps, robotTask, type Snapshot } from './simulation'

type Point = readonly [number, number, number]

export const BALLS = 4
export const BALL_D = 30
export const TRAY: readonly Point[] = [[565.99, -315.46, 79.67], [566.19, -283.45, 77.88], [566.39, -251.43, 76.09], [566.59, -219.42, 74.3]]
export const PAN: readonly Point[] = [[379.89, -92.09, 186.14], [412.7, -91.78, 186.57], [379.65, -58.88, 186.99], [413.31, -57.68, 186.25]]
export const KNOB: Point = [405.56, -240.02, 167.3]
export const FLOOR = -47 // table surface under the robot base, as the grid
export const PLATE: Point = [560, 60, FLOOR] // assumed, not taught; sits on the table
export const PLATE_SPOTS: readonly Point[] = [[-17, -17], [17, -17], [-17, 17], [17, 17]]
  .map(([dx, dy]) => [PLATE[0] + dx, PLATE[1] + dy, PLATE[2] + BALL_D / 2 + 4] as const)

export const STEPS = ['가스레인지 켜기', '기름 바르기', '타코야키 로딩', '타코야키 뒤집기', '플레이팅', '소스 바르기', '가스레인지 끄기'] as const
const [GAS, OIL, LOAD, FLIP, PLATING, SAUCE, GAS_OFF] = STEPS
const TOOLS: Record<string, string> = { [OIL]: '붓', [FLIP]: '송곳', [PLATING]: '송곳', [SAUCE]: '소스통' }

export interface SceneSteps { order: string; balls?: number; steps: { name: string; used: number; duration: number }[] }
export interface Ball { where: 'tray' | 'pan' | 'plate'; centre: Point; flip: number; sauce: boolean }
export interface KitchenView { order: string; knob: number; oiled: number; balls: Ball[]; step: string; tool: string; known: boolean }

// The job the arm is working on, else the earliest started one; shared with the operator API.
export function sceneSteps(state: Snapshot): SceneSteps | null {
  const shown = robotTask(state) ?? currentSteps(state).find(({ job }) => job.steps[0].used > 0)
  return shown ? { order: shown.order.id, balls: shown.job.balls ?? BALLS,
    // Finished steps count as full and running ones just short of full, so robot-reported steps that ran
    // longer or shorter than the recipe time still read as done / in progress.
    steps: shown.job.steps.map(({ name, used, duration, end }) => ({ name, duration,
      used: end !== null ? duration : Math.min(used, Math.max(0, duration - 1)) })) } : null
}

const counted = (fraction: number, n = BALLS) => Math.min(n, Math.floor(fraction * n + 1e-9))
const trayOnly = () => TRAY.map(centre => ({ where: 'tray' as const, centre, flip: 0, sauce: false }))

export function buildKitchen(scene: SceneSteps | null): KitchenView {
  if (!scene) return { order: '', knob: 0, oiled: 0, balls: trayOnly(), step: '', tool: '', known: true }
  const done = new Map(scene.steps.map(s => [s.name, s.duration ? Math.min(1, s.used / s.duration) : 1]))
  if (!STEPS.every(name => done.has(name))) return { order: scene.order, knob: 0, oiled: 0, balls: trayOnly(), step: '', tool: '', known: false }
  const p = (name: string) => done.get(name) ?? 0
  const step = scene.steps.find(s => s.used > 0 && s.used < s.duration)?.name ?? ''
  const n = Math.max(1, Math.min(BALLS, scene.balls ?? BALLS))  // ordered balls; the rest stay on the tray
  const [loaded, plated, sauced] = [counted(p(LOAD), n), counted(p(PLATING), n), counted(p(SAUCE), n)]
  const balls = Array.from({ length: BALLS }, (_, i): Ball => i >= n
    ? { where: 'tray', centre: TRAY[i], flip: 0, sauce: false }
    : i < plated
    ? { where: 'plate', centre: PLATE_SPOTS[i], flip: 1, sauce: i < sauced }
    : i < loaded
      ? { where: 'pan', centre: PAN[i], flip: Math.max(0, Math.min(1, p(FLIP) * n - i)), sauce: false }
      : { where: 'tray', centre: TRAY[i], flip: 0, sauce: false })
  return { order: scene.order, knob: p(GAS) - p(GAS_OFF), oiled: counted(p(OIL), n), balls, step, tool: TOOLS[step] ?? '', known: true }
}

export function kitchenCaption(view: KitchenView) {
  if (!view.order) return '타코야키 · 주문 대기'
  if (!view.known) return view.order + ' · 이전 공정표 주문 · 타코야키 표시 생략'
  return view.order + ' · ' + (view.step || '단계 대기') + (view.tool ? ' · 도구 ' + view.tool : '') + ' · 예정 시간 기준'
}
