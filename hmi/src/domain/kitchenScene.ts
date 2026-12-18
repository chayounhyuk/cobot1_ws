import { currentSteps, robotTask, type Snapshot } from './simulation'

const BALLS = 4

export interface SceneSteps { order: string; balls?: number; steps: { name: string; used: number; duration: number }[] }

/** PyQt5 작업 화면에 표시할 주문과 단계별 진행 시간을 추린다. 진행 중인 단계는 완료로 보이지 않게 제한한다. */
export function sceneSteps(state: Snapshot): SceneSteps | null {
  const shown = robotTask(state) ?? currentSteps(state).find(({ job }) => job.steps[0].used > 0)
  return shown ? { order: shown.order.id, balls: shown.job.balls ?? BALLS,
    // Finished steps count as full and running ones just short of full, so robot-reported steps that ran
    // longer or shorter than the recipe time still read as done / in progress.
    steps: shown.job.steps.map(({ name, used, duration, end }) => ({ name, duration,
      used: end !== null ? duration : Math.min(used, Math.max(0, duration - 1)) })) } : null
}
