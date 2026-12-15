import { AlertOctagon, Box, Crosshair, Home, Minus, Plus, Square, Target } from 'lucide-react'
import { useEffect, useRef, useState, type FormEvent, type KeyboardEvent, type PointerEvent } from 'react'
import { useKitchen, type KitchenAdapter, type VirtualRobotAction, type VirtualRobotStatus } from '../adapter'
import modelLicense from '../assets/m0609/LICENSE?raw'
import { forward, homeJoints, inverse, motionRates, poseOf, taskAxes, transformOf, type Pose, type TaskAxis } from '../domain/m0609'
import { armJoints, hasArmMotion, type ManualArm } from '../domain/manualArm'
import { canJog, telemetry } from '../domain/controls'
import { ActionLink, Button, Flag } from '../ui'
import { RobotScene } from './RobotScene'

const zeroRate = { linear: 0, angular: 0 }
const display = (value: number) => (Math.abs(value) < .05 ? 0 : value).toFixed(1)

function PoseFields({
  pose, edits, selected, enabled, onSelect, onEdit,
}: {
  pose: Pose | null
  edits: Partial<Record<TaskAxis, string>>
  selected?: TaskAxis
  enabled: boolean
  onSelect?: (axis: TaskAxis) => void
  onEdit: (axis: TaskAxis, value: string) => void
}) {
  return <div className="robot-fields" aria-label="현재 TCP 좌표 · 베이스 기준">
    {taskAxes.map(axis => {
      const label = axis.toUpperCase()
      const unit = axis.startsWith('r') ? '°' : 'mm'
      const fallback = pose ? display(pose[axis]) : '—'
      return <div key={label} className={'robot-field' + (selected === axis ? ' selected' : '')}>
        <button type="button" aria-label={label + ' 축 선택'} aria-pressed={selected === axis}
          onClick={() => onSelect?.(axis)}>{label}</button>
        <input aria-label={label + ' ' + unit} type="text" inputMode="decimal"
          value={edits[axis] ?? fallback} readOnly={!enabled || !pose}
          onFocus={event => {
            onSelect?.(axis)
            if (enabled && pose) event.target.select()
          }}
          onChange={event => onEdit(axis, event.target.value)}
        />
        <span>{unit}</span>
      </div>
    })}
  </div>
}

function validPoseEdits(pose: Pose | null, edits: Partial<Record<TaskAxis, string>>, enabled: boolean) {
  if (!enabled || !pose) return { editedAxes: [] as TaskAxis[], canSubmit: false }
  const editedAxes = taskAxes.filter(axis => edits[axis] !== undefined)
  const canSubmit = editedAxes.length > 0 && editedAxes.every(axis => {
    const value = edits[axis]?.trim()
    return value && Number.isFinite(Number(value))
  }) && editedAxes.some(axis => Number(edits[axis]) !== Number(display(pose[axis])))
  return { editedAxes, canSubmit }
}

function useArmFrame(arm: ManualArm | undefined, frozenAt: number | null) {
  const [frame, setFrame] = useState(() => ({
    joints: armJoints(arm),
    moving: false,
    rates: zeroRate,
    samples: [zeroRate],
  }))

  useEffect(() => {
    let frameId: number
    let previousTime = Date.now()
    let previousPose = forward(armJoints(arm, previousTime)).tcp
    function update() {
      const now = Date.now()
      const joints = armJoints(arm, frozenAt ?? now)
      const moving = frozenAt === null && hasArmMotion(arm, now)
      const tcp = forward(joints).tcp
      const rates = motionRates(previousPose, tcp, (now - previousTime) / 1000)
      previousTime = now
      previousPose = tcp
      setFrame(last => ({
        joints, moving, rates: moving ? rates : zeroRate,
        samples: last.moving || moving ? [...last.samples.slice(-47), moving ? rates : zeroRate] : last.samples,
      }))
    }
    function render() {
      const moving = hasArmMotion(arm, Date.now())
      if (!moving || Date.now() - previousTime >= 44) update()
      if (moving) frameId = requestAnimationFrame(render)
    }
    update()
    if (frozenAt === null && hasArmMotion(arm, Date.now())) frameId = requestAnimationFrame(render)
    return () => cancelAnimationFrame(frameId)
  }, [arm, frozenAt])

  return frame
}

function SpeedPlot({ samples, rates }: { samples: typeof zeroRate[]; rates: typeof zeroRate }) {
  const width = 320
  const height = 60
  function points(key: keyof typeof zeroRate, ceiling: number) {
    const padded = [...Array.from({ length: 48 - samples.length }, () => zeroRate), ...samples]
    return padded.map((sample, i) => (i / 47 * width).toFixed(1) + ',' +
      (height - 5 - (height - 9) * Math.min(1, sample[key] / ceiling)).toFixed(1)).join(' ')
  }
  const linearScale = Math.max(200, Math.ceil(Math.max(...samples.map(sample => sample.linear)) / 50) * 50)
  const angularScale = Math.max(90, Math.ceil(Math.max(...samples.map(sample => sample.angular)) / 30) * 30)
  return <section className="robot-speed-plot" aria-label="가상 TCP 속도 추이">
    <div><span><i /> {rates.linear.toFixed(0)} mm/s</span><span><i /> {rates.angular.toFixed(0)} °/s</span></div>
    <svg viewBox={'0 0 ' + width + ' ' + height} preserveAspectRatio="none" aria-hidden="true">
      <path d="M0 13 H320 M0 34 H320 M0 55 H320" stroke="#304663" />
      <polyline points={points('linear', linearScale)} fill="none" stroke="#60dfcb" strokeWidth="2" vectorEffect="non-scaling-stroke" />
      <polyline points={points('angular', angularScale)} fill="none" stroke="#ffc581" strokeWidth="2" vectorEffect="non-scaling-stroke" />
    </svg>
  </section>
}

export function RobotWorkspace() {
  const { adapter } = useKitchen()
  return adapter.virtualRobot ? <VirtualRobotTest controller={adapter.virtualRobot} /> : <MockRobotWorkspace />
}

function VirtualRobotTest({ controller }: { controller: NonNullable<KitchenAdapter['virtualRobot']> }) {
  const { adapter, snapshot, connection } = useKitchen()
  const [status, setStatus] = useState<VirtualRobotStatus | null>(null)
  const [pending, setPending] = useState<VirtualRobotAction | null>(null)
  const [result, setResult] = useState('')
  const [edits, setEdits] = useState<Partial<Record<TaskAxis, string>>>({})
  const [speed, setSpeed] = useState(40)
  const [view, setView] = useState(0)

  useEffect(() => {
    const abort = new AbortController()
    let timer: number
    async function refresh() {
      try {
        const next = await controller.read(abort.signal)
        if (!abort.signal.aborted) setStatus(next)
      } catch {
        if (!abort.signal.aborted) setStatus(null)
      } finally {
        if (!abort.signal.aborted) timer = window.setTimeout(refresh, 100)
      }
    }
    void refresh()
    return () => {
      abort.abort()
      window.clearTimeout(timer)
    }
  }, [controller])

  async function run(action: VirtualRobotAction, payload?: { joints?: number[]; speed?: number }) {
    setPending(action)
    setResult('')
    try {
      await controller.test(action, payload)
      setResult(
        action === 'move' ? (payload?.joints ? '입력한 목표 좌표로 가상 로봇이 이동해요.' : '가상 컨트롤러가 J1 이동을 시작했어요.')
        : action === 'home' ? '가상 로봇이 홈 자세로 이동해요.'
        : action === 'stop' ? '모의 비상정지로 가상 로봇 동작을 정지했어요.'
        : action === 'open' ? '가상 RG2 그리퍼를 열어요.'
        : '가상 RG2 그리퍼를 닫아요.',
      )
    } catch (error) {
      setResult(error instanceof Error ? error.message : '가상 컨트롤러 연결을 확인해 주세요.')
    } finally {
      setPending(null)
    }
  }

  const states: Record<number, string> = {
    0: '초기화', 1: '대기', 2: '이동 중', 3: '서보 OFF', 4: '직접 교시', 5: '안전 정지',
    6: '비상정지', 7: '홈 복귀', 8: '복구 모드', 9: '안전 정지', 10: '서보 OFF', 15: '준비 안 됨',
  }
  const code = status?.state ?? null
  const joints = status?.joints ?? null
  const pose = joints ? poseOf(forward(joints).tcp) : null
  const blocked = snapshot.emergencyStop || snapshot.collision || snapshot.fault !== null
  const canControl = !blocked && !pending
  const { editedAxes, canSubmit } = validPoseEdits(pose, edits, canControl && !!status?.canMove)
  const label = snapshot.emergencyStop ? '모의 비상정지'
    : code === null ? '연결 대기'
    : code === 1 && status?.moving ? '이동 중'
    : states[code] ?? '상태 코드 ' + code
  const flagKind = snapshot.emergencyStop ? 'error' : status?.moving || code === 2 ? 'info' : code === 1 ? 'done' : 'warn'

  function submitTarget(event: FormEvent) {
    event.preventDefault()
    if (!canSubmit || !pose || !joints) return
    const target = { ...pose }
    for (const axis of editedAxes) target[axis] = Number(edits[axis])
    const goal = inverse(transformOf(target), joints) ?? inverse(transformOf(target), homeJoints)
    if (!goal) {
      setResult('입력한 TCP 좌표에 도달할 수 없어요. 가까운 목표로 다시 시도해 주세요.')
      return
    }
    setEdits({})
    void run('move', { joints: goal.map(value => value * 180 / Math.PI), speed })
  }

  return <section className="paper robot-workstation" aria-label="두산 가상 컨트롤러 테스트">
    <header className="robot-workspace-header">
      <div><h2>M0609 · RViz 연동 테스트</h2>
        <span role="status"><Flag kind={flagKind}>{label}</Flag></span>
      </div>
      {snapshot.emergencyStop && <ActionLink to="/admin/settings">설정에서 비상정지 해제</ActionLink>}
    </header>
    <div className="robot-workspace-grid">
      <div className="robot-visual">
        <RobotScene joints={joints ?? homeJoints} resetKey={view} fingerAngle={status?.finger} />
        <div className="robot-render-label"><Box size={15} aria-hidden="true" /> M0609 <span>· RViz 가상 RG2</span></div>
        <button className="btn robot-view-button" type="button" onClick={() => setView(view + 1)} title="카메라 원위치" aria-label="카메라 원위치">
          <Crosshair size={17} aria-hidden="true" />
        </button>
        <div className="robot-axis-legend" aria-label="좌표축 색상"><span>X</span><span>Y</span><span>Z</span></div>
      </div>
      <div className="robot-inputs">
        <h3 className="robot-coordinate-title">수동 운전 · TCP 좌표 입력 <small>베이스 기준</small></h3>
        <form className="robot-target-form" onSubmit={submitTarget}>
          <PoseFields pose={pose} edits={edits} enabled={canControl && !!status?.canMove}
            onEdit={(axis, value) => setEdits(current => ({ ...current, [axis]: value }))} />
          <div className="robot-target-actions">
            {editedAxes.length > 0 && <Button onClick={() => setEdits({})}>취소</Button>}
            <Button variant="primary" icon={Target} type="submit" disabled={!canSubmit}>목표로 이동</Button>
            <Button icon={Home} disabled={!canControl || !status?.canMove}
              onClick={() => { setEdits({}); void run('home', { speed }) }}>모의 홈</Button>
          </div>
        </form>
        <label className="robot-speed" htmlFor="virtual-speed">
          <span>수동 이동 속도</span><output>{speed}%</output>
        </label>
        <input id="virtual-speed" type="range" min="10" max="100" step="5" value={speed} disabled={!canControl}
          onChange={event => setSpeed(Number(event.target.value))} />
        <dl className="robot-fields virtual-robot-values" aria-label="실시간 관절 및 그리퍼 각도">
          <div><dt>J1~J3</dt><dd>{joints ? joints.slice(0, 3).map(v => display(v * 180 / Math.PI)).join(' / ') : '—'} <small>°</small></dd></div>
          <div><dt>RG2</dt><dd>{status?.finger != null ? display(status.finger * 180 / Math.PI) : '—'} <small>°</small></dd></div>
        </dl>
        <div className="robot-motion-actions">
          <Button variant="primary" disabled={!canControl || !status?.canMove} onClick={() => void run('move')}>Move · J1 0° ↔ 45°</Button>
          <Button disabled={!canControl || !status?.canGrip} onClick={() => void run('open')}>Grip 열기</Button>
          <Button disabled={!canControl || !status?.canGrip} onClick={() => void run('close')}>Grip 닫기</Button>
          <Button variant="danger" icon={AlertOctagon} disabled={snapshot.emergencyStop || !connection.online}
            onClick={() => {
              setResult('모의 비상정지가 작동하여 가상 로봇 동작을 정지했어요.')
              void adapter.command({ type: 'emergency', enabled: true })
            }}>모의 비상정지</Button>
        </div>
        <p className="robot-jog-note">
          {snapshot.emergencyStop
            ? '모의 비상정지가 활성 상태예요. 시스템 설정에서 해제해야 다시 움직일 수 있어요.'
            : '좌표 입력 이동과 Move·Grip·비상정지가 ROS 2 가상 컨트롤러·RViz에 실시간 반영돼요.'}
        </p>
        {result && <p className="robot-jog-note" role="status">{result}</p>}
      </div>
    </div>
    <details className="robot-attribution">
      <summary>3D 모델 출처</summary>
      <p>두산 Robotics doosan-robot2 Jazzy의 M0609 STL을 glTF로 변환했습니다. RG2는 단순화한 모형입니다.</p>
      <pre>{modelLicense}</pre>
    </details>
  </section>
}

function MockRobotWorkspace() {
  const { adapter, snapshot, connection } = useKitchen()
  const enabled = connection.online && canJog(snapshot)
  const [frozenAt, setFrozenAt] = useState<number | null>(null)
  const frame = useArmFrame(snapshot.manualArm, frozenAt)
  const pose = poseOf(forward(frame.joints).tcp)
  const [selected, setSelected] = useState<keyof Pose>('x')
  const [edits, setEdits] = useState<Partial<Record<keyof Pose, string>>>({})
  const [speedDraft, setSpeedDraft] = useState<number | null>(null)
  const [view, setView] = useState(0)
  const hold = useRef<{ token: string; started: Promise<void>; timer: number; pending: boolean } | null>(null)
  const speedTimer = useRef<number | undefined>(undefined)
  const pendingSpeed = useRef(snapshot.motionSpeed)
  const speed = speedDraft ?? snapshot.motionSpeed
  const { editedAxes, canSubmit } = validPoseEdits(pose, edits, enabled)

  function endJog() {
    const active = hold.current
    if (!active) return
    hold.current = null
    window.clearInterval(active.timer)
    const stoppedAt = Date.now()
    setFrozenAt(stoppedAt)
    void active.started.then(() => adapter.command({ type: 'arm-release', token: active.token })).finally(() => {
      setFrozenAt(current => current === stoppedAt ? null : current)
    })
  }
  const endJogRef = useRef(endJog)
  endJogRef.current = endJog
  useEffect(() => {
    const stop = () => endJogRef.current()
    window.addEventListener('blur', stop)
    document.addEventListener('visibilitychange', stop)
    return () => {
      stop()
      window.clearTimeout(speedTimer.current)
      window.removeEventListener('blur', stop)
      document.removeEventListener('visibilitychange', stop)
    }
  }, [])
  useEffect(() => {
    if (!enabled) endJogRef.current()
  }, [enabled])

  function beginJog(direction: -1 | 1) {
    if (!enabled || hold.current) return
    setEdits({})
    setFrozenAt(null)
    const token = crypto.getRandomValues(new Uint32Array(4)).join('-')
    const started = adapter.command({ type: 'arm-jog', axis: selected, direction, frame: 'base', token })
    const active = { token, started, timer: 0, pending: true }
    hold.current = active
    void started.finally(() => { active.pending = false })
    active.timer = window.setInterval(() => {
      if (active.pending || hold.current !== active || !adapter.getConnection().online) return
      active.pending = true
      void adapter.command({ type: 'arm-keep', token }).finally(() => { active.pending = false })
    }, 180)
  }

  function press(event: PointerEvent<HTMLButtonElement>, direction: -1 | 1) {
    if (event.button !== 0) return
    event.preventDefault()
    event.currentTarget.focus()
    event.currentTarget.setPointerCapture(event.pointerId)
    beginJog(direction)
  }

  function keyPress(event: KeyboardEvent<HTMLButtonElement>, direction: -1 | 1) {
    if (event.key !== ' ' && event.key !== 'Enter') return
    event.preventDefault()
    if (!event.repeat) beginJog(direction)
  }

  function keyRelease(event: KeyboardEvent<HTMLButtonElement>) {
    if (event.key === ' ' || event.key === 'Enter') {
      event.preventDefault()
      endJog()
    }
  }

  function changeSpeed(value: number) {
    pendingSpeed.current = value
    setSpeedDraft(value)
    if (speedTimer.current !== undefined) return
    speedTimer.current = window.setTimeout(() => {
      speedTimer.current = undefined
      const percent = pendingSpeed.current
      void adapter.command({ type: 'motion-speed', percent }).finally(() => {
        setSpeedDraft(current => current === percent ? null : current)
      })
    }, 140)
  }

  function submitTarget(event: FormEvent) {
    event.preventDefault()
    if (!canSubmit) return
    endJog()
    const target = { ...pose }
    for (const axis of editedAxes) target[axis] = Number(edits[axis])
    void adapter.command({ type: 'arm-move', target })
    setEdits({})
  }

  const effectiveSpeed = telemetry(snapshot).speed
  return <section className="paper robot-workstation" aria-label="M0609 3D 및 수동 조작">
    <header className="robot-workspace-header">
      <div><h2>M0609 수동 조작</h2><Flag kind={frame.moving ? 'info' : 'done'}>{frame.moving ? '모의 이동 중' : '모의 대기'}</Flag></div>
      <div className="chips">
        <Button variant={snapshot.operatingMode === 'auto' ? 'chip chosen' : 'chip'} aria-pressed={snapshot.operatingMode === 'auto'}
          disabled={!connection.online} onClick={() => adapter.command({ type: 'operating-mode', mode: 'auto' })}>자동 운전</Button>
        <Button variant={snapshot.operatingMode === 'manual' ? 'chip chosen' : 'chip'} aria-pressed={snapshot.operatingMode === 'manual'}
          disabled={!connection.online} onClick={() => adapter.command({ type: 'operating-mode', mode: 'manual' })}>모의 수동 운전</Button>
      </div>
    </header>
    <div className="robot-workspace-grid">
      <div className="robot-visual">
        <RobotScene joints={frame.joints} resetKey={view} />
        <div className="robot-render-label"><Box size={15} aria-hidden="true" /> M0609 <span>· RG2 모형</span></div>
        <button className="btn robot-view-button" type="button" onClick={() => setView(view + 1)} title="카메라 원위치" aria-label="카메라 원위치">
          <Crosshair size={17} aria-hidden="true" />
        </button>
        <div className="robot-axis-legend" aria-label="좌표축 색상"><span>X</span><span>Y</span><span>Z</span></div>
      </div>
      <div className="robot-inputs">
        <h3 className="robot-coordinate-title">로봇 끝점 좌표 <small>TCP · 베이스 기준</small></h3>
        <form className="robot-target-form" onSubmit={submitTarget}>
          <PoseFields pose={pose} edits={edits} selected={selected} enabled={enabled}
            onSelect={axis => { endJog(); setSelected(axis) }}
            onEdit={(axis, value) => setEdits(current => ({ ...current, [axis]: value }))} />
          <div className="robot-target-actions">
            {editedAxes.length > 0 && <Button onClick={() => setEdits({})}>취소</Button>}
            <Button variant="primary" icon={Target} type="submit" disabled={!canSubmit}>목표로 이동</Button>
          </div>
        </form>
        <div className="robot-jog" aria-label="선택한 축 조그">
          {([-1, 1] as const).map(direction => <button type="button" className="btn robot-jog-btn" key={direction}
            aria-label={selected.toUpperCase() + (direction < 0 ? ' −' : ' +')}
            disabled={!enabled} onPointerDown={event => press(event, direction)}
            onPointerUp={endJog} onPointerCancel={endJog} onLostPointerCapture={endJog} onBlur={endJog}
            onKeyDown={event => keyPress(event, direction)} onKeyUp={keyRelease}>
            {direction < 0 ? <Minus size={20} aria-hidden="true" /> : <Plus size={20} aria-hidden="true" />}
            {selected.toUpperCase()}
          </button>)}
        </div>
        <p className="robot-jog-note">{enabled ? '축을 고른 뒤 − 또는 +를 누르는 동안 이동해요.' : '수동 모드와 가상 안전 상태를 확인해 주세요.'}</p>
        <label className="robot-speed" htmlFor="manual-speed">
          <span>모의 이동 속도</span><output>{speed}%{snapshot.speedLimited ? ' · 적용 ' + effectiveSpeed + '%' : ''}</output>
        </label>
        <input id="manual-speed" type="range" min="10" max="100" step="5" value={speed} disabled={!enabled}
          onChange={event => changeSpeed(Number(event.target.value))} />
        <SpeedPlot samples={frame.samples} rates={frame.rates} />
        <div className="robot-motion-actions">
          <Button icon={Home} disabled={!enabled} onClick={() => { endJog(); setEdits({}); void adapter.command({ type: 'arm-home' }) }}>모의 홈</Button>
          <Button variant="danger" icon={Square} disabled={!connection.online || !frame.moving}
            onClick={() => { endJog(); void adapter.command({ type: 'arm-stop' }) }}>수동 이동 중지</Button>
        </div>
      </div>
    </div>
    <details className="robot-attribution">
      <summary>3D 모델 출처</summary>
      <p>두산 Robotics doosan-robot2 Jazzy의 M0609 STL을 glTF로 변환했습니다. RG2는 단순화한 모형입니다.</p>
      <pre>{modelLicense}</pre>
    </details>
  </section>
}
