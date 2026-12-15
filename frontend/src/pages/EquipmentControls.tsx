import { useEffect, useState } from 'react'
import { useOutletContext } from 'react-router-dom'
import { useKitchen, type EquipmentAction } from '../adapter'
import { Button, type RealReading } from '../ui'

const messages: Record<string,string> = {
  accepted: '서비스 승인 · 실제 상태는 수신값 확인', held: '0% · HMI 신규 이동 차단',
  stale: '상태 변경 또는 수신 만료', limit: '관절 범위 초과', blocked: '운전 상태와 속도 확인 필요',
  rejected: '컨트롤러 거부', unavailable: '서비스 미확인', busy: '이전 요청 처리 중',
  resumed: '서비스 승인 · 재개 후 이동 확인', resume_unconfirmed: '서비스 승인 · 재개 후 이동 미확인',
  motion_unavailable: 'CheckMotion 응답 미확인 · 일시정지 미전송', motion_not_busy: 'CheckMotion에서 이동 중 아님 · 일시정지 미전송',
}

function homeReason(reading: RealReading, speed: number) {
  if (!reading) return '브리지 응답 미확인'
  if (reading.disconnected) return '실기 연결 끊김'
  if (!reading.ready) return '실기 대상 미확인'
  if (reading.restarted) return '정지 후 재이동 감지'
  const eq = reading.equipment
  if (!eq) return '장비 제어 응답 없음 · 브리지 버전 확인'
  const values = reading.telemetry?.values
  const reasons = []
  if (reading.pcAuthority !== true) reasons.push(reading.pcAuthority === false ? 'PC 제어권 미보유' : 'PC 제어권 미확인')
  if (reading.joints?.length !== 6) reasons.push('관절 미수신')
  if (values?.state !== 1) reasons.push(values?.state == null ? '상태 미확인' : '대기 상태 아님')
  if (values?.mode !== 1) reasons.push(values?.mode === 0 ? '수동 모드' : '자동 모드 미확인')
  if (reasons.length) return reasons.join(' · ')
  if (!eq.token) return eq.reason ?? '명령 승인 정보 미수신'
  if (eq.paused) return '일시정지 중'
  if (eq.target || eq.lifting) return '이전 이동의 목표 도달 확인 중'
  if (eq.speed == null) return '속도 적용 필요 · 슬라이더 설정 후 속도 적용'
  if (eq.speed === 0) return '적용 속도 0%'
  return eq.speed === speed ? '' : `설정 ${speed}%와 승인 속도 ${eq.speed}% 불일치`
}

export function EquipmentControls() {
  const { adapter } = useKitchen()
  const reading = useOutletContext<RealReading>()
  const eq = reading?.equipment
  const values = reading?.telemetry?.values
  const [speed, setSpeed] = useState(0)
  const [pending, setPending] = useState(false)
  const [confirm, setConfirm] = useState('')
  const [result, setResult] = useState('')
  const live = !!(reading?.ready && !reading.disconnected && reading.pcAuthority && eq?.token && !pending)
  const idle = live && values?.state === 1 && !eq?.paused && !eq?.target && !eq?.lifting
  // ROS motions keep the controller state at STANDBY, so the bridge's own moves count as moving.
  const moving = values?.state === 2 || !!eq?.target || !!eq?.lifting
  const homeReady = eq?.homeMode === 'joint'  // HOME goes straight to the HOME joints, no lift
  const reason = homeReason(reading, speed)
  const move = !reason && idle && values?.mode === 1 && speed > 0 && eq?.speed === speed

  useEffect(() => {
    if (!live || (confirm.startsWith('J') || confirm.startsWith('HOME')) && !move) setConfirm('')
    const timer = window.setTimeout(() => setConfirm(''), 5000)
    return () => window.clearTimeout(timer)
  }, [confirm, live, move])

  async function send(action: EquipmentAction, label: string, value?: number) {
    if (!adapter.realRobotStop || !live || !eq?.token) return
    if (action !== 'pause' && action !== 'speed' && label !== confirm) {
      setConfirm(label)
      return
    }
    setConfirm('')
    setPending(true)
    const response = await adapter.realRobotStop.control(eq.token, action, value).catch(() => 'unconfirmed')
    setResult(label + ' · ' + (messages[response] ?? '응답 미확인 · 현장 확인 필요'))
    setPending(false)
  }
  return <section className="paper hmi-panel">
    <div className="actions">
      <Button disabled={!idle || values?.mode === 0} onClick={() => send('manual','수동')}>수동</Button>
      <Button disabled={!idle || values?.mode === 1} onClick={() => send('auto','자동')}>자동</Button>
      <Button disabled={!move || !homeReady} onClick={() => send('home_lift','HOME · 관절 → [0, 0, 90, 0, 90, 0]° · 속도 ' + (eq?.homeSpeed ?? 50) + '%')}>HOME</Button>
      <Button disabled={!live || !moving || eq?.paused} onClick={() => send('pause','STOP')}>STOP</Button>
      <Button disabled={!live || !eq?.paused || eq.speed === 0} onClick={() => send('resume','START')}>START</Button>
    </div>
    <div className="equipment-grid">
      <div className="joint-list">
        {Array.from({length:6}, (_,i) => <div key={i}>
          <strong>J{i+1}</strong>
          <Button aria-label={'J'+(i+1)+' −1°'} disabled={!move} onClick={() => send('step', 'J'+(i+1)+' −1°',-i-1)}>−</Button>
          <span>{reading?.joints?.[i]?.toFixed(2) ?? '—'}°</span>
          <Button aria-label={'J'+(i+1)+' +1°'} disabled={!move} onClick={() => send('step', 'J'+(i+1)+' +1°',i+1)}>+</Button>
        </div>)}
      </div>
      <div className="equipment-speed">
        <output>설정 {speed}%</output>
        <input type="range" min={0} max={100} value={speed} aria-label="실기 속도" disabled={!live}
          onChange={e => { setConfirm(''); setSpeed(Number(e.target.value)) }}
          onPointerUp={e => send('speed', '속도 '+e.currentTarget.value+'%', Number(e.currentTarget.value))} />
        <Button disabled={!live} onClick={() => send('speed','속도 '+speed+'%',speed)}>속도 적용</Button>
      </div>
    </div>
    <p role="status">{confirm ? confirm+' · 미전송 · 경로 확인 후 5초 안에 같은 버튼으로 확인' : pending ? '요청 중' : result}</p>
    {!pending && !confirm && <p>{eq?.homeError ?? eq?.task ?? (reason ? 'HOME 불가 · ' + reason : !homeReady ? 'HOME 불가 · 관절 직행 HOME 브리지 필요' : '관절 이동 승인 속도 ' + eq?.speed + '%')}</p>}
    <p>0%는 신규 이동 차단 · 이동 중 일시정지 요청 · 외부 프로그램 별도 관리</p>
  </section>
}
