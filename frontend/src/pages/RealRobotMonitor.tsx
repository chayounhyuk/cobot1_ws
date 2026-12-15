import { useEffect, useState } from 'react'
import { useOutletContext } from 'react-router-dom'
import type { JointAngles } from '../domain/m0609'
import { Button, Flag, type RealReading } from '../ui'
import { RobotScene } from './RobotScene'

export function RealRobotMonitor() {
  const reading = useOutletContext<RealReading>()
  const [lastReading, setLastReading] = useState<RealReading>(null)
  const [camera, setCamera] = useState(0)
  const fresh = reading?.joints?.length === 6 && reading.joints.every(Number.isFinite)

  useEffect(() => {
    if (fresh) setLastReading(reading)
  }, [fresh, reading])

  const displayed = fresh ? reading : lastReading
  const degrees = displayed?.joints
  const joints = degrees?.map(angle => angle * Math.PI / 180) as JointAngles | undefined

  return <section className="paper hmi-panel real-monitor">
    <div className="real-monitor-heading">
      <h2>M0609 관절 모니터</h2>
      <Flag kind={fresh ? 'done' : degrees ? 'warn' : 'error'}>
        {fresh ? '관절 데이터 수신 중' : degrees ? '마지막 수신 자세' : '관절 데이터 수신 대기'}
      </Flag>
    </div>
    <div className="real-monitor-grid">
      <div>
        {joints
          ? <div className="real-monitor-viewport"><RobotScene joints={joints} resetKey={camera} label={fresh ? '실기 M0609 관절 자세' : '실기 M0609 마지막 수신 자세'} /></div>
          : <p>관절 데이터가 들어오면 3D 자세를 표시해요.</p>}
        {joints && <Button onClick={() => setCamera(camera + 1)}>시점 초기화</Button>}
      </div>
      <div>
        <dl className="hmi-metrics">
          <div><dt>실기 ROS 응답</dt><dd>{reading?.disconnected ? '연결 끊김' : reading?.ready ? '응답 중' : '미확인'}</dd></div>
          <div><dt>화면 마지막 수신</dt><dd>{displayed?.time ?? '—'}</dd></div>
          {Array.from({ length: 6 }, (_, index) => <div key={index}>
            <dt>J{index + 1}</dt>
            <dd>{degrees ? Number(degrees[index].toFixed(2)).toFixed(2) + '°' : '—'}</dd>
          </div>)}
        </dl>
        <p>3D 팔 자세는 실기 관절값을 사용해요. 그리퍼 형상은 참고용이에요.</p>
        <p>관절값과 제어권은 실기 브리지에서 수신합니다.</p>
      </div>
    </div>
  </section>
}
