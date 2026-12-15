import { Pause, Play } from 'lucide-react'
import { useKitchen } from '../adapter'
import { activeOrders, motionBlocked } from '../domain/simulation'
import { Button } from '../ui'

export function AdminControls() {
  const { adapter, snapshot, connection } = useKitchen()
  const running = snapshot.mode === 'running'
  const disabled = !connection.online || !activeOrders(snapshot).length
  return <div className="actions">
    <Button icon={Pause} disabled={disabled || !running} onClick={() => adapter.command({ type: 'pause' })}>일시정지</Button>
    <Button icon={Play} disabled={disabled || running || motionBlocked(snapshot) || snapshot.operatingMode !== 'auto'}
      onClick={() => adapter.command({ type: 'resume' })}>재개</Button>
  </div>
}
