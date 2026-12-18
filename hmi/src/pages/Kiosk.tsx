import { ArrowRight } from 'lucide-react'
import { useRef, useState } from 'react'
import { useNavigate } from 'react-router-dom'
import { useKitchen } from '../adapter'
import takoyakiIcon from '../assets/takoyaki.webp'
import { MAX_ORDER_ITEMS, menus, money } from '../domain/simulation'
import { Button, Heading } from '../ui'

const menu = menus.tako
const orderLabel = import.meta.env.VITE_DOOSAN_REAL_STOP === '1' ? '주문하기' : '모의 주문하기'

/** 메뉴와 수량별 합계를 표시하고 주문을 접수하면 해당 주문의 상세 화면으로 이동한다. */
export function Kiosk() {
  const { adapter } = useKitchen()
  const navigate = useNavigate()
  const [quantity, setQuantity] = useState(1)
  const [notice, setNotice] = useState('')
  const [submitting, setSubmitting] = useState(false)
  const submittingRef = useRef(false)
  const request = useRef<{ quantity: number; key: string } | null>(null)

  /** 연속 클릭을 막고, 같은 수량으로 실패한 주문을 재시도할 때 요청 키를 재사용해 중복 접수를 방지한다. */
  async function placeOrder() {
    if (submittingRef.current) return
    submittingRef.current = true
    setSubmitting(true)
    setNotice('')
    if (request.current?.quantity !== quantity) {
      request.current = { quantity, key: crypto.getRandomValues(new Uint32Array(4)).join('-') }
    }
    try {
      const id = await adapter.submit([{ menu: 'tako', option: menu.options[0], qty: quantity }], request.current.key)
      navigate('/orders/' + id)
    } catch (error) {
      setNotice(error instanceof Error ? error.message : '주문에 실패했습니다. 다시 시도해 주세요.')
    } finally {
      submittingRef.current = false
      setSubmitting(false)
    }
  }

  return <main className="customer-content kiosk">
    <section className="paper kiosk-grid" aria-label="타코야키 주문">
      <div className="menupic">
        <span aria-hidden="true">{menu.jp}</span>
        <img src={takoyakiIcon} alt="" />
      </div>
      <div className="order-details">
        <Heading title={menu.name} subtitle={menu.detail} />
        <div className="serving"><span>{menu.options[0]} 소스 · 한 알</span><strong>{money(menu.price)}</strong></div>
        <div className="quantity-row">
          <div>수량 (알)<small>1~{MAX_ORDER_ITEMS}알</small></div>
          <div className="stepper">
            <Button variant="step" aria-label="수량 줄이기" disabled={submitting || quantity <= 1} onClick={() => setQuantity(quantity - 1)}>−</Button>
            <output aria-label="수량">{quantity}</output>
            <Button variant="step" aria-label="수량 늘리기" disabled={submitting || quantity >= MAX_ORDER_ITEMS} onClick={() => setQuantity(quantity + 1)}>+</Button>
          </div>
        </div>
        <div className="total" aria-live="polite"><span>합계</span><strong>{money(menu.price * quantity)}</strong></div>
        {notice && <p className="notice" role="alert">{notice}</p>}
        <Button variant="primary wide" icon={ArrowRight} disabled={submitting} onClick={placeOrder}>
          {submitting ? '주문 접수 중…' : orderLabel}
        </Button>
      </div>
    </section>
  </main>
}
