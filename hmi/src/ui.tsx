import { ArrowRight, Check, Menu, Ticket, type LucideIcon } from 'lucide-react'
import { useEffect, useRef, type ButtonHTMLAttributes, type ReactNode } from 'react'
import { Link, NavLink, Outlet, useLocation } from 'react-router-dom'

interface ButtonProps extends ButtonHTMLAttributes<HTMLButtonElement> {
  variant?: string
  icon?: LucideIcon
}

/** 수량 변경과 주문 접수에 쓰는 버튼으로, 클릭 처리와 비활성화 조건은 호출하는 화면에서 지정한다. */
export function Button({ variant = 'outline', className = '', icon: Icon, children, ...props }: ButtonProps) {
  return <button type="button" className={'btn ' + variant + ' ' + className} {...props}>
    {Icon && <Icon size={18} aria-hidden="true" />}{children}
  </button>
}

/** 메뉴로 돌아가는 등 화면을 이동하는 링크에 공통 버튼 스타일과 아이콘을 적용한다. */
export function ActionLink({ to, children, icon: Icon = ArrowRight, variant = 'outline' }: {
  to: string
  children: ReactNode
  icon?: LucideIcon
  variant?: string
}) {
  return <Link to={to} className={'btn ' + variant}><Icon size={18} aria-hidden="true" />{children}</Link>
}

/** 주문 상태를 색상과 텍스트로 함께 표시한다. */
export function Flag({ children, kind = 'info' }: {
  children: ReactNode
  kind?: 'info' | 'warn' | 'done' | 'error'
}) {
  return <span className={'flag ' + kind}><i aria-hidden="true" />{children}</span>
}

/** 화면 제목과 선택적인 설명, 동작 버튼을 배치한다. 화면 전환 시 제목으로 포커스를 옮길 수 있다. */
export function Heading({ title, subtitle, action }: { title: string; subtitle?: string; action?: ReactNode }) {
  return <div className="heading">
    <div><h1 tabIndex={-1}>{title}</h1>{subtitle && <p>{subtitle}</p>}</div>
    {action}
  </div>
}

/** 주문번호를 아직 입력하지 않았거나 일치하는 주문이 없을 때 안내와 이동 버튼을 보여 준다. */
export function EmptyView({ title, children, actions }: { title: string; children: ReactNode; actions: ReactNode }) {
  return <section className="paper empty-view">
    <div className="title-icon"><Ticket size={24} aria-hidden="true" /></div>
    <h2>{title}</h2><p>{children}</p><div className="actions">{actions}</div>
  </section>
}

const customerNav = [
  { url: '/kiosk', label: '메뉴 주문', icon: Menu },
  { url: '/orders', label: '주문 현황', icon: Ticket },
]

/** 주문과 조회 화면이 공유하는 메뉴를 구성하고 경로가 바뀌면 화면 상단과 제목으로 이동한다. */
export function Layout() {
  const { pathname } = useLocation()
  const app = useRef<HTMLDivElement>(null)
  const initialPath = useRef(pathname)

  useEffect(() => {
    if (initialPath.current === pathname) return
    initialPath.current = pathname
    window.scrollTo(0, 0)
    app.current?.querySelector('h1')?.focus({ preventScroll: true })
  }, [pathname])

  return <div ref={app} className="app customer">
    <header className="header"><div className="top">
      <Link className="brand" to="/kiosk" aria-label="ROBOT KITCHEN 홈">
        <span className="brandmark" aria-hidden="true">🐙</span>
        <span><strong>ROBOT KITCHEN</strong><small>ロボットキッチン</small></span>
      </Link>
      <nav className="tabs" aria-label="고객 메뉴">
        {customerNav.map(({ url, label, icon: Icon }) =>
          <NavLink key={url} to={url} className={({ isActive }) => 'nav-item' + (isActive ? ' on' : '')}>
            <Icon size={17} aria-hidden="true" />{label}
          </NavLink>,
        )}
      </nav>
    </div></header>
    <Outlet />
    <footer className="footer"><span aria-hidden="true" /><span className="footer-brand">ROBOT KITCHEN</span></footer>
  </div>
}

/** 완료된 조리 단계에서 순서 번호를 대신하는 체크 표시다. */
export function CheckIcon({ size = 17 }: { size?: number }) {
  return <Check size={size} aria-hidden="true" />
}
