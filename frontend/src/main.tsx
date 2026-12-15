import { createRoot } from 'react-dom/client'
import { BrowserRouter, HashRouter, Navigate, Route, Routes } from 'react-router-dom'
import { createKitchenAdapter, KitchenProvider } from './adapter'
import { Layout } from './ui'
import { Kiosk } from './pages/Kiosk'
import { Orders } from './pages/Orders'
import { Dashboard, Settings } from './pages/Admin'
import { History, Monitor } from './pages/Operations'
import './styles.css'
import './robot-workspace.css'

const Router = window.location.protocol === 'file:' ? HashRouter : BrowserRouter
const adapter = createKitchenAdapter()

createRoot(document.getElementById('root')!).render(
  <KitchenProvider adapter={adapter}>
    <Router future={{ v7_startTransition: true, v7_relativeSplatPath: true }}>
      <Routes>
        <Route element={<Layout />}>
          <Route index element={<Navigate to="/kiosk" replace />} />
          <Route path="/kiosk" element={<Kiosk />} />
          <Route path="/orders" element={<Orders />} />
          <Route path="/orders/:id" element={<Orders />} />
        </Route>
        <Route path="/admin" element={<Layout operator />}>
          <Route index element={<Dashboard />} />
          <Route path="schedule" element={<Navigate to="/admin" replace />} />
          <Route path="monitor" element={<Monitor />} />
          <Route path="history" element={<History />} />
          <Route path="settings" element={<Settings />} />
        </Route>
        <Route path="*" element={<Navigate to="/kiosk" replace />} />
      </Routes>
    </Router>
  </KitchenProvider>,
)

