import { createRoot } from 'react-dom/client'
import { BrowserRouter, HashRouter, Navigate, Route, Routes } from 'react-router-dom'
import { createKitchenAdapter, KitchenProvider } from './adapter'
import { Layout } from './ui'
import { Kiosk } from './pages/Kiosk'
import { Orders } from './pages/Orders'
// The operator HMI is the PyQt app in desktop/ (team decision 2026-12-16). The web keeps only the customer
// kiosk and order status; src/pages/Admin.tsx and Operations.tsx stay in the tree but are not routed.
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
        <Route path="*" element={<Navigate to="/kiosk" replace />} />
      </Routes>
    </Router>
  </KitchenProvider>,
)

