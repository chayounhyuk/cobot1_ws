import { createRoot } from 'react-dom/client'
import { BrowserRouter, Navigate, Route, Routes } from 'react-router-dom'
import { createKitchenAdapter, KitchenProvider } from './adapter'
import { Layout } from './ui'
import { Kiosk } from './pages/Kiosk'
import { Orders } from './pages/Orders'
import './styles.css'

const adapter = createKitchenAdapter()

createRoot(document.getElementById('root')!).render(
  <KitchenProvider adapter={adapter}>
    <BrowserRouter future={{ v7_startTransition: true, v7_relativeSplatPath: true }}>
      <Routes>
        <Route element={<Layout />}>
          <Route index element={<Navigate to="/kiosk" replace />} />
          <Route path="/kiosk" element={<Kiosk />} />
          <Route path="/orders" element={<Orders />} />
          <Route path="/orders/:id" element={<Orders />} />
        </Route>
        <Route path="*" element={<Navigate to="/kiosk" replace />} />
      </Routes>
    </BrowserRouter>
  </KitchenProvider>,
)
