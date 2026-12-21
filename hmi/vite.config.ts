import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'
import { kitchenDemoApi } from './server/demo-api'

export default defineConfig(() => {
  const realStop = process.env.VITE_DOOSAN_REAL_STOP === '1'
  const robotApi = '/api/doosan-real-stop'

  return {
    plugins: [react(), kitchenDemoApi()],
    server: realStop ? {
      host: '127.0.0.1', port: 5189, strictPort: true,
      proxy: {
        [robotApi + '/']: {
          target: 'http://127.0.0.1:8768',
          rewrite: path => path.slice(robotApi.length),
        },
      },
    } : undefined,
  }
})
