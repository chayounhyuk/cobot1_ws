import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'
import { viteSingleFile } from 'vite-plugin-singlefile'
import { kitchenDemoApi } from './server/demo-api'

export default defineConfig(({ mode }) => {
  const standalone = mode === 'standalone'
  const virtual = !standalone && process.env.VITE_DOOSAN_VIRTUAL === '1'
  const realStop = !standalone && process.env.VITE_DOOSAN_REAL_STOP === '1'
  if (virtual && realStop) throw new Error('Choose one Doosan mode per HMI server.')

  const robotApi = realStop ? '/api/doosan-real-stop' : '/api/doosan-virtual'

  return {
    plugins: [react(), ...(standalone ? [viteSingleFile()] : [kitchenDemoApi()])],
    server: virtual || realStop ? {
      ...(realStop ? { host: '127.0.0.1', port: 5189, strictPort: true } : {}),
      proxy: {
        [robotApi + '/']: {
          target: realStop ? 'http://127.0.0.1:8768' : 'http://127.0.0.1:8767',
          rewrite: path => path.slice(robotApi.length),
        },
      },
    } : undefined,
    build: {
      outDir: standalone ? 'dist/standalone' : 'dist',
    },
  }
})
