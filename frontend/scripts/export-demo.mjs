import { copyFile } from 'node:fs/promises'

await copyFile(
  new URL('../dist/standalone/index.html', import.meta.url),
  new URL('../robot-kitchen-demo.html', import.meta.url),
)
