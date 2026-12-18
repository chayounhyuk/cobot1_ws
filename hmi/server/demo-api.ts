import { operatorData, virtualPose } from './operator'
import { mkdirSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { DatabaseSync } from 'node:sqlite'
import type { IncomingMessage, ServerResponse } from 'node:http'
import type { Plugin, PreviewServer, ViteDevServer } from 'vite'
import { acceptOrder, advance, applyCommand, type Command } from '../src/domain/controls'
import { applyRobotEvent, parseRobotEvent } from '../src/domain/robotProgress'
import { initialSnapshot, log, type Alarm, type Event, type Order, type OrderLine, type Snapshot } from '../src/domain/simulation'

type Runtime = Omit<Snapshot, 'orders' | 'logs' | 'alarms'>
type Payload =
  | { action: 'submit'; lines: OrderLine[]; requestKey: string }
  | { action: 'command'; command: Command }
  | { action: 'robot'; event: unknown }

const endpoint = '/api/kitchen'
const schema = [
  'CREATE TABLE IF NOT EXISTS runtime (id INTEGER PRIMARY KEY CHECK (id = 1), snapshot TEXT NOT NULL, last_tick INTEGER NOT NULL)',
  'CREATE TABLE IF NOT EXISTS orders (id TEXT PRIMARY KEY, created_at TEXT NOT NULL, amount INTEGER NOT NULL, details TEXT NOT NULL)',
  'CREATE TABLE IF NOT EXISTS events (id INTEGER PRIMARY KEY, order_id TEXT REFERENCES orders(id), occurred_at TEXT NOT NULL, severity TEXT NOT NULL, scope TEXT NOT NULL, details TEXT NOT NULL)',
  'CREATE TABLE IF NOT EXISTS alarms (id INTEGER PRIMARY KEY, order_id TEXT REFERENCES orders(id), occurred_at TEXT NOT NULL, acknowledged_at TEXT, cleared_at TEXT, details TEXT NOT NULL)',
  'CREATE INDEX IF NOT EXISTS events_by_order ON events(order_id, id)',
].join(';\n')

function createStore(file: string) {
  mkdirSync(dirname(file), { recursive: true })
  const db = new DatabaseSync(file)
  db.exec('PRAGMA busy_timeout = 2000; PRAGMA journal_mode = WAL; PRAGMA foreign_keys = ON;')
  db.exec(schema)

  const readRuntime = db.prepare('SELECT snapshot, last_tick FROM runtime WHERE id = 1')
  const readOrders = db.prepare('SELECT details FROM orders ORDER BY rowid')
  const readEvents = db.prepare('SELECT details FROM events ORDER BY id DESC')
  const readAlarms = db.prepare('SELECT details FROM alarms ORDER BY id DESC')
  const saveRuntime = db.prepare('INSERT INTO runtime VALUES (1, ?, ?) ON CONFLICT(id) DO UPDATE SET snapshot = excluded.snapshot, last_tick = excluded.last_tick')
  const saveOrder = db.prepare('INSERT INTO orders VALUES (?, ?, ?, ?) ON CONFLICT(id) DO UPDATE SET details = excluded.details')
  const saveEvent = db.prepare('INSERT INTO events VALUES (?, ?, ?, ?, ?, ?) ON CONFLICT(id) DO NOTHING')
  const saveAlarm = db.prepare('INSERT INTO alarms VALUES (?, ?, ?, ?, ?, ?) ON CONFLICT(id) DO UPDATE SET acknowledged_at = excluded.acknowledged_at, cleared_at = excluded.cleared_at, details = excluded.details')

  function readDetails<T>(statement: ReturnType<DatabaseSync['prepare']>) {
    return statement.all().map(row => JSON.parse(String(row.details)) as T)
  }

  function read() {
    const row = readRuntime.get()
    if (!row) return { snapshot: initialSnapshot(), lastTick: 0 }
    const runtime: Runtime = JSON.parse(String(row.snapshot))
    const snapshot: Snapshot = {
      ...runtime,
      orders: readDetails<Order>(readOrders),
      logs: readDetails<Event>(readEvents),
      alarms: readDetails<Alarm>(readAlarms),
    }
    return { snapshot, lastTick: Number(row.last_tick) }
  }

  function persist(snapshot: Snapshot, previous: Snapshot, lastTick: number, reset: boolean) {
    if (reset) db.exec('DELETE FROM alarms; DELETE FROM events; DELETE FROM orders;')
    const { orders, logs, alarms, ...runtime } = snapshot
    const priorOrders = new Map(previous.orders.map(order => [order.id, JSON.stringify(order)]))
    for (const order of orders) {
      const details = JSON.stringify(order)
      if (reset || priorOrders.get(order.id) !== details) saveOrder.run(order.id, order.acceptedAt, order.amount, details)
    }
    for (const event of logs) {
      if (reset || event.id >= previous.nextEvent) {
        saveEvent.run(event.id, event.orderId ?? null, event.time, event.kind, event.scope, JSON.stringify(event))
      }
    }
    const priorAlarms = new Map(previous.alarms.map(alarm => [alarm.id, JSON.stringify(alarm)]))
    for (const alarm of alarms) {
      const details = JSON.stringify(alarm)
      if (reset || priorAlarms.get(alarm.id) !== details) {
        saveAlarm.run(alarm.id, alarm.orderId ?? null, alarm.openedAt, alarm.acknowledgedAt, alarm.clearedAt, details)
      }
    }
    saveRuntime.run(JSON.stringify(runtime), lastTick)
  }

  function transaction<T>(operation: () => T, write = true) {
    db.exec(write ? 'BEGIN IMMEDIATE' : 'BEGIN')
    try {
      const result = operation()
      db.exec('COMMIT')
      return result
    } catch (error) {
      db.exec('ROLLBACK')
      throw error
    }
  }

  transaction(() => {
    if (readRuntime.get()) return
    const state = initialSnapshot()
    persist(state, state, Date.now(), true)
  })
  // KITCHEN_PROGRESS=robot: steps move only on robot reports. Default time: the recipe clock, as before.
  transaction(() => {
    const { snapshot, lastTick } = read()
    const source = process.env.KITCHEN_PROGRESS === 'robot' ? 'robot' : 'time'
    if ((snapshot.progressSource ?? 'time') === source) return
    const next = structuredClone(snapshot)
    next.progressSource = source
    log(next, source === 'robot' ? '공정 진행 = 로봇 보고 기준' : '공정 진행 = 예상 시간 기준', 'info', 'system')
    next.revision = snapshot.revision + 1
    persist(next, snapshot, lastTick, false)
  })

  return {
    snapshot: () => transaction(() => read().snapshot, false),
    close: () => db.close(),
    tick() {
      transaction(() => {
        const { snapshot, lastTick } = read()
        const now = Date.now()
        if (now - lastTick < 950) return
        const next = advance(snapshot)
        if (next === snapshot) return
        next.revision = snapshot.revision + 1
        persist(next, snapshot, now, false)
      })
    },
    mutate(payload: Payload) {
      return transaction(() => {
        const { snapshot, lastTick } = read()
        let next = structuredClone(snapshot)
        let id: string | undefined
        let reset = false
        switch (payload?.action) {
          case 'submit':
            id = acceptOrder(next, payload.lines, payload.requestKey).id
            if (next.nextOrder === snapshot.nextOrder) return { snapshot, id }
            break
          case 'robot':
            applyRobotEvent(next, parseRobotEvent(payload.event))
            break
          case 'command':
            next = applyCommand(snapshot, payload.command)
            if (next === snapshot) return { snapshot }
            reset = payload.command.type === 'reset'
            break
          default:
            throw new Error('요청 동작을 확인해 주세요.')
        }
        next.revision = snapshot.revision + 1
        persist(next, snapshot, lastTick, reset)
        return { snapshot: next, id }
      })
    },
  }
}

async function jsonBody(request: IncomingMessage): Promise<Payload> {
  const contentType = String(request.headers['content-type']).split(';')[0].trim()
  if (contentType !== 'application/json') throw new Error('JSON 요청이 필요해요.')
  const chunks: Buffer[] = []
  let bytes = 0
  for await (const chunk of request) {
    const buffer = Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk)
    bytes += buffer.length
    if (bytes > 16_384) throw new Error('요청이 너무 커요.')
    chunks.push(buffer)
  }
  return JSON.parse(Buffer.concat(chunks).toString('utf8'))
}

function respond(response: ServerResponse, status: number, data: unknown) {
  response.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' })
  response.end(JSON.stringify(data))
}

export function kitchenDemoApi(): Plugin {
  function configure(server: ViteDevServer | PreviewServer) {
    const file = resolve(process.env.KITCHEN_DB_PATH ?? '.data/robot-kitchen.sqlite')
    // REAL waits for the operator's START; mock and virtual keep starting orders on arrival.
    const store = createStore(file)
    const timer = setInterval(() => {
      try { store.tick() }
      catch (error) { server.config.logger.error('ROBOT KITCHEN DB: ' + String(error)) }
    }, 1000)
    timer.unref()
    server.httpServer?.once('close', () => {
      clearInterval(timer)
      store.close()
    })
    server.middlewares.use((request, response, next) => {
      const path = request.url?.split('?')[0]
      if (path === endpoint + '/operator' && request.method === 'GET') {
        try { respond(response, 200, operatorData(store.snapshot())) }
        catch { respond(response, 500, { error: '운영 상태 조회 실패' }) }
        return
      }
      if (path === endpoint + '/virtual-pose' && request.method === 'POST') {
        void jsonBody(request).then(input => respond(response, 200, virtualPose(input)))
          .catch(error => respond(response, 400, { error: error.message }))
        return
      }
      if (path !== endpoint) return next()
      if (request.method === 'GET') {
        try { respond(response, 200, { snapshot: store.snapshot() }) }
        catch (error) {
          server.config.logger.error('ROBOT KITCHEN DB: ' + String(error))
          respond(response, 500, { error: '주문 DB를 읽지 못했어요.' })
        }
        return
      }
      if (request.method !== 'POST') return respond(response, 405, { error: '지원하지 않는 요청이에요.' })
      void (async () => {
        try { respond(response, 200, store.mutate(await jsonBody(request))) }
        catch (error) {
          if (error instanceof Error && 'code' in error && String(error.code).startsWith('ERR_SQLITE')) {
            server.config.logger.error('ROBOT KITCHEN DB: ' + String(error))
            respond(response, 500, { error: '주문 DB에 저장하지 못했어요.' })
          } else respond(response, 400, { error: error instanceof Error ? error.message : '요청을 처리하지 못했어요.' })
        }
      })()
    })
  }

  return { name: 'robot-kitchen-demo-api', configureServer: configure, configurePreviewServer: configure }
}

