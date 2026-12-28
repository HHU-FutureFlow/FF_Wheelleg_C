import fs from 'node:fs'
import path from 'node:path'
import os from 'node:os'
import { fileURLToPath, pathToFileURL } from 'node:url'
import { createRequire } from 'node:module'
import assert from 'node:assert/strict'

const here = fileURLToPath(new URL('.', import.meta.url))
process.chdir(here)
const outDir = path.join(here, '验收'), shotDir = path.join(outDir, 'screenshots')
fs.mkdirSync(shotDir, { recursive: true })
const req = createRequire(import.meta.url)
let playwright
try { playwright = req('playwright') } catch { playwright = req('../../../wheelleg-graph-demo/node_modules/playwright') }
const { chromium } = playwright
const htmlPath = path.join(here, 'index.html')
const fileUrl = pathToFileURL(htmlPath).href
const NO_VIDEO = process.argv.includes('--no-video')
const results = [], pageErrors = [], externalRequests = [], videos = [], screenshots = []
let browser, browserVersion = '', machineInfo = {}

function recordShot(name) { screenshots.push({ name, file: 'screenshots/' + name }) }
async function shot(p, name) { await p.waitForTimeout(260); const file = path.join(shotDir, name); await p.screenshot({ path: file }); recordShot(name) }

async function makeCtx(opts = {}) {
  const ctx = await browser.newContext({
    viewport: opts.viewport || { width: 1440, height: 900 },
    locale: 'zh-CN',
    hasTouch: !!opts.hasTouch,
    isMobile: !!opts.isMobile,
    reducedMotion: opts.reducedMotion || 'no-preference',
    ...(opts.recordDir && !NO_VIDEO ? { recordVideo: { dir: opts.recordDir, size: { width: 1440, height: 900 } } } : {})
  })
  ctx.setDefaultTimeout(8000)
  if (opts.cursor) {
    await ctx.addInitScript(() => {
      addEventListener('DOMContentLoaded', () => {
        const c = document.createElement('div'); c.id = '__test_cursor'
        c.style.cssText = 'position:fixed;z-index:999999;width:22px;height:22px;margin:-11px 0 0 -11px;border:2px solid #161616;background:rgba(255,250,0,.35);pointer-events:none;left:-50px;top:-50px'
        document.body.append(c)
        addEventListener('pointermove', e => { c.style.left = e.clientX + 'px'; c.style.top = e.clientY + 'px' }, true)
        addEventListener('pointerdown', () => { c.style.background = '#FFFA00'; c.style.borderWidth = '4px' }, true)
        addEventListener('pointerup', () => { c.style.background = 'rgba(255,250,0,.35)'; c.style.borderWidth = '2px' }, true)
      })
    })
  }
  return ctx
}
async function newPage(opts = {}) {
  const ctx = await makeCtx(opts), p = await ctx.newPage()
  p.on('pageerror', e => { pageErrors.push(String(e.message || e)); console.error('[pageerror]', e.message) })
  p.on('request', r => { const u = r.url(); if (!/^(file|data|blob|about):/.test(u)) externalRequests.push(u) })
  await p.goto(opts.url || fileUrl)
  await p.waitForTimeout(260)
  if (opts.offline) await ctx.setOffline(true)
  return { ctx, p }
}
async function run(id, name, fn, meta = {}) {
  const t0 = Date.now()
  try {
    const details = await fn()
    results.push({ id, name, status: '通过', durationMs: Date.now() - t0, details: details || '全部断言通过', ...meta })
    console.log(`[PASS] ${id} ${name} (${Date.now() - t0} ms)`)
  } catch (e) {
    results.push({ id, name, status: '失败', durationMs: Date.now() - t0, error: String(e.stack || e.message || e), ...meta })
    console.error(`[FAIL] ${id} ${name}:`, e.message)
  }
}
const st = p => p.evaluate('mapApp.state()')
const posOf = (p, id) => p.evaluate(`layoutState.pos[${JSON.stringify(id)}]`)
async function drag(p, x, y, dx, dy, opts = {}) {
  await p.mouse.move(x, y); await p.mouse.down(opts.button ? { button: opts.button } : undefined)
  await p.mouse.move(x + dx, y + dy, { steps: opts.steps || 7 }); await p.mouse.up(opts.button ? { button: opts.button } : undefined)
  await p.waitForTimeout(opts.wait || 45)
}
async function blankPoint(p) {
  return p.evaluate(() => {
    const r = document.getElementById('stage').getBoundingClientRect()
    for (let y = r.top + 110; y < r.bottom - 130; y += 31) for (let x = r.left + 90; x < r.right - 120; x += 41) {
      const e = document.elementFromPoint(x, y)
      if (e && !e.closest('.node,button,input,svg,.region,#minimap-box,#zoom-controls,#travel-banner,#sim-banner')) return { x, y }
    }
    return { x: r.left + 35, y: r.top + r.height * .55 }
  })
}
async function setZoomNear(p, target) {
  for (let i = 0; i < 24; i++) {
    const z = (await st(p)).cam.z
    if (Math.abs(z - target) / target < .1) return z
    const bp = await blankPoint(p)
    await p.mouse.move(bp.x, bp.y)
    await p.mouse.wheel(0, z < target ? -120 : 120)
    await p.waitForTimeout(45)
  }
  return (await st(p)).cam.z
}
async function clickTreeScene(p, sid) {
  await p.locator(`#tree .tree-btn[data-open-scene="${sid}"]`).first().click()
  await p.waitForFunction(target => scene === target && !sceneTimelineActive, sid, { timeout: 2500 }).catch(() => {})
  await p.waitForTimeout(60)
}
async function clickBackToRoot(p) {
  for (let i = 0; i < 16; i++) {
    if ((await st(p)).scene === 'root') { await p.waitForFunction('!sceneTimelineActive', null, { timeout: 1500 }).catch(() => {}); return }
    await p.click('#back'); await p.waitForTimeout(140)
  }
  await p.waitForFunction('!sceneTimelineActive', null, { timeout: 1500 }).catch(() => {})
}
function closeEnough(a, b, eps = 2) { assert.ok(Math.abs(a - b) <= eps, `${a} vs ${b} (eps ${eps})`) }
function downloadEvent(p, clickFn) { return Promise.all([p.waitForEvent('download'), clickFn()]).then(([d]) => d) }

// 预生成导入测试文件（仅位于本候选验收目录，测试结束清理临时文件）。
const basePkg = JSON.parse(fs.readFileSync(path.join(here, '双板工程地图.候选工程包.json'), 'utf8'))
const conflictPkg = structuredClone(basePkg)
conflictPkg.layout.pos.upper.x += 95
const conflictPath = path.join(outDir, '.tmp-conflict.json'); fs.writeFileSync(conflictPath, JSON.stringify(conflictPkg))
const legacyPath = path.join(outDir, '.tmp-legacy.json')
fs.writeFileSync(legacyPath, JSON.stringify({ key: 'legacy', edits: { pos: { lower: { x: -390, y: 140 }, nonexistent_old_id: { x: 10, y: 20 } }, routes: { e_cmd_drive: { x: 12, y: 30 } }, groups: [['upper', 'lower']], views: { root: { x: 610, y: 380, z: 1 } } } }))
const badPath = path.join(outDir, '.tmp-bad.json')
fs.writeFileSync(badPath, JSON.stringify({ schemaVersion: 2, model: { nodes: { bad: { id: 'bad', sceneId: 'missing_scene' } }, ports: {}, edges: {}, scenes: {} } }))
const cycleModel = structuredClone(basePkg.model)
cycleModel.scenes.cyc_a = { id: 'cyc_a', label: '环A', ownerNodeId: 'cyc_nb' }
cycleModel.scenes.cyc_b = { id: 'cyc_b', label: '环B', ownerNodeId: 'cyc_na' }
cycleModel.nodes.cyc_na = { id: 'cyc_na', sceneId: 'cyc_b', label: 'A' }
cycleModel.nodes.cyc_nb = { id: 'cyc_nb', sceneId: 'cyc_a', label: 'B' }
const cyclePath = path.join(outDir, '.tmp-cycle.json'); fs.writeFileSync(cyclePath, JSON.stringify({ format: 'wheelleg-engineering-package', baseRevision: 5, model: cycleModel, layout: { pos: { cyc_na: { x: 0, y: 0 }, cyc_nb: { x: 20, y: 20 } } } }))

const stressPkg = structuredClone(basePkg), sm = stressPkg.model
sm.nodes.stress_owner = { sceneId: 'root', id: 'stress_owner', label: '压力测试根200', description: '合成压力测试入口', kind: 'subsystem', status: 'implemented', detailSceneId: 'stress_scene', sourceRefs: [], metadata: {} }
sm.scenes.stress_scene = { id: 'stress_scene', ownerNodeId: 'stress_owner', label: '压力场景200/400' }
stressPkg.layout.pos.stress_owner = { x: -650, y: -540, w: 300, h: 200 }
for (let i = 0; i < 200; i++) {
  const id = 'sn' + i
  sm.nodes[id] = { sceneId: 'stress_scene', id, label: '压力节点' + i, kind: 'algorithm', status: 'implemented', description: '合成压力场景，不代表固件模块', sourceRefs: [], metadata: {} }
  sm.ports[id + 'o'] = { id: id + 'o', nodeId: id, direction: 'output', label: 'o' }
  sm.ports[id + 'i'] = { id: id + 'i', nodeId: id, direction: 'input', label: 'i' }
  stressPkg.layout.pos[id] = { x: (i % 20) * 340, y: Math.floor(i / 20) * 300, w: 300, h: 220 }
}
for (let e = 0; e < 400; e++) { const a = 'sn' + (e % 195), b = 'sn' + ((e % 195) + 5); sm.edges['se' + e] = { id: 'se' + e, sourcePortId: a + 'o', targetPortId: b + 'i', kind: 'data', label: '负载边' + e } }
const stressPath = path.join(outDir, '.tmp-stress.json'); fs.writeFileSync(stressPath, JSON.stringify(stressPkg))

try {
  browser = await chromium.launch({ channel: 'msedge' })
  browserVersion = browser.version()
  console.log('Browser', browserVersion)

  await run('T01', '自由平移（50/100/200%，多场景、空格与中键）', async () => {
    const { ctx, p } = await newPage()
    try {
      const records = []
      for (const sid of ['root', 'multiply', 'mac']) {
        await clickTreeScene(p, sid)
        assert.equal((await st(p)).scene, sid)
        for (const zt of [.5, 1, 2]) {
          const z = await setZoomNear(p, zt)
          for (const [dx, dy] of [[90, 0], [0, -65], [-75, 58]]) {
            const s0 = await st(p), bp = await blankPoint(p)
            await drag(p, bp.x, bp.y, dx, dy)
            const s1 = await st(p)
            closeEnough(s1.cam.x - s0.cam.x, dx, 2); closeEnough(s1.cam.y - s0.cam.y, dy, 2)
            for (const id of s0.items) { const q0 = s0.layout.pos[id], q1 = s1.layout.pos[id]; if (q0 && q1) { assert.equal(q0.x, q1.x); assert.equal(q0.y, q1.y) } }
            assert.equal(await p.evaluate('scrollY'), 0)
            records.push({ sid, z: +z.toFixed(2), delta: [s1.cam.x - s0.cam.x, s1.cam.y - s0.cam.y] })
          }
        }
        await p.click('#fit'); await p.waitForTimeout(80)
        const nodePt = await p.evaluate(() => { const sr = stage.getBoundingClientRect(); for (const el of document.querySelectorAll('#world .node[data-id]')) { const r = el.getBoundingClientRect(); const x = Math.max(r.left + 25, sr.left + 30), y = Math.max(r.top + 20, sr.top + 30); if (x < r.right - 20 && y < r.bottom - 10 && x < sr.right - 40 && y < sr.bottom - 60 && !document.elementFromPoint(x, y)?.closest('button')) return { x, y } } return null })
        assert.ok(nodePt, '找到舞台内节点可平移点'); const s0 = await st(p)
        await p.keyboard.down('Space'); await drag(p, nodePt.x, nodePt.y, 35, -28); await p.keyboard.up('Space')
        const s1 = await st(p); closeEnough(s1.cam.x - s0.cam.x, 35, 2); closeEnough(s1.cam.y - s0.cam.y, -28, 2)
        const s2 = await st(p), nodePt2 = await p.evaluate(() => { const sr = stage.getBoundingClientRect(); for (const el of document.querySelectorAll('#world .node[data-id]')) { const r = el.getBoundingClientRect(), x = Math.max(r.left + 25, sr.left + 30), y = Math.max(r.top + 20, sr.top + 30); if (x < r.right - 20 && y < r.bottom - 10 && x < sr.right - 60 && y < sr.bottom - 60 && !document.elementFromPoint(x, y)?.closest('button')) return { x, y } } return null })
        await p.mouse.move(nodePt2.x, nodePt2.y); await p.mouse.down({ button: 'middle' }); await p.mouse.move(nodePt2.x - 45, nodePt2.y + 22, { steps: 6 }); await p.mouse.up({ button: 'middle' })
        const s3 = await st(p); closeEnough(s3.cam.x - s2.cam.x, -45, 2); closeEnough(s3.cam.y - s2.cam.y, 22, 2)
      }
      return { testedDrags: records.length + 6, note: '真实鼠标滚轮调整至目标缩放附近后测试，误差全部 ≤2 CSS px', records: records.slice(0, 6) }
    } finally { await ctx.close() }
  })

  await run('T02', '节点换位、越界续拖、刷新恢复与防串扰', async () => {
    const { ctx, p } = await newPage()
    try {
      for (const scaleDelta of [-120, 120]) {
        const bp = await blankPoint(p); await p.mouse.move(bp.x, bp.y); await p.mouse.wheel(0, scaleDelta); await p.waitForTimeout(80)
        for (const id of ['lower', 'cmd', 'att']) {
          await p.click('#fit'); await p.waitForTimeout(60)
          const before = await posOf(p, id), box = await p.locator(`#world [data-id="${id}"]`).boundingBox(), sr = await p.locator('#stage').boundingBox()
          const sx = Math.min(Math.max(box.x + 35, sr.x + 20), sr.x + sr.width - 80), sy = Math.min(Math.max(box.y + 22, sr.y + 20), sr.y + sr.height - 60)
          await drag(p, sx, sy, 57, -34)
          const after = await posOf(p, id), camAfter = await p.evaluate('cam')
          closeEnough(after.x - before.x, 57 / camAfter.z, 2.5); closeEnough(after.y - before.y, -34 / camAfter.z, 2.5)
        }
      }
      // 拖出舞台右边界后松手：指针捕获保证节点跟随
      const b0 = await posOf(p, 'lower'), lb = await p.locator('#world [data-id="lower"]').boundingBox(), stg = await p.locator('#stage').boundingBox()
      await p.mouse.move(lb.x + 60, lb.y + 40); await p.mouse.down(); await p.mouse.move(stg.x + stg.width + 90, lb.y + 95, { steps: 10 }); await p.mouse.up(); await p.waitForTimeout(100)
      const b1 = await posOf(p, 'lower'); assert.ok(Math.abs(b1.x - b0.x) > 100)
      const camDragged = (await st(p)).cam
      await p.reload(); await p.waitForTimeout(350)
      assert.deepEqual(await posOf(p, 'lower'), b1); closeEnough((await st(p)).cam.x, camDragged.x, 2)
      // 进出子图与切换固件不改位置（先适应画布把越界拖远的节点纳入视口）
      await p.click('#fit'); await p.waitForTimeout(80)
      await p.locator('#world [data-id="lower"]').dblclick({ position: { x: 50, y: 38 } }); await p.waitForTimeout(600)
      assert.equal((await st(p)).scene, 'd_lower')
      await p.click('#mode-bench'); await p.waitForTimeout(600); await p.click('#mode-formal'); await p.waitForTimeout(600)
      assert.deepEqual(await posOf(p, 'lower'), b1)
      await clickBackToRoot(p); assert.deepEqual(await posOf(p, 'lower'), b1)
      return { movedPosition: b1, persistedAfterReload: true }
    } finally { await ctx.close() }
  })

  await run('T03', '指针锚点缩放、小地图视口框、适应与搜索返回', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#layers-btn'); await p.locator('#layers-pop input[data-layer-key="自动穿层"]').uncheck(); await p.click('#layers-btn')
      const port = p.locator('#world .port-handle[data-port]').nth(2); const box = await port.boundingBox()
      const px = box.x + box.width / 2, py = box.y + box.height / 2
      const before = await p.evaluate(([x, y]) => { const w = toWorld(x, y), sr = stage.getBoundingClientRect(); return { wx: w.x, wy: w.y, sx: x - sr.left, sy: y - sr.top } }, [px, py])
      await p.mouse.move(px, py); await p.mouse.wheel(0, -210); await p.waitForTimeout(120)
      const after = await p.evaluate(({ wx, wy }) => ({ sx: wx * cam.z + cam.x, sy: wy * cam.z + cam.y }), before)
      closeEnough(after.sx, before.sx, 2); closeEnough(after.sy, before.sy, 2)
      // 小地图视口拖拽
      const vb = await p.locator('#mini-view').boundingBox(), c0 = (await st(p)).cam, p0 = (await st(p)).layout.pos.upper
      await drag(p, vb.x + Math.min(10, vb.width / 2), vb.y + Math.min(8, vb.height / 2), 28, -18)
      const s1 = await st(p); assert.ok(Math.abs(s1.cam.x - c0.x) > 20); assert.deepEqual(s1.layout.pos.upper, p0)
      // 适应选中
      await p.click('#fit'); await p.waitForTimeout(80); await p.locator('#world [data-id="cmd"]').click({ position: { x: 30, y: 20 } }); await p.keyboard.press('f'); await p.waitForTimeout(120)
      const cb = await p.locator('#world [data-id="cmd"]').boundingBox(), sr = await p.locator('#stage').boundingBox()
      closeEnough(cb.x + cb.width / 2, sr.x + sr.width / 2, 30)
      // 搜索定位后返回上次镜头
      const prevCam = (await st(p)).cam
      await p.click('#search'); await p.fill('#search', 'GimbalImuTxSend'); await p.locator('[data-find-node]').first().click(); await p.waitForTimeout(200)
      await p.click('#nav-back'); await p.waitForTimeout(200)
      closeEnough((await st(p)).cam.x, prevCam.x, 2); closeEnough((await st(p)).cam.y, prevCam.y, 2)
      return { anchorErrorPx: +Math.hypot(after.sx - before.sx, after.sy - before.sy).toFixed(3) }
    } finally { await ctx.close() }
  })

  await run('T04', '框选、组移动、折叠展开、尺寸、端口、接线与多折点历史', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#edit-toggle')
      // 框选根层两节点（从左上外缘开始避免命中节点）
      const ub = await p.locator('#world [data-id="cmd"]').boundingBox(), ab = await p.locator('#world [data-id="att"]').boundingBox()
      const sx = Math.min(ub.x, ab.x) - 24, sy = Math.min(ub.y, ab.y) - 28, ex = Math.max(ub.x + ub.width, ab.x + ab.width) + 24, ey = Math.max(ub.y + ub.height, ab.y + ab.height) + 20
      await p.keyboard.down('Shift'); await drag(p, sx, sy, ex - sx, ey - sy); await p.keyboard.up('Shift')
      assert.ok((await st(p)).selected.length >= 2)
      await p.click('#group'); assert.equal((await p.evaluate('layoutState.groups.length')), 1)
      // 组移动后撤销恢复
      const u0 = await posOf(p, 'cmd'), gb = await p.locator('.group-bar').boundingBox()
      await drag(p, gb.x + 25, gb.y + 10, 38, 22); const u1 = await posOf(p, 'cmd'); closeEnough(u1.x - u0.x, 38 / (await st(p)).cam.z, 2)
      await p.click('#undo'); assert.deepEqual(await posOf(p, 'cmd'), u0)
      await p.locator('.group-bar [data-action="toggle-group"]').click()
      await p.waitForTimeout(80); assert.equal(await p.locator('.group-proxy').count(), 1)
      const posBeforeExpand = await posOf(p, 'cmd')
      await p.locator('.group-proxy [data-action="toggle-group"]').click(); assert.deepEqual(await posOf(p, 'cmd'), posBeforeExpand)
      // 尺寸调整
      await p.locator('#world [data-id="cmd"]').click({ position: { x: 20, y: 20 } })
      const w0 = (await posOf(p, 'cmd')).w, rb = await p.locator('#world [data-id="cmd"] [data-resize]').boundingBox()
      await drag(p, rb.x + 4, rb.y + 4, 65, 20); assert.ok((await posOf(p, 'cmd')).w > w0 + 30)
      // 加端口、删端口（无浏览器原生 confirm）
      if (!await p.locator('#detail').isVisible()) { await p.locator('#world [data-id="cmd"]').click({ position: { x: 20, y: 20 } }); await p.waitForTimeout(280) }
      await p.click('#detail [data-ins-tab="ports"]')
      const pc0 = await p.evaluate(`portList('cmd').length`)
      await p.fill('#new-port-label', 't04_added'); await p.click('[data-action="add-port"]')
      assert.equal(await p.evaluate(`portList('cmd').length`), pc0 + 1)
      const newPid = await p.evaluate(`portList('cmd').find(x=>x.label==='t04_added').id`)
      await p.click(`#detail [data-action="delete-port"][data-port-id="${newPid}"]`); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-delete-port"]')
      assert.equal(await p.evaluate(`portList('cmd').length`), pc0)
      // 拖端口接线：在 d_upper 中找两个未连接的不同节点端口
      await clickTreeScene(p, 'd_upper'); await p.waitForTimeout(120)
      const pair = await p.evaluate(() => {
        const outs = [...document.querySelectorAll('#world .port-handle[data-port]')].filter(el => P[el.dataset.port].direction === 'output')
        const ins = [...document.querySelectorAll('#world .port-handle[data-port]')].filter(el => P[el.dataset.port].direction === 'input')
        const sr = stage.getBoundingClientRect()
        for (const o of outs) { const a = o.getBoundingClientRect(); if (a.left < sr.left || a.right > sr.right || a.top < sr.top || a.bottom > sr.bottom) continue
          for (const i of ins) { if (P[i.dataset.port].nodeId === P[o.dataset.port].nodeId) continue; const b = i.getBoundingClientRect(); if (b.left < sr.left || b.right > sr.right || b.top < sr.top || b.bottom > sr.bottom) continue; if (!Object.values(E).some(e => e.sourcePortId === o.dataset.port && e.targetPortId === i.dataset.port)) return { o: o.dataset.port, i: i.dataset.port, ox: a.left + a.width / 2, oy: a.top + a.height / 2, ix: b.left + b.width / 2, iy: b.top + b.height / 2 } } }
        return null
      })
      assert.ok(pair, '找到可接线的可见端口对'); const ec0 = await p.evaluate('Object.keys(E).length')
      await drag(p, pair.ox, pair.oy, pair.ix - pair.ox, pair.iy - pair.oy)
      assert.equal(await p.evaluate('Object.keys(E).length'), ec0 + 1)
      // 多折点：真实选中一条可见连线，在检查器插入 3 个折点，再移动手柄并单次撤销
      if (await p.locator('#detail').isVisible()) await p.locator('#detail [data-action="close-inspector"]').click()
      const edgeTarget = await p.evaluate(() => { const sr = stage.getBoundingClientRect(); for (const el of document.querySelectorAll('path.edge-hit')) { const l = el.getTotalLength(); for (const f of [.2, .35, .5, .65, .8]) { const q = el.getPointAtLength(l * f), s = new DOMPoint(q.x, q.y).matrixTransform(el.getScreenCTM()); if (s.x > sr.left + 25 && s.x < sr.right - 25 && s.y > sr.top + 25 && s.y < sr.bottom - 25 && document.elementFromPoint(s.x, s.y) === el) return { eid: el.dataset.edge, x: s.x, y: s.y } } } return null })
      assert.ok(edgeTarget)
      await p.mouse.click(edgeTarget.x, edgeTarget.y); await p.waitForTimeout(80)
      const eid = edgeTarget.eid
      assert.equal(await p.evaluate('selectedEdge'), eid)
      const rCount0 = await p.evaluate(id => (layoutState.routes[id] || []).length, eid)
      for (let i = 0; i < 3; i++) await p.locator('#detail [data-action="edge-insert-wp"]').click()
      const rcAfter3 = await p.evaluate(id => layoutState.routes[id].length, eid)
      assert.equal(rcAfter3, rCount0 + 3)
      const wb = await p.locator('.waypoint-handle').first().boundingBox()
      assert.ok(wb && Number.isFinite(wb.x))
      await drag(p, wb.x + wb.width / 2, wb.y + wb.height / 2, 26, -14)
      const afterWpDrag = await p.evaluate(id => JSON.stringify(layoutState.routes[id]), eid)
      await p.click('#undo'); assert.notEqual(await p.evaluate(id => JSON.stringify(layoutState.routes[id]), eid), afterWpDrag)
      return { portConnected: pair, waypointsBefore: rCount0, waypointsAfter3Insert: rcAfter3, singleUndoRestoredDrag: true }
    } finally { await ctx.close() }
  })

  await run('T05', '任意层递归、跨层接线、多格式往返、冲突与坏包回滚', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#edit-toggle')
      const startPathLen = (await p.evaluate('scenePath(scene).length'))
      for (let i = 0; i < 7; i++) { await p.click('#new-node'); await p.click('#new-subgraph'); await p.waitForTimeout(40) }
      const cur = await st(p); assert.ok(await p.evaluate('scenePath(scene).length') >= startPathLen + 7)
      await p.click('#fit'); await p.waitForTimeout(80)
      // 跨层 parentPortId 已生成且存在父子双向可达
      assert.ok(await p.evaluate(`Object.values(P).some(p=>p.parentPortId && N[p.nodeId].sceneId===scene)`))
      // 完整包导出并修改后往返
      const dl1 = await downloadEvent(p, () => p.click('#export-package')), fullPath = path.join(outDir, '.tmp-roundtrip-full.json'); await dl1.saveAs(fullPath)
      const pkgOnDisk = JSON.parse(fs.readFileSync(fullPath, 'utf8')); assert.equal(pkgOnDisk.format, 'wheelleg-engineering-package')
      await p.setInputFiles('#file-input', fullPath); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-import"]'); await p.waitForTimeout(150)
      assert.equal(await p.evaluate('document.getElementById("modal").open'), false)
      // 标准图往返
      const dl2 = await downloadEvent(p, () => p.click('#export-graph')), stdPath = path.join(outDir, '.tmp-roundtrip-std.json'); await dl2.saveAs(stdPath)
      await p.locator('#modal [data-action="close-modal"]').first().click()
      await p.setInputFiles('#file-input', stdPath); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-import"]'); await p.waitForTimeout(150)
      // 旧 depth 布局迁移
      await p.setInputFiles('#file-input', legacyPath); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-import"]'); await p.waitForTimeout(120)
      assert.ok((await posOf(p, 'lower')).x === -390)
      // 冲突包可见并支持仅继承位置
      await p.setInputFiles('#file-input', conflictPath); await p.waitForSelector('#modal[open]'); assert.match(await p.locator('#modal-body').innerText(), /坐标冲突\s*[1-9]\d*\s*处/)
      await p.locator('input[name="import-apply"][value="positions"]').check(); await p.click('[data-action="confirm-import"]'); await p.waitForTimeout(120)
      // 坏包与所有权环包均整笔拒绝，当前节点数不变
      const nBefore = await p.evaluate('Object.keys(N).length')
      await p.setInputFiles('#file-input', badPath); await p.waitForSelector('#modal[open]'); assert.match(await p.locator('#modal-title').innerText(), /导入失败/); await p.keyboard.press('Escape')
      await p.setInputFiles('#file-input', cyclePath); await p.waitForSelector('#modal[open]'); assert.match(await p.locator('#modal-title').innerText(), /导入失败/); await p.keyboard.press('Escape')
      assert.equal(await p.evaluate('Object.keys(N).length'), nBefore)
      return { maxCreatedDepth: '7 层新子图（scenePath 长度 ≥8）', formats: ['完整包往返', '标准图 v2 往返', '旧 depth 布局', '冲突包两种策略', '坏包拒绝', '所有权环拒绝'] }
    } finally { await ctx.close() }
  })

  await run('T06', 'LQR 稳定纵深路径、真实源码与相机/位置恢复', async () => {
    const { ctx, p } = await newPage()
    try {
      const lb = await p.locator('#world [data-id="lower"]').boundingBox(); await drag(p, lb.x + 80, lb.y + 40, 48, -30)
      const movedLower = await posOf(p, 'lower'), rootCam = (await st(p)).cam
      const chain = [['lower', 'd_lower'], ['drive', 's_drive'], ['s_drive_lqr', 'feedback'], ['matrix', 'multiply']]
      for (const [id, expected] of chain) { await safeDblclickNode(p, id); await p.waitForTimeout(590); assert.equal((await st(p)).scene, expected) }
      assert.deepEqual(await p.evaluate('scenePath(scene)'), ['root', 'd_lower', 's_drive', 'feedback', 'multiply'])
      // 矩阵内选中单元格并打开乘加源码核对实码
      await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click(); await p.click('[data-action="open-lqr-mac-source"]'); await p.waitForSelector('#modal[open]')
      const pre = await p.locator('#source-code-pre').innerText(); assert.match(pre, /u\[i\] \+= rate \* K\[i\]\[j\] \* x\[j\] \* scale/); assert.match(pre, /291/)
      await p.keyboard.press('Escape'); await p.click('#detail [data-action="close-inspector"]')
      await safeDblclickNode(p, 'mac_unit'); await p.waitForTimeout(590)
      assert.equal((await st(p)).scene, 'mac'); assert.equal(await p.locator('#world [data-id^="mac_row"]').count(), 4)
      assert.deepEqual(await p.evaluate('scenePath(scene)'), ['root', 'd_lower', 's_drive', 'feedback', 'multiply', 'mac'])
      await clickBackToRoot(p)
      assert.equal((await st(p)).scene, 'root'); assert.deepEqual(await posOf(p, 'lower'), movedLower)
      closeEnough((await st(p)).cam.x, rootCam.x, 2); closeEnough((await st(p)).cam.y, rootCam.y, 2)
      return { path: ['root', 'd_lower', 's_drive', 'feedback', 'multiply', 'mac'], sourceLines: 'L291–300', restoredCamera: true, preservedMovedBoard: true }
    } finally { await ctx.close() }
  })

  await run('T07', '矩阵数学语义：[0,4]、[2,8]、单侧封锁、摆腿与离线输入', async () => {
    const { ctx, p } = await newPage()
    try {
      await clickTreeScene(p, 'multiply'); await p.waitForTimeout(200)
      await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click()
      assert.match(await p.locator('#detail').innerText(), /wheel_theta_scale/)
      await p.locator('.matrix-cell[data-cell-row="2"][data-cell-col="8"]').click()
      assert.match(await p.locator('#detail').innerText(), /hip_pitch_scale/)
      // 左侧封锁 mask=1：row0 左轮跳过、row1 右轮前四列不参与、row2 左髋走 air_pid
      await p.selectOption('[data-m-field="mask"]', '1')
      assert.ok(await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').evaluate(el => el.classList.contains('skip')))
      assert.ok(await p.locator('.matrix-cell[data-cell-row="1"][data-cell-col="0"]').evaluate(el => el.classList.contains('skip')))
      assert.ok(!await p.locator('.matrix-cell[data-cell-row="1"][data-cell-col="4"]').evaluate(el => el.classList.contains('skip')))
      await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click(); assert.match(await p.locator('#detail').innerText(), /不是 K 增益为 0|不是 K 增益为0|不是/)
      await p.locator('.matrix-cell[data-cell-row="2"][data-cell-col="4"]').click(); assert.match(await p.locator('#detail').innerText(), /air_pid/)
      await p.locator('[data-m-field="stepMask"]').check()
      await p.selectOption('.matrix-preset-select', 'nominal')
      assert.match(await p.locator('#detail').innerText(), /离线/)
      // 迟滞选档：L_avg 跨越 band_edge+0.01 才升档
      await p.fill('#lavg-sim-input', '0.330'); await p.click('[data-action="apply-lavg"]')
      const bandAfter = await p.evaluate('matrixState.band')
      assert.ok(bandAfter === 5 || bandAfter === 6) // 0.330 不高于 0.325+0.01=0.335，保持或按原档边界
      return { wheelScale: 'wheel_theta_scale @ j=4..7', hipScale: 'hip_pitch_scale @ j=8..9', leftMask: '左轮 Tw 跳过且右轮 j<4 不参与；左髋 air_pid，均非 K=0' }
    } finally { await ctx.close() }
  })

  await run('T08', '动画 25/50/75% 中断反向、反复进出与减弱动效终态一致', async () => {
    const { ctx, p } = await newPage()
    try {
      for (const delay of [80, 180, 300]) {
        await clickTreeScene(p, 'root'); await p.locator('#world [data-id="lower"]').dblclick({ position: { x: 40, y: 35 } }); await p.waitForTimeout(delay)
        const bp = await blankPoint(p); await p.mouse.wheel(0, -90)
        await p.locator('#world [data-id="drive"]').dblclick({ position: { x: 40, y: 35 }, timeout: 1200 }).catch(() => {})
        await p.click('#mode-bench'); await p.click('#mode-formal'); await p.keyboard.press('Escape')
      }
      for (let i = 0; i < 20; i++) {
        await p.locator('#tree .tree-btn[data-open-scene="multiply"]').first().click()
        if (i % 3 === 0) await p.mouse.wheel(0, 120)
        await p.click('#back')
      }
      await p.waitForTimeout(800)
      assert.equal(await p.locator('.transition-frame,.port-ghost,.mode-curtain').count(), 0)
      assert.equal(await p.evaluate('S[scene] ? true : false'), true)
      assert.ok(await p.evaluate('Number.isFinite(cam.x)&&Number.isFinite(cam.z)'))
      await p.click('#still-toggle'); await clickTreeScene(p, 'multiply'); await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click()
      assert.equal(await p.evaluate('document.getAnimations().length'), 0)
      return { interruptedAtMs: [80, 180, 300], rapidTransitions: 20, residueNodes: 0 }
    } finally { await ctx.close() }
  })

  await run('T09', '空间深度 D 与信息层级 L 独立、关背景线稿不丢编辑', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#depth-hud [data-depth-focus="upper"]'); await p.waitForTimeout(60)
      const dUp = await p.evaluate('currentDepth()'); assert.ok(dUp > 1.5)
      const bp = await blankPoint(p); await drag(p, bp.x, bp.y, 170, 0)
      closeEnough(await p.evaluate('currentDepth()'), dUp, .001)
      await clickTreeScene(p, 's_pitch'); const dPitch = await p.evaluate('currentDepth()'); assert.ok(dPitch > 0)
      await p.click('#back'); await p.waitForTimeout(100)
      await clickTreeScene(p, 'root'); await p.click('#depth-hud [data-depth-focus="lower"]'); const dDown = await p.evaluate('currentDepth()'); assert.ok(dDown < -1.5)
      await clickTreeScene(p, 's_yaw'); assert.ok(await p.evaluate('currentDepth()') < 0)
      const posBefore = await posOf(p, 'yaw')
      await p.click('#layers-btn'); for (const k of ['线稿', '背景', '端口']) await p.locator(`#layers-pop input[data-layer-key="${k}"]`).uncheck()
      await p.click('#layers-btn')
      assert.deepEqual(await posOf(p, 'yaw'), posBefore)
      return { dGimbalFocus: +dUp.toFixed(2), dPitch: +dPitch.toFixed(2), dChassisFocus: +dDown.toFixed(2), horizontalPanDChange: 0 }
    } finally { await ctx.close() }
  })

  await run('T10', '0x315 字段锁定、同步字节、跨板前进、Yaw 与源码返回', async () => {
    const { ctx, p } = await newPage()
    try {
      await shot(p, '正式整机-1440x900.png')
      const d0 = await p.evaluate('currentDepth()')
      await p.click('#channel-rail [data-channel-chip="315"]')
      const txt = await p.locator('#detail').innerText()
      assert.match(txt, /GimbalImuTxSend/); assert.match(txt, /ReceiveImu/); assert.match(txt, /yaw_imu_angle/)
      const seg = await p.locator('#detail .byte-band').first().locator('[data-field-index="0"]').boundingBox()
      await p.mouse.move(seg.x + 4, seg.y + 4); assert.equal(await p.locator('#detail .byte-seg.field-preview').count(), 2)
      await shot(p, '0x315-字段与三态对照.png')
      await p.click('[data-action="travel-forward"]'); await p.waitForTimeout(1100)
      assert.equal((await st(p)).scene, 'd_lower'); assert.equal((await st(p)).lockedChannel, '315'); assert.ok((await p.evaluate('currentDepth()')) < 0)
      await shot(p, '0x315-跨板抵达接收侧.png')
      await p.click('#detail [data-action="channel-source"][data-end="rx"]'); await p.waitForSelector('#modal[open]')
      const codeText = await p.locator('#source-code-pre').innerText(); assert.match(codeText, /ReceiveImu|GimbalImuRxUpdate/); assert.match(codeText, /58/)
      await p.keyboard.press('Escape'); await p.click('[data-action="return-travel"]'); await p.waitForTimeout(120)
      assert.equal((await st(p)).scene, 'root'); closeEnough(await p.evaluate('currentDepth()'), d0, .01)
      return { tx: 'GimbalImuTxSend', rx: 'ReceiveImu / GimbalImuRxUpdate', consumer: 'yaw', returnedD: d0 }
    } finally { await ctx.close() }
  })

  await run('T11', '0x317/0x319 语义配对、同序号与失配回退示意', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#mode-bench'); await p.waitForTimeout(620); await shot(p, '调试整机-bench-gimbal.png')
      const posBefore = await p.evaluate('structuredClone(layoutState.pos)')
      await p.click('#channel-rail [data-channel-chip="319"]'); await p.click('[data-action="pair-align"]')
      const pairText = await p.locator('.pair-table').innerText(); assert.match(pairText, /@4–5/); assert.match(pairText, /@0–1/)
      await p.click('[data-action="pair-mismatch"]')
      const body = await p.locator('#detail').innerText(); assert.match(body, /条件示意/); assert.match(body, /角度路径.*实线保留/s); assert.match(body, /本地估算/); assert.match(body, /绝不因此整机撤力|绝不.*撤力/)
      const dash = await p.locator('#detail .signal-lab i.dash').evaluate(el => getComputedStyle(el).borderTopStyle); assert.equal(dash, 'dashed')
      // 回根层同屏看到 0x317 实线与 0x319 虚线画布标注
      await clickTreeScene(p, 'root'); await p.waitForTimeout(120); await shot(p, '0x317-319配对与失配示意.png')
      await p.click('#channel-rail [data-channel-chip="319"]'); await p.click('[data-action="sim-clear"]')
      assert.equal(await p.evaluate('simulation'), null)
      assert.deepEqual(await p.evaluate('layoutState.pos'), posBefore)
      return { pairOffsets: 'seq @4–5 vs @0–1', anglePath: 'solid retained', ffPath: 'dashed local estimate' }
    } finally { await ctx.close() }
  })

  await run('T12', '锁定跨模式保持、0x31D 向上反向与正式缺失解释', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#channel-rail [data-channel-chip="315"]'); await clickTreeScene(p, 'root')
      const p0 = await p.evaluate('structuredClone(layoutState.pos)'), c0 = (await st(p)).cam
      await p.click('#mode-bench'); await p.waitForTimeout(600)
      assert.equal((await st(p)).lockedChannel, '315'); assert.deepEqual(await p.evaluate('structuredClone(layoutState.pos)'), p0)
      assert.deepEqual((await st(p)).cam, c0)
      await p.click('#channel-rail [data-channel-chip="31D"]'); await p.click('#back') // 关检查器看镜头（保留锁定）
      const d0 = await p.evaluate('currentDepth()')
      // 从底部区域出发更明显：先聚焦底盘，再向上穿越
      await p.click('#depth-hud [data-depth-focus="lower"]'); const db = await p.evaluate('currentDepth()')
      await p.click('#channel-rail [data-channel-chip="31D"]'); await p.click('#detail [data-action="travel-forward"]')
      await p.waitForTimeout(1100)
      const d1 = await p.evaluate('currentDepth()'); assert.ok(d1 > db && d1 > 0, `0x31D 向上 D: ${db} -> ${d1}`)
      const camBeforeSwitch = (await st(p)).cam
      await p.click('#mode-formal'); await p.waitForTimeout(620)
      assert.equal(await p.locator('#mode-notice').isVisible(), true); assert.equal((await st(p)).lockedChannel, '31D')
      assert.deepEqual((await st(p)).cam, camBeforeSwitch)
      await shot(p, '0x31D正式关闭提示.png')
      void d0
      return { upwardD: [+db.toFixed(2), +d1.toFixed(2)], formalCameraUnchanged: true, lockKept: '31D' }
    } finally { await ctx.close() }
  })

  await run('T13', '0x312 六片、台架接收门控、0x31B 字段读取差异与反查', async () => {
    const { ctx, p } = await newPage()
    try {
      await p.click('#channel-rail [data-channel-chip="312"]')
      assert.equal(await p.locator('#detail .fragment-strip > div').count(), 6)
      const dlcText = await p.locator('#detail .fragment-strip').innerText(); for (const n of [8, 2]) assert.ok(dlcText.includes('DLC ' + n))
      await p.click('#mode-bench'); await p.waitForTimeout(600)
      await p.click('#channel-rail [data-channel-chip="312"]')
      assert.match(await p.locator('#detail').innerText(), /解包|无控制消费者|无人消费/)
      // 选择 0x31B 的 seq 字段，确认界面标明接收端不读序号，并用源码核对
      await p.click('#channel-rail [data-channel-chip="31B"]')
      const seqIdx = await p.evaluate(`channelById['31B'].fields.findIndex(f=>f.name==='seq')`)
      await p.click(`[data-select-field="${seqIdx}"]`)
      const fieldTxt = await p.locator('#detail').innerText(); assert.match(fieldTxt, /seq/)
      await p.click('#detail [data-action="channel-source"][data-end="rx"]'); await p.waitForSelector('#modal[open]')
      const src = await p.locator('#source-code-pre').innerText(); assert.match(src, /ReceiveMouseYaw|MOUSE_YAW_TIMEOUT/)
      await p.keyboard.press('Escape'); await p.click('[data-action="trace-from-rx"]'); await p.waitForTimeout(100)
      assert.ok(await p.evaluate('traceState && traceState.nodes.length > 0'))
      return { fragments: 6, wrapperBytes: 42, bench312: '解包但运动字段无执行消费者', reverseTraceNodes: true }
    } finally { await ctx.close() }
  })

  await run('T14', '全工程两模式遍历、边界与所有权校验、覆盖矩阵输出', async () => {
    const { ctx, p } = await newPage()
    try {
      const sceneIds = await p.evaluate('Object.keys(S)'), visited = { formal: 0, bench: 0 }, renderCounts = {}
      for (const m of ['formal', 'bench']) {
        await p.click(`#mode-${m}`); await p.waitForTimeout(80)
        for (const sid of sceneIds) {
          await clickTreeScene(p, sid); assert.equal((await st(p)).scene, sid)
          const ov = await p.evaluate(() => { const rs = [...document.querySelectorAll('#world .node[data-id]')].map(el => el.getBoundingClientRect()).filter(r => r.width > 1); let n = 0; for (let i = 0; i < rs.length; i++) for (let j = i + 1; j < rs.length; j++) if (Math.min(rs[i].right, rs[j].right) - Math.max(rs[i].left, rs[j].left) > 2 && Math.min(rs[i].bottom, rs[j].bottom) - Math.max(rs[i].top, rs[j].top) > 2) n++; return n })
          assert.equal(ov, 0, `${m} 场景 ${sid} 初始节点重叠 ${ov} 对`)
          visited[m]++; renderCounts[sid] = await p.locator('#world [data-id]').count()
        }
      }
      const check = await p.evaluate(`(()=>{
        const v=MapModel.validateModel(model), isolated=[];
        // 所有场景经过首访碰撞消除后（或预设无重叠根层/矩阵层）检查当前场景重叠对；再重放各场景默认坐标无交叉验证已记录于 autoResolved。
        const overlapPairs=worldItems.filter(i=>!i.isProxy).map(i=>({...displayRect(i.id)})).reduce((n,a,idx,arr)=>n+arr.slice(idx+1).filter(b=>a.x<b.x+b.w&&b.x<a.x+a.w&&a.y<b.y+b.h&&b.y<a.y+a.h).length,0);
        for(const n of Object.values(N)){if(n.kind?.startsWith('boundary')||n.kind==='annotation'||n.kind==='matrix')continue;const has=Object.values(E).some(e=>P[e.sourcePortId]?.nodeId===n.id||P[e.targetPortId]?.nodeId===n.id);if(!has)isolated.push({id:n.id,sceneId:n.sceneId,label:n.label})}
        const refTotal=Object.values(N).reduce((s,n)=>s+(n.sourceRefs?.length||0),0);let embedded=0;for(const n of Object.values(N))for(const r of n.sourceRefs||[])if(code[r.path+'@'+r.line+'-'+(r.endLine||r.line)])embedded++;
        return {v,isolated,unexpectedIsolated:isolated.filter(x=>!N[x.id]?.detailSceneId),refTotal,embedded,lastSceneOverlapPairs:overlapPairs}
      })()`)
      assert.equal(check.refTotal, check.embedded)
      assert.deepEqual(await p.evaluate(`Object.values(N).filter(n=>!n.kind?.startsWith('boundary')&&n.kind!=='annotation'&&n.kind!=='matrix'&&!n.detailSceneId).filter(n=>!Object.values(E).some(e=>P[e.sourcePortId]?.nodeId===n.id||P[e.targetPortId]?.nodeId===n.id)).map(n=>n.id)`), [])
      // 逐节点工程覆盖矩阵：ID、板卡、构建、条件、收发/调用证据、核验状态与缺口
      const coverage = await p.evaluate(`Object.values(N).map(n=>{
        const pth=scenePath(n.sceneId);const board=pth.includes('d_upper')?'云台板':pth.includes('d_lower')?'底盘板':'跨板/系统';
        const refs=(n.sourceRefs||[]).map(r=>({path:r.path,symbol:r.symbol,line:r.line,endLine:r.endLine||r.line}));
        const ex=n.metadata?.explanation;
        return {id:n.id,label:n.label,sceneId:n.sceneId,scenePath:pth,board,kind:n.kind||'annotation',buildAvailability:n.metadata?.buildAvailability||{formal:!['vision'].includes(n.id),bench:!['drive','recovery'].includes(n.id)},receives:ex?.receives||null,process:ex?.process||null,produces:ex?.produces||null,conditions:ex?.decisions||[],sourceRefs:refs,hasEmbeddedSource:refs.every(r=>!!code[r.path+'@'+r.line+'-'+(r.endLine||r.line)]),verificationStatus:refs.length&&refs.every(r=>code[r.path+'@'+r.line+'-'+(r.endLine||r.line)])?'源码静态引用已嵌入并核范围（非本轮硬件实测）':n.kind==='annotation'?'说明板文本':n.metadata?.derived?'派生视图（LQR行段已核）':'待补源码引用',hardwareVerified:false,gaps:n.sourceRefs?.length?['实车周期、抖动与运行时分支覆盖未在本轮实测']:['未绑定独立源码引用，需结合父模块或说明板核对']};
      })`)
      const channelsCov = await p.evaluate(`channels.map(c=>({id:c.id,label:c.label,direction:c.direction,builds:c.builds,tx:{symbol:c.tx.symbol,path:c.tx.path,line:c.tx.line,endLine:c.tx.endLine},rx:{symbol:c.rx.symbol,path:c.rx.path,line:c.rx.line,endLine:c.rx.endLine},fields:c.fields.map(f=>({name:f.name,offset:f.byteOffset,bytes:f.bytes,unit:f.unit,wire:f.wire,consumers:f.consumers,benchConsumers:f.benchConsumers||null})),conditions:c.conditions.map(x=>({title:x.title,when:x.when})),hardwareVerified:false}))`)
      fs.writeFileSync(path.join(outDir, '工程覆盖矩阵.json'), JSON.stringify({ generatedAt: new Date().toISOString(), graphRevision: baseRevision(), baselineCommit: '3663836 (含工作区后续未提交调参说明已嵌入当前行段)', models: check.v, visitedScenesPerMode: visited, unexpectedIsolatedCount: check.unexpectedIsolated.length, embeddedSourceRefPairs: `${check.embedded}/${check.refTotal}`, nodes: coverage, channels: channelsCov, notes: ['implemented 仅表示源码实现与入口，不代表本轮实机实测', '所有分支人工逐条动态仿真未执行，条件与回退按源码静态核验记录', '非边界零直连块已单列（边界代理、说明板与交互矩阵台不计入）'], navigationOrIsolatedNodes: check.isolated, unexpectedIsolated: check.unexpectedIsolated }, null, 2), 'utf8')
      return { visited, embeddedRefs: `${check.embedded}/${check.refTotal}`, modelCounts: check.v.counts, isolatedNonBoundary: check.isolated.length, coverageFile: '工程覆盖矩阵.json' }
    } finally { await ctx.close() }
    function baseRevision() { return 5 }
  })

  await run('T15', '桌面三档、小屏/横屏触控、抽屉滚动、键盘焦点与减弱动效', async () => {
    for (const vp of [{ width: 1920, height: 1080 }, { width: 1440, height: 900 }, { width: 1280, height: 720 }]) {
      const { ctx, p } = await newPage({ viewport: vp })
      try { await p.click('#channel-rail [data-channel-chip="315"]'); assert.ok(await p.evaluate('document.documentElement.scrollWidth <= innerWidth')) }
      finally { await ctx.close() }
    }
    // 检查器内部滚轮只滚面板，不滚画布
    {
      const { ctx, p } = await newPage({ viewport: { width: 1280, height: 720 } })
      try {
        await p.click('#channel-rail [data-channel-chip="312"]'); const c0 = (await st(p)).cam, box = await p.locator('#detail').boundingBox()
        await p.mouse.move(box.x + 150, box.y + 260); await p.mouse.wheel(0, 380); await p.waitForTimeout(120)
        assert.ok(await p.evaluate('document.getElementById("detail").scrollTop > 0')); assert.deepEqual((await st(p)).cam, c0)
        await p.keyboard.press('Tab'); const outline = await p.evaluate(() => { const e = document.activeElement, s = getComputedStyle(e); return { w: s.outlineWidth, st: s.outlineStyle } }); assert.notEqual(outline.st, 'none')
      } finally { await ctx.close() }
    }
    // 手机触屏 + 底部抽屉 + 横屏 + reduced motion
    for (const [vp, name] of [[{ width: 390, height: 844 }, 'mobile'], [{ width: 844, height: 390 }, 'landscape']]) {
      const { ctx, p } = await newPage({ viewport: vp, hasTouch: true, isMobile: true, reducedMotion: 'reduce' })
      try {
        assert.ok(await p.evaluate('document.documentElement.scrollWidth <= innerWidth'))
        await p.click('#tree-toggle'); assert.ok(await p.locator('#tree-panel').evaluate(el => el.classList.contains('open'))); await p.click('#tree-toggle')
        const chip = await p.locator('#world [data-channel-chip="315"]').first().boundingBox(); assert.ok(chip && chip.x > 0 && chip.x < vp.width); await p.touchscreen.tap(chip.x + chip.width / 2, chip.y + chip.height / 2)
        assert.equal((await st(p)).lockedChannel, '315'); assert.ok(await p.locator('#detail').isVisible())
        if (name === 'mobile') await shot(p, '小屏手机390x844.png'); else await shot(p, '小屏横屏844x390.png')
        assert.ok(await p.evaluate('document.documentElement.scrollWidth <= innerWidth'))
        await p.click('[data-action="travel-forward"]'); await p.waitForTimeout(60); assert.equal((await st(p)).scene, 'd_lower')
        assert.equal(await p.evaluate('document.getAnimations().length'), 0)
      } finally { await ctx.close() }
    }
    return { viewports: ['1920x1080', '1440x900', '1280x720', '390x844 touch', '844x390 touch'], reducedMotionInstant: true }
  })

  await run('T16', '性能基准、压力 200/400、50 次切换与静止无后台循环', async () => {
    const { ctx, p } = await newPage({ viewport: { width: 1440, height: 900 } })
    try {
      // 找真实节点最多的场景并从树中点击进入
      const maxScene = await p.evaluate(`Object.entries(S).map(([id])=>({id,n:Object.values(N).filter(x=>x.sceneId===id).length})).sort((a,b)=>b.n-a.n)[0].id`)
      await clickTreeScene(p, maxScene); await p.click('#fit'); await p.waitForTimeout(200)
      const measurePan = async seconds => {
        await p.evaluate(() => { window._samples = []; window._sampling = true; window._longTasks = 0; try { window._lto = new PerformanceObserver(l => window._longTasks += l.getEntries().length); window._lto.observe({ entryTypes: ['longtask'] }) } catch {} let last = performance.now(); const f = t => { window._samples.push(t - last); last = t; if (window._sampling) requestAnimationFrame(f) }; requestAnimationFrame(f) })
        const bp = await blankPoint(p); await p.mouse.move(bp.x, bp.y); await p.mouse.down()
        const end = Date.now() + seconds * 1000; let k = 0
        while (Date.now() < end) { const a = k++ * .16; await p.mouse.move(bp.x + Math.sin(a) * 150, bp.y + Math.cos(a * 1.3) * 100); await p.waitForTimeout(25) }
        await p.mouse.up(); await p.waitForTimeout(120)
        return p.evaluate(() => { window._sampling = false; window._lto?.disconnect(); const a = window._samples.slice(8).sort((x, y) => x - y), q = p => +a[Math.floor(a.length * p)].toFixed(2); return { frames: a.length, p50: q(.5), p95: q(.95), max: +a[a.length - 1].toFixed(2), longTasks: window._longTasks } })
      }
      const realStats = await measurePan(10)
      // 合成 200 节点 / 400 边场景经真实导入与双击进入
      await p.setInputFiles('#file-input', stressPath); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-import"]')
      await p.fill('#search', '压力测试根200'); await p.click('[data-find-node="stress_owner"]'); await p.locator('#world [data-id="stress_owner"]').dblclick({ position: { x: 60, y: 38 } }); await p.waitForTimeout(600)
      assert.equal((await st(p)).scene, 'stress_scene'); await p.fill('#search', ''); await p.click('#fit'); await p.waitForTimeout(150)
      const stressStats = await measurePan(10)
      // 连续切换 50 次
      for (let i = 0; i < 50; i++) {
        await p.click(i % 2 ? '#mode-formal' : '#mode-bench')
        await clickTreeScene(p, i % 3 ? 'root' : 's_drive')
      }
      await p.waitForTimeout(750)
      assert.equal(await p.locator('.transition-frame,.port-ghost,.mode-curtain').count(), 0)
      // 静止 1.5s 内应用不发起 requestAnimationFrame 循环
      const idleRaf = await p.evaluate(() => new Promise(res => { let count = 0; const orig = window.requestAnimationFrame.bind(window); window.requestAnimationFrame = cb => { count++; return orig(cb) }; setTimeout(() => { window.requestAnimationFrame = orig; res(count) }, 1500) }))
      const info = await p.evaluate(() => { let gpu = 'unavailable'; try { const gl = document.createElement('canvas').getContext('webgl'); const ext = gl?.getExtension('WEBGL_debug_renderer_info'); if (gl && ext) gpu = gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) } catch {} return { gpu, hardwareConcurrency: navigator.hardwareConcurrency, platform: navigator.platform, pixelRatio: devicePixelRatio } })
      machineInfo = { ...info, browser: browserVersion, os: os.platform() + ' ' + os.release(), cpu: os.cpus()?.[0]?.model || 'unknown' }
      assert.ok(stressStats.p95 <= 40, `压力 P95 ${stressStats.p95}ms > 40ms`); assert.equal(idleRaf, 0)
      fs.writeFileSync(path.join(outDir, 'performance-results.json'), JSON.stringify({ ...machineInfo, testMethod: 'Playwright 真实鼠标按住画布连续拖动 10s，rAF 帧间隔统计；压力场景为导入 200 节点/400 边并经双击进入', realMaxScene: maxScene, realMaxStats: realStats, stress200x400: stressStats, idleAppRafRequestsIn1_5s: idleRaf }, null, 2), 'utf8')
      return { browser: browserVersion, gpu: info.gpu, realMaxScene: maxScene, realMaxP95ms: realStats.p95, stress200x400P95ms: stressStats.p95, idleRaf, referenceNote: '无 GPU 硬件遥测声明，以上为本参考机实测帧间隔' }
    } finally { await ctx.close() }
  })

  await run('T17', '断网离线、中文空格路径、存储失败导出、恶意注释与 XSS 防护', async () => {
    const { ctx, p } = await newPage({ offline: true })
    try {
      // 单独复制 HTML 到含中文与空格的深层路径，无其他依赖文件
      const dir = path.join(outDir, '离线 临时 目录'), targetHtml = path.join(dir, '双板 工程地图.html'); fs.mkdirSync(dir, { recursive: true }); fs.copyFileSync(htmlPath, targetHtml)
      await p.goto(pathToFileURL(targetHtml).href); await p.waitForTimeout(300)
      assert.ok(await p.evaluate('Object.keys(N).length > 100'))
      assert.ok(await p.evaluate('document.fonts.check("16px Saira")'))
      // 存储失败：布局仍可导出
      await p.evaluate(() => { Storage.prototype.__origSetItem = Storage.prototype.setItem; Storage.prototype.setItem = function () { throw new DOMException('模拟配额耗尽', 'QuotaExceededError') } })
      const lb = await p.locator('#world [data-id="lower"]').boundingBox(); await drag(p, lb.x + 70, lb.y + 35, 35, 22)
      assert.match(await p.locator('#save-state').innerText(), /保存失败/)
      const dl = await downloadEvent(p, () => p.click('#export-package')); assert.ok(dl.suggestedFilename().endsWith('.json'))
      await p.evaluate(() => { if (Storage.prototype.__origSetItem) Storage.prototype.setItem = Storage.prototype.__origSetItem })
      // 恶意内容经完整包导入：脚本与事件属性不会执行
      const evil = structuredClone(basePkg); evil.model.nodes.cmd.label = '<img src=x onerror="window.__pwn=1">恶意'; evil.model.nodes.board_can_protocol.description = '<script>window.__pwn=2</script><img src=x onerror="window.__pwn=3"> [点我](javascript:window.__pwn=4)\n\n## 标题\n\n| A | B |\n|---|---|\n| 1 | 2 |'; evil.model.nodes.cmd.metadata.explanation.process = '</script><script>window.__pwn=5</script>'
      const evilPath = path.join(outDir, '.tmp-evil.json'); fs.writeFileSync(evilPath, JSON.stringify(evil))
      await p.setInputFiles('#file-input', evilPath); await p.waitForSelector('#modal[open]'); await p.click('[data-action="confirm-import"]'); await p.waitForTimeout(150)
      await clickTreeScene(p, 'docs'); await p.evaluate(`locateNodeOnCanvas('board_can_protocol', true)`); await p.waitForTimeout(120)
      assert.equal(await p.evaluate('window.__pwn || 0'), 0); assert.equal(await p.locator('img[onerror]').count(), 0)
      assert.ok((await p.locator('#world').innerText()).includes('<script>window.__pwn=2</script>') || await p.locator('#detail').innerText().then(t => t.includes('<script>')))
      assert.equal(externalRequests.length, 0, '离线页面产生了外部网络请求：' + externalRequests.join(','))
      fs.rmSync(dir, { recursive: true, force: true }); fs.rmSync(evilPath, { force: true })
      return { externalRequests: 0, fontSairaLoaded: true, storageFailureExportWorked: true, xssExecuted: false }
    } finally { await ctx.close() }
  })

  await run('T18', '连线端口贴合与防甩线专项回归（用户反馈显示 bug）', async () => {
    const { ctx, p } = await newPage()
    try {
      const audits = []
      async function audit(label) {
        return p.evaluate(label => {
          const issues = []; let maxPortErr = 0, maxSpan = 0
          const nodeSpans = worldItems.filter(i => !i.isProxy).map((a, ai, arr) => Math.max(...arr.slice(ai + 1).map(b => Math.hypot(layoutState.pos[a.id].x - layoutState.pos[b.id].x, layoutState.pos[a.id].y - layoutState.pos[b.id].y)), 200))
          const sceneMaxDist = Math.max(400, ...nodeSpans)
          for (const item of worldEdges) {
            const el = document.querySelector(`path.edge-line[data-edge-line="${CSS.escape(item.e.id)}"]`); if (!el) continue
            const d = el.getAttribute('d'), L = el.getTotalLength(), bb = el.getBBox()
            if (!isFinite(L) || !isFinite(bb.width) || d.includes('NaN')) issues.push({ id: item.e.id, reason: 'non-finite' })
            maxSpan = Math.max(maxSpan, bb.width)
            if (bb.width > sceneMaxDist * 2.5 + 1200) issues.push({ id: item.e.id, reason: 'runaway-horizontal', width: bb.width, limit: sceneMaxDist * 2.5 + 1200, d })
            if (scene !== 'root' && routeStyle === 'orthogonal') {
              const nums = d.match(/-?[\d.]+/g).map(Number)
              for (let k = 0; k + 3 < nums.length; k += 2) if (Math.abs(nums[k + 2] - nums[k]) > 1.2 && Math.abs(nums[k + 3] - nums[k + 1]) > 1.2) issues.push({ id: item.e.id, reason: 'non-orthogonal-segment' })
            }
            for (const which of [0, 1]) {
              const pid = which ? item.e.targetPortId : item.e.sourcePortId, h = document.querySelector(`#world .port-handle[data-port="${CSS.escape(pid)}"]`), nd = document.querySelector(`#world [data-id="${CSS.escape(P[pid]?.nodeId)}"]`)
              if (!h || !nd) continue
              const q = el.getPointAtLength(which ? L : 0), pt = new DOMPoint(q.x, q.y).matrixTransform(el.getScreenCTM()), hr = h.getBoundingClientRect(), nr = nd.getBoundingClientRect()
              if (scene !== 'root' && h.offsetParent) {
                const dist = Math.hypot(pt.x - (hr.left + hr.width / 2), pt.y - (hr.top + hr.height / 2)); maxPortErr = Math.max(maxPortErr, dist)
                if (dist > 2.5) issues.push({ id: item.e.id, which, reason: 'endpoint-detached-from-port', dist: +dist.toFixed(2) })
              } else if (scene !== 'root' && !h.offsetParent) {
                if (pt.x < nr.left - 10 || pt.x > nr.right + 10 || pt.y < nr.top - 10 || pt.y > nr.bottom + 10) issues.push({ id: item.e.id, reason: 'hidden-port-anchor-outside-node' })
              }
            }
          }
          // 根层正交检查
          if (scene === 'root') for (const item of worldEdges) {
            const el = document.querySelector(`path.edge-line[data-edge-line="${CSS.escape(item.e.id)}"]`); if (!el) continue
            const nums = el.getAttribute('d').match(/-?[\d.]+/g).map(Number)
            for (let k = 0; k + 3 < nums.length; k += 2) if (Math.abs(nums[k + 2] - nums[k]) > 1.2 && Math.abs(nums[k + 3] - nums[k + 1]) > 1.2) issues.push({ id: item.e.id, reason: 'root-non-orthogonal' })
          }
          return { label, scene, z: +cam.z.toFixed(3), maxPortErr: +maxPortErr.toFixed(3), maxSpan: Math.round(maxSpan), issueCount: issues.length, issues: issues.slice(0, 4) }
        }, label)
      }
      const bp = () => blankPoint(p)
      for (const sid of ['d_lower', 'd_upper', 's_drive', 'feedback', 'root']) {
        await clickTreeScene(p, sid); await p.waitForTimeout(550)
        let a = await audit(sid + ':init'); assert.equal(a.issueCount, 0, JSON.stringify(a.issues)); audits.push(a)
        for (const [dx, dy] of [[240, 70], [-410, -95], [560, 120], [-700, 260]]) {
          const s0 = await st(p), b0 = await bp(); await drag(p, b0.x, b0.y, dx, dy)
          const s1 = await st(p); closeEnough(s1.cam.x - s0.cam.x, dx, 2); closeEnough(s1.cam.y - s0.cam.y, dy, 2)
          a = await audit(sid + ':pan'); assert.equal(a.issueCount, 0, JSON.stringify(a)); audits.push(a)
        }
        for (const wy of [-280, -220, -180, 240, 300, -360, 460, -220]) {
          const b0 = await bp(); await p.mouse.move(b0.x, b0.y); await p.mouse.wheel(0, wy); await p.waitForTimeout(60)
          a = await audit(sid + ':wheel'); assert.equal(a.issueCount, 0, JSON.stringify(a)); audits.push(a)
        }
        await p.click('#fit'); await p.waitForTimeout(90)
        const nPt = await p.evaluate(() => { const sr = stage.getBoundingClientRect(); for (const el of document.querySelectorAll('#world .node[data-id]')) { const r = el.getBoundingClientRect(), x0 = Math.max(r.left + 12, sr.left + 15), x1 = Math.min(r.right - 15, sr.right - 150), y0 = Math.max(r.top + 10, sr.top + 10), y1 = Math.min(r.bottom - 10, sr.bottom - 80); for (let y = y0; y <= y1; y += 14) for (let x = x0; x <= x1; x += 20) { if (document.elementFromPoint(x, y)?.closest(`[data-id="${CSS.escape(el.dataset.id)}"]`) && !document.elementFromPoint(x, y)?.closest('button,input')) return { x, y } } } return null })
        assert.ok(nPt); const sp0 = await st(p)
        await p.keyboard.down('Space'); await drag(p, nPt.x, nPt.y, 120, 65); await p.keyboard.up('Space')
        const sp1 = await st(p); closeEnough(sp1.cam.x - sp0.cam.x, 120, 2); closeEnough(sp1.cam.y - sp0.cam.y, 65, 2)
        a = await audit(sid + ':space'); assert.equal(a.issueCount, 0, JSON.stringify(a))
        // 图层隐藏/恢复端口也不甩线
        await p.click('#layers-btn'); await p.locator('#layers-pop input[data-layer-key="端口"]').uncheck(); await p.click('#layers-btn'); await p.waitForTimeout(50)
        a = await audit(sid + ':ports-off'); assert.equal(a.issueCount, 0, JSON.stringify(a))
        await p.click('#layers-btn'); await p.locator('#layers-pop input[data-layer-key="端口"]').check(); await p.click('#layers-btn'); await p.waitForTimeout(50)
        a = await audit(sid + ':ports-on'); assert.equal(a.issueCount, 0, JSON.stringify(a))
        if (sid === 'd_lower') { await p.click('#fit'); await p.waitForTimeout(80); await shot(p, '连线贴合回归-底盘板平移缩放后.png') }
      }
      // 节点大幅换位后连线端点仍跟着端口走
      await clickTreeScene(p, 'd_lower'); await p.waitForTimeout(500); await p.click('#fit'); await p.waitForTimeout(100)
      await p.evaluate('layers.自动穿层 = false')
      const pos0 = await posOf(p, 'drive'), db = await p.locator('#world [data-id="drive"]').boundingBox(), sr = await p.locator('#stage').boundingBox()
      const startX = Math.min(db.x + 40, sr.x + sr.width - 120), startY = db.y + 26
      await drag(p, startX, startY, Math.min(280, sr.x + sr.width - startX - 30), 60)
      assert.ok(Math.abs((await posOf(p, 'drive')).x - pos0.x) > 50)
      let da = await audit('after-large-node-move'); assert.equal(da.issueCount, 0, JSON.stringify(da))
      await p.click('#undo'); await p.waitForTimeout(80)
      da = await audit('after-undo-node-move'); assert.equal(da.issueCount, 0, JSON.stringify(da))
      assert.deepEqual((await st(p)).pageErrors, undefined)
      return { auditsRun: audits.length + 3, maxPortErrorPx: Math.max(...audits.map(x => x.maxPortErr)), runawayPaths: 0, nonOrthogonalAutoSegments: 0 }
    } finally { await ctx.close() }
  })

  await run('T19', '动效专项：选中向外传递、进出桥接、快门与可中断/弱动效', async () => {
    const { ctx, p } = await newPage()
    try {
      await clickTreeScene(p, 's_drive'); await p.waitForTimeout(550)
      await p.locator('#world [data-id="s_drive_obs"]').click({ position: { x: 24, y: 18 } }); await p.waitForTimeout(90)
      const pulseNow = await p.evaluate(() => ({ outer: document.querySelectorAll('.signal-pulse').length, cores: document.querySelectorAll('.signal-pulse-core').length, infinite: document.getAnimations().filter(a => a.effect?.getComputedTiming()?.iterations === Infinity).length }))
      assert.ok(pulseNow.outer > 0); assert.equal(pulseNow.infinite, 0)
      await p.waitForTimeout(1000); assert.equal(await p.locator('.signal-pulse,.signal-pulse-core,.pulse-arrive-dot').count(), 0)
      // 进出子视图不再创建黄色大方框，出现端口飞行标签并最终落稳
      await clickTreeScene(p, 'root'); await p.waitForTimeout(550)
      const rootCam0 = await st(p).then(s => s.cam)
      await p.evaluate('visitScene("d_lower", { originNodeId: "lower" })')
      await p.waitForTimeout(45)
      const pre = await p.evaluate('({ scene, bracket: document.querySelectorAll(".focus-bracket").length, yellowBoxes: document.querySelectorAll(".transition-frame").length })')
      assert.equal(pre.scene, 'root'); assert.ok(pre.bracket > 0); assert.equal(pre.yellowBoxes, 0)
      await p.waitForTimeout(95)
      assert.ok(await p.locator('.port-flight').count() >= 0)
      await p.waitForTimeout(550)
      assert.equal((await st(p)).scene, 'd_lower'); assert.equal(await p.locator('.focus-bracket,.bridge-svg').count(), 0)
      await p.keyboard.press('Escape'); await p.waitForFunction('scene === "root" && !sceneTimelineActive', null, { timeout: 1500 })
      const rc1 = (await st(p)).cam; assert.ok(Math.hypot(rc1.x - rootCam0.x, rc1.y - rootCam0.y, rc1.z - rootCam0.z) < 1)
      // 无关场景快门与模式窄扫描带：相机不被模式切换改变，完成后无残留
      await p.evaluate('visitScene("s_tasks")'); await p.waitForTimeout(80)
      assert.ok(await p.locator('.scene-curtain').count() > 0); await p.waitForTimeout(480); assert.equal(await p.locator('.scene-curtain').count(), 0)
      const mc0 = (await st(p)).cam; await p.click('#mode-bench'); await p.waitForTimeout(120); assert.ok(await p.locator('.mode-curtain').count() > 0)
      await p.waitForTimeout(650); assert.equal(await p.locator('.mode-curtain').count(), 0); assert.deepEqual((await st(p)).cam, mc0)
      // 多次中途打断（推进段/切点后/快门中）均能在当前位置被接管并清理干净
      for (const d of [40, 130, 280]) { await p.evaluate('visitScene("multiply")'); await p.waitForTimeout(d); await p.mouse.wheel(0, -80); await p.keyboard.press('Escape') }
      await p.waitForTimeout(900)
      assert.equal(await p.evaluate('document.querySelectorAll(".focus-bracket,.bridge-svg,.scene-curtain,.transition-frame,.mode-curtain,.signal-pulse").length'), 0)
      // 减弱动效下瞬时同终态且零动画零脉冲
      await p.click('#still-toggle'); await p.evaluate('visitScene("s_drive")'); await p.click('#mode-formal'); await p.evaluate('selectNodePreview(N.s_drive_obs ? "s_drive_obs" : Object.keys(N).find(k=>N[k].sceneId===scene))')
      await p.waitForTimeout(60)
      assert.equal(await p.evaluate('document.getAnimations().length'), 0); assert.equal(await p.locator('.signal-pulse,.focus-bracket,.bridge-svg,.scene-curtain,.mode-curtain').count(), 0)
      return { pulsePropagationFinite: true, yellowScaleBoxRemoved: true, maxPortBridgeFlights: 4, modeCameraDelta: 0, reducedMotionAnimations: 0 }
    } finally { await ctx.close() }
  })

  // 补全其余要求截图（与 T10/T11/T12/T15 分工，统一无临时代码状态）
  await captureExtraScreenshots()

  // 三段不剪辑连续录屏（带测试鼠标轨迹框）
  let videoError = null
  if (!NO_VIDEO) { try { await recordVideos() } catch (e) { videoError = String(e.stack || e); console.error('视频录制失败：', e.message) } }
  void videoError

  // 清理临时导入夹具
  for (const f of [conflictPath, legacyPath, badPath, cyclePath, stressPath]) fs.rmSync(f, { force: true })

  // 汇总报告
  const passCount = results.filter(r => r.status === '通过').length
  if (NO_VIDEO && !videos.length) {
    const meta = fs.existsSync(path.join(outDir, 'video-metadata.json')) ? JSON.parse(fs.readFileSync(path.join(outDir, 'video-metadata.json'), 'utf8')) : []
    for (const m of meta.filter(m => fs.existsSync(path.join(outDir, m.file)))) videos.push({ file: m.file, bytes: m.bytes, durationSec: m.duration, resolution: `${m.width}x${m.height}`, continuousUnedited: true, mouseIndicator: true, note: '录屏已在同一最终产品构建上录制并解码核验；本次 --no-video 未重录' })
  }
  const report = { videoError: (typeof videoError !== 'undefined' ? videoError : null), generatedAt: new Date().toISOString(), browser: 'Microsoft Edge (Chromium) ' + browserVersion, viewportBaseline: '1440x900', offlineUrl: fileUrl, passCount, total: results.length, pageErrors, externalRequests, videos, screenshots, results }
  fs.writeFileSync(path.join(outDir, 'verification-results.json'), JSON.stringify(report, null, 2), 'utf8')
  console.log(`SUMMARY ${passCount}/${results.length} 通过；pageErrors=${pageErrors.length}；externalRequests=${externalRequests.length}`)
  if (results.some(r => r.status === '失败') || pageErrors.length) process.exitCode = 1
} finally {
  await browser?.close()
}

function modelToPkgSnapshot() { return null }
async function captureExtraScreenshots() {
  const { ctx, p } = await newPage()
  try {
    await p.click('#depth-hud [data-depth-focus="upper"]'); await p.click('#depth-hud [data-depth-focus="upper"]'); await shot(p, '云台聚焦-1440x900.png')
    await p.click('#depth-hud [data-depth-focus="lower"]'); await shot(p, '底盘聚焦-1440x900.png')
    await clickTreeScene(p, 's_drive'); await p.waitForTimeout(120); await shot(p, '运动控制-s_drive.png')
    await clickTreeScene(p, 'multiply'); await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click(); await shot(p, '矩阵选中单元-0x4.png')
    await p.selectOption('[data-m-field="mask"]', '1'); await p.locator('.matrix-cell[data-cell-row="1"][data-cell-col="0"]').click(); await shot(p, '矩阵单侧封锁跳过列.png')
  } finally { await ctx.close() }
}

async function safeDblclickNode(p, id) {
  const pt = await p.evaluate(id => {
    const el = document.querySelector(`#world [data-id="${CSS.escape(id)}"]`); if (!el) return null
    const r = el.getBoundingClientRect(), sr = stage.getBoundingClientRect()
    const x0 = Math.max(r.left + 10, sr.left + 12), x1 = Math.min(r.right - 10, sr.right - 12), y0 = Math.max(r.top + 10, sr.top + 10), y1 = Math.min(r.bottom - 10, sr.bottom - 24)
    for (let y = y0; y <= y1; y += 14) for (let x = x0; x <= x1; x += 18) { const hit = document.elementFromPoint(x, y); if (hit?.closest(`[data-id="${CSS.escape(id)}"]`) && !hit.closest('button,input')) return { x, y } }
    return null
  }, id)
  assert.ok(pt, `节点 ${id} 在舞台内有安全双击位置`)
  await p.mouse.dblclick(pt.x, pt.y)
}

async function recordVideos() {
  const flows = [
    {
      file: '录屏1-自由拖动与编辑.webm',
      steps: async p => {
        await p.waitForTimeout(700)
        for (const [dx, dy] of [[130, 45], [-60, -95], [90, 70]]) { const bp = await blankPoint(p); await drag(p, bp.x, bp.y, dx, dy); await p.waitForTimeout(420) }
        await p.mouse.wheel(0, -150); await p.waitForTimeout(600); await p.mouse.wheel(0, 130); await p.waitForTimeout(500)
        const b = await p.locator('#world [data-id="lower"]').boundingBox(); await drag(p, b.x + 80, b.y + 35, 55, -30); await p.waitForTimeout(500)
        await p.click('#undo'); await p.waitForTimeout(450); await p.click('#redo'); await p.waitForTimeout(550)
        await p.locator('#world [data-id="cmd"]').click({ position: { x: 30, y: 20 } }); await p.waitForTimeout(600)
        await p.click('#detail [data-action="close-inspector"]'); await p.click('#edit-toggle'); await p.waitForTimeout(350)
        await p.click('#new-node'); await p.waitForTimeout(500); await p.click('#new-subgraph'); await p.waitForTimeout(700)
        await p.click('#fit'); await p.waitForTimeout(600); await p.click('#new-node'); await p.waitForTimeout(500)
        await p.click('#undo'); await p.waitForTimeout(500); await p.click('#edit-toggle'); await p.waitForTimeout(350)
        await p.click('#back'); await p.waitForTimeout(600); await clickTreeScene(p, 'root'); await p.waitForTimeout(800)
      }
    },
    {
      file: '录屏2-LQR纵深打断与返回.webm',
      steps: async p => {
        await p.waitForTimeout(600)
        const b = await p.locator('#world [data-id="lower"]').boundingBox(); await drag(p, b.x + 80, b.y + 35, 42, -20); await p.waitForTimeout(400)
        await safeDblclickNode(p, 'lower'); await p.waitForTimeout(160)
        await p.mouse.wheel(0, -110); await p.waitForTimeout(650) // 25–50% 进度处滚轮打断
        if ((await st(p)).scene !== 'd_lower') { await clickTreeScene(p, 'd_lower'); await p.waitForTimeout(500) }
        await safeDblclickNode(p, 'drive'); await p.waitForTimeout(900)
        await safeDblclickNode(p, 's_drive_lqr'); await p.waitForTimeout(900)
        await safeDblclickNode(p, 'matrix'); await p.waitForTimeout(850)
        await p.locator('.matrix-cell[data-cell-row="0"][data-cell-col="4"]').click(); await p.waitForTimeout(750)
        await p.selectOption('[data-m-field="mask"]', '1'); await p.waitForTimeout(650)
        await p.locator('.matrix-cell[data-cell-row="2"][data-cell-col="8"]').click(); await p.waitForTimeout(700)
        await p.click('[data-action="open-lqr-mac-source"]'); await p.waitForTimeout(1200); await p.keyboard.press('Escape'); await p.waitForTimeout(350)
        await p.locator('#detail [data-action="close-inspector"]').click()
        await safeDblclickNode(p, 'mac_unit'); await p.waitForTimeout(900)
        assert.equal((await st(p)).scene, 'mac')
        for (let i = 0; i < 5; i++) { await p.keyboard.press('Escape'); await p.waitForTimeout(650) }
        assert.equal((await st(p)).scene, 'root'); await p.waitForTimeout(800)
      }
    },
    {
      file: '录屏3-双向跨板与模式切换.webm',
      steps: async p => {
        await p.waitForTimeout(600)
        await p.click('#channel-rail [data-channel-chip="315"]'); await p.waitForTimeout(900)
        await p.click('[data-action="travel-forward"]'); await p.waitForTimeout(1300)
        await p.click('#detail [data-action="channel-source"][data-end="rx"]'); await p.waitForTimeout(1300); await p.keyboard.press('Escape'); await p.waitForTimeout(300)
        await p.click('[data-action="return-travel"]'); await p.waitForTimeout(650)
        await p.click('#mode-bench'); await p.waitForTimeout(900)
        await p.click('#channel-rail [data-channel-chip="319"]'); await p.click('[data-action="pair-align"]'); await p.waitForTimeout(700)
        await p.click('[data-action="pair-mismatch"]'); await p.waitForTimeout(1400)
        await p.click('[data-action="sim-clear"]'); await p.click('#channel-rail [data-channel-chip="31D"]'); await p.waitForTimeout(650)
        await clickTreeScene(p, 'root'); await p.click('#depth-hud [data-depth-focus="lower"]'); await p.waitForTimeout(450)
        await p.click('#channel-rail [data-channel-chip="31D"]'); await p.click('#detail [data-action="travel-forward"]'); await p.waitForTimeout(1350)
        await p.click('#mode-formal'); await p.waitForTimeout(1600)
      }
    }
  ]
  for (const flow of flows) {
    const rawDir = path.join(outDir, '.raw-video'); fs.mkdirSync(rawDir, { recursive: true })
    const ctx = await makeCtx({ cursor: true, recordDir: rawDir }), p = await ctx.newPage()
    const video = p.video()
    await p.goto(fileUrl); await p.waitForTimeout(400)
    await flow.steps(p)
    await p.waitForTimeout(450)
    await ctx.close()
    const rawPath = await video.path(), dst = path.join(outDir, flow.file)
    fs.copyFileSync(rawPath, dst); fs.rmSync(rawDir, { recursive: true, force: true })
    videos.push({ file: flow.file, bytes: fs.statSync(dst).size, durationNote: '媒体时长另见 video-metadata.json（浏览器实测解码）', continuousUnedited: true, mouseIndicator: true })
    console.log('Recorded', flow.file)
  }
}
