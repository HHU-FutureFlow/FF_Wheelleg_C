import fs from 'node:fs'
import path from 'node:path'
import vm from 'node:vm'
import { fileURLToPath } from 'node:url'
import { createHash } from 'node:crypto'
import { execFileSync } from 'node:child_process'

const here = fileURLToPath(new URL('.', import.meta.url))
process.chdir(here)
const repoRoot = path.resolve(here, '..', '..')
const read = p => fs.readFileSync(p, 'utf8').replace(/^﻿/, '')
const sha256 = s => createHash('sha256').update(s).digest('hex')
const graph = JSON.parse(read('../双板工程地图.graph.json'))
const config = JSON.parse(read('../tools/view-config.json'))

let gitHeadShort = 'unknown', gitBranch = 'unknown', workspaceStatus = ''
try {
  gitHeadShort = execFileSync('git', ['rev-parse', '--short', 'HEAD'], { cwd: repoRoot, encoding: 'utf8' }).trim()
  gitBranch = execFileSync('git', ['branch', '--show-current'], { cwd: repoRoot, encoding: 'utf8' }).trim()
  workspaceStatus = execFileSync('git', ['status', '--short'], { cwd: repoRoot, encoding: 'utf8' })
} catch (e) { console.warn('git 元数据读取失败（不影响离线构建）', e.message) }
const gitDirtyFiles = workspaceStatus ? workspaceStatus.split(/\r?\n/).filter(Boolean).length : 0

const lqrPath = 'chassis/application/chassis/LQR.c'
const lqrText = read(path.join(repoRoot, lqrPath))
const lqrLines = lqrText.split(/\r?\n/)
const findLine = needle => {
  const idx = lqrLines.findIndex(l => l.includes(needle))
  if (idx < 0) throw new Error('LQR.c 未找到关键语句：' + needle)
  return idx + 1
}
// 去除块注释但保留字符数与换行，确保旧注释表不会被误解析且行号不漂移。
const stripped = lqrText.replace(/\/\*[\s\S]*?\*\//g, m => m.replace(/[^\n]/g, ' '))
const names = ['K_l010', 'K_l0125', 'K_l015', 'K_l020', 'K_l025', 'K_l030', 'K_l035', 'K_l040']
const lengthsMm = [100, 125, 150, 200, 250, 300, 350, 400]
const bands = names.map((name, i) => {
  const re = new RegExp('float\\s+' + name + '\\s*\\[4\\]\\[10\\]\\s*=\\s*\\{([\\s\\S]*?)\\n\\s*\\};')
  const m = re.exec(stripped)
  if (!m) throw new Error('未解析到有效 K 表：' + name)
  const nums = (m[1].match(/[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?/gi) || []).map(Number)
  if (nums.length !== 40) throw new Error(`${name} 系数数量不是 40：${nums.length}`)
  const values = [0, 1, 2, 3].map(r => nums.slice(r * 10, r * 10 + 10))
  const lineStart = stripped.slice(0, m.index).split('\n').length
  const endLine = stripped.slice(0, m.index + m[0].length).split('\n').length - 1
  const rowLines = values.map((row, r) => {
    // 在表体内逐行匹配 10 个浮点数的行，取对应源码行文本与精确行号。
    const bodyStartLine = lineStart
    for (let ln = bodyStartLine; ln <= endLine; ln++) {
      const ns = (lqrLines[ln - 1].match(/[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?f/gi) || []).map(s => Number(s.replace(/f$/i, '')))
      if (ns.length === 10 && Math.abs(ns[0] - row[0]) < 1e-5) return { line: ln, text: lqrLines[ln - 1], rowIndex: r }
    }
    return { line: lineStart, text: lqrLines[lineStart - 1], rowIndex: r }
  })
  return { name, lengthMm: lengthsMm[i], values, lineStart, endLine, rowLines }
})
const edgeMatch = /band_edge\s*\[\]\s*=\s*\{([^}]+)\}/.exec(stripped)
const bandEdges = (edgeMatch?.[1].match(/[\d.]+/g) || []).map(Number)
if (bandEdges.length !== 7) throw new Error('band_edge 解析失败')
const macLine = findLine('u[i] += rate * K[i][j] * x[j] * scale')
if (macLine < 291 || macLine > 300) throw new Error('LQR 乘加行号漂移出基线 291–300：' + macLine)

const lqr = {
  path: lqrPath,
  bands,
  bandEdges,
  rateLine: findLine('float rate = 1.0f'),
  lesoCompGainLine: findLine('leso_comp_gain ='),
  macRange: [macLine - 8, macLine + 1],
  refs: {
    observe: [214, 231], gain: [232, 245], error: [246, 261], mask: [263, 290], mac: [291, 300], leso: [302, 375], write: [366, 374]
  }
}

const channels = []
for (const n of Object.values(graph.model.nodes)) for (const c of n.metadata?.channels || []) if (!channels.some(x => x.id === c.id)) channels.push(c)
const chOrder = ['312', '315', '317', '319', '31B', '31D']
channels.sort((a, b) => chOrder.indexOf(a.id) - chOrder.indexOf(b.id))
if (channels.length !== 6) throw new Error('应有 6 条已核 CAN 通道，实际 ' + channels.length)

const extraRefs = [
  ...Object.values(lqr.refs).map(([line, endLine]) => ({ path: lqrPath, line, endLine, symbol: 'LQR_calc' })),
  { path: lqrPath, line: 366, endLine: 374, symbol: 'LESO 写回' },
  ...bands.map(b => ({ path: lqrPath, line: b.lineStart, endLine: b.endLine, symbol: b.name }))
]
const allRefList = []
const pushRef = r => { if (r?.path && r?.line) allRefList.push(r) }
for (const n of Object.values(graph.model.nodes)) for (const r of n.sourceRefs || []) pushRef(r)
for (const r of extraRefs) pushRef(r)
for (const c of channels) {
  pushRef(c.tx); for (const r of c.tx.extraRefs || []) pushRef(r)
  pushRef(c.rx); for (const r of c.rx.consumerRefs || []) pushRef(r)
  for (const cond of c.conditions || []) for (const r of cond.refs || []) pushRef(r)
}
// 派生 LQR 节点引用的行段同样收录。
const sandbox = { window: {}, structuredClone, console }
vm.runInNewContext(read('src/model.js'), sandbox)
const derived = sandbox.window.MapModel.build(graph)
for (const n of Object.values(derived.N)) for (const r of n.sourceRefs || []) pushRef(r)

const code = {}, codeWork = {}, refDrift = {}, headLineCache = {}
for (const r of allRefList) {
  if (!/^(chassis|gimbal)\//.test(r.path) || r.path.includes('..') || path.isAbsolute(r.path)) throw new Error('源码路径越界：' + r.path)
  const abs = path.resolve(repoRoot, r.path)
  if (!abs.startsWith(repoRoot + path.sep)) throw new Error('路径逃逸：' + r.path)
  if (!fs.existsSync(abs)) throw new Error('源码文件不存在：' + r.path)
  const lines = read(abs).split(/\r?\n/), end = r.endLine || r.line
  if (!(r.line > 0 && r.line <= end && end <= lines.length)) throw new Error('源码行段越界：' + JSON.stringify(r))
  const key = `${r.path}@${r.line}-${end}`
  const workSeg = lines.slice(r.line - 1, end)
  if (!(r.path in headLineCache)) {
    try { headLineCache[r.path] = execFileSync('git', ['show', 'HEAD:' + r.path], { cwd: repoRoot, encoding: 'utf8', maxBuffer: 20 * 1024 * 1024 }).replace(/\r/g, '').split('\n') } catch { headLineCache[r.path] = null }
  }
  const hl = headLineCache[r.path]
  code[key] = hl ? hl.slice(r.line - 1, end) : workSeg
  codeWork[key] = workSeg
  const headSeg = code[key].join('\n')
  refDrift[key] = sha256(headSeg) !== sha256(workSeg.join('\n'))
}

const graphHash = sha256(JSON.stringify(graph)).slice(0, 16)
const buildInfo = { gitHeadShort, gitBranch, gitDirtyFiles, generatedAt: new Date().toISOString(), graphHash, key: graphHash }
const payload = { graph, config, code, codeWork, refDrift, lqr, channels, buildInfo, key: graphHash }
const dataJs = 'const data=' + JSON.stringify(payload).replaceAll('<', '\\u003c') + ';\n'
const scripts = ['src/model.js', 'src/engineering.js', 'src/core.js', 'src/panels.js', 'src/boot.js'].map(f => read(f)).join('\n;\n')
const css = read('style.css').replace('FONT64', () => fs.readFileSync('Saira.ttf').toString('base64'))
const html = read('index.tpl').replace('/*CSS*/', () => css).replace('/*JS*/', () => dataJs + '\n' + scripts)
fs.writeFileSync('index.html', html, 'utf8')

// 初始可编辑工程包与标准图快照（不覆盖仓库原图）。
const defaultPos = {}
for (const sid of Object.keys(derived.S)) Object.assign(defaultPos, sandbox.window.MapModel.defaultLayout(derived, sid))
const initLayout = { pos: defaultPos, routes: {}, groups: [], locked: {}, appearance: {}, routeLocked: {}, orphans: {} }
const pkg = { format: 'wheelleg-engineering-package', version: 2, projectId: graph.projectId, exportedAt: buildInfo.generatedAt, baseRevision: graph.revision, graphRevision: graph.revision, sourceCommit: gitHeadShort, model: { nodes: derived.N, ports: derived.P, edges: derived.E, scenes: derived.S, groups: derived.G }, layout: initLayout, cameras: { root: { x: 80, y: 240, z: 1 } }, scene: 'root', mode: 'formal', bookmarks: [], migrations: { sourceSchemaVersion: graph.schemaVersion, derivedViews: ['d_upper', 'd_lower', 'docs', 'feedback', 'multiply', 'mac'], macDetailScene: 'mac' } }
fs.writeFileSync('双板工程地图.候选工程包.json', JSON.stringify(pkg, null, 2), 'utf8')
const stdOut = sandbox.window.MapModel.toStandardGraph(graph, derived, initLayout, { root: { x: 80, y: 240, z: 1 } })
fs.writeFileSync('双板工程地图.候选标准图.json', JSON.stringify(stdOut.graph, null, 2), 'utf8')
const officialCli = path.resolve(repoRoot, '../wheelleg-graph-demo/scripts/graph-cli.mjs')
let officialValidation = null
if (fs.existsSync(officialCli)) {
  try { officialValidation = JSON.parse(execFileSync('node', [officialCli, 'validate', '--file', path.join(here, '双板工程地图.候选标准图.json')], { cwd: path.dirname(path.dirname(officialCli)), encoding: 'utf8' })) }
  catch (e) { const raw = String(e.stdout || e.stderr || e.message), idx = raw.indexOf('{'); try { officialValidation = JSON.parse(raw.slice(idx)) } catch { officialValidation = { valid: false, raw: raw.slice(0, 600) } } }
}

const driftFiles = [...new Set(Object.keys(refDrift).filter(k => refDrift[k]).map(k => k.split('@')[0]))].sort()
const report = { ...buildInfo, officialValidation, standardExportReport: stdOut.report, driftFiles, driftPolicy: '主源码框展示 HEAD 基线行段以保持与 revision 5 字段表一致；工作区漂移处另附当前同行号片段供对照重核', revision: graph.revision, scenes: Object.keys(derived.S).length, nodes: Object.keys(derived.N).length, ports: Object.keys(derived.P).length, edges: Object.keys(derived.E).length, sourceRanges: Object.keys(code).length, driftRanges: Object.values(refDrift).filter(Boolean).length, kBands: bands.length, channels: channels.map(c => ({ id: c.id, fields: c.fields.length })), macLine, htmlBytes: Buffer.byteLength(html) }
fs.writeFileSync('build-report.json', JSON.stringify(report, null, 2), 'utf8')
console.log(report)
if (officialValidation && officialValidation.valid === false) { console.error('候选标准图未通过官方 v2 校验：', officialValidation); process.exit(1) }
