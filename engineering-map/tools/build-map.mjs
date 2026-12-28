#!/usr/bin/env node
/**
 * 可重复离线地图快照生成器
 * 输入：
 *   - 导出的工程图 JSON（默认 FF_Wheelleg_C/engineering-map/双板工程地图.graph.json，唯一工程数据来源）
 *   - view-config.json（仅布局几何、D 锚点、呈现参数与设计说明，不存放业务路由/字段清单）
 *   - 本机固件源码（按 graph JSON 中所有 sourceRefs / channels.refs 的 path + line/endLine 实时截取，保证源码摘录新鲜）
 * 输出：
 *   - FF_Wheelleg_C/engineering-map/双板工程地图.html（单文件离线可用，内嵌 Saira 字体及 OFL 许可证）
 *   - engineering-map/tools/build-report.json（生成报告与缺失源码检查）
 */
import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';
import { execSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const mapDir = path.resolve(here, '..');
const repoRoot = path.resolve(here, '..', '..');

function arg(name, fallback) {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 && process.argv[i + 1] ? process.argv[i + 1] : fallback;
}

const graphPath = path.resolve(mapDir, arg('graph', '双板工程地图.graph.json'));
const outPath = path.resolve(mapDir, arg('out', '双板工程地图.html'));
const configPath = path.resolve(here, 'view-config.json');

const graph = JSON.parse(fs.readFileSync(graphPath, 'utf8'));
const viewConfig = JSON.parse(fs.readFileSync(configPath, 'utf8'));

let gitCommit = 'unknown';
let gitFull = 'unknown';
try {
  gitFull = execSync('git rev-parse HEAD', { cwd: repoRoot, encoding: 'utf8' }).trim();
  gitCommit = gitFull.slice(0, 7);
} catch {}

// 收集图中所有源码引用，按引用行范围提取真实源码行
const refs = new Map();
function addRef(r, padBefore = 5, padAfter = 16) {
  if (!r || !r.path || !r.line) return;
  const key = `${r.path}:${r.line}:${r.endLine || r.line}`;
  if (!refs.has(key)) refs.set(key, { ...r, padBefore, padAfter });
}
for (const n of Object.values(graph.model.nodes || {})) {
  for (const r of n.sourceRefs || []) addRef(r);
  for (const c of n.metadata?.channels || []) {
    for (const r of c.refs || []) addRef(r);
    for (const side of ['tx', 'rx']) {
      const s = c[side];
      if (s?.path && s?.line) addRef(s, 4, 22);
      for (const extra of s?.extraRefs || []) addRef(extra, 4, 14);
      for (const cr of s?.consumerRefs || []) addRef(cr, 4, 14);
    }
    for (const cond of c.conditions || []) for (const r of cond.refs || []) addRef(r, 3, 10);
    if (c.pairRef) addRef(c.pairRef, 4, 18);
  }
}

const fileCache = new Map();
function linesOf(rel) {
  if (!fileCache.has(rel)) {
    const full = path.join(repoRoot, rel);
    if (!fs.existsSync(full)) fileCache.set(rel, null);
    else fileCache.set(rel, fs.readFileSync(full, 'utf8').replace(/\r\n/g, '\n').split('\n'));
  }
  return fileCache.get(rel);
}

const excerpts = {};
const missingFiles = new Set();
for (const r of refs.values()) {
  const arr = linesOf(r.path);
  if (!arr) { missingFiles.add(r.path); continue; }
  const start = Math.max(1, r.line - r.padBefore);
  const targetEnd = r.endLine || r.line;
  const end = Math.min(arr.length, Math.max(targetEnd + r.padAfter, r.line + r.padAfter));
  const rows = [];
  for (let ln = start; ln <= end; ln++) rows.push([ln, arr[ln - 1] ?? '']);
  excerpts[`${r.path}:${r.line}`] = { start, end, focus: [r.line, targetEnd], path: r.path, rows };
}

const chans = Object.values(graph.model.nodes || {}).flatMap(n => n.metadata?.channels || []);
const sceneIds = Object.keys(graph.model.scenes || {});
const nodeCount = Object.keys(graph.model.nodes || {}).length;
const edgeCount = Object.keys(graph.model.edges || {}).length;
const portCount = Object.keys(graph.model.ports || {}).length;

const graphHash = crypto.createHash('sha256').update(JSON.stringify(graph.model)).digest('hex').slice(0, 12);

const buildMeta = {
  generatedAt: new Date().toISOString(),
  gitCommit,
  gitFull,
  graphRevision: graph.revision,
  graphHash,
  scenes: sceneIds.length,
  nodes: nodeCount,
  edges: edgeCount,
  ports: portCount,
  channels: chans.length,
  excerptCount: Object.keys(excerpts).length,
  missingFiles: [...missingFiles],
};

const projectPayload = {
  schemaVersion: graph.schemaVersion,
  projectId: graph.projectId,
  title: graph.title,
  revision: graph.revision,
  rootSceneId: graph.rootSceneId,
  sourceRoots: graph.sourceRoots,
  model: graph.model,
  view: graph.view,
};

const configPayload = {
  ...viewConfig,
  buildMeta,
  excerpts,
};

const safeJson = v => JSON.stringify(v).replace(/<\//g, '<\\/').replace(/<!--/g, '<\\!--');
const readLocal = f => fs.readFileSync(path.join(here, f), 'utf8');

const fontCss = `@font-face{font-family:"Saira";src:url(data:font/ttf;base64,${fs.readFileSync(path.join(here, 'Saira.ttf')).toString('base64')}) format("truetype");font-weight:100 900;font-stretch:50% 125%;font-style:normal;font-display:swap}\n`;
const oflText = readLocal('Saira-OFL.txt');

let html = readLocal('template.html');
const replacements = {
  '/*__FONT_FACE__*/': fontCss,
  '/*__VIEWER_CSS__*/': readLocal('viewer.css'),
  '/*__MAP_PROJECT__*/': safeJson(projectPayload),
  '/*__MAP_CONFIG__*/': safeJson(configPayload),
  '/*__LINEART_JS__*/': readLocal('lineart.js'),
  '/*__VIEWER_JS__*/': readLocal('viewer.js'),
};
for (const [k, v] of Object.entries(replacements)) {
  if (!html.includes(k)) throw new Error(`模板缺少占位符 ${k}`);
  html = html.replace(k, () => v);
}
html = html.replace('</head>', `<!--\nSaira Font License (SIL Open Font License 1.1) — 内嵌字体许可证随附\n${oflText.replace(/--/g, '—')}\n-->\n</head>`);

if (missingFiles.size > 0) {
  console.error('ERROR: 有源码引用文件不存在（未覆盖写出 HTML）：', [...missingFiles].join(', '));
  process.exit(2);
}
fs.mkdirSync(path.dirname(outPath), { recursive: true });
fs.writeFileSync(outPath, html, 'utf8');
const report = { ...buildMeta, out: outPath, outBytes: Buffer.byteLength(html), refFilesChecked: fileCache.size };
fs.writeFileSync(path.join(here, 'build-report.json'), JSON.stringify(report, null, 2) + '\n', 'utf8');
console.log(JSON.stringify(report, null, 2));
