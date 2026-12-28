/* 画布与相机核心：单一权威相机、模型布局分离、自由平移、节点/折点/端口/分组编辑、可中断过渡。 */
'use strict';
const $ = id => document.getElementById(id);
const esc = MapEng.esc, vals = Object.values;
const baseGraph = data.graph, code = data.code, config = data.config, lqr = data.lqr, channels = data.channels, buildInfo = data.buildInfo, baseKey = data.key;
const channelById = Object.fromEntries(channels.map(c => [c.id, c]));
const STORAGE_KEY = 'wheelleg-depth-endfield:' + (baseGraph.projectId || 'wheelleg');

let model = MapModel.build(baseGraph);
let N = model.N, P = model.P, E = model.E, S = model.S, G = model.G;
let layoutState = { pos: {}, routes: {}, groups: [], locked: {}, appearance: {}, routeLocked: {}, orphans: {}, autoResolved: { root: true, multiply: true } };
let cameras = {}, scene = 'root', mode = 'formal', cam = { x: 0, y: 0, z: 1 };
let selected = new Set(), selectedEdge = null, focusNode = null, inspectorSubject = null, inspectorTab = 'overview', inspectorPinned = true;
let lockedChannel = null, selectedField = 0, channelTab = 'wire', channelEnd = 'tx', pairAlign = false, simulation = null;
let traceState = null, matrixState = Object.assign(MapEng.defaultMatrixState(), { selRow: 0, selCol: 4 });
let editMode = false, snapEnabled = false, manualStill = false, routeStyle = 'orthogonal';
let layers = { 连线: true, 端口: true, 注释: true, 线稿: true, 背景: true, 小地图: true, 自动穿层: true };
let history = [], future = [], viewBackStack = [], sceneSelections = {}, bookmarks = [], recent = [], lastSearchContext = null;
let semanticModified = false, storageFailed = false, dirtySinceExport = false, treeOpen = false;
let drag = null, spaceDown = false, suppressNextClick = false, toastTimer = 0, inspectTimer = 0;
let motionToken = 0, motionRaf = 0, activeAnimations = new Set(), travelSession = null;
let worldItems = [], worldEdges = [], points = {}, runtimeH = {}, densityMap = {}, miniState = { x: 0, y: 0, w: 1, h: 1, s: 1, ox: 0, oy: 0 };
let wireDraftTimer = 0, dwellTimer = 0, wheelGesture = { id: 0, crossed: false, last: 0 };
const mqReduced = matchMedia('(prefers-reduced-motion: reduce)');
const isReduced = () => manualStill || mqReduced.matches;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

function rebindModel(next, validate = true) {
  if (validate) MapModel.validateModel(next);
  model = next; N = model.N; P = model.P; E = model.E; S = model.S; G = model.G;
  ensureAllLayouts();
}
function scenePath(id = scene) { return MapModel.scenePath(S, N, id); }
function parentScene(id = scene) {
  if (id === 'root') return null;
  const owner = S[id]?.ownerNodeId;
  if (owner && N[owner] && N[owner].sceneId !== id) return N[owner].sceneId;
  return S[id]?.parentSceneId || (id === 'docs' ? 'root' : 'root');
}
function nodeUnavailableReason(id) {
  if (mode !== 'formal' && mode !== 'bench') return '';
  for (const key of [id, ...scenePath(N[id]?.sceneId || 'root').map(s => S[s]?.ownerNodeId).filter(Boolean)]) {
    const msg = config.moduleUnavailable?.[key]?.[mode];
    if (msg) return msg;
  }
  const n = N[id];
  const avail = n?.metadata?.buildAvailability;
  if (avail && avail[mode] === false) return (n.metadata?.unavailableNote?.[mode]) || (mode === 'bench' ? '该模块在 bench-gimbal 构建未启用执行。' : '该模块在正式固件构建未启用。');
  if (mode === 'formal' && ['vision', 'ff', 'aux'].includes(id)) return id === 'vision' ? '正式固件视觉走 USB CDC，不走 CAN1 台架视觉通道。' : '该跨板通道仅在云台调试构建（bench-gimbal）启用，当前位置保留虚框供对照。';
  if (mode === 'bench' && ['drive', 'recovery'].includes(id)) return config.moduleUnavailable?.[id]?.bench || 'bench-gimbal 下 ChassisTask 未创建，本模块不运行。';
  if (mode === 'bench' && id === 'cmd') return '';
  return '';
}
function nodeChannelIds(n) {
  const map = { cmd: ['312'], att: ['315'], ff: ['317', '319'], aux: ['31B', '31D'] };
  return map[n.id] || (n.channelId ? [n.channelId] : []);
}
function nodeOff(n) {
  if (nodeUnavailableReason(n.id)) return true;
  const chs = nodeChannelIds(n);
  if (chs.length && chs.every(id => !channelById[id]?.builds?.[mode])) return true;
  return false;
}
function edgeEnabled(e) {
  const a = P[e.sourcePortId], b = P[e.targetPortId];
  if (!a || !b) return false;
  if (nodeOff(N[a.nodeId]) || nodeOff(N[b.nodeId])) return false;
  const id = (e.originalId || e.id).replace(/^inner_/, '').split('_upper')[0].split('_lower')[0];
  if (mode === 'bench' && /^(e_cmd_drive|e_cmd_yaw)$/.test(id)) return false;
  if (mode === 'formal' && /^(e_ff_yaw|e_vision_ff|e_aux_yaw|e_yaw_aux|e_input_aux|e_aux_imu)$/.test(id)) return false;
  return true;
}

/* ---------------- 布局与持久化 ---------------- */
function defaultLayoutFor(sid) { return MapModel.defaultLayout(model, sid); }
function ensureSceneLayout(sid) {
  if (!S[sid]) return;
  const def = defaultLayoutFor(sid);
  for (const n of vals(N).filter(x => x.sceneId === sid)) {
    if (!layoutState.pos[n.id] || !Number.isFinite(layoutState.pos[n.id].x)) {
      const d = def[n.id] || { x: 0, y: 0, w: 300, h: 220 };
      layoutState.pos[n.id] = { ...d };
    }
  }
}
function ensureAllLayouts() { for (const sid of Object.keys(S)) ensureSceneLayout(sid); }
function heightOf(id) { return runtimeH[id] || layoutState.pos[id]?.h || 220; }
function slotRect(id) { const p = layoutState.pos[id]; return p ? { x: p.x, y: p.y, w: p.w, h: p.h || 420 } : null; }
function makeSnap(withModel = false) {
  return { layout: structuredClone(layoutState), model: withModel ? structuredClone(model) : null };
}
function restoreSnap(snap) {
  layoutState = structuredClone(snap.layout);
  if (snap.model) rebindModel(structuredClone(snap.model));
  ensureAllLayouts(); renderAll(); saveNow();
}
function pushHistory(before, label = '编辑') {
  history.push({ ...before, label }); if (history.length > 60) history.shift();
  future = []; dirtySinceExport = true; updateHistoryButtons(); saveNow();
}
function commitLayout(before, label = '布局调整') { pushHistory(before, label); updateHistoryButtons(); }
function commitSemantic(before, label = '语义编辑') { semanticModified = true; pushHistory(before, label); rebindModel(model); renderAll(); saveNow(); }
function undo() {
  if (!history.length) return;
  const entry = history.pop();
  future.push({ layout: structuredClone(layoutState), model: entry.model ? structuredClone(model) : null, label: entry.label });
  restoreSnap(entry); toast('已撤销：' + entry.label); updateHistoryButtons();
}
function redo() {
  if (!future.length) return;
  const entry = future.pop();
  history.push({ layout: structuredClone(layoutState), model: entry.model ? structuredClone(model) : null, label: entry.label });
  restoreSnap(entry); toast('已重做：' + entry.label); updateHistoryButtons();
}
function updateHistoryButtons() { $('undo').disabled = !history.length; $('redo').disabled = !future.length; }

function sanitizeLayout(raw) {
  if (!raw || typeof raw !== 'object') throw new Error('布局数据不是对象');
  const out = { pos: {}, routes: {}, groups: [], locked: {}, appearance: {}, routeLocked: {}, orphans: {}, autoResolved: { root: true, multiply: true, ...(raw.autoResolved || {}) } };
  const finite = n => Number.isFinite(n) && Math.abs(n) < 1e7;
  for (const [id, p] of Object.entries(raw.pos || {})) {
    if (!finite(p?.x) || !finite(p?.y)) throw new Error('节点坐标非法：' + id);
    if (!N[id]) { out.orphans[id] = p; continue; }
    out.pos[id] = { x: p.x, y: p.y, w: finite(p.w) ? clamp(p.w, 120, 2400) : 300, h: finite(p.h) ? clamp(p.h, 70, 1800) : 220 };
  }
  for (const [eid, r] of Object.entries(raw.routes || {})) {
    if (!E[eid]) continue;
    const arr = Array.isArray(r) ? r : (r && Number.isFinite(r.x) ? [r] : null);
    if (!arr || arr.length > 64 || !arr.every(p => finite(p.x) && finite(p.y))) throw new Error('折点数据非法：' + eid);
    out.routes[eid] = arr.map(p => ({ x: p.x, y: p.y }));
  }
  for (const k of ['routeLocked', 'locked', 'appearance']) if (raw[k] && typeof raw[k] === 'object') out[k] = structuredClone(raw[k]);
  if (Array.isArray(raw.groups)) {
    for (const g of raw.groups) {
      if (Array.isArray(g)) { // 旧 depth 格式：节点 ID 数组
        const ids = g.filter(id => N[id]); if (ids.length) out.groups.push({ id: 'grp_' + out.groups.length, name: '分组 ' + (out.groups.length + 1), nodeIds: ids, color: 'plain', collapsed: false });
      } else if (g && Array.isArray(g.nodeIds)) {
        const ids = [...new Set(g.nodeIds.filter(id => N[id]))];
        out.groups.push({ id: String(g.id || 'grp_' + out.groups.length), name: String(g.name || '分组'), nodeIds: ids, color: String(g.color || 'plain'), collapsed: !!g.collapsed });
      }
    }
  }
  // 同一节点只归入一个视觉分组，避免多重父级。
  const seen = new Set();
  out.groups = out.groups.filter(g => { const ids = g.nodeIds.filter(id => !seen.has(id)); ids.forEach(id => seen.add(id)); g.nodeIds = ids; return ids.length > 0; });
  return out;
}

function saveNow() {
  clearTimeout(wireDraftTimer);
  const payload = {
    v: 2, projectId: baseGraph.projectId, baseRevision: baseGraph.revision, savedAt: new Date().toISOString(),
    layout: layoutState, cameras, scene, mode, bookmarks, recent, semanticModified,
    model: semanticModified ? model : null
  };
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(payload));
    storageFailed = false; dirtySinceExport = false;
    setSaveStatus('本地已保存', false);
  } catch (err) {
    storageFailed = true;
    setSaveStatus('保存失败 · 请导出', true);
  }
  updateStatusText();
}
function saveSoon() { clearTimeout(wireDraftTimer); wireDraftTimer = setTimeout(saveNow, 160); }
function setSaveStatus(text, warn) { $('save-state').textContent = text; $('save-state').classList.toggle('warn', !!warn); $('save-detail').textContent = text; }
function updateStatusText() {
  const active = worldEdges.filter(e => edgeEnabled(e.e || e)).length;
  $('scene-stat').textContent = `${worldItems.length} 节点 │ ${worldEdges.length} 连线 │ 修订 ${baseGraph.revision}`;
  if (!storageFailed) $('save-detail').textContent = dirtySinceExport ? '本地已保存 · 待导出' : '本地已保存';
  void active;
}
function loadSaved() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY); if (!raw) return;
    const v = JSON.parse(raw);
    if (v?.layout) layoutState = sanitizeLayout(v.layout);
    if (v?.cameras && typeof v.cameras === 'object') {
      for (const [sid, c] of Object.entries(v.cameras)) if (S[sid] && Number.isFinite(c.x) && Number.isFinite(c.y) && c.z >= .06 && c.z <= 3) cameras[sid] = { x: c.x, y: c.y, z: c.z };
    }
    if (v?.model && v.baseRevision === baseGraph.revision) {
      const candidate = v.model;
      rebindModel({ N: candidate.nodes || candidate.N, P: candidate.ports || candidate.P, E: candidate.edges || candidate.E, S: candidate.scenes || candidate.S, G: candidate.groups || candidate.G });
      semanticModified = true;
    }
    if (v?.mode === 'bench' || v?.mode === 'formal') mode = v.mode;
    if (Array.isArray(v?.bookmarks)) bookmarks = v.bookmarks.slice(0, 40);
    if (Array.isArray(v?.recent)) recent = v.recent.slice(0, 16);
  } catch (e) { console.warn('忽略无法读取的本地缓存', e); }
}

/* ---------------- 相机、深度与导航 ---------------- */
function W() { return $('stage').clientWidth || 1000; }
function H() { return $('stage').clientHeight || 700; }
function toWorld(clientX, clientY) {
  const r = $('stage').getBoundingClientRect();
  return { x: (clientX - r.left - cam.x) / cam.z, y: (clientY - r.top - cam.y) / cam.z };
}
function currentDepth() {
  const wy = (H() / 2 - cam.y) / cam.z;
  const p = scenePath(scene);
  if (scene === 'root') return clamp(-wy / 160, -3, 3);
  if (p.includes('d_upper')) return clamp(2.25 - (wy + 80) / 2400, .15, 3);
  if (p.includes('d_lower')) return clamp(-2.25 - (wy - 80) / 2400, -3, -.15);
  return clamp(-wy / 360, -3, 3);
}
function applyCamera(save = true) {
  $('world').style.transform = `translate(${cam.x.toFixed(2)}px,${cam.y.toFixed(2)}px) scale(${cam.z.toFixed(5)})`;
  $('world').style.setProperty('--z', cam.z.toFixed(5));
  if (!sceneTimelineActive) cameras[scene] = { ...cam };
  const z = cam.z;
  $('grid').style.backgroundSize = `${72 * z}px ${72 * z}px`;
  $('grid').style.backgroundPosition = `${((cam.x % (72 * z)) + 72 * z) % (72 * z)}px ${((cam.y % (72 * z)) + 72 * z) % (72 * z)}px`;
  $('art-far').style.transform = `translate(${((cam.x - W() / 2) * .04).toFixed(1)}px,${((cam.y - H() / 2) * .04).toFixed(1)}px)`;
  $('art-mid').style.transform = `translate(${((cam.x - W() / 2) * .16).toFixed(1)}px,${((cam.y - H() / 2) * .16).toFixed(1)}px)`;
  const d = currentDepth();
  $('depth-value').textContent = (d > 0 ? '+' : '') + d.toFixed(2);
  $('layer-value').textContent = 'L ' + String(Math.max(0, scenePath(scene).length - 1)).padStart(2, '0');
  $('zoom').textContent = Math.round(z * 100) + '%';
  $('art-far').style.opacity = String(clamp(.06 + d * .012, .025, .1));
  $('art-mid').style.opacity = String(clamp(.08 - d * .012, .03, .12));
  updateDepthRuler(d); updateMinimapViewport();
  const densityChanged = applyDensity();
  if (densityChanged && worldItems.length) {
    // 密度切换改变端口行可见性与卡片高度：必须重测锚点并重算路径，绝不让线离开端口。
    updatePointsFromDOM(); renderWires(); renderMinimap();
  }
  updateStatusText();
  if (save) saveSoon();
}
function zoomAt(factor, px = W() / 2, py = H() / 2, record = false) {
  cancelCameraMotion();
  const oldZ = cam.z, z = clamp(oldZ * factor, .06, 3), k = z / oldZ;
  cam = { x: px + (cam.x - px) * k, y: py + (cam.y - py) * k, z };
  applyCamera();
}
function boundsForNodes(ids = worldItems.map(i => i.id)) {
  const rects = ids.map(id => slotRect(id)).filter(Boolean);
  if (!rects.length) return { x: -200, y: -150, w: 400, h: 300 };
  const x = Math.min(...rects.map(r => r.x)), y = Math.min(...rects.map(r => r.y));
  const x2 = Math.max(...rects.map(r => r.x + r.w)), y2 = Math.max(...rects.map(r => r.y + r.h));
  return { x, y, w: Math.max(40, x2 - x), h: Math.max(40, y2 - y) };
}
function fitCamera(ids, remember = true) {
  const list = ids?.length ? ids : worldItems.filter(i => !i.isProxy).map(i => i.id);
  if (remember) pushViewState();
  const b = boundsForNodes(list);
  const z = clamp(Math.min((W() - 76) / b.w, (H() - 90) / b.h), .12, 1.35);
  cam = { z, x: W() / 2 - (b.x + b.w / 2) * z, y: H() / 2 - (b.y + b.h / 2) * z };
  applyCamera();
}
function focusCameraOnNode(id, z = Math.max(cam.z, .95), remember = true) {
  const r = displayRect(id); if (!r) return;
  if (remember) pushViewState();
  cam = { z: clamp(z, .1, 2.4), x: (W() - (detail.hidden ? 0 : 0)) / 2 - (r.x + r.w / 2) * z, y: H() / 2 - (r.y + r.h / 2) * z };
  applyCamera();
}
function pushViewState() { viewBackStack.push({ scene, cam: { ...cam }, selected: [...selected] }); if (viewBackStack.length > 60) viewBackStack.shift(); $('nav-back').disabled = false; }
function goViewBack() {
  const prev = viewBackStack.pop();
  if (!prev) { toast('没有更早的镜头位置'); return; }
  cancelMotion(); scene = prev.scene; selected = new Set(prev.selected); inspectorSubject = null; inspectorOpen(false);
  cam = { ...prev.cam }; renderAll(); applyCamera(); saveNow();
}
function focusDepth(where) {
  pushViewState();
  if (scene !== 'root') { visitScene('root', { noAnim: true, keepInspector: true }); }
  const z = Math.max(cam.z, .86), worldY = where === 'upper' ? -320 : where === 'lower' ? 320 : 0;
  cam = { z, x: cam.x, y: H() / 2 - worldY * z }; applyCamera();
}

/* ---------------- 显示位置、分组与几何 ---------------- */
function groupForNode(id) { return layoutState.groups.find(g => g.nodeIds.includes(id)); }
function groupBounds(g) {
  const ns = g.nodeIds.filter(id => N[id] && N[id].sceneId === scene && layoutState.pos[id]);
  if (!ns.length) return null;
  const b = boundsForNodesRaw(ns);
  return { x: b.x - 18, y: b.y - 18, w: b.w + 36, h: b.h + 36 };
}
function boundsForNodesRaw(ids) {
  const rs = ids.map(id => { const p = layoutState.pos[id]; return { x: p.x, y: p.y, w: p.w, h: heightOf(id) }; });
  const x = Math.min(...rs.map(r => r.x)), y = Math.min(...rs.map(r => r.y));
  return { x, y, w: Math.max(...rs.map(r => r.x + r.w)) - x, h: Math.max(...rs.map(r => r.y + r.h)) - y };
}
function proxyRect(g) {
  if (!layoutState.groupProxyPos) layoutState.groupProxyPos = {};
  if (!layoutState.groupProxyPos[g.id]) {
    const b = groupBounds(g) || { x: 0, y: 0, w: 260, h: 150 };
    layoutState.groupProxyPos[g.id] = { x: b.x, y: b.y, w: Math.max(250, Math.min(380, b.w)), h: 116 };
  }
  return layoutState.groupProxyPos[g.id];
}
function displayRect(id) {
  const n = N[id]; if (!n) return null;
  const g = groupForNode(id);
  if (g?.collapsed) return proxyRect(g);
  const p = layoutState.pos[id]; if (!p) return null;
  return { x: p.x, y: p.y, w: p.w, h: heightOf(id) };
}
function portList(nodeId) { return vals(P).filter(p => p.nodeId === nodeId).sort((a, b) => (a.order || 0) - (b.order || 0)); }
function updatePointsFromDOM() {
  // 以端口相对所属节点 DOM 矩形的位置反推世界坐标，完全不依赖 #world 当前 CSS transform 是否与 cam 同步。
  points = {};
  const ctxMap = new Map();
  for (const ne of $('nodes-layer').querySelectorAll('.node[data-id]')) {
    const id = ne.dataset.id, lp = layoutState.pos[id]; if (!lp) continue;
    const nr = ne.getBoundingClientRect(), scale = ne.offsetWidth > 0 && nr.width > 0 ? nr.width / ne.offsetWidth : (cam.z || 1);
    runtimeH[id] = ne.offsetHeight;
    const nx = lp.x, ny = lp.y, nw = lp.w || ne.offsetWidth, nh = ne.offsetHeight || lp.h || 200;
    ctxMap.set(id, { nx, ny, nw, nh });
    for (const el of ne.querySelectorAll('.port-handle[data-port]')) {
      const hr = el.getBoundingClientRect();
      if (!el.offsetParent || hr.width < 0.2) continue; // 密度隐藏的端口不读 0,0
      const wx = nx + (hr.left - nr.left + hr.width / 2) / scale, wy = ny + (hr.top - nr.top + hr.height / 2) / scale;
      points[el.dataset.port] = { x: clamp(wx, nx - 8, nx + nw + 8), y: clamp(wy, ny + 4, ny + nh - 4) };
    }
  }
  // 被密度折叠隐藏的端口给出节点侧缘附近的有限锚点；板壳端口由根层专用几何处理。
  for (const item of worldItems) {
    if (item.isProxy || item.id === 'upper' || item.id === 'lower') continue;
    const ctx = ctxMap.get(item.id); if (!ctx) continue;
    const allP = portList(item.id);
    for (const p of allP) {
      if (points[p.id]) continue;
      const same = allP.filter(q => q.direction === p.direction), idx = Math.max(0, same.findIndex(q => q.id === p.id));
      const frac = (idx + 1) / (same.length + 1), y = ctx.ny + ctx.nh * (0.44 + 0.46 * frac);
      points[p.id] = p.direction === 'output' ? { x: ctx.nx + ctx.nw, y } : { x: ctx.nx, y };
    }
  }
}
function portAnchorNear(pt, rect, isSource) {
  if (pt && Number.isFinite(pt.x) && Number.isFinite(pt.y) && pt.x >= rect.x - 22 && pt.x <= rect.x + rect.w + 22 && pt.y >= rect.y - 24 && pt.y <= rect.y + rect.h + 24) return { x: pt.x, y: pt.y };
  return { x: isSource ? rect.x + rect.w : rect.x, y: clamp(pt && Number.isFinite(pt.y) ? pt.y : rect.y + rect.h * .55, rect.y + 36, rect.y + rect.h - 28) };
}
function segHitsRect(a, b, r) {
  const x1 = r.x + 6, x2 = r.x + r.w - 6, y1 = r.y + 6, y2 = r.y + r.h - 6;
  if (x2 <= x1 || y2 <= y1) return false;
  if (Math.abs(a.y - b.y) < .5) { const y = a.y; return y > y1 && y < y2 && Math.min(Math.max(a.x, b.x), x2) - Math.max(Math.min(a.x, b.x), x1) > 1; }
  if (Math.abs(a.x - b.x) < .5) { const x = a.x; return x > x1 && x < x2 && Math.min(Math.max(a.y, b.y), y2) - Math.max(Math.min(a.y, b.y), y1) > 1; }
  return true;
}
function spreadPortX(nodeId, portId, rect) {
  const ps = portList(nodeId).filter(p => p.direction === (P[portId]?.direction || 'output'));
  const idx = Math.max(0, ps.findIndex(p => p.id === portId));
  const ratio = ps.length > 1 ? (idx + 1) / (ps.length + 1) : .5;
  return rect.x + rect.w * clamp(ratio, .1, .9);
}
function autoEdgePoints(e) {
  const a = P[e.sourcePortId], b = P[e.targetPortId]; if (!a || !b) return [];
  const ra = displayRect(a.nodeId), rb = displayRect(b.nodeId); if (!ra || !rb) return [];
  const samePair = worldEdges.filter(x => {
    const pa = P[x.e.sourcePortId], pb = P[x.e.targetPortId];
    return (pa.nodeId === a.nodeId && pb.nodeId === b.nodeId) || (pa.nodeId === b.nodeId && pb.nodeId === a.nodeId);
  });
  const lane = (samePair.findIndex(x => x.e.id === e.id) - (samePair.length - 1) / 2) * 16;
  if (scene === 'root') {
    const down = (rb.y + rb.h / 2) >= (ra.y + ra.h / 2);
    const sy = down ? ra.y + ra.h : ra.y, ty = down ? rb.y : rb.y + rb.h;
    const sx = (ra.w > 400 ? spreadPortX(a.nodeId, e.sourcePortId, ra) : ra.x + ra.w / 2) + lane * .35;
    const tx = (rb.w > 400 ? spreadPortX(b.nodeId, e.targetPortId, rb) : rb.x + rb.w / 2) + lane * .35;
    const midY = (sy + ty) / 2 + lane * .3;
    return [{ x: sx, y: sy }, { x: sx, y: midY }, { x: tx, y: midY }, { x: tx, y: ty }];
  }
  const p = portAnchorNear(points[e.sourcePortId], ra, true), q = portAnchorNear(points[e.targetPortId], rb, false);
  const p1 = { x: p.x + 22, y: p.y }, q1 = { x: q.x - 22, y: q.y };
  const loX = Math.min(ra.x, rb.x) - 80, hiX = Math.max(ra.x + ra.w, rb.x + rb.w) + 80;
  const nearRects = worldItems.filter(n => !n.isProxy && n.id !== a.nodeId && n.id !== b.nodeId).map(n => displayRect(n.id)).filter(r => r && r.x < hiX && r.x + r.w > loX);
  const yTop = Math.min(ra.y, rb.y, ...nearRects.map(r => r.y)) - 26 - (Math.abs(lane) % 5) * 12;
  const yBot = Math.max(ra.y + ra.h, rb.y + rb.h, ...nearRects.map(r => r.y + r.h)) + 26 + (Math.abs(lane) % 5) * 12;
  const midX = (p1.x + q1.x) / 2 + lane;
  const midOptions = [
    [{ x: midX, y: p.y }, { x: midX, y: q.y }],
    [{ x: q1.x - 24 - Math.abs(lane) * .3, y: p.y }, { x: q1.x - 24 - Math.abs(lane) * .3, y: q.y }],
    [{ x: p1.x, y: yTop }, { x: q1.x, y: yTop }],
    [{ x: p1.x, y: yBot }, { x: q1.x, y: yBot }],
    [{ x: p1.x + 18, y: p.y }, { x: p1.x + 18, y: yTop + 10 }, { x: q1.x - 12, y: yTop + 10 }, { x: q1.x - 12, y: q.y }]
  ];
  const obstacles = worldItems.filter(n => !n.isProxy).map(n => displayRect(n.id)).filter(Boolean);
  let best = null, bestScore = Infinity;
  for (const mids of midOptions) {
    const pts = [p, p1, ...mids, q1, q];
    let crossings = 0, len = 0, lastX = 0;
    for (let i = 0; i < pts.length - 1; i++) {
      const u = pts[i], v = pts[i + 1];
      len += Math.abs(v.x - u.x) + Math.abs(v.y - u.y);
      // 首尾两段只是端口短引出，不参与内部矩形穿越判定。
      if (i === 0 || i === pts.length - 2) continue;
      for (const r of obstacles) if (segHitsRect(u, v, r)) crossings++;
      void lastX;
    }
    const score = crossings * 1e7 + len + pts.length * 18;
    if (score < bestScore) { bestScore = score; best = pts; }
  }
  return best || [p, q];
}
function pointsToPath(pts, smooth = false) {
  if (!pts.length) return '';
  const clean = pts.filter((p, i) => i === 0 || Math.hypot(p.x - pts[i - 1].x, p.y - pts[i - 1].y) > .4);
  if (clean.length < 2) return '';
  if (!smooth || clean.length < 2) return 'M' + clean.map((p, i) => (i ? 'L' : '') + p.x.toFixed(1) + ' ' + p.y.toFixed(1)).join(' ');
  const a = clean[0], b = clean[clean.length - 1], dx = Math.max(40, Math.abs(b.x - a.x) * .5);
  return `M${a.x.toFixed(1)} ${a.y.toFixed(1)} C${(a.x + dx).toFixed(1)} ${a.y.toFixed(1)} ${(b.x - dx).toFixed(1)} ${b.y.toFixed(1)} ${b.x.toFixed(1)} ${b.y.toFixed(1)}`;
}
function edgeRoute(e) {
  const auto = autoEdgePoints(e), wps = layoutState.routes[e.id];
  let pts = auto;
  if (wps?.length) {
    const first = auto[0], last = auto[auto.length - 1];
    pts = [first, ...wps, last];
  } else if (routeStyle === 'straight') pts = [auto[0], auto[auto.length - 1]];
  const d = pointsToPath(pts, routeStyle === 'bezier');
  let mid = pts[Math.floor(pts.length / 2)] || { x: 0, y: 0 };
  if (pts.length >= 2) {
    const a = pts[Math.floor((pts.length - 1) / 2)], b = pts[Math.floor((pts.length - 1) / 2) + 1];
    mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
  }
  return { pts, d, mid };
}

/* ---------------- 画布渲染 ---------------- */
function matrixSummaryInner(n) { return typeof renderMatrixBoard === 'function' ? renderMatrixBoard(n) : ''; }
function explanationHTML(n) {
  const ex = n.metadata?.explanation;
  if (!ex) return `<p class="node-desc">${esc(n.description || '待补充说明')}</p>`;
  return ['receives', 'process', 'produces'].filter(k => ex[k]).map(k => `<div class="exp-line"><b>${{ receives: '接收', process: '处理', produces: '输出' }[k]}</b>${esc(ex[k])}</div>`).join('');
}
function cardHTML(item) {
  const n = N[item.id];
  if (item.isProxy) {
    return `<article class="node group-proxy" data-proxy-group="${esc(item.g.id)}" tabindex="0" style="left:${item.r.x}px;top:${item.r.y}px;width:${item.r.w}px;height:${item.r.h}px"><div class="panel-eyebrow">// COLLAPSED GROUP</div><h3>${esc(item.g.name)}</h3><p class="node-desc">${item.g.nodeIds.length} 个内部节点已折叠；展开恢复原坐标</p><button data-action="toggle-group" data-group-id="${esc(item.g.id)}">展开分组</button></article>`;
  }
  const p = layoutState.pos[n.id];
  const off = nodeOff(n), sel = selected.has(n.id), locked = !!layoutState.locked[n.id];
  const ref = n.sourceRefs?.[0], chs = nodeChannelIds(n), isBoard = n.id === 'upper' || n.id === 'lower';
  const traceHit = traceState?.nodes?.has(n.id) || traceState?.nodes?.has ? (traceState?.nodes?.has?.(n.id) ? 1 : 0) : 0;
  const classes = ['node', isBoard ? 'board' + (n.id === 'lower' ? ' lower-board' : '') : '', chs.length ? 'bus-node' : '', n.kind === 'matrix' ? 'matrix-node' : '', n.kind === 'annotation' ? 'kind-annotation' : '', off ? 'unavailable' : '', sel ? 'selected' : '', traceState ? (traceState.nodes.includes(n.id) ? 'trace-hit' : 'muted') : ''].filter(Boolean).join(' ');
  const st = `left:${p.x}px;top:${p.y}px;width:${p.w}px;${n.kind === 'matrix' ? '' : `min-height:${Math.min(p.h, 260)}px`}`;
  let inner = '';
  if (isBoard) {
    const children = (n.id === 'upper' ? ['input', 'imu', 'pitch', 'vision'] : ['drive', 'yaw', 'recovery']).map(id => N[id]).filter(Boolean);
    const loopLabels = { input: '5 ms · 输入汇总', imu: '1 kHz INS · 姿态', pitch: '500 Hz · 本板闭环', vision: 'USB SP · 视觉源', drive: '1 kHz · LQR / VMC', yaw: '500 Hz · 本板闭环', recovery: 'S0–S7 · 状态机' };
    inner = `<div class="board-top"><div><div class="panel-eyebrow">// ${n.id === 'upper' ? 'GIMBAL' : 'CHASSIS'} BOARD / ${off ? 'BUILD OFF' : 'LOCAL LOOPS'}</div><h3>${esc(n.label)}</h3><div class="board-sub">${n.id === 'upper' ? 'Pitch 在本板 CAN2 闭环 │ 发送 0x315 / 台架帧' : 'Yaw 在本板 CAN1 闭环 │ 运动反馈走本板 IMU'}</div></div><div class="board-actions"><button data-focus-board="${n.id}">聚焦</button><button class="go-btn" data-action="enter-scene" data-scene-id="${n.detailSceneId}">进入 ↗</button></div></div>` +
      `<div class="board-preview">${children.map(c => `<button class="preview-module ${nodeOff(c) ? 'unavailable' : ''}" data-board-child="${c.id}" title="进入所属板内定位 ${esc(c.label)}"><span class="pm-text"><small>${esc(loopLabels[c.id] || '模块')}</small><strong>${esc(c.label.split(' · ')[0])}</strong></span><span>↗</span></button>`).join('')}</div>` +
      `<div class="board-port-rail">${portList(n.id).slice(0, 12).map((pt, i, arr) => `<span class="port-handle bp" data-port="${pt.id}" title="${esc(pt.label)}" style="left:${((i + 1) / (arr.length + 1) * 100).toFixed(1)}%"></span>`).join('')}</div>`;
  } else if (chs.length) {
    inner = `<div class="bus-inner"><div class="bus-title"><span>CAN1 ${off ? '／ 本构建未启用' : '／ 零截面链路'}</span><span>${n.id.toUpperCase()}</span></div><div class="bus-frames">${chs.map(id => { const c = channelById[id]; return `<button data-channel-chip="${id}" class="${lockedChannel === id ? 'locked' : ''} ${c.builds[mode] ? '' : 'disabled'}" aria-pressed="${lockedChannel === id}">0x${id} ${c.direction === 'up' ? '↑' : '↓'}</button>`; }).join('')}</div></div>`;
  } else if (n.kind === 'matrix') {
    inner = `<div class="node-head"><span>// INTERACTIVE MATRIX</span><span class="tag">4 × 10</span></div>${matrixSummaryInner(n)}`;
  } else {
    const kindLabel = n.kind?.startsWith('boundary') ? 'BOUNDARY' : (n.kind || 'FUNCTION').toUpperCase();
    const tag = off ? '本构建未启用' : n.status === 'implemented' ? '源码已实现' : '待核';
    const portsHTML = layers.端口 ? `<div class="node-ports">${portList(n.id).map((pt, idx) => {
      const out = pt.direction === 'output';
      return `<div class="port-row ${out ? 'output' : 'input'} ${idx >= 3 ? 'extra-port' : ''}" title="${esc(pt.label)}${pt.unit ? ' [' + esc(pt.unit) + ']' : ''}"><span class="port-handle" data-port="${pt.id}" title="${esc(pt.label)}"></span><span class="p-label">${esc(pt.label)}${pt.unit ? ' [' + esc(pt.unit) + ']' : ''}</span></div>`;
    }).join('')}</div>` : '';
    const ex = n.metadata?.explanation;
    const noteBody = n.kind === 'annotation' ? `<div class="note-body" data-no-drag>${MapEng.markdown(n.description || '')}</div>` : explanationHTML(n) + (n.description && ex ? `<p class="node-desc">${esc(n.description.slice(0, 90))}</p>` : '');
    const snippet = ref && code[`${ref.path}@${ref.line}-${ref.endLine || ref.line}`]?.find(l => l.trim() && !/^\s*(\/\/|\*|\/\*|\{|\})/.test(l));
    inner = `<div class="node-head"><span>// ${esc(kindLabel)}</span><span class="tag">${esc(tag)}</span></div><h3>${esc(n.label)}</h3>${ref ? `<div class="symbol-line">${esc(ref.symbol || '—')}</div>` : ''}<div class="node-body">${noteBody}${portsHTML}</div><div class="node-foot"><span>${ref ? `${esc(ref.path.split('/').pop())} L${ref.line}${ref.endLine && ref.endLine !== ref.line ? '–' + ref.endLine : ''}` : '说明资料 / 无源码引用'}</span><span class="node-foot-actions">${locked ? '<span class="lock-badge">锁</span>' : ''}${ref ? `<button data-node-source="${n.id}" title="打开真实源码">源码</button>` : ''}${n.detailSceneId ? `<button data-action="enter-scene" data-scene-id="${n.detailSceneId}">进入</button>` : ''}</span></div>${snippet ? `<div class="lens">${esc(snippet.trim())}</div>` : ''}`;
  }
  return `<article tabindex="0" data-id="${n.id}" class="${classes}" style="${st}">${inner}${n.kind !== 'matrix' ? '<span class="resize-handle" data-resize="' + n.id + '" title="拖动调整尺寸"></span>' : ''}</article>`;
}


function resolveFirstVisitOverlaps() {
  if (layoutState.autoResolved?.[scene]) return;
  const ids = worldItems.filter(i => !i.isProxy).map(i => i.id);
  const overlaps = (a, b) => a.x < b.x + b.w + 18 && b.x < a.x + a.w + 18 && a.y < b.y + b.h + 34 && b.y < a.y + a.h + 34;
  for (let pass = 0; pass < 40; pass++) {
    let changed = false;
    const list = ids.map(id => ({ id, ...slotRect(id) })).sort((a, b) => a.y - b.y || a.x - b.x);
    for (let i = 0; i < list.length; i++) for (let j = i + 1; j < list.length; j++) {
      const a = list[i], b = list[j];
      if (overlaps(a, b)) {
        layoutState.pos[b.id].y = Math.round(a.y + a.h + 42);
        b.y = layoutState.pos[b.id].y; changed = true;
      }
    }
    if (!changed) break;
  }
  for (const id of ids) { const el = $('nodes-layer').querySelector(`[data-id="${CSS.escape(id)}"]`); if (el) el.style.top = layoutState.pos[id].y + 'px'; }
  layoutState.autoResolved = layoutState.autoResolved || { root: true, multiply: true };
  layoutState.autoResolved[scene] = true;
  syncRuntimeHeights(); updatePointsFromDOM(); saveSoon();
}

function groupHTML(g) {
  if (g.collapsed) return '';
  const b = groupBounds(g); if (!b) return '';
  return `<div class="region" style="left:${b.x}px;top:${b.y}px;width:${b.w}px;height:${b.h}px"><div class="group-bar" data-group-bar="${esc(g.id)}"><strong>${esc(g.name)}</strong><span>${g.nodeIds.length}</span><button data-action="toggle-group" data-group-id="${esc(g.id)}" title="折叠分组">折叠</button></div></div>`;
}

function renderWorld() {
  ensureSceneLayout(scene);
  const groupsHere = layoutState.groups.filter(g => g.nodeIds.some(id => N[id]?.sceneId === scene));
  const proxies = groupsHere.filter(g => g.collapsed && groupBounds(g)).map(g => ({ isProxy: true, id: '__proxy_' + g.id, g, r: proxyRect(g) }));
  worldItems = vals(N).filter(n => n.sceneId === scene && (layers.注释 || n.kind !== 'annotation') && !groupForNode(n.id)?.collapsed).map(n => ({ id: n.id, isProxy: false })).concat(proxies);
  const edgesInScene = vals(E).filter(e => { const a = P[e.sourcePortId], b = P[e.targetPortId]; return a && b && N[a.nodeId]?.sceneId === scene && N[b.nodeId]?.sceneId === scene; });
  worldEdges = edgesInScene.filter(e => {
    const a = P[e.sourcePortId].nodeId, b = P[e.targetPortId].nodeId;
    const ga = groupForNode(a)?.collapsed, gb = groupForNode(b)?.collapsed;
    return !(ga && gb && groupForNode(a).id === groupForNode(b).id);
  }).map(e => ({ e }));

  $('groups-layer').innerHTML = groupsHere.map(groupHTML).join('');
  $('can-section').innerHTML = scene === 'root' ? `<div class="can-band" style="left:-1500px;top:-39px;width:3000px;height:78px"><div class="hatch-edge top"></div><span class="band-caption">CAN1 · 零截面 00</span><span class="band-caption-right">数据交换带 / 箭头按真实发送方向</span><div class="hatch-edge bottom"></div></div>` : '';
  $('nodes-layer').innerHTML = worldItems.map(cardHTML).join('');
  // 先把相机 transform 与密度类落到 DOM，再读取相对节点矩形得到的端口世界坐标，最后画线。
  $('world').style.transform = `translate(${cam.x.toFixed(2)}px,${cam.y.toFixed(2)}px) scale(${cam.z.toFixed(5)})`;
  $('world').style.setProperty('--z', cam.z.toFixed(5));
  syncRuntimeHeights();
  applyDensity();
  syncRuntimeHeights();
  resolveFirstVisitOverlaps();
  updatePointsFromDOM();
  renderWires();
  renderWaypoints();
  renderMinimap();
  applyCamera(false);
}
function syncRuntimeHeights() {
  for (const item of worldItems) {
    const id = item.isProxy ? item.id : item.id;
    const el = item.isProxy ? document.querySelector(`[data-proxy-group="${CSS.escape(item.g.id)}"]`) : $('nodes-layer').querySelector(`[data-id="${CSS.escape(item.id)}"]`);
    if (el) runtimeH[id] = el.offsetHeight;
  }
}
function renderWires() {
  const markers = `<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5.5" markerHeight="5.5" orient="auto"><path d="M0 0L10 5L0 10Z" fill="context-stroke"/></marker></defs>`;
  if (!layers.连线) { $('wires').innerHTML = markers; return; }
  let html = markers;
  for (const item of worldEdges) {
    const { e } = item, r = edgeRoute(e), en = edgeEnabled(e);
    const sa = P[e.sourcePortId]?.nodeId, sb = P[e.targetPortId]?.nodeId;
    const outFromSel = selected.has(sa), inToSel = selected.has(sb), selRel = outFromSel || inToSel;
    const hoverRel = hoverNodeId && (sa === hoverNodeId || sb === hoverNodeId);
    const focusOn = hoverNodeId ? true : (selected.size === 1 && !traceState);
    const focusRel = hoverNodeId ? hoverRel : selRel;
    const lit = selectedEdge === e.id || traceState?.edges?.includes(e.id) || (!hoverNodeId && selRel) || hoverRel;
    const kind = e.kind === 'control' ? 'kind-control' : e.kind === 'state' ? 'kind-state' : 'kind-data';
    const cls = `edge-line ${kind} ${lit ? 'lit' : ''} ${!en ? 'inactive' : ''} ${focusOn && !focusRel && en ? 'context-dim' : ''} ${hoverRel ? 'hover-rel' : ''}`;
    html += `<g class="edge-group" data-edge-group="${esc(e.id)}"><path class="edge-hit" data-edge="${esc(e.id)}" d="${r.d}"><title>${esc(e.label || P[e.sourcePortId]?.label || e.id)}${e.condition ? ' / ' + esc(e.condition) : ''}</title></path><path class="${cls}" data-edge-line="${esc(e.id)}" d="${r.d}" marker-end="url(#arrow)"/>`;
    if (lit || selectedEdge === e.id || (scene === 'root' && en)) {
      const lab = (P[e.sourcePortId]?.label || e.label || '').slice(0, 22);
      if (lab && selectedEdge === e.id || lit && lab) html += `<text class="edge-label ${lit ? 'lit' : ''}" data-edge-label="${esc(e.id)}" x="${r.mid.x + 5}" y="${r.mid.y - 5}">${esc(lab)}</text>`;
    }
    html += `</g>`;
  }
  if (simulation === 'pair-mismatch' && scene === 'root') {
    const a = layoutState.pos.ff, b = layoutState.pos.lower;
    if (a && b) {
      const sy = a.y + a.h, ty = b.y, x1 = a.x + 70, x2 = a.x + 120;
      html += `<path class="edge-line sim-angle" d="M${x1} ${sy} V${(sy + ty) / 2 - 12} H${x1 + 16} V${ty}" marker-end="url(#arrow)"/><path class="edge-line" stroke-dasharray="7 6" d="M${x2} ${sy} V${(sy + ty) / 2 + 14} H${x2 + 34} V${ty}" marker-end="url(#arrow)"/><text class="edge-label lit" x="${x1 + 20}" y="${(sy + ty) / 2}">0x317 角度实线保留</text><text class="edge-label" x="${x2 + 40}" y="${(sy + ty) / 2 + 28}">0x319 前馈虚线 → 本地估算</text>`;
    }
  }
  $('wires').innerHTML = html;
}
function renderWaypoints() {
  const show = new Set(Object.keys(layoutState.routes));
  if (selectedEdge) show.add(selectedEdge);
  let html = '';
  if (editMode) {
    for (const eid of show) {
      if (!E[eid] || (layoutState.routeLocked[eid] && eid !== selectedEdge)) continue;
      const wps = layoutState.routes[eid]; if (!wps) continue;
      wps.forEach((p, i) => { html += `<button class="waypoint-handle" data-wp-edge="${esc(eid)}" data-wp-index="${i}" style="left:${p.x}px;top:${p.y}px" title="拖动折点"></button>`; });
    }
  }
  $('waypoints-layer').innerHTML = html;
}
function updateEdgesIncremental(changedNodeIds) {
  const set = new Set(changedNodeIds);
  for (const item of worldEdges) {
    const a = P[item.e.sourcePortId]?.nodeId, b = P[item.e.targetPortId]?.nodeId;
    if (!set.has(a) && !set.has(b)) continue;
    const r = edgeRoute(item.e);
    for (const p of document.querySelectorAll(`[data-edge="${CSS.escape(item.e.id)}"],[data-edge-line="${CSS.escape(item.e.id)}"]`)) p.setAttribute('d', r.d);
    const lab = document.querySelector(`[data-edge-label="${CSS.escape(item.e.id)}"]`); if (lab) { lab.setAttribute('x', r.mid.x + 5); lab.setAttribute('y', r.mid.y - 5); }
  }
}

function applyDensity() {
  let changed = false;
  for (const item of worldItems) {
    if (item.isProxy || N[item.id].kind === 'matrix') continue;
    const n = N[item.id], sw = (layoutState.pos[n.id]?.w || 300) * cam.z;
    const prev = densityMap[n.id] ?? 2;
    let next = prev;
    const th = prev === 0 ? 143 : prev === 1 ? 264 : prev === 2 ? 462 : 0;
    const downTh = prev === 3 ? 378 : prev === 2 ? 216 : prev === 1 ? 117 : 0;
    if (sw > th && prev < 3) next = sw > 462 ? 3 : sw > 264 ? 2 : sw > 143 ? 1 : 0;
    else if (sw < downTh && prev > 0) next = sw < 117 ? 0 : sw < 216 ? 1 : 2;
    else next = sw < 130 ? 0 : sw < 240 ? 1 : sw < 420 ? 2 : 3;
    if (next !== prev) changed = true;
    densityMap[n.id] = next;
    const el = $('nodes-layer').querySelector(`[data-id="${CSS.escape(n.id)}"]`);
    if (el) { el.classList.remove('density-0', 'density-1', 'density-2', 'density-3'); el.classList.add('density-' + next); runtimeH[n.id] = el.offsetHeight; }
  }
  return changed;
}
function renderMinimap() {
  const box = $('minimap');
  if (!layers.小地图) { $('minimap-box').hidden = true; return; }
  $('minimap-box').hidden = false;
  const rects = worldItems.map(it => ({ ... (it.isProxy ? it.r : displayRect(it.id)), proxy: it.isProxy }));
  const x = rects.length ? Math.min(...rects.map(r => r.x)) : -100, y = rects.length ? Math.min(...rects.map(r => r.y)) : -100;
  const w = rects.length ? Math.max(...rects.map(r => r.x + r.w)) - x : 200, h = rects.length ? Math.max(...rects.map(r => r.y + r.h)) - y : 200;
  const padX = w * .12 + 40, padY = h * .12 + 40;
  const bx = x - padX, by = y - padY, bw = w + padX * 2, bh = h + padY * 2;
  const s = Math.min(176 / bw, 102 / bh), ox = 90 - (bx + bw / 2) * s, oy = 54 - (by + bh / 2) * s;
  miniState = { s, ox, oy, bx, by };
  box.innerHTML = rects.map(r => `<rect x="${(ox + r.x * s).toFixed(1)}" y="${(oy + r.y * s).toFixed(1)}" width="${Math.max(1.5, r.w * s).toFixed(1)}" height="${Math.max(1.5, r.h * s).toFixed(1)}" fill="currentColor" opacity="${r.proxy ? '.25' : '.55'}"/>`).join('') + `<rect id="mini-view" fill="transparent" stroke="currentColor" stroke-width="1.8" x="0" y="0" width="20" height="20"/>`;
  updateMinimapViewport();
}
function updateMinimapViewport() {
  const el = $('mini-view'); if (!el) return;
  const { s, ox, oy } = miniState;
  el.setAttribute('x', (ox - cam.x / cam.z * s).toFixed(2)); el.setAttribute('y', (oy - cam.y / cam.z * s).toFixed(2));
  el.setAttribute('width', Math.max(2, W() / cam.z * s).toFixed(2)); el.setAttribute('height', Math.max(2, H() / cam.z * s).toFixed(2));
}
function renderDepthRulerStatic() {
  let h = '';
  for (let v = 3; v >= -3; v--) {
    const y = 20 + (3 - v) * 53.33, major = v === 0;
    h += `<line class="${major ? 'zero-line' : 'tick-line'}" x1="${major ? 2 : 12}" y1="${y}" x2="30" y2="${y}"/><text class="tick-label" x="30" y="${y + 3}" text-anchor="end">${v > 0 ? '+' + v : v}</text>`;
  }
  h += `<g id="depth-marker"><polygon class="d-marker" points="0,0 -9,-6 -9,6"/></g>`;
  $('depth-ruler').innerHTML = h;
}
function updateDepthRuler(d) {
  const g = $('depth-marker'); if (!g) return;
  const y = 20 + (3 - d) * (320 / 6);
  g.setAttribute('transform', `translate(10,${y.toFixed(1)})`);
}

/* ---------------- 背景线稿（原创，不连接端口） ---------------- */
function initArt() {
  const strata = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  strata.setAttribute('viewBox', '0 0 1600 1000'); strata.setAttribute('preserveAspectRatio', 'none');
  let p = '';
  for (let i = 0; i < 18; i++) {
    let d = '';
    for (let x = -40; x <= 1640; x += 32) { const y = 45 + i * 56 + Math.sin(x / 210 + i * .55) * 24 + Math.cos(x / 90 - i) * 9; d += (x === -40 ? 'M' : 'L') + x + ' ' + y.toFixed(1); }
    p += `<path d="${d}" fill="none" stroke="currentColor" stroke-width="${i % 4 === 0 ? 1.4 : .8}" stroke-opacity="${i % 4 === 0 ? '.8' : '.5'}"/>`;
  }
  strata.innerHTML = p; $('art-far').append(strata);
  const mech = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  mech.setAttribute('viewBox', '0 0 1600 1000'); mech.setAttribute('preserveAspectRatio', 'none');
  // 左上云台俯仰轴弧与右上轮毂；刻意避开中间 CAN 分叉与板卡文字。
  mech.innerHTML = `<g fill="none" stroke="currentColor" stroke-width="1.5">
    <path d="M40 210 H250 L320 260 V390 H40"/><circle cx="190" cy="325" r="96"/><circle cx="190" cy="325" r="70"/><path d="M190 190 A135 135 0 0 1 325 325" stroke-dasharray="4 7"/>
    <g transform="translate(1390,740)"><circle r="150"/><circle r="122" stroke-dasharray="6 9"/><circle r="46"/><circle r="26"/></g>
    <g transform="translate(105,720)"><circle r="82"/><circle r="62" stroke-dasharray="5 8"/></g></g>
    <text x="34" y="90" font-family="Saira,sans-serif" font-size="15" letter-spacing="4" fill="currentColor" stroke="none" opacity=".7">PITCH AXIS / STRUCTURE SKETCH</text>
    <text x="1130" y="955" font-family="Saira,sans-serif" font-size="14" letter-spacing="3" fill="currentColor" stroke="none" opacity=".6">CHASSIS LINKAGE / NOT TO SCALE</text>`;
  $('art-mid').append(mech);
}

/* ---------------- 标记选中与追踪样式 ---------------- */
let sceneTimelineActive = false, hoverNodeId = null;
const fxTimers = new Set();
function laterFx(fn, ms) { const id = setTimeout(() => { fxTimers.delete(id); fn(); }, ms); fxTimers.add(id); return id; }
function clearFxTimers() { for (const id of fxTimers) clearTimeout(id); fxTimers.clear(); }
function ensurePulseLayer() {
  let svg = $('pulse-layer');
  if (!svg) { svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); svg.setAttribute('id', 'pulse-layer'); $('world').append(svg); }
  return svg;
}
function removeSceneFxNodes() {
  document.querySelectorAll('.transition-frame,.port-ghost,.mode-curtain,.scene-curtain,.bridge-svg,.focus-bracket').forEach(el => el.remove());
  clearFxTimers();
  sceneTimelineActive = false;
}
function clearPulseLayer() { const s = $('pulse-layer'); if (s) s.innerHTML = ''; }

function markSelectionDOM() {
  const relatedToSingle = new Set(selected);
  if (selected.size === 1) for (const e of Object.values(E)) { const sa = P[e.sourcePortId]?.nodeId, sb = P[e.targetPortId]?.nodeId; if (selected.has(sa)) relatedToSingle.add(sb); if (selected.has(sb)) relatedToSingle.add(sa); }
  for (const el of $('nodes-layer').querySelectorAll('[data-id]')) {
    const id = el.dataset.id;
    el.classList.toggle('selected', selected.has(id));
    el.classList.toggle('trace-hit', !!traceState && traceState.nodes.includes(id));
    el.classList.toggle('muted', !!traceState && !traceState.nodes.includes(id));
    el.classList.toggle('context-dim', !traceState && ((selected.size === 1 && !relatedToSingle.has(id)) || (hoverNodeId && id !== hoverNodeId && !relatedToSingle.has(id))));
  }
  renderWires(); renderWaypoints();
}
function applyHoverPreview() {
  if (hoverNodeId) {
    const ns = new Set([hoverNodeId]);
    for (const e of Object.values(E)) { const a = P[e.sourcePortId]?.nodeId, b = P[e.targetPortId]?.nodeId; if (a === hoverNodeId) ns.add(b); if (b === hoverNodeId) ns.add(a); }
    for (const el of $('nodes-layer').querySelectorAll('[data-id]')) { el.classList.toggle('context-dim', !ns.has(el.dataset.id) && !traceState); el.classList.toggle('hover-neighbor', ns.has(el.dataset.id) && el.dataset.id !== hoverNodeId); }
  } else for (const el of $('nodes-layer').querySelectorAll('[data-id]')) { el.classList.remove('context-dim', 'hover-neighbor'); if (selected.size === 1) { const id = el.dataset.id, near = Object.values(E).some(e => (P[e.sourcePortId]?.nodeId === selected.values().next().value && P[e.targetPortId]?.nodeId === id) || (P[e.targetPortId]?.nodeId === selected.values().next().value && P[e.sourcePortId]?.nodeId === id)); el.classList.toggle('context-dim', !selected.has(id) && !near); } }
  renderWires();
}
function clearTransientSelection(closePanel = false) {
  traceState = null; selectedEdge = null; fieldHighlightClear(); clearPulseLayer();
  if (closePanel) { inspectorSubject = null; inspectorOpen(false); }
  markSelectionDOM();
}
function fieldHighlightClear() { document.querySelectorAll('.field-consumer-hit,.field-preview').forEach(el => el.classList.remove('field-consumer-hit', 'field-preview')); }

/* ---------------- 选中后向外的单次机械脉冲（不循环，沿真实信号方向） ---------------- */
function pulseEdges(edgeIds, opts = {}) {
  if (isReduced()) return;
  const layer = ensurePulseLayer(), svgNS = 'http://www.w3.org/2000/svg';
  const entries = edgeIds.map(eid => E[eid]).filter(Boolean);
  for (const [i, e] of entries.slice(0, 28).entries()) {
    if (!edgeEnabled(e)) continue;
    const r = edgeRoute(e), probe = document.createElementNS(svgNS, 'path');
    probe.setAttribute('d', r.d); probe.setAttribute('fill', 'none');
    const L = Math.max(30, probe.getTotalLength ? (() => { $('pulse-layer').append(probe); const l = probe.getTotalLength(); probe.remove(); return l; })() : 200);
    const seg = clamp(L * .28, 34, 110), delay = (opts.baseDelay || 0) + i * (opts.stagger ?? 34), dur = clamp(230 + L * .24, 250, 370);
    const path = document.createElementNS(svgNS, 'path');
    path.setAttribute('class', 'signal-pulse'); path.setAttribute('d', r.d); path.setAttribute('stroke-dasharray', `${seg} ${L + seg}`); path.style.opacity = '0';
    const core = path.cloneNode(); core.setAttribute('class', 'signal-pulse-core');
    layer.append(path, core);
    const offAt = t => seg - t * (L + seg);
    for (const node of [path, core]) waapi(node, [
      { strokeDashoffset: `${offAt(0)}`, opacity: 0 }, { strokeDashoffset: `${offAt(.1)}`, opacity: 1, offset: .1 },
      { strokeDashoffset: `${offAt(.84)}`, opacity: 1, offset: .84 }, { strokeDashoffset: `${offAt(1)}`, opacity: 0, offset: 1 }
    ], dur, 'linear', delay);
    laterFx(() => core.remove(), delay + dur + 60);
    // 到达目标端口时一个小方点闪烁一次，表明传到谁。
    const tp = points[e.targetPortId], sq = document.createElementNS(svgNS, 'rect');
    if (tp) {
      sq.setAttribute('x', tp.x - 4); sq.setAttribute('y', tp.y - 4); sq.setAttribute('width', 8); sq.setAttribute('height', 8); sq.setAttribute('class', 'pulse-arrive-dot');
      layer.append(sq);
      const dDelay = delay + dur * .72;
      waapi(sq, [{ opacity: 1 }, { opacity: 0 }], 170, 'cubic-bezier(.7,0,.2,1)', dDelay);
      laterFx(() => sq.remove(), dDelay + 220);
    }
    laterFx(() => path.remove(), delay + dur + 60);
  }
}
function pulseFromNode(id, opts = {}) {
  if (!N[id] || isReduced()) return;
  const maxDepth = opts.maxDepth || 2, visitedNodes = new Set([id]), visitedEdges = new Set(), queue = [{ id, depth: 0 }], levels = [];
  while (queue.length) {
    const { id: nid, depth } = queue.shift(); if (depth >= maxDepth) continue;
    const outs = Object.values(E).filter(e => P[e.sourcePortId]?.nodeId === nid && edgeEnabled(e));
    for (const e of outs) {
      const to = P[e.targetPortId]?.nodeId;
      if (!to || N[to]?.sceneId !== scene) continue; // 当前可见层内按真实下游走，跨层由边界预览承接
      if (visitedEdges.has(e.id)) continue;
      visitedEdges.add(e.id);
      (levels[depth] ||= []).push(e.id);
      if (!visitedNodes.has(to)) { visitedNodes.add(to); queue.push({ id: to, depth: depth + 1 }); }
    }
  }
  for (const [depth, ids] of levels.entries()) pulseEdges(ids, { baseDelay: depth * 88, stagger: Math.min(34, 120 / Math.max(1, ids.length)) });
}
function flashNodes(ids, color = 'header') {
  if (isReduced()) return;
  for (const id of ids.slice(0, 6)) {
    const el = document.querySelector(`#world [data-id="${CSS.escape(id)}"]`); if (!el) continue;
    const target = el.querySelector('.node-head') || el, cs = getComputedStyle(target);
    waapi(target, [{ backgroundColor: '#FFFA00', color: '#161616' }, { backgroundColor: cs.backgroundColor, color: cs.color }], 320, 'cubic-bezier(.7,0,.2,1)', 40);
  }
}

/* ---------------- 过渡与可打断时间轴 ---------------- */
function cancelAnimationsOnly() {
  motionToken++; removeSceneFxNodes();
  if (motionRaf) cancelAnimationFrame(motionRaf); motionRaf = 0;
  for (const a of activeAnimations) { try { a.cancel(); } catch {} }
  activeAnimations.clear(); clearTimeout(dwellTimer); dwellTimer = 0; clearPulseLayer();
}
function cancelMotion() { clearTimeout(inspectTimer); cancelAnimationsOnly(); }
function cancelCameraMotion() {
  if (motionRaf) { motionToken++; cancelAnimationFrame(motionRaf); motionRaf = 0; }
  if (sceneTimelineActive) {
    for (const a of activeAnimations) { if (a._sceneFx) { try { a.cancel(); } catch {} activeAnimations.delete(a); } }
    removeSceneFxNodes(); document.querySelectorAll('.mode-curtain').forEach(el => el.remove()); cameras[scene] = { ...cam };
  } else document.querySelectorAll('.scene-curtain,.bridge-svg,.focus-bracket,.mode-curtain').forEach(el => el.remove());
}
function waapi(el, frames, duration, easing = 'cubic-bezier(.7,0,.2,1)', delay = 0, isSceneFx = false, fillMode = 'none') {
  if (isReduced()) return null;
  const a = el.animate(frames, { duration, easing, delay, fill: fillMode }); a._sceneFx = isSceneFx;
  activeAnimations.add(a);
  a.finished.then(() => activeAnimations.delete(a), () => activeAnimations.delete(a));
  return a;
}
function runTimeline(duration, onUpdate, onDone) {
  if (motionRaf) { cancelAnimationFrame(motionRaf); motionRaf = 0; }
  const token = motionToken, start = performance.now();
  if (isReduced() || duration <= 0) { onUpdate(1, 1); onDone?.(); return; }
  const step = now => {
    if (token !== motionToken) return;
    const t = clamp((now - start) / duration, 0, 1), e = t < .5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
    onUpdate(e, t);
    if (t < 1) motionRaf = requestAnimationFrame(step); else { motionRaf = 0; onDone?.(); }
  };
  motionRaf = requestAnimationFrame(step);
}
function lerpCam(a, b, t) { return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, z: a.z + (b.z - a.z) * t }; }
function easeOutHard(t) { return 1 - Math.pow(1 - t, 3); }
function easeMech(t) { return t < .5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2; }
function camAroundWorld(wx, wy, z, anchorX = W() / 2, anchorY = H() / 2) { return { x: anchorX - wx * z, y: anchorY - wy * z, z }; }
function screenPortMap() {
  const map = new Map(), sr = $('stage').getBoundingClientRect();
  for (const el of document.querySelectorAll('#world .port-handle[data-port]')) {
    if (!el.offsetParent) continue;
    const p = P[el.dataset.port]; if (!p) continue;
    const r = el.getBoundingClientRect();
    map.set(p.parentPortId || p.id, { x: r.left - sr.left + r.width / 2, y: r.top - sr.top + r.height / 2, label: p.label || p.id });
  }
  return map;
}
function makeBridgeOverlay(fromMap) {
  const layer = document.createElement('div'); layer.className = 'bridge-svg bridge-chip-layer';
  const newMap = screenPortMap(), pairs = [];
  const inView = (k, p) => p.x > 12 && p.x < W() - 12 && p.y > 12 && p.y < H() - 12 && newMap.has(k);
  const sorted = [...fromMap.entries()].filter(([k, p]) => inView(k, p)).sort((x, y) => Math.hypot(x[1].x - W() / 2, x[1].y - H() / 2) - Math.hypot(y[1].x - W() / 2, y[1].y - H() / 2));
  for (const [key, from] of sorted) {
    if (!newMap.has(key) || pairs.length >= 4) continue;
    const chip = document.createElement('div'); chip.className = 'port-flight';
    chip.innerHTML = `<i></i><span>${esc(String(from.label || key).slice(0, 12))}</span>`;
    layer.append(chip); pairs.push({ key, el: chip, lastX: from.x, lastY: from.y });
  }
  if (!pairs.length) return null;
  $('stage').append(layer);
  return {
    layer, pairs,
    update(newPMap, opacity = 1, prog = 1) {
      layer.style.opacity = String(opacity);
      for (const p of pairs) {
        const from = fromMap.get(p.key), to = newPMap.get(p.key); if (!from || !to) { p.el.style.display = 'none'; continue; }
        const x = from.x + (to.x - from.x) * prog, y = from.y + (to.y - from.y) * prog;
        p.el.style.transform = `translate(${x.toFixed(1)}px,${y.toFixed(1)}px) translate(-50%,-50%)`;
      }
    }
  };
}

function visitScene(id, opts = {}) {
  if (!S[id] || id === scene) return;
  const prevScene = scene, wasActive = sceneTimelineActive, prevCam = { ...cam };
  const pathPrev = scenePath(prevScene), pathNext = scenePath(id);
  const isDirectEnter = parentScene(id) === prevScene, isDirectExit = parentScene(prevScene) === id || opts.reverse === true;
  const originId = opts.originNodeId || S[id].ownerNodeId || S[prevScene]?.ownerNodeId;
  const oldAnchorEl = originId ? document.querySelector(`#world [data-id="${CSS.escape(originId)}"]`) : null;
  const stageR = $('stage').getBoundingClientRect();

  if (!opts.noViewPush && prevScene !== id) pushViewState();
  cancelMotion(); // 清理旧过渡并保证下面只存在这一条时间轴
  if (!wasActive) { cameras[prevScene] = { ...prevCam }; sceneSelections[prevScene] = [...selected]; }
  clearPulseLayer();

  const finalizeCommon = () => {
    sceneTimelineActive = false; applyCamera(false); cameras[scene] = { ...cam };
    document.querySelectorAll('.scene-curtain,.bridge-svg,.focus-bracket').forEach(el => el.remove());
    recent = [id, ...recent.filter(x => x !== id)].slice(0, 14); saveNow();
  };
  const applyTargetDOM = nextCam => {
    scene = id; sceneTimelineActive = true; cam = { ...nextCam };
    selected = new Set(opts.keepSelection || (sceneSelections[id] || []));
    if (!opts.keepTrace) { traceState = null; selectedEdge = null; }
    if (!opts.keepInspector) { inspectorSubject = null; inspectorOpen(false); }
    ensureSceneLayout(id);
    renderWorld(); cam = { ...nextCam }; applyCamera(false);
    renderTree(); renderBreadcrumbs(); renderQuickLists(); updateModeUI();
  };

  if (opts.noAnim || isReduced()) {
    sceneTimelineActive = false; scene = id; ensureSceneLayout(id); cam = cameras[id] ? { ...cameras[id] } : computeInitialCamera(id);
    if (id === 'root' && !cameras[id]) cam.y = H() / 2;
    selected = new Set(opts.keepSelection || (sceneSelections[id] || [])); traceState = null; selectedEdge = null;
    if (!opts.keepInspector) { inspectorSubject = null; inspectorOpen(false); }
    renderWorld(); cam = { ...cam }; applyCamera(false); renderTree(); renderBreadcrumbs(); renderQuickLists(); updateModeUI();
    recent = [id, ...recent.filter(x => x !== id)].slice(0, 14); saveNow(); return;
  }

  if (isDirectEnter || isDirectExit) {
    // 计算目标层落点镜头（先用纯布局槽位尺寸，不依赖全局 scene 已切换）。
    const hadCam = !!cameras[id], targetCam = hadCam ? { ...cameras[id] } : computeInitialCamera(id);
    if (id === 'root' && !hadCam) targetCam.y = H() / 2;
    let anchorTargetWorld = null;
    if (isDirectEnter) {
      const bs = Object.values(N).filter(n => n.sceneId === id && n.kind === 'boundary-input');
      const pts = bs.map(n => layoutState.pos[n.id]).filter(Boolean);
      if (pts.length) anchorTargetWorld = { x: pts.reduce((s, p) => s + p.x + p.w / 2, 0) / pts.length, y: pts.reduce((s, p) => s + p.y + p.h / 2, 0) / pts.length };
    }
    if (!anchorTargetWorld) {
      const ownTarget = isDirectExit ? S[prevScene]?.ownerNodeId : S[id]?.ownerNodeId, r = ownTarget ? layoutState.pos[ownTarget] : null;
      if (r) anchorTargetWorld = { x: r.x + r.w / 2, y: r.y + r.h / 2 };
    }
    const entryCam = anchorTargetWorld ? camAroundWorld(anchorTargetWorld.x, anchorTargetWorld.y, targetCam.z * (isDirectEnter ? 1.14 : 1.2)) : { ...targetCam, z: targetCam.z * 1.08 };

    // 前段只做克制的镜头推向目标：目标移向画面中心附近并轻微放大，同时细墨框紧贴节点。
    const r0 = oldAnchorEl ? displayRect(originId) : null;
    const pushTarget = r0 && isDirectEnter ? camAroundWorld(r0.x + r0.w / 2, r0.y + r0.h / 2, prevCam.z * 1.12, W() * .56, H() * .48) : { ...prevCam, z: prevCam.z * .96 };
    let bracket = null;
    if (oldAnchorEl) {
      bracket = document.createElement('div'); bracket.className = 'focus-bracket';
      bracket.innerHTML = `<span>${esc(N[originId]?.label || S[id].label).slice(0, 18)}</span>`; $('stage').append(bracket);
    }
    let switched = false, bridge = null, cutMap = null, entryStartCam = entryCam;
    const total = isDirectEnter ? 480 : 360, cutAt = .2;
    sceneTimelineActive = true;

    runTimeline(total, (e, t) => {
      if (t < cutAt) {
        const k = easeOutHard(t / cutAt); cam = lerpCam(prevCam, pushTarget, k); applyCamera(false);
        if (bracket && oldAnchorEl?.isConnected) {
          const rr = oldAnchorEl.getBoundingClientRect(); bracket.style.left = (rr.left - stageR.left - 4) + 'px'; bracket.style.top = (rr.top - stageR.top - 4) + 'px'; bracket.style.width = (rr.width + 8) + 'px'; bracket.style.height = (rr.height + 8) + 'px';
        }
      } else {
        if (!switched) {
          switched = true;
          cutMap = screenPortMap(); // 切点前旧视图最后一帧的端口屏幕位置
          // 提前算好的 entryCam 基于全局 prevScene 可能影响 group proxy，直接在目标 DOM 后用 targetCam 微调一次不显示。
          applyTargetDOM(entryStartCam);
          if (!hadCam && anchorTargetWorld) { /* entryCam 已按目标槽位算出，保持不变 */ }
          bridge = makeBridgeOverlay(cutMap);
          if (bracket) { bracket.remove(); bracket = null; }
          const cards = [...$('nodes-layer').querySelectorAll('.node[data-id]')].slice(0, 24);
          cards.forEach((el, i) => waapi(el, [{ opacity: .25, transform: 'translateY(6px)' }, { opacity: 1, transform: 'none' }], 200, 'cubic-bezier(.16,1,.3,1)', Math.min(i, 8) * 20, true, 'backwards'));
          const layer = ensurePulseLayer(), ns = 'http://www.w3.org/2000/svg';
          worldEdges.slice(0, 10).forEach((it, i) => { const p = document.createElementNS(ns, 'path'); p.setAttribute('class', 'signal-draw'); p.setAttribute('d', edgeRoute(it.e).d); layer.append(p); const L = Math.max(120, p.getTotalLength()); p.setAttribute('stroke-dasharray', `${L} ${L + 10}`); waapi(p, [{ strokeDashoffset: `${L}`, opacity: .85 }, { strokeDashoffset: `-${L}`, opacity: 0 }], 280, 'linear', 40 + i * 16, true); laterFx(() => p.remove(), 620); });
        }
        const u = clamp((t - cutAt) / (1 - cutAt), 0, 1), k = easeMech(u);
        cam = lerpCam(entryStartCam, targetCam, k); applyCamera(false);
        if (bridge) bridge.update(screenPortMap(), u < .55 ? 1 : clamp(1 - (u - .55) / .4, 0, 1), easeOutHard(clamp(u / .86, 0, 1)));
      }
    }, () => { cam = { ...targetCam }; finalizeCommon(); });
    return;
  }

  // 无关场景跳转：带前导墨线与斜纹边的窄快门，标签随前导边进入；完全遮住时才换场。
  const goForward = pathNext.length >= pathPrev.length;
  const curtain = document.createElement('div'); curtain.className = 'scene-curtain ' + (goForward ? 'dir-forward' : 'dir-back');
  curtain.innerHTML = `<i class="curtain-hatch"></i><b>${esc(S[id].label || id)}</b>`;
  $('stage').append(curtain);
  let switched = false;
  runTimeline(400, (e, t) => {
    const cut = .4;
    if (t < cut) { const k = easeMech(t / cut), x = goForward ? (-104 + 104 * k) : (104 - 104 * k); curtain.style.transform = `translateX(${x}%)`; }
    else {
      if (!switched) {
        switched = true;
        const targetCam = cameras[id] ? { ...cameras[id] } : computeInitialCamera(id);
        applyTargetDOM(targetCam);
      }
      const k = easeMech(clamp((t - cut) / (1 - cut), 0, 1)), x = goForward ? (104 * k) : (-104 * k); curtain.style.transform = `translateX(${x}%)`;
    }
  }, () => { applyCamera(false); finalizeCommon(); });
}
function computeInitialCamera(sid) {
  const items = vals(N).filter(n => n.sceneId === sid);
  const ids = sid === 'multiply' && N.matrix_lab ? ['matrix_lab'] : items.map(n => n.id);
  const rects = ids.map(id => slotRect(id)).filter(Boolean);
  if (!rects.length) return { x: W() / 2, y: H() / 2, z: .8 };
  const x = Math.min(...rects.map(r => r.x)), y = Math.min(...rects.map(r => r.y)), w = Math.max(...rects.map(r => r.x + r.w)) - x, h = Math.max(...rects.map(r => r.y + r.h)) - y;
  const z = clamp(Math.min((W() - 70) / Math.max(100, w), (H() - 85) / Math.max(100, h)), .12, sid === 'root' ? 1.18 : 1.08);
  return { z, x: W() / 2 - (x + w / 2) * z, y: H() / 2 - (y + h / 2) * z };
}
function openNode(id) {
  clearTimeout(inspectTimer);
  const n = N[id]; if (!n) return;
  if (n.detailSceneId) { travelSession = null; $('travel-banner').hidden = true; visitScene(n.detailSceneId, { originNodeId: id }); }
  else if (n.kind === 'boundary-input' || n.kind === 'boundary-output') { backOneLevel(); }
  else openNodeSource(id);
}
function backOneLevel() {
  if (drag) { cancelActiveDrag(); return; }
  if (travelSession) { returnFromTravel(); return; }
  if (!$('modal').open && inspectorSubject && !$('detail').hidden) { inspectorOpen(false); markSelectionDOM(); return; }
  const p = parentScene(scene);
  if (p && p !== scene) visitScene(p, { reverse: true, originNodeId: S[scene]?.ownerNodeId });
}

/* ---------------- 指针与画布交互 ---------------- */
function onStagePointerDown(e) {
  suppressNextClick = false;
  if (e.target.closest('#inspector,#detail,#minimap-box,#zoom-controls,#depth-ruler,#layers-pop,#toast,#depth-hud')) return;
  if (travelSession?.running) interruptTravelByUser();
  if (e.button === 2) return;
  if (e.target.closest('button,input,select,textarea,a,[data-no-drag]') && !(spaceDown || e.button === 1 || e.target.closest('[data-wp-edge],[data-resize],.port-handle'))) return;
  if (e.target.closest('[data-no-pan-popup]')) return;
  cancelCameraMotion();
  const sr = $('stage').getBoundingClientRect();
  const pan = spaceDown || e.button === 1;
  const wpEl = !pan ? e.target.closest('[data-wp-edge]') : null;
  const resizeEl = !pan ? e.target.closest('[data-resize]') : null;
  const pinEl = !pan ? e.target.closest('.port-handle') : null;
  const proxyEl = !pan ? e.target.closest('[data-proxy-group]') : null;
  const groupBar = !pan ? e.target.closest('[data-group-bar]') : null;
  const nodeEl = !pan ? e.target.closest('.node[data-id]') : null;
  const edgeEl = !pan ? e.target.closest('.edge-hit') : null;
  const before = makeSnap(false);
  drag = {
    pid: e.pointerId, type: pan ? 'pan' : wpEl ? 'waypoint' : resizeEl ? 'resize' : pinEl && editMode ? 'wire' : pinEl ? 'port-click' : proxyEl ? 'proxy' : groupBar ? 'group-move' : nodeEl ? 'node' : edgeEl ? 'edge' : e.shiftKey || e.ctrlKey || e.metaKey ? 'marquee' : 'pan',
    startX: e.clientX, startY: e.clientY, startLocal: { x: e.clientX - sr.left, y: e.clientY - sr.top }, cam0: { ...cam },
    moved: false, before, multi: e.shiftKey || e.ctrlKey || e.metaKey
  };
  if (wpEl) { drag.edgeId = wpEl.dataset.wpEdge; drag.wpIndex = Number(wpEl.dataset.wpIndex); }
  if (resizeEl) { drag.nodeId = resizeEl.dataset.resize; drag.p0 = { ...layoutState.pos[drag.nodeId] }; }
  if (pinEl) { drag.pinId = pinEl.dataset.port; drag.pinDir = P[drag.pinId]?.direction; }
  if (proxyEl) { const g = layoutState.groups.find(x => x.id === proxyEl.dataset.proxyGroup); drag.groupId = g.id; drag.nodes0 = snapshotPositions(g.nodeIds); drag.proxy0 = { ...proxyRect(g) }; }
  if (groupBar) { const g = layoutState.groups.find(x => x.id === groupBar.dataset.groupBar); drag.groupId = g.id; drag.nodes0 = snapshotPositions(g.nodeIds); }
  if (nodeEl) {
    const id = nodeEl.dataset.id; drag.nodeId = id;
    if (!drag.multi && !selected.has(id)) selected = new Set([id]);
    const baseIds = drag.multi ? (selected.has(id) ? [...selected] : [...new Set([...selected, id])]) : [...selected];
    const ids = baseIds.filter(k => N[k] && N[k].sceneId === scene && !layoutState.locked[k]);
    drag.nodes0 = snapshotPositions(ids.length ? ids : [id]);
    if (layoutState.locked[id] && !drag.multi) drag.lockedNode = true;
    traceState = null; markSelectionDOM();
  }
  if (edgeEl) drag.edgeId = edgeEl.dataset.edge;
  // 平移/框选/接线与手柄拖动无单击/双击语义，立即捕获防首帧大步移出窗口丢事件；节点主体与连线单击延迟到 4px。
  if (['pan', 'marquee', 'wire', 'resize', 'waypoint'].includes(drag.type)) { try { $('stage').setPointerCapture(e.pointerId); } catch {} }
  e.preventDefault();
}
function snapshotPositions(ids) { const out = {}; for (const id of ids) if (layoutState.pos[id]) out[id] = { ...layoutState.pos[id] }; return out; }
function onStagePointerMove(e) {
  const sr = $('stage').getBoundingClientRect();
  $('cursor-coord').textContent = `X ${Math.round((e.clientX - sr.left - cam.x) / cam.z)} │ Y ${Math.round((e.clientY - sr.top - cam.y) / cam.z)}`;
  if (!drag || drag.pid !== e.pointerId) return;
  const dx = e.clientX - drag.startX, dy = e.clientY - drag.startY;
  if (!drag.moved && Math.hypot(dx, dy) < 4) return;
  if (!drag.moved) { try { $('stage').setPointerCapture(e.pointerId); } catch {} }
  drag.moved = true; clearTimeout(inspectTimer);
  $('stage').classList.toggle('panning', drag.type === 'pan');
  if (drag.type === 'pan') {
    cam.x = drag.cam0.x + dx; cam.y = drag.cam0.y + dy; applyCamera(false);
  } else if (drag.type === 'node' || drag.type === 'group-move' || drag.type === 'proxy') {
    if (drag.lockedNode || !Object.keys(drag.nodes0).length) { if (!drag.warned) { toast('节点已锁定，解除锁定后再移动'); drag.warned = true; } return; }
    let wdx = dx / cam.z, wdy = dy / cam.z;
    if (snapEnabled && !e.altKey) {
      const firstId = Object.keys(drag.nodes0)[0], base = drag.nodes0[firstId];
      const nx = Math.round((base.x + wdx) / 8) * 8, ny = Math.round((base.y + wdy) / 8) * 8;
      wdx = nx - base.x; wdy = ny - base.y;
    }
    if (drag.type === 'proxy') {
      const pr = { x: drag.proxy0.x + wdx, y: drag.proxy0.y + wdy, w: drag.proxy0.w, h: drag.proxy0.h };
      layoutState.groupProxyPos[drag.groupId] = pr;
      const pel = document.querySelector(`[data-proxy-group="${CSS.escape(drag.groupId)}"]`);
      if (pel) { pel.style.left = pr.x + 'px'; pel.style.top = pr.y + 'px'; }
    }
    const changed = [];
    for (const [id, p0] of Object.entries(drag.nodes0)) {
      if (!layoutState.pos[id]) continue;
      layoutState.pos[id].x = p0.x + wdx; layoutState.pos[id].y = p0.y + wdy;
      const el = $('nodes-layer').querySelector(`[data-id="${CSS.escape(id)}"]`);
      if (el) { el.style.left = layoutState.pos[id].x + 'px'; el.style.top = layoutState.pos[id].y + 'px'; }
      changed.push(id);
    }
    updatePointsFromDOM();
    refreshGroupBarsOnly(); updateEdgesIncremental(changed); renderMinimap(); applyCamera(false);
  } else if (drag.type === 'resize') {
    if (layoutState.locked[drag.nodeId]) return;
    const w = clamp(drag.p0.w + dx / cam.z, 200, 1800), h = clamp(drag.p0.h + dy / cam.z, 100, 1600);
    layoutState.pos[drag.nodeId].w = w; layoutState.pos[drag.nodeId].h = h;
    const el = $('nodes-layer').querySelector(`[data-id="${CSS.escape(drag.nodeId)}"]`);
    if (el) { el.style.width = w + 'px'; el.style.minHeight = h + 'px'; runtimeH[drag.nodeId] = el.offsetHeight; }
    updatePointsFromDOM(); updateEdgesIncremental([drag.nodeId]); renderMinimap();
  } else if (drag.type === 'waypoint') {
    if (layoutState.routeLocked[drag.edgeId]) return;
    const p = toWorld(e.clientX, e.clientY);
    if (layoutState.routes[drag.edgeId]?.[drag.wpIndex]) { layoutState.routes[drag.edgeId][drag.wpIndex] = p; renderWaypoints(); refreshSingleEdge(drag.edgeId); }
  } else if (drag.type === 'edge') {
    if (layoutState.routeLocked[drag.edgeId]) { toast('该连线的折点已锁定'); return; }
    if (!drag.edgeInit) {
      const auto = autoEdgePoints(E[drag.edgeId]);
      const base = layoutState.routes[drag.edgeId] ? structuredClone(layoutState.routes[drag.edgeId]) : auto.slice(1, -1).map(q => ({ ...q }));
      if (!base.length) base.push({ x: (auto[0].x + auto[auto.length - 1].x) / 2, y: (auto[0].y + auto[auto.length - 1].y) / 2 });
      const full = [auto[0], ...base, auto[auto.length - 1]];
      const local0 = toWorld(drag.startX, drag.startY), local = toWorld(e.clientX, e.clientY);
      const seg = nearestSegmentIndex(full, local0);
      base.splice(clamp(seg, 0, base.length), 0, local); drag.wpIndex = clamp(seg, 0, base.length - 1);
      layoutState.routes[drag.edgeId] = base; drag.edgeInit = true;
    }
    const p = toWorld(e.clientX, e.clientY);
    if (layoutState.routes[drag.edgeId]?.[drag.wpIndex]) { layoutState.routes[drag.edgeId][drag.wpIndex] = p; refreshSingleEdge(drag.edgeId); renderWaypoints(); }
  } else if (drag.type === 'wire') {
    const sr2 = $('stage').getBoundingClientRect();
    $('wire-preview').innerHTML = `<path d="M${drag.startLocal.x} ${drag.startLocal.y} L${e.clientX - sr2.left} ${e.clientY - sr2.top}"/>`;
  } else if (drag.type === 'marquee') {
    const x = Math.min(drag.startLocal.x, e.clientX - sr.left), y = Math.min(drag.startLocal.y, e.clientY - sr.top), w = Math.abs(dx), h = Math.abs(dy);
    $('marquee').hidden = false; $('marquee').style.cssText = `left:${x}px;top:${y}px;width:${w}px;height:${h}px`;
    const a = { x: (x - cam.x) / cam.z, y: (y - cam.y) / cam.z }, b = { x: (x + w - cam.x) / cam.z, y: (y + h - cam.y) / cam.z };
    if (!e.shiftKey && !e.ctrlKey && !e.metaKey) selected.clear();
    for (const it of worldItems) {
      if (it.isProxy) continue; const r = displayRect(it.id);
      if (r.x + r.w > a.x && r.x < b.x && r.y + r.h > a.y && r.y < b.y) selected.add(it.id);
    }
    markSelectionDOM();
  }
}
function updatePortPointsForNodes(changed, wdx, wdy) {
  for (const pid of Object.keys(points)) if (changed.has(P[pid]?.nodeId)) { points[pid].x += wdx; points[pid].y += wdy; }
}
function refreshGroupBarsOnly() {
  for (const g of layoutState.groups.filter(g => !g.collapsed)) {
    const b = groupBounds(g); if (!b) continue;
    const el = document.querySelector(`.region .group-bar[data-group-bar="${CSS.escape(g.id)}"]`)?.parentElement;
    if (el) { el.style.left = b.x + 'px'; el.style.top = b.y + 'px'; el.style.width = b.w + 'px'; el.style.height = b.h + 'px'; }
  }
}
function refreshSingleEdge(eid) {
  const e = E[eid]; if (!e) return;
  const r = edgeRoute(e);
  document.querySelectorAll(`[data-edge="${CSS.escape(eid)}"],[data-edge-line="${CSS.escape(eid)}"]`).forEach(p => p.setAttribute('d', r.d));
}
function nearestSegmentIndex(pts, p) {
  let best = 0, bd = Infinity;
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i], b = pts[i + 1], dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy || 1;
    const t = clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0, 1), d = Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}
function onStagePointerUp(e) {
  if (!drag || drag.pid !== e.pointerId) return;
  const d = drag; drag = null; $('stage').classList.remove('panning'); $('marquee').hidden = true; $('wire-preview').innerHTML = '';
  try { if ($('stage').hasPointerCapture(e.pointerId)) $('stage').releasePointerCapture(e.pointerId); } catch {}
  if (e.type === 'pointercancel') { layoutState = d.before.layout; renderWorld(); markSelectionDOM(); return; }
  if (d.type === 'wire') {
    if (!d.moved) { toast('编辑态：从端口拖到目标输入端口松手接线，Esc 取消'); return; }
    const targetEl = document.elementFromPoint(e.clientX, e.clientY)?.closest('.port-handle');
    if (!targetEl) { toast('接线取消：未落在端口上'); return; }
    const targetId = targetEl.dataset.port;
    let outId = d.pinId, inId = targetId;
    if (P[outId]?.direction === 'input' && P[targetId]?.direction === 'output') { outId = targetId; inId = d.pinId; }
    const before = makeSnap(true);
    try { const eid = MapModel.connectPorts(model, outId, inId); commitSemantic(before, '新建连线'); toast('已建立连线 ' + eid); }
    catch (err) { toast('无法接线：' + err.message); renderWorld(); }
    return;
  }
  if (d.moved) {
    suppressNextClick = true; setTimeout(() => { suppressNextClick = false }, 0);
    if (['node', 'group-move', 'proxy', 'resize', 'waypoint', 'edge'].includes(d.type)) {
      commitLayout(d.before, d.type === 'edge' || d.type === 'waypoint' ? '折点编辑' : d.type === 'resize' ? '调整尺寸' : '移动位置');
    }
    saveNow(); return;
  }
  // 未超过 4px 的移动按点击语义处理。
  if (d.type === 'port-click' || (d.type === 'node' && e.target.closest('.port-handle'))) {
    const pin = P[d.pinId]; if (pin) traceFromPort(pin.id, pin.direction === 'input' ? 'up' : 'down'); return;
  }
  // click 事件统一完成单选/多选、连线和分组框点击，避免 pointerup 与 click 重复切换。
}
function cancelActiveDrag() {
  if (!drag) return; layoutState = drag.before.layout; drag = null; $('marquee').hidden = true; $('wire-preview').innerHTML = ''; renderWorld(); toast('已取消当前操作');
}
function onStageDblClick(e) {
  if (e.target.closest('button,input,select,textarea,.matrix-cell')) return;
  const node = e.target.closest('.node[data-id]');
  if (node) { openNode(node.dataset.id); return; }
  const edge = e.target.closest('.edge-hit');
  if (edge) { addWaypointAt(e.clientX, e.clientY, edge.dataset.edge); return; }
}
function selectNodePreview(id) {
  clearTimeout(inspectTimer);
  selected = new Set([id]); selectedEdge = null; traceState = null; focusNode = id; inspectorSubject = { type: 'node', id }; inspectorTab = 'overview';
  markSelectionDOM(); pulseFromNode(id);
  if (!$('detail').hidden) { renderInspector(); return; }
  // 检查器不能抢走第二击：首击只即时高亮，延迟展开侧栏期间舞台宽度不变，双击或拖动可取消展开。
  inspectTimer = setTimeout(() => { inspectTimer = 0; if (!drag && inspectorSubject?.type === 'node' && inspectorSubject.id === id) openInspectorForSubject(); }, 230);
}
function selectEdgeById(id) {
  selectedEdge = id; traceState = null; inspectorSubject = { type: 'edge', id }; openInspectorForSubject(); markSelectionDOM();
}
function addWaypointAt(clientX, clientY, edgeId) {
  const e = E[edgeId]; if (!e) return;
  const p = toWorld(clientX, clientY), before = makeSnap(false);
  const arr = layoutState.routes[edgeId] ? structuredClone(layoutState.routes[edgeId]) : autoEdgePoints(e).slice(1, -1).map(q => ({ ...q }));
  arr.push(p); layoutState.routes[edgeId] = arr.slice(0, 64); commitLayout(before, '插入折点'); renderWorld();
}

/* ---------------- 端口追踪与缩略图 ---------------- */
function traceFromPort(pinId, direction = 'down') {
  const res = MapEng.tracePorts(model, pinId, direction);
  traceState = { pins: res.pins, nodes: res.nodes, edges: res.edges };
  selected.clear(); inspectorSubject = { type: 'trace', pinId, direction, result: res }; markSelectionDOM(); openInspectorForSubject();
}
function minimapPanTo(clientX, clientY) {
  const r = $('minimap').getBoundingClientRect(), vx = (clientX - r.left) * (180 / r.width), vy = (clientY - r.top) * (108 / r.height);
  const wx = (vx - miniState.ox) / miniState.s, wy = (vy - miniState.oy) / miniState.s;
  cam.x = W() / 2 - wx * cam.z; cam.y = H() / 2 - wy * cam.z; applyCamera();
}

/* ---------------- 舞台事件绑定 ---------------- */
function bindStageEvents() {
  const stage = $('stage');
  stage.addEventListener('pointerdown', onStagePointerDown);
  stage.addEventListener('pointermove', onStagePointerMove);
  stage.addEventListener('pointerup', onStagePointerUp);
  stage.addEventListener('pointercancel', onStagePointerUp);
  stage.addEventListener('lostpointercapture', e => { if (drag && drag.pid === e.pointerId && !e._finished) { /* pointerup 已清空则忽略 */ } });
  stage.addEventListener('dblclick', onStageDblClick);
  stage.addEventListener('wheel', e => {
    if (e.target.closest('#detail,input,textarea,.matrix-table-wrap,.note-body') && e.target.closest('#detail,.matrix-table-wrap,.note-body')) return;
    e.preventDefault(); if (travelSession?.running) interruptTravelByUser(); cancelCameraMotion();
    const r = stage.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const factor = Math.exp(-clamp(e.deltaY, -180, 180) * .0016);
    zoomAt(factor, px, py);
    // 连续穿层：同一可进入节点持续 150ms 且覆盖 65% 视宽，每次滚轮手势最多一层。
    clearTimeout(dwellTimer); wheelGesture.id++;
    const nodeEl = e.target.closest?.('.node[data-id]');
    if (nodeEl && !e.target.closest('.port-handle') && e.deltaY < 0 && layers.自动穿层 && !drag && selected.size <= 1 && !editMode) {
      const id = nodeEl.dataset.id, n = N[id], box = nodeEl.getBoundingClientRect();
      if (n?.detailSceneId && box.width >= W() * .65) {
        const token = motionToken, wid = wheelGesture.id;
        dwellTimer = setTimeout(() => {
          if (token !== motionToken || wid !== wheelGesture.id || drag || document.activeElement?.matches('input,textarea,select')) return;
          const elNow = document.elementFromPoint(e.clientX, e.clientY)?.closest('.node[data-id]');
          if (elNow?.dataset.id === id && N[id].detailSceneId) { wheelGesture.crossed = true; visitScene(N[id].detailSceneId, { originNodeId: id }); }
        }, 155);
      }
    }
  }, { passive: false });

$('world').addEventListener('pointerover', e => { const n = e.target.closest?.('.node[data-id]'); if (!n || (e.relatedTarget && n.contains(e.relatedTarget))) return; if (hoverNodeId !== n.dataset.id) { hoverNodeId = n.dataset.id; applyHoverPreview(); } });
$('world').addEventListener('pointerout', e => { const n = e.target.closest?.('.node[data-id]'); if (!n || (e.relatedTarget && n.contains(e.relatedTarget))) return; if (hoverNodeId === n.dataset.id) { hoverNodeId = null; applyHoverPreview(); } });
  window.addEventListener('blur', () => { spaceDown = false; hoverNodeId = null; applyHoverPreview(); if (drag) cancelActiveDrag(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden && drag) cancelActiveDrag(); });

  $('world').addEventListener('click', e => {
    e.stopPropagation(); // 世界内重绘会让原 target 脱离 DOM，禁止继续冒泡到 document 重复触发动作
    if (suppressNextClick) { suppressNextClick = false; return; }
    const act = e.target.closest('button');
    if (act) {
      if (act.dataset.channelChip) { selectChannel(act.dataset.channelChip, true); return; }
      if (act.dataset.focusBoard) { focusDepth(act.dataset.focusBoard); return; }
      if (act.dataset.boardChild) { const id = act.dataset.boardChild, n = N[id]; if (n) { visitScene(n.sceneId, { originNodeId: n.sceneId === scene ? n.id : S[n.sceneId].ownerNodeId, noAnim: false }); selected = new Set([id]); focusCameraOnNode(id, Math.max(cam.z, .9), false); selectNodePreview(id); } return; }
      if (act.dataset.nodeSource) { openNodeSource(act.dataset.nodeSource); return; }
      if (act.dataset.enterScene) { visitScene(act.dataset.enterScene, { originNodeId: e.target.closest('[data-id]')?.dataset.id }); return; }
      if (act.dataset.action) { handleAction(act.dataset.action, act); return; }
      if (act.classList.contains('matrix-cell')) { selectMatrixCell(Number(act.dataset.cellRow), Number(act.dataset.cellCol)); return; }
      if (act.dataset.mPreset) { applyMatrixPreset(act.dataset.mPreset); return; }
      if (act.classList.contains('waypoint-handle')) return;
      return;
    }
    if (e.target.closest('.port-handle,.matrix-board,.note-body')) return;
    const edge = e.target.closest('.edge-hit'); if (edge) { selectEdgeById(edge.dataset.edge); return; }
    const proxy = e.target.closest('[data-proxy-group]'); if (proxy) return;
    const node = e.target.closest('.node[data-id]');
    if (node) {
      const id = node.dataset.id;
      if (e.shiftKey || e.ctrlKey || e.metaKey) { if (selected.has(id)) selected.delete(id); else selected.add(id); markSelectionDOM(); }
      else selectNodePreview(id);
    }
  });
  $('world').addEventListener('keydown', e => {
    if (e.key === 'Enter' && e.target.classList.contains('node')) { e.preventDefault(); openNode(e.target.dataset.id); }
  });

  const mini = $('minimap');
  mini.addEventListener('pointerdown', e => {
    e.preventDefault(); e.stopPropagation(); cancelCameraMotion();
    const r = mini.getBoundingClientRect(), vx = (e.clientX - r.left) * (180 / r.width), vy = (e.clientY - r.top) * (108 / r.height);
    const m = miniState, wx = (vx - m.ox) / m.s, wy = (vy - m.oy) / m.s;
    const vw = W() / cam.z, vh = H() / cam.z, vx0 = -cam.x / cam.z, vy0 = -cam.y / cam.z;
    const inside = wx >= vx0 && wx <= vx0 + vw && wy >= vy0 && wy <= vy0 + vh;
    const gx = inside ? wx - vx0 : vw / 2, gy = inside ? wy - vy0 : vh / 2;
    const startLocalX = e.clientX, startLocalY = e.clientY, cam0 = { ...cam };
    mini.setPointerCapture(e.pointerId);
    const move = ev => {
      const dx = ev.clientX - startLocalX, dy = ev.clientY - startLocalY;
      const curRect = mini.getBoundingClientRect();
      cam.x = cam0.x - dx * (180 / curRect.width) / m.s * cam.z; cam.y = cam0.y - dy * (108 / curRect.height) / m.s * cam.z; applyCamera();
    };
    const up = ev => { mini.removeEventListener('pointermove', move); mini.removeEventListener('pointerup', up); mini.removeEventListener('pointercancel', up); try { mini.releasePointerCapture(ev.pointerId); } catch {} saveNow(); };
    mini.addEventListener('pointermove', move); mini.addEventListener('pointerup', up); mini.addEventListener('pointercancel', up);
    void gx; void gy;
  });
  $('depth-ruler').addEventListener('pointerdown', e => {
    const moveTo = ev => {
      const r = $('depth-ruler').getBoundingClientRect(), py = (ev.clientY - r.top) * (360 / r.height);
      const targetD = clamp(3 - ((py - 20) / 320) * 6, -3, 3), z = Math.max(cam.z, .85);
      const wy = scene === 'root' ? -targetD * 160 : (scenePath(scene).includes('d_upper') ? -2.25 * 160 : 2.25 * 160) * targetD * .5;
      cam.y = H() / 2 - wy * z; applyCamera();
    };
    moveTo(e);
  });
}
