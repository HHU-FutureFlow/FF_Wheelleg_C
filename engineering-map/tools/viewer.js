/* 轮腿 C 板双板工程地图 · 离线交互渲染器
 * 数据来源：#map-project（graph-cli 导出的同源工程 JSON）+ #map-config（view-config.json + 构建期真实源码摘录）
 * 状态分离：固件构建 build、空间深度 depthD、缩放 viewZoom、信息层级（由 selected 推导，不绑架 D）、锁定对象、临时预览、导航历史。
 */
(function () {
  'use strict';
  const $ = id => document.getElementById(id);
  const all = sel => Array.from(document.querySelectorAll(sel));
  const esc = s => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;').replace(/'/g, '&#39;');
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

  const project = JSON.parse($('map-project').textContent);
  const cfg = JSON.parse($('map-config').textContent);
  const model = project.model;
  const meta = cfg.buildMeta || {};
  const nodes = model.nodes || {};
  const ports = model.ports || {};
  const rootNodes = Object.values(nodes).filter(n => n.sceneId === project.rootSceneId);
  const rootNodeMap = Object.fromEntries(rootNodes.map(n => [n.id, n]));

  const channels = [];
  const seenChan = new Set();
  for (const n of Object.values(nodes)) {
    for (const c of (n.metadata && n.metadata.channels) || []) {
      if (seenChan.has(c.id)) continue;
      seenChan.add(c.id);
      channels.push(normalizeChannel(c, n.id));
    }
  }
  channels.sort((a, b) => parseInt(a.id, 16) - parseInt(b.id, 16));
  const chanById = Object.fromEntries(channels.map(c => [c.id, c]));

  function normalizeChannel(c, ownerNodeId) {
    const tx = c.tx || {};
    const rx = c.rx || {};
    const txModules = c.txModules || (c.routeModules && c.routeModules[0] ? [c.routeModules[0]] : []);
    const fields = (c.fields || []).map(f => ({
      name: f.name || f.label || '',
      unit: f.unit || '',
      bytes: f.bytes || null,
      byteOffset: f.byteOffset ?? f.offset ?? null,
      proto: f.proto || f.sender || f.name || '',
      wire: f.wire || f.packed || '',
      sink: f.sink || f.receiver || '',
      scale: f.scale || '',
      consumers: f.consumers || c.rxModules || [],
      benchConsumers: f.benchConsumers,
      pairKey: f.pairKey || null,
      note: f.note || '',
    }));
    const rxMods = Array.from(new Set([
      ...(c.rxModules || []),
      ...fields.flatMap(f => f.consumers || []),
    ])).filter(id => rootNodeMap[id]);
    return {
      ...c,
      ownerNodeId,
      builds: c.builds || { formal: true, bench: true },
      txModules: txModules.filter(id => rootNodeMap[id]),
      rxModules: rxMods,
      rxModulesByBuild: c.rxModulesByBuild || null,
      fields,
      tx: { symbol: tx.symbol || tx.func || '', path: tx.path || '', line: tx.line || 0, endLine: tx.endLine || tx.line || 0, note: tx.note || '', extraRefs: tx.extraRefs || [] },
      rx: { symbol: rx.symbol || rx.func || '', path: rx.path || '', line: rx.line || 0, endLine: rx.endLine || rx.line || 0, note: rx.note || '', consumerRefs: rx.consumerRefs || [] },
      conditions: c.conditions || [],
      routeModules: Array.from(new Set([...txModules, ...rxMods])).filter(id => rootNodeMap[id]),
    };
  }

  const posCfg = cfg.modulesPos || {};
  const boardOfModule = {};
  for (const [id, p] of Object.entries(posCfg)) boardOfModule[id] = p.board;
  for (const n of rootNodes) {
    if (boardOfModule[n.id]) continue;
    if (n.groupId && model.groups[n.groupId]) {
      const g = model.groups[n.groupId].label || '';
      if (/GIMBAL/i.test(g)) boardOfModule[n.id] = 1;
      else if (/CHASSIS/i.test(g)) boardOfModule[n.id] = -1;
    }
  }

  const localLinks = [];
  for (const e of Object.values(model.edges || {})) {
    const sp = ports[e.sourcePortId], tp = ports[e.targetPortId];
    if (!sp || !tp) continue;
    const sn = nodes[sp.nodeId], tn = nodes[tp.nodeId];
    if (!sn || !tn || sn.sceneId !== project.rootSceneId || tn.sceneId !== project.rootSceneId) continue;
    const b1 = boardOfModule[sn.id], b2 = boardOfModule[tn.id];
    if (b1 && b1 === b2 && posCfg[sn.id] && posCfg[tn.id]) {
      localLinks.push({ from: sn.id, to: tn.id, label: e.label || tp.label || '', condition: e.condition || '', kind: e.kind || 'data' });
    }
  }

  const mediaReduce = window.matchMedia('(prefers-reduced-motion: reduce)');
  const state = {
    build: 'formal',
    depthD: 0, targetD: 0,
    viewZoom: 1,
    selected: { type: 'none' },
    viewMode: 'proto',
    selectedField: null,
    showConditions: false,
    showCompare: false,
    pairAlignOpen: false,
    condVisual: null,
    focusEnd: null,
    previewKey: null,
    calmManual: false,
    history: [],
    lastTriggerId: null,
  };

  const isCalm = () => state.calmManual || mediaReduce.matches;
  const activeChans = build => channels.filter(c => c.builds && c.builds[build]);
  const isChAvailable = c => !!(c.builds && c.builds[state.build]);
  const effRxModules = c => (c.rxModulesByBuild && c.rxModulesByBuild[state.build]) || c.rxModules;
  const fieldConsumers = f => (state.build === 'bench' && Array.isArray(f.benchConsumers)) ? f.benchConsumers : (f.consumers || []);
  const isModAvailable = id => !(cfg.moduleBuilds && cfg.moduleBuilds[id] && cfg.moduleBuilds[id][state.build] === false);

  function gimbalShare(D) {
    const pts = [[-3, 0.14], [-2, 0.24], [-1, 0.36], [0, 0.50], [1, 0.64], [2, 0.76], [3, 0.86]];
    const d = clamp(D, -3, 3);
    for (let i = 0; i < pts.length - 1; i++) {
      const [x0, y0] = pts[i], [x1, y1] = pts[i + 1];
      if (d >= x0 && d <= x1) return y0 + (y1 - y0) * ((d - x0) / (x1 - x0));
    }
    return 0.5;
  }

  function dZoneText(D) {
    if (D >= 2.5) return '云台侧 · 上层意图来源';
    if (D >= 1.5) return '云台侧 · 本地处理与控制';
    if (D >= 0.5) return '云台侧 · 发送封装与条件';
    if (D > -0.5) return '双板零截面 · 帧号与方向';
    if (D > -1.5) return '底盘侧 · 接收解包与有效期';
    if (D > -2.5) return '底盘侧 · 平衡与偏航控制';
    return '底盘侧 · 执行与保护输出';
  }

  const mechEase = t => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
  let rafId = 0;
  let animState = null;
  let pulseUntil = 0;
  let pulseChanId = null;
  let wheelSnapTimer = 0;

  function animateD(to, dur = 320) {
    state.targetD = clamp(to, -3, 3);
    if (isCalm()) {
      state.depthD = state.targetD;
      animState = null;
      renderDynamicOnly();
      return;
    }
    animState = { fromD: state.depthD, toD: state.targetD, t0: performance.now(), dur: Math.max(1, dur) };
    kick();
  }

  function kick() { if (!rafId) rafId = requestAnimationFrame(tick); }

  function tick(now) {
    rafId = 0;
    if (animState) {
      const t = clamp((now - animState.t0) / animState.dur, 0, 1);
      state.depthD = animState.fromD + (animState.toD - animState.fromD) * mechEase(t);
      if (t >= 1) animState = null;
    } else if (Math.abs(state.targetD - state.depthD) > 0.0008) {
      state.depthD += (state.targetD - state.depthD) * 0.24;
    } else {
      state.depthD = state.targetD;
    }
    renderDynamicOnly();
    if (animState || Math.abs(state.targetD - state.depthD) > 0.0008 || now < pulseUntil) {
      rafId = requestAnimationFrame(tick);
    } else {
      pulseChanId = null;
      updateNodeClasses();
      drawLinks();
    }
  }

  function updateDepthReadout() {
    const d = state.depthD;
    $('d-readout').textContent = (d >= 0 ? '+' : '−') + Math.abs(d).toFixed(2);
    $('d-zone').textContent = dZoneText(d);
    const trackH = $('ruler-track').clientHeight || 600;
    $('ruler-cursor').style.top = (((3 - d) / 6) * trackH).toFixed(1) + 'px';
    for (const b of all('.ruler-tick')) {
      b.setAttribute('aria-current', Math.abs(d - parseFloat(b.dataset.d)) < 0.06 ? 'true' : 'false');
    }
    const sh = gimbalShare(d);
    const upFold = sh < 0.3, lowFold = (1 - sh) < 0.3;
    const cf = state.selected.type === 'frame' ? chanById[state.selected.id] : null;
    const sig = `${upFold}|${lowFold}|${cf ? cf.id + cf.direction : ''}`;
    if (sig !== updateDepthReadout._foldSig) {
      updateDepthReadout._foldSig = sig;
      $('plate-upper').classList.toggle('is-folded-band', upFold);
      $('plate-lower').classList.toggle('is-folded-band', lowFold);
      $('plate-upper').querySelector('.cn').innerHTML = upFold
        ? `云台板 <em>点此展开</em> <span class="fold-arrow">${cf ? (cf.direction === 'up' ? '↔ 0x' + cf.id + ' 在下方' : '↔ 0x' + cf.id + ' 经上方') : 'GIMBAL'}</span>`
        : `云台板 <em>+2</em>`;
      $('plate-lower').querySelector('.cn').innerHTML = lowFold
        ? `底盘板 <em>点此展开</em> <span class="fold-arrow">${cf ? (cf.direction === 'up' ? '↑ 0x' + cf.id + ' 上行发出' : '↓ 0x' + cf.id + ' 下发至此') : 'CHASSIS'}</span>`
        : `底盘板 <em>−2</em>`;
    }
  }

  function applySpatial() {
    const share = gimbalShare(state.depthD);
    $('stage').style.setProperty('--split', (share * 100).toFixed(3) + '%');
    $('stage').style.setProperty('--zoom', state.viewZoom.toFixed(4));
    const zeroProx = Math.exp(-Math.pow(state.depthD / 0.42, 2));
    const dShift = -state.depthD * 12;
    const s = isCalm() ? 1 : 1 - zeroProx * 0.32;
    $('up-terrain').style.transform = `translateY(${dShift * 0.35}px) scaleY(${s})`;
    $('low-terrain').style.transform = `translateY(${-dShift * 0.35}px) scaleY(${s})`;
    $('up-draft').style.transform = `translateY(${dShift * 0.12}px)`;
    $('low-draft').style.transform = `translateY(${-dShift * 0.12}px)`;
  }

  const nodeEls = {};
  const layoutCache = {};

  function positionNodes() {
    const H = $('stage').clientHeight;
    const W = $('stage').clientWidth;
    const share = gimbalShare(state.depthD);
    const bands = {
      1: { top: 0, bottom: share * H, vis: share },
      '-1': { top: share * H, bottom: H, vis: 1 - share },
    };
    for (const [id, p] of Object.entries(posCfg)) {
      const el = nodeEls[id];
      el.classList.toggle('is-unavail', !isModAvailable(id));
      if (!el) continue;
      const band = bands[p.board];
      const padTop = p.board > 0 ? 118 : 34;
      const padBottom = p.board > 0 ? 44 : 76;
      const safeTop = band.top + padTop;
      const safeBottom = band.bottom - padBottom;
      const avail = safeBottom - safeTop;
      const nw = el.offsetWidth || 160, nh = el.offsetHeight || 54;
      const xPx = (p.x / 100) * W;
      const u = p.u ?? 0.5;
      const yPx = avail > nh + 8 ? safeTop + u * avail : (band.top + band.bottom) / 2;
      el.style.transform = `translate(${(xPx - nw / 2).toFixed(1)}px, ${(yPx - nh / 2).toFixed(1)}px)`;
      const compressed = band.vis < 0.3;
      el.style.opacity = compressed ? '0' : '';
      el.style.pointerEvents = compressed ? 'none' : '';
      el.tabIndex = compressed ? -1 : 0;
      layoutCache[id] = { cx: xPx, cy: yPx, w: nw, h: nh, hidden: compressed };
    }
  }

  function portPoint(id, where) {
    const r = layoutCache[id];
    if (!r) return null;
    if (where === 'bottom') return [r.cx, r.cy + r.h / 2 - 2];
    if (where === 'top') return [r.cx, r.cy - r.h / 2 + 2];
    return [r.cx, r.cy];
  }

  function buildScene() {
    const art = window.MapLineArt.buildLineArt();
    const mkSvg = () => {
      const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
      s.setAttribute('class', 'terrain-svg');
      s.setAttribute('viewBox', '0 0 1600 1000');
      s.setAttribute('preserveAspectRatio', 'none');
      return s;
    };
    const sUpT = mkSvg();
    sUpT.style.color = 'var(--up-fg)';
    sUpT.style.opacity = '0.55';
    sUpT.appendChild(art.openStrata(0.4, 30, 26));
    $('up-terrain').appendChild(sUpT);
    art.up.style.color = 'var(--up-fg)';
    $('up-draft').appendChild(art.up);

    const sLowT = mkSvg();
    sLowT.style.color = 'var(--down-fg)';
    sLowT.style.opacity = '0.42';
    sLowT.appendChild(art.openStrata(2.1, 30, 22));
    $('low-terrain').appendChild(sLowT);
    art.down.style.color = 'var(--down-fg)';
    $('low-draft').appendChild(art.down);

    const g1 = art.gridOverlay(), g2 = art.gridOverlay();
    g1.style.color = 'var(--up-fg)'; g2.style.color = 'var(--down-fg)';
    $('up-grid').appendChild(g1); $('low-grid').appendChild(g2);

    for (const [id, p] of Object.entries(posCfg)) {
      const n = rootNodeMap[id];
      if (!n) continue;
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'node';
      b.dataset.module = id;
      b.id = 'node-' + id;
      b.innerHTML = `<span class="rtag" aria-hidden="true"></span><span class="en">${esc(p.en || n.id.toUpperCase())}</span><span class="cn">${esc(p.shortLabel || n.label.replace(/^.*·\s*/, ''))}</span><span class="meta">${esc(p.meta || '')}</span>`;
      b.setAttribute('aria-pressed', 'false');
      b.setAttribute('aria-label', `${n.label}（${p.board > 0 ? '云台板' : '底盘板'}）`);
      b.addEventListener('click', e => { e.stopPropagation(); selectModule(id, e.currentTarget.id); });
      b.addEventListener('pointerenter', e => { if (e.pointerType === 'mouse') setPreview('mod:' + id); });
      b.addEventListener('pointerleave', e => { if (e.pointerType === 'mouse') setPreview(null); });
      b.addEventListener('focus', () => { if (document.activeElement === b) setPreview('mod:' + id); });
      b.addEventListener('blur', () => { if (state.previewKey === 'mod:' + id) setPreview(null); });
      $(p.board > 0 ? 'upper-nodes' : 'lower-nodes').appendChild(b);
      nodeEls[id] = b;
    }

    const track = $('ruler-track');
    for (let v = 3; v >= -3; v--) {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'ruler-tick major' + (v === 0 ? ' zero' : '');
      b.dataset.d = String(v);
      b.style.top = (((3 - v) / 6) * 100).toFixed(3) + '%';
      b.textContent = v > 0 ? '+' + v : (v < 0 ? '−' + Math.abs(v) : '0');
      b.title = `深度 D ${b.textContent}：${dZoneText(v)}`;
      b.setAttribute('aria-label', `跳到深度 ${b.textContent}（${dZoneText(v)}）`);
      b.addEventListener('click', e => { e.stopPropagation(); animateD(v, 360); });
      track.appendChild(b);
    }
    buildRulerDrag();
    bindStageControls();
  }

  function buildRulerDrag() {
    const track = $('ruler-track');
    let dragging = false;
    const DFromEvent = e => {
      const r = track.getBoundingClientRect();
      const t = clamp((e.clientY - r.top) / r.height, 0, 1);
      return 3 - t * 6;
    };
    track.addEventListener('pointerdown', e => {
      if (e.target.closest('.ruler-tick')) return;
      dragging = true;
      track.setPointerCapture(e.pointerId);
      animState = null;
      state.targetD = DFromEvent(e);
      kick();
    });
    track.addEventListener('pointermove', e => {
      if (!dragging) return;
      state.targetD = DFromEvent(e);
      kick();
    });
    const end = e => {
      if (!dragging) return;
      dragging = false;
      try { track.releasePointerCapture(e.pointerId); } catch {}
      animateD(Math.round(clamp(state.targetD, -3, 3)), 260);
    };
    track.addEventListener('pointerup', end);
    track.addEventListener('pointercancel', end);
    track.addEventListener('wheel', e => {
      e.preventDefault(); e.stopPropagation();
      nudgeWheelD(e.deltaY);
    }, { passive: false });
  }

  function nudgeWheelD(deltaY) {
    clearTimeout(wheelSnapTimer);
    animState = null;
    const step = Math.sign(deltaY) * 0.35;
    state.targetD = clamp(state.targetD - step, -3, 3);
    wheelSnapTimer = setTimeout(() => animateD(Math.round(state.targetD), 240), 180);
    kick();
  }

  function bindStageControls() {
    $('plate-upper').addEventListener('click', () => animateD(2, 420));
    $('plate-lower').addEventListener('click', () => animateD(-2, 420));
    $('bus-label-btn').addEventListener('click', () => animateD(0, 360));
    $('bus-overview').addEventListener('click', () => goOverview());
    $('ruler-fit').addEventListener('click', () => goOverview());
    $('btn-home').addEventListener('click', () => goOverview());

    const stage = $('stage');
    stage.addEventListener('wheel', e => {
      if (e.target.closest('#ruler') || e.target.closest('#field-ribbon')) return;
      e.preventDefault();
      if (e.ctrlKey) {
        state.viewZoom = clamp(state.viewZoom - Math.sign(e.deltaY) * 0.06, 0.85, 1.4);
        renderDynamicOnly();
      } else if (Math.abs(e.deltaY) >= 2) {
        nudgeWheelD(e.deltaY);
      }
    }, { passive: false });

    stage.addEventListener('dblclick', e => { if (!e.target.closest('button')) goOverview(); });

    const handle = $('drawer-handle');
    const insp = $('inspector');
    let dStart = null;
    let moved = false;
    handle.addEventListener('pointerdown', e => {
      if (window.innerWidth > 960) return;
      dStart = { y: e.clientY, h: insp.getBoundingClientRect().height };
      moved = false;
      insp.classList.add('dragging');
      handle.setPointerCapture(e.pointerId);
    });
    handle.addEventListener('pointermove', e => {
      if (!dStart) return;
      if (Math.abs(e.clientY - dStart.y) > 5) moved = true;
      const totalH = $('layout').getBoundingClientRect().height;
      const nh = clamp(dStart.h + (dStart.y - e.clientY), 64, totalH * 0.86);
      insp.style.setProperty('--drawer-h', ((nh / totalH) * 100).toFixed(2) + '%');
    });
    const dEnd = e => {
      if (!dStart) return;
      dStart = null;
      insp.classList.remove('dragging');
      try { handle.releasePointerCapture(e.pointerId); } catch {}
      const totalH = $('layout').getBoundingClientRect().height;
      const curFrac = insp.getBoundingClientRect().height / totalH;
      const anchors = [112 / totalH, 0.44, 0.78];
      const best = anchors.reduce((a, b) => Math.abs(b - curFrac) < Math.abs(a - curFrac) ? b : a);
      insp.style.setProperty('--drawer-h', best === anchors[0] ? '112px' : (best === 0.78 ? '78%' : '44%'));
    };
    handle.addEventListener('pointerup', dEnd);
    handle.addEventListener('pointercancel', dEnd);
    handle.addEventListener('click', () => {
      if (window.innerWidth > 960 || moved) return;
      const totalH = $('layout').getBoundingClientRect().height;
      const curH = insp.getBoundingClientRect().height;
      insp.style.setProperty('--drawer-h', curH < totalH * 0.6 ? '44%' : '78%');
    });
  }

  function setPreview(key) {
    if (state.previewKey === key) return;
    state.previewKey = key;
    updateNodeClasses();
    drawLinks();
  }

  function effectiveFrameId() {
    if (state.previewKey && state.previewKey.startsWith('frame:')) return state.previewKey.slice(6);
    if (state.previewKey && state.previewKey.startsWith('mod:')) return null;
    if (state.selected.type === 'frame') return state.selected.id;
    return null;
  }

  function activePreviewModule() {
    if (state.previewKey && state.previewKey.startsWith('mod:')) return state.previewKey.slice(4);
    if (state.selected.type === 'module' || state.selected.type === 'subnode') return state.selected.moduleId || state.selected.id;
    return null;
  }

  // 计算当前应该高亮的帧集合与每帧的目标接收模块
  function computeHighlights() {
    const fId = effectiveFrameId();
    const mId = activePreviewModule();
    const frameHits = new Set();
    const modHits = new Set();
    const fieldTargetMap = {};

    if (fId && chanById[fId]) {
      frameHits.add(fId);
      for (const m of chanById[fId].routeModules) modHits.add(m);
      if (state.selectedField != null && chanById[fId].fields[state.selectedField]) {
        fieldTargetMap[fId] = fieldConsumers(chanById[fId].fields[state.selectedField]);
      }
    } else if (mId) {
      for (const c of channels) {
        if (!isChAvailable(c) && !(state.selected.type === 'frame' && state.selected.id === c.id)) continue;
        if (c.routeModules.includes(mId)) {
          frameHits.add(c.id);
          for (const r of c.routeModules) modHits.add(r);
          // 只把与当前模块相连的支路突出：由 drawLinks 单独判断端点
          fieldTargetMap[c.id] = c.txModules.includes(mId) ? c.rxModules : (c.txModules.includes(mId) ? c.rxModules : c.txModules);
        }
      }
      modHits.add(mId);
    } else if (state.selected.type === 'frame' && chanById[state.selected.id]) {
      const c = chanById[state.selected.id];
      frameHits.add(c.id);
      for (const m of [...c.txModules, ...effRxModules(c)]) modHits.add(m);
    }
    if (fId && chanById[fId] && state.selected.type === 'frame') {
      // 当前构建实际参与本帧的消费者进入 modHits；静态其余根模块只做途经参考
      for (const m of effRxModules(chanById[fId])) modHits.add(m);
    }

    const hasFrameFilter = !!(fId || mId);
    // TX/RX 角色标签
    const roles = {};
    const activeForRoles = fId ? [chanById[fId]].filter(Boolean) : (mId ? channels.filter(c => frameHits.has(c.id)) : []);
    for (const c of activeForRoles) {
      for (const t of c.txModules) roles[t] = roles[t] === 'RX' ? 'TX·RX' : 'TX';
      const rxList = fieldTargetMap[c.id] || c.rxModules;
      for (const r of rxList) roles[r] = roles[r] === 'TX' ? 'TX·RX' : (roles[r] || 'RX');
    }
    return { frameHits, modHits, fieldTargetMap, hasFrameFilter, roles };
  }

  function updateNodeClasses() {
    const hl = computeHighlights();
    for (const c of channels) {
      const inBuild = isChAvailable(c);
      const hit = hl.frameHits.has(c.id);
      for (const btn of all(`.frame-chip[data-frame="${c.id}"]`)) {
        const locked = state.selected.type === 'frame' && state.selected.id === c.id;
        const preview = state.previewKey === 'frame:' + c.id;
        btn.classList.toggle('is-locked', locked || (preview && !(state.selected.type === 'frame')));
        btn.classList.toggle('is-preview', preview && !locked);
        btn.classList.toggle('is-foreign', !inBuild);
        btn.classList.toggle('is-dim', hl.hasFrameFilter && !hit && !locked && !state.condVisual);
        btn.setAttribute('aria-pressed', locked ? 'true' : 'false');
      }
    }
    for (const [id, el] of Object.entries(nodeEls)) {
      const isSel = (state.selected.type === 'module' || state.selected.type === 'subnode') && (state.selected.id === id || state.selected.moduleId === id);
      const isPrev = state.previewKey === 'mod:' + id;
      const linked = hl.modHits.has(id) && !isSel && !isPrev;
      el.classList.toggle('is-active', isSel || isPrev);
      el.classList.toggle('is-linked', linked);
      el.classList.toggle('is-dim', hl.hasFrameFilter && !hl.modHits.has(id) && !isSel);
      el.dataset.avail = isModAvailable(id) ? '1' : '0';
      el.setAttribute('aria-pressed', isSel ? 'true' : 'false');
      const rt = el.querySelector('.rtag');
      if (rt) rt.textContent = hl.roles[id] || '';
    }
  }

  // 主线路绘制（同一次计算产出 SVG 与条件标签，严格同步）
  function drawLinks() {
    const svg = $('links-svg');
    const condBox = $('cond-labels');
    const W = $('stage').clientWidth, H = $('stage').clientHeight;
    svg.setAttribute('width', W);
    svg.setAttribute('height', H);

    const bench = state.build === 'bench';
    if ($('up-grid').firstChild) $('up-grid').firstChild.style.opacity = bench ? '1' : '0';
    if ($('low-grid').firstChild) $('low-grid').firstChild.style.opacity = bench ? '1' : '0';
    if ($('up-terrain').firstChild) $('up-terrain').firstChild.style.opacity = bench ? '0.2' : '0.55';
    if ($('low-terrain').firstChild) $('low-terrain').firstChild.style.opacity = bench ? '0.18' : '0.42';

    const hl = computeHighlights();
    const traceForBoard = b => {
      const dark = b > 0 ? bench : !bench; // formal: 上浅下深；bench: 上深下浅
      return dark ? '#fffa00' : '#161616';
    };

    let h = `<defs>
      <marker id="arr-ink" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,1 L9,5 L0,9" fill="none" stroke="#161616" stroke-width="1.8"/></marker>
      <marker id="arr-yel" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,1 L9,5 L0,9" fill="none" stroke="#fffa00" stroke-width="1.8"/></marker>
    </defs>`;
    const condTags = [];
    const stageRect = $('stage').getBoundingClientRect();

    const pathEl = (d, opts = {}) => {
      const dash = opts.dash ? ` stroke-dasharray="${opts.dash}"` : '';
      const cls = opts.cls ? ` class="${opts.cls}"` : '';
      const marker = opts.arrow ? ` marker-end="url(#${opts.arrow === 'yel' ? 'arr-yel' : 'arr-ink'})"` : '';
      h += `<path d="${d}" fill="none" stroke="${opts.stroke}" stroke-width="${opts.w || 1.5}" opacity="${opts.opacity ?? 1}"${dash}${cls}${marker}/>`;
    };

    // 同板局部细线（只画在未被压缩板幅里）
    for (const l of localLinks) {
      const la = layoutCache[l.from], lb = layoutCache[l.to];
      if (!la || !lb || la.hidden || lb.hidden) continue;
      const on = hl.modHits.has(l.from) && hl.modHits.has(l.to) && hl.hasFrameFilter;
      const op = hl.hasFrameFilter ? (on ? 0.75 : 0.06) : 0.24;
      const stroke = traceForBoard(boardOfModule[l.from]);
      const sx = la.cx + (lb.cx >= la.cx ? la.w / 2 : -la.w / 2), sy = la.cy;
      const tx = lb.cx + (lb.cx >= la.cx ? -lb.w / 2 : lb.w / 2), ty = lb.cy;
      const mx = (sx + tx) / 2;
      pathEl(`M${sx.toFixed(1)},${sy.toFixed(1)} C${mx.toFixed(1)},${sy.toFixed(1)} ${mx.toFixed(1)},${ty.toFixed(1)} ${tx.toFixed(1)},${ty.toFixed(1)}`,
        { stroke: on ? stroke : (boardOfModule[l.from] === 1 ? 'rgba(22,22,22,0.4)' : 'rgba(232,236,230,0.35)'), w: on ? 2 : 1.2, opacity: boardOfModule[l.from] === -1 && bench ? (on ? 0.85 : 0.24) : op });
    }

    for (const c of channels) {
      const inBuild = isChAvailable(c);
      const ffExtra = state.condVisual === 'ff_fallback' && c.id === '317';
      const hit = hl.frameHits.has(c.id) || ffExtra;
      if (!inBuild && !hit) continue; // 当前构建未启用且未选中时不拉线（总线保留虚框）
      const badge = document.querySelector(`.frame-chip[data-frame="${c.id}"]`);
      if (!badge) continue;
      const br = badge.getBoundingClientRect();
      const bx = (br.left - stageRect.left + br.width / 2) / state.viewZoom;
      const byTop = (br.top - stageRect.top) / state.viewZoom;
      const byBot = (br.bottom - stageRect.top) / state.viewZoom;

      const up = c.direction === 'up';
      const focusMod = activePreviewModule();
      const viaThisModOnly = focusMod && !state.previewKey?.startsWith('frame:') && state.selected.type !== 'frame';

      const txPts = c.txModules.map(m => ({ m, pt: portPoint(m, up ? 'top' : 'bottom') })).filter(x => x.pt && !layoutCache[x.m].hidden);
      let rxIds = hl.fieldTargetMap[c.id] ? hl.fieldTargetMap[c.id].slice() : effRxModules(c).slice();
      if (viaThisModOnly && focusMod) {
        // 悬停/选中模块时只高亮与该模块直接相连的端：若模块在 TX 端，保持全部消费支路；若模块在 RX 端，只高亮通向它的支路
        if (c.txModules.includes(focusMod)) {
          // TX 模块连接全部 rx 分支
        } else if (c.rxModules.includes(focusMod)) {
          rxIds = rxIds.filter(id => id === focusMod);
        }
      }
      const rxPts = rxIds.map(m => ({ m, pt: portPoint(m, up ? 'bottom' : 'top') })).filter(x => x.pt && !layoutCache[x.m].hidden);

      const baseOp = ffExtra ? 1 : (hl.hasFrameFilter ? (hit ? 0.96 : 0.08) : (inBuild ? 0.34 : 0.1));
      const w = hit ? 2.5 : 1.45;

      const txBoard = up ? -1 : 1;
      const rxBoard = up ? 1 : -1;
      const idleOnBoard = b => ((b > 0 ? bench : !bench) ? 'rgba(232,236,230,0.34)' : 'rgba(22,22,22,0.32)');
      const txStroke = hit ? traceForBoard(txBoard) : idleOnBoard(txBoard);
      const rxStroke = hit ? traceForBoard(rxBoard) : idleOnBoard(rxBoard);
      for (const t of txPts) {
        const [x0, y0] = t.pt;
        const endY = up ? byBot : byTop;
        const my = (y0 + endY) / 2;
        pathEl(`M${x0.toFixed(1)},${y0.toFixed(1)} C${x0.toFixed(1)},${my.toFixed(1)} ${bx.toFixed(1)},${my.toFixed(1)} ${bx.toFixed(1)},${endY.toFixed(1)}`,
          { stroke: txStroke, w, opacity: baseOp, arrow: hit, arrowKey: (txBoard > 0 ? bench : !bench) ? 'yel' : 'ink' });
      }
      if (rxPts.length > 1 && hit) {
        h += `<circle cx="${bx.toFixed(1)}" cy="${(up ? byBot - 8 : byTop + 8).toFixed(1)}" r="3.2" fill="${traceForBoard(rxBoard)}"/>`;
      }
      const ffFallback = state.condVisual === 'ff_fallback' && (c.id === '319' || c.id === '317');
      for (const r of rxPts) {
        const [x1, y1] = r.pt;
        const startY = up ? byBot : byTop;
        const my = (startY + y1) / 2;
        const d = `M${bx.toFixed(1)},${startY.toFixed(1)} C${bx.toFixed(1)},${my.toFixed(1)} ${x1.toFixed(1)},${my.toFixed(1)} ${x1.toFixed(1)},${y1.toFixed(1)}`;
        if (ffFallback && c.id === '319') {
          // 前馈支路改虚线（本地估算接管）
          pathEl(d, { stroke: rxStroke, w: 2.4, opacity: 0.95, dash: '6 5' });
        } else if (ffFallback && c.id === '317') {
          // 0x317 角度路径保留实线强调
          pathEl(d, { stroke: traceForBoard(rxBoard), w: 3.2, opacity: 1, arrow: true, arrowKey: (rxBoard > 0 ? bench : !bench) ? 'yel' : 'ink' });
        } else {
          pathEl(d, { stroke: rxStroke, w, opacity: baseOp, arrow: hit, arrowKey: (rxBoard > 0 ? bench : !bench) ? 'yel' : 'ink' });
        }
      }

      // 锁定一次性短脉冲：分两段（发送端到零截面、零截面到接收端）接力走一次
      if (!isCalm() && pulseChanId === c.id && performance.now() < pulseUntil && txPts.length && rxPts.length) {
        const t0 = txPts[0].pt, r0 = rxPts[0].pt;
        const d1 = `M${t0[0].toFixed(1)},${t0[1].toFixed(1)} L${bx.toFixed(1)},${up ? byBot.toFixed(1) : byTop.toFixed(1)}`;
        const d2 = `M${bx.toFixed(1)},${up ? byBot.toFixed(1) : byTop.toFixed(1)} L${r0[0].toFixed(1)},${r0[1].toFixed(1)}`;
        h += `<path d="${d1}" fill="none" stroke="#fffa00" stroke-width="4" class="pulse-once"/>`;
        h += `<path d="${d2}" fill="none" stroke="#fffa00" stroke-width="4" class="pulse-once" style="animation-delay:0.16s"/>`;
      }

      // 条件示意虚线 + 标签（从锚点外拉到空白侧缘，标签放在端子方块外侧，绝不盖住模块与信号线）
      if (state.showConditions && state.selected.type === 'frame' && state.selected.id === c.id) {
        const hostBoard = up ? 1 : -1;
        const list = c.conditions.slice(0, 3);
        list.forEach((cond, i) => {
          const anchorId = c.txModules[0] || rxIds[0];
          const base = layoutCache[anchorId];
          if (!base || base.hidden) return;
          // 优先拉到模块朝向画布外侧的一侧（左半幅往左拉、右半幅往右拉）
          const side = base.cx < W * 0.5 ? -1 : 1;
          const ex = side < 0 ? clamp(base.cx - base.w / 2 - 95, 145, W - 240) : clamp(base.cx + base.w / 2 + 95, 180, W - 135);
          const midY = clamp(base.cy - 70 + i * 36, 150, H - 120);
          pathEl(`M${base.cx.toFixed(1)},${base.cy.toFixed(1)} C${base.cx.toFixed(1)},${(midY).toFixed(1)} ${ex.toFixed(1)},${(base.cy).toFixed(1)} ${ex.toFixed(1)},${midY.toFixed(1)}`,
            { stroke: traceForBoard(hostBoard), w: 1.4, opacity: 0.85, dash: '4 5' });
          h += `<rect x="${(ex - 3.5).toFixed(1)}" y="${(midY - 3.5).toFixed(1)}" width="7" height="7" fill="none" stroke="${traceForBoard(hostBoard)}" stroke-width="1.4"/>`;
          const shortTxt = (cond.short || cond.title || cond.when || '条件分支').slice(0, 15);
          const tone = cond.tone === 'fallback' || cond.kind === 'fallback' ? 'warn' : '';
          const tx = side < 0 ? ex - 9 : ex + 9;
          condTags.push(`<span class="cond-tag ${side < 0 ? 'left' : 'right'} ${tone}" style="left:${tx.toFixed(1)}px;top:${midY.toFixed(1)}px" title="${esc(cond.title || cond.when)}">${esc(shortTxt)}</span>`);
        });
      }
    }

    svg.innerHTML = h;
    condBox.innerHTML = condTags.join('');

    // 失配线型图例
    const lg = $('trace-legend');
    if (lg) {
      if (state.condVisual === 'ff_fallback') {
        lg.classList.add('open');
        lg.innerHTML = `<div class="lg"><span class="sw"></span><span>角度实线：0x317 角度目标保留</span></div><div class="lg"><span class="sw dash"></span><span>前馈虚线：0x319 回退本地估算（条件示意）</span></div>`;
      } else {
        lg.classList.remove('open');
        lg.innerHTML = '';
      }
    }
  }

  function renderBus() {
    const wrap = $('bus-frames');
    wrap.innerHTML = '';
    const order = cfg.busOrder || null;
    const list = order ? order.map(id => chanById[id]).filter(Boolean).concat(channels.filter(c => !order.includes(c.id))) : channels;
    for (const c of list) {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'frame-chip';
      b.dataset.frame = c.id;
      b.id = 'frame-' + c.id;
      const arrow = c.direction === 'up' ? '↑' : '↓';
      const avail = isChAvailable(c);
      b.innerHTML = `<span>0x${esc(c.id)}</span><span class="dir" aria-hidden="true">${arrow}</span>`;
      b.setAttribute('aria-pressed', 'false');
      b.title = `0x${c.id} ${c.label}（${c.direction === 'up' ? '底盘板 → 云台板' : '云台板 → 底盘板'}）${avail ? '' : '｜当前构建未启用'}`;
      b.setAttribute('aria-label', `0x${c.id} ${c.label}，方向${c.direction === 'up' ? '底盘到云台' : '云台到底盘'}${avail ? '' : '，当前构建未启用'}`);
      b.addEventListener('click', e => selectFrame(c.id, e.currentTarget.id));
      b.addEventListener('pointerenter', e => { if (e.pointerType === 'mouse') setPreview('frame:' + c.id); });
      b.addEventListener('pointerleave', e => { if (e.pointerType === 'mouse') setPreview(null); });
      b.addEventListener('focus', () => setPreview('frame:' + c.id));
      b.addEventListener('blur', () => { if (state.previewKey === 'frame:' + c.id) setPreview(null); });
      wrap.appendChild(b);
    }
  }

  // 历史与快照
  function snapshotState() {
    return {
      build: state.build, depthD: state.depthD, targetD: state.targetD, viewZoom: state.viewZoom,
      selected: JSON.parse(JSON.stringify(state.selected)),
      viewMode: state.viewMode, selectedField: state.selectedField,
      showConditions: state.showConditions, showCompare: state.showCompare, pairAlignOpen: state.pairAlignOpen, condVisual: state.condVisual,
      focusEnd: state.focusEnd, triggerId: document.activeElement?.id || state.lastTriggerId || null,
    };
  }
  function pushHistory() {
    state.history.push(snapshotState());
    if (state.history.length > 50) state.history.shift();
  }
  function restoreSnapshot(s) {
    state.build = s.build;
    document.documentElement.dataset.mode = s.build === 'bench' ? 'bench' : 'formal';
    state.depthD = s.depthD; state.targetD = s.targetD; state.viewZoom = s.viewZoom;
    state.selected = s.selected; state.viewMode = s.viewMode; state.selectedField = s.selectedField;
    state.showConditions = s.showConditions; state.showCompare = s.showCompare; state.pairAlignOpen = s.pairAlignOpen; state.condVisual = s.condVisual || null;
    state.focusEnd = s.focusEnd; state.previewKey = null;
    animState = null;
    syncModeButtons();
    renderAll();
    if (s.triggerId) { const el = document.getElementById(s.triggerId); if (el) el.focus({ preventScroll: true }); }
  }

  function goBack() {
    const s = state.selected;
    if (s.type === 'code') {
      // openCode 曾压入一条当前（源码打开前）快照，返回时消费掉该栈项避免下次「返回上一端」停在原地
      if (state.history.length) state.history.pop();
      state.selected = s.returnTo || { type: 'none' };
      renderAll(); restoreFocusTrigger(); return;
    }
    if (s.type === 'subnode') {
      if (state.history.length) state.history.pop();
      state.selected = { type: 'module', id: s.moduleId, moduleId: s.moduleId };
      renderAll(); restoreFocusTrigger(); return;
    }
    if (state.showConditions || state.showCompare || state.pairAlignOpen || state.selectedField != null || state.condVisual) {
      state.showConditions = false; state.showCompare = false; state.pairAlignOpen = false; state.selectedField = null; state.condVisual = null;
      renderAll(); restoreFocusTrigger(); return;
    }
    if (state.selected.type !== 'none') {
      state.selected = { type: 'none' };
      state.focusEnd = null;
      renderAll(); restoreFocusTrigger(); return;
    }
    if (state.history.length) { restoreSnapshot(state.history.pop()); return; }
    if (Math.abs(state.depthD) > 0.05 || state.viewZoom !== 1) { state.viewZoom = 1; animateD(0, 380); }
  }

  function restoreFocusTrigger() {
    if (state.lastTriggerId) { const el = document.getElementById(state.lastTriggerId); if (el) el.focus({ preventScroll: true }); }
  }

  function goOverview() {
    pushHistory();
    state.selected = { type: 'none' };
    state.selectedField = null; state.showConditions = false; state.showCompare = false; state.pairAlignOpen = false; state.condVisual = null;
    state.focusEnd = null; state.previewKey = null; state.viewZoom = 1;
    renderAll();
    animateD(0, 420);
    announce('已回到双板零截面总览');
  }

  function selectFrame(id, triggerId) {
    if (!chanById[id]) return;
    const prevTrigger = triggerId || (document.activeElement && document.activeElement.id) || ('frame-' + id);
    const same = state.selected.type === 'frame' && state.selected.id === id;
    if (!same) pushHistory();
    state.lastTriggerId = prevTrigger;
    state.selected = { type: 'frame', id };
    state.selectedField = null; state.showCompare = false; state.pairAlignOpen = false; state.condVisual = null;
    state.previewKey = null;
    if (!same) { pulseChanId = id; pulseUntil = performance.now() + 520; }
    if (window.innerWidth <= 960) $('inspector').style.setProperty('--drawer-h', '44%');
    renderAll();
    kick();
    announce(`已选中 CAN 0x${id} ${chanById[id].label}，${chanById[id].direction === 'up' ? '底盘板到云台板' : '云台板到底盘板'}`);
  }

  function selectModule(id, triggerId) {
    if (!rootNodeMap[id]) return;
    pushHistory();
    state.lastTriggerId = triggerId || ('node-' + id);
    state.selected = { type: 'module', id, moduleId: id };
    state.selectedField = null; state.internalOpen = null; state.previewKey = null;
    const share = gimbalShare(state.depthD);
    const vis = (posCfg[id]?.board || 1) > 0 ? share : 1 - share;
    if (vis < 0.26) animateD((posCfg[id].board) * 1.6, 420);
    if (window.innerWidth <= 960) $('inspector').style.setProperty('--drawer-h', '44%');
    renderAll();
  }

  function traverseToEnd(end) {
    const c = state.selected.type === 'frame' ? chanById[state.selected.id] : null;
    if (!c) return;
    pushHistory();
    state.focusEnd = end;
    const targetBoard = end === 'rx' ? (c.toBoard || (c.direction === 'up' ? 1 : -1)) : (c.fromBoard || (c.direction === 'up' ? -1 : 1));
    renderAll();
    animateD(targetBoard * 1.15, 680);
    announce(end === 'rx' ? `正沿 0x${c.id} 信号追踪到接收端` : `正回到 0x${c.id} 发送端`);
  }

  function openCode(ref, label, returnTo, triggerId) {
    pushHistory();
    state.lastTriggerId = triggerId || document.activeElement?.id || state.lastTriggerId;
    state.selected = { type: 'code', ref, label: label || ref.symbol || ref.path, returnTo: returnTo || state.selected };
    state.previewKey = null;
    renderAll(); // 不改变 D
    kick();
  }

  function switchBuild(mode) {
    if (state.build === mode) return;
    pushHistory();
    state.build = mode;
    document.documentElement.dataset.mode = mode === 'bench' ? 'bench' : 'formal';
    state.previewKey = null;
    syncModeButtons();
    if (!isCalm()) {
      const scan = $('scan-band');
      scan.classList.remove('run');
      void scan.offsetWidth;
      scan.classList.add('run');
    }
    renderAll();
    kick();
    announce(`已切换到${mode === 'bench' ? '调试固件' : '正式固件'}视图（仅文档视图，未写板）`);
  }

  function syncModeButtons() {
    $('btn-formal').setAttribute('aria-pressed', state.build === 'formal' ? 'true' : 'false');
    $('btn-bench').setAttribute('aria-pressed', state.build === 'bench' ? 'true' : 'false');
    $('build-target-v').textContent = (cfg.buildTargets && cfg.buildTargets[state.build] && cfg.buildTargets[state.build].target) || (state.build === 'bench' ? 'bench-gimbal' : 'formal');
  }

  // ================== 检查器 ==================
  function infoLevel() {
    const t = state.selected.type;
    return t === 'code' ? 3 : t === 'frame' ? 2 : (t === 'module' || t === 'subnode') ? 1 : 0;
  }

  function renderBreadcrumb() {
    const bc = $('breadcrumb');
    const items = [{ label: '总览', fn: () => goOverview() }];
    const s = state.selected;
    if (s.type === 'frame' && chanById[s.id]) {
      items.push({ label: `0x${s.id}`, fn: null });
    } else if (s.type === 'module') {
      items.push({ label: rootNodeMap[s.id]?.label || s.id, fn: null });
    } else if (s.type === 'subnode') {
      items.push({ label: rootNodeMap[s.moduleId]?.label || s.moduleId, fn: () => { state.selected = { type: 'module', id: s.moduleId, moduleId: s.moduleId }; renderAll(); } });
      items.push({ label: nodes[s.id]?.label || s.id, fn: null });
    } else if (s.type === 'code') {
      const rt = s.returnTo;
      if (rt && rt.type === 'frame' && chanById[rt.id]) items.push({ label: `0x${rt.id}`, fn: () => { state.selected = rt; renderAll(); } });
      else if (rt && rt.type === 'module') items.push({ label: rootNodeMap[rt.id]?.label || rt.id, fn: () => { state.selected = rt; renderAll(); } });
      items.push({ label: `源码 L${s.ref.line}`, fn: null });
    }
    bc.innerHTML = '';
    items.forEach((it, i) => {
      if (i > 0) { const sep = document.createElement('span'); sep.className = 'sep'; sep.textContent = '/'; bc.appendChild(sep); }
      const b = document.createElement('button');
      b.type = 'button'; b.textContent = it.label;
      if (i === items.length - 1) { b.className = 'cur'; b.disabled = true; b.setAttribute('aria-current', 'page'); }
      else if (it.fn) b.addEventListener('click', it.fn);
      bc.appendChild(b);
    });
    const lv = infoLevel();
    $('level-label').textContent = ['00 总览', '01 模块', '02 帧与字段', '03 源码'][lv];
    Array.from($('level-dots').children).forEach((el, i) => el.classList.toggle('on', i <= lv));
  }

  function excerptHtml(ref) {
    const ex = cfg.excerpts[`${ref.path}:${ref.line}`];
    const head = `<dl class="kv" style="margin:6px 0 8px"><dt>文件</dt><dd class="mono">${esc(ref.path)}:${ref.line}${ref.endLine && ref.endLine !== ref.line ? '–' + ref.endLine : ''}</dd><dt>符号</dt><dd class="mono">${esc(ref.symbol || '')}</dd></dl>`;
    if (!ex) return head + `<div class="notice" data-flag="离线">未内嵌该位置源码摘录，可点击下方相对路径链接打开源文件核对。</div>`;
    const rows = ex.rows.map(([ln, txt]) => `<span class="ln${ln >= ex.focus[0] && ln <= ex.focus[1] ? ' hl' : ''}"><span class="no">${ln}</span>${esc(txt) || ' '}</span>`).join('');
    return head + `<div class="excerpt" role="region" aria-label="源码摘录">${rows}</div>`;
  }

  function srcBtnHtml(ref, roleLabel) {
    const sym = ref.symbol || ref.func || ref.label || '定位源码';
    const b = JSON.stringify({ path: ref.path, line: ref.line, endLine: ref.endLine || ref.line, symbol: sym }).replace(/'/g, '&#39;');
    return `<button type="button" class="src-btn" data-openref='${b}'>
      <span class="k"><span>${esc(roleLabel)}</span><span>${ref.path.startsWith('gimbal') ? '云台板' : (ref.path.startsWith('chassis') ? '底盘板' : '共享')}</span></span>
      <span class="f">${esc(sym)} ↗</span>
      <span class="p">${esc(ref.path)}:${ref.line}${ref.endLine && ref.endLine !== ref.line ? '–' + ref.endLine : ''}</span>
    </button>`;
  }

  function shortModLabel(id) {
    const n = rootNodeMap[id];
    if (!n) return id;
    return posCfg[id]?.shortLabel || n.label.replace(/^.*·\s*/, '').slice(0, 8);
  }

  function fieldCardHtml(f, idx) {
    const on = state.selectedField === idx;
    let topMeta = '', sub = '';
    if (state.viewMode === 'proto') { topMeta = f.unit || (f.bytes ? f.bytes + ' B' : ''); sub = f.proto; }
    else if (state.viewMode === 'wire') { topMeta = (f.byteOffset != null ? '@' + f.byteOffset + 'B' : (f.bytes ? f.bytes + ' B' : '')) + (f.unit ? ' / ' + f.unit : ''); sub = f.wire || f.proto; }
    else { topMeta = f.bytes ? f.bytes + ' B' : (f.unit || ''); sub = f.sink; }
    const fcList = fieldConsumers(f);
    const consumersHtml = state.viewMode === 'sink'
      ? (fcList.length ? `<span class="fc-consumers">${fcList.map(m => `<i>${esc(shortModLabel(m))}</i>`).join('')}</span>` : `<span class="fc-consumers"><i>本构建无控制消费者</i></span>`) : '';
    return `<button type="button" class="field-card" data-fieldidx="${idx}" aria-pressed="${on}">
      <div class="fc-top"><b>${esc(f.name)}</b><span>${esc(topMeta)}</span></div>
      <div class="fc-sub">${esc(sub)}${f.note ? '（' + esc(f.note) + '）' : ''}</div>
      ${consumersHtml}
    </button>`;
  }

  function renderOverviewPanel() {
    const act = activeChans(state.build);
    const foreign = channels.filter(c => !isChAvailable(c));
    const bt = (cfg.buildTargets && cfg.buildTargets[state.build]) || {};
    let h = `<p class="lead-guide">选一条帧，沿信号查看两端</p>`;
    h += `<div class="sec-title"><span>当前构建</span><span class="state-tag solid">${state.build === 'formal' ? '正式固件' : '调试固件'}</span></div>`;
    h += `<dl class="kv">
      <dt>构建预设</dt><dd class="mono">${esc(bt.target || (state.build === 'bench' ? 'bench-gimbal' : 'formal'))}</dd>
      <dt>CMake 目标</dt><dd class="mono">${esc(bt.cmakeTarget || 'basic_framework')}</dd>
      <dt>源码基线</dt><dd class="mono">${esc(meta.gitCommit || '')} │ rev ${project.revision}</dd>
      <dt>地图规模</dt><dd class="mono">${meta.scenes || 0} 视图 │ ${meta.nodes || 0} 节点 │ ${meta.edges || 0} 连线</dd>
    </dl>`;
    if (state.build === 'bench') h += `<p class="prose">当前为 <b class="mono">${esc(bt.target || 'bench-gimbal')}</b> 台架构建。${esc(bt.note || '')}更多调试构建核实后再加入。</p>`;

    h += `<div class="sec-title"><span>可追踪通信路径</span><span class="ef-field">${act.length} 条</span></div><ul class="rows">`;
    for (const c of act) {
      h += `<li><button type="button" class="row" data-selectframe="${c.id}"><span class="rt">0x${esc(c.id)}</span><span class="rn">${esc(c.label)}</span><span class="rs">${c.direction === 'up' ? '↑' : '↓'} ${esc(c.periodShort || '')}</span></button></li>`;
    }
    h += `</ul>`;

    if (foreign.length) {
      h += `<div class="sec-title"><span>当前构建未启用</span><span class="ef-field">${foreign.length} 条</span></div><ul class="rows">`;
      for (const c of foreign) {
        h += `<li><button type="button" class="row" data-selectframe="${c.id}"><span class="rt" style="opacity:.65">0x${esc(c.id)}</span><span class="rn">${esc(c.label)}</span><span class="state-tag dashed">未启用</span></button></li>`;
      }
      h += `</ul>`;
    }

    h += `<div class="sec-title"><span>工程入口</span><span class="ef-field">构建与调度</span></div><div class="btn-row">
      ${['modes', 'tasks'].filter(id => rootNodeMap[id]).map(id => `<button type="button" class="cbtn small" data-selectmodule="${id}">${esc(rootNodeMap[id].label)}</button>`).join('')}
    </div>`;
    h += `<p class="prose" style="color:var(--ef-ink-2);font-size:12px">点板名进入 ±2 局部处理层；滚轮或右缘标尺移动空间深度 D；点帧号后可用「追到底盘接收端」沿信号穿越零截面。</p>`;
    return h;
  }

  function renderFramePanel(c) {
    const avail = isChAvailable(c);
    const up = c.direction === 'up';
    const fromName = up ? '底盘板' : '云台板';
    const toName = up ? '云台板' : '底盘板';
    let h = `<div style="display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-bottom:4px">
      <span class="ch-tag">CAN1 / 0x${esc(c.id)}</span>
      ${avail ? `<span class="state-tag solid">当前构建生效</span>` : `<span class="state-tag warn">当前构建未启用</span>`}
      <span class="state-tag dashed">${up ? '上行 ↑' : '下行 ↓'}</span>
    </div>`;
    h += `<h3 class="insp-h">${esc(c.label)}</h3>`;
    h += `<div class="ef-field">${fromName} ${up ? '↑' : '↓'} ${toName}${c.periodLabel ? ' │ ' + esc(c.periodLabel) : ''}</div>`;

    if (!avail) {
      const altHtml = (c.alternatives || []).map(a =>
        a.switchTo
          ? `<button type="button" class="cbtn small" data-switchgo="${esc(a.switchTo)}" data-switchframe="${esc(a.frame || '')}">${esc(a.label)}</button>`
          : `<button type="button" class="cbtn small" data-selectframe="${esc(a.frame)}">${esc(a.label)}</button>`
      ).join('');
      h += `<div class="notice" data-flag="未启用">${esc(c.unavailableNote || `0x${c.id} 在 ${state.build === 'formal' ? '正式固件' : '调试固件'}构建中不发送或不接收。下方保留静态定义供对照，不代表当前固件正在传输。`)}</div>`;
      if (altHtml) h += `<div class="btn-row">${altHtml}</div>`;
    }

    h += `<dl class="kv">
      <dt>谁发送</dt><dd>${fromName} │ <span class="mono">${esc(c.tx.symbol || '')}</span></dd>
      <dt>送什么</dt><dd>${esc(c.payloadSummary || c.label)}${c.logicalBytes ? `（逻辑载荷 ${esc(c.logicalBytes)} B）` : ''}</dd>
      <dt>谁使用</dt><dd>${esc((c.rxConsumersNoteByBuild && c.rxConsumersNoteByBuild[state.build]) || c.consumersSummary || effRxModules(c).map(shortModLabel).join('、'))}</dd>
    </dl>`;

    h += `<div class="btn-row">
      <button type="button" class="cbtn primary" data-traced="rx">${up ? '追到云台接收端 ↑' : '追到底盘接收端 ↓'}</button>
      <button type="button" class="cbtn" data-traced="tx">看发送端 TX</button>
      ${state.history.length ? `<button type="button" class="cbtn" id="btn-return-prev">返回上一端</button>` : ''}
    </div>`;
    h += `<div class="btn-row">
      <button type="button" class="cbtn small" id="btn-cond" aria-pressed="${state.showConditions}">查看条件</button>
      ${c.compare ? `<button type="button" class="cbtn small" id="btn-compare" aria-pressed="${state.showCompare}">比较两版</button>` : ''}
      ${c.pairWith ? `<button type="button" class="cbtn small" id="btn-pairalign" aria-pressed="${state.pairAlignOpen}">字段配对对齐</button>` : ''}
    </div>`;

    if (c.pairWith && chanById[c.pairWith]) {
      const pc = chanById[c.pairWith];
      h += `<div class="notice" data-flag="关联" style="align-items:center">
        <span>关联帧 <b class="mono">0x${esc(pc.id)}</b> ${esc(pc.label)}${c.pairNote ? '：' + esc(c.pairNote) : ''}</span>
        <button type="button" class="cbtn small" data-selectframe="${esc(pc.id)}" style="margin-left:auto">查看</button>
      </div>`;
    }

    const cap = {
      proto: '发送端本地变量与物理量（打包前的内存含义）。',
      wire: c.bytesVerified ? 'CAN1 逻辑载荷字节布局（已核准偏移与长度，按字节宽度比例显示）。' : 'CAN1 线上字段顺序与单位换算（逻辑顺序示意，非字节比例）。',
      sink: '接收端变量解释与实际消费者。点任一字段，只强调读取它的支路。',
    };
    h += `<div class="sec-title"><span>字段对照（${c.fields.length} 项）</span></div>
      <div class="mode-tabs" role="group" aria-label="信息形态切换">
        <button type="button" data-vm="proto" aria-pressed="${state.viewMode === 'proto'}">变量原型</button>
        <button type="button" data-vm="wire" aria-pressed="${state.viewMode === 'wire'}">帧封装</button>
        <button type="button" data-vm="sink" aria-pressed="${state.viewMode === 'sink'}">接收析出</button>
      </div><p class="mode-caption">${esc(cap[state.viewMode])}</p><div class="field-list">`;
    c.fields.forEach((f, i) => { h += fieldCardHtml(f, i); });
    h += `</div>`;
    if (c.packetNote) h += `<p class="mode-caption" style="margin-top:6px">${esc(c.packetNote)}</p>`;

    if (c.pairWith && chanById[c.pairWith] && (state.pairAlignOpen || (state.selectedField != null && c.fields[state.selectedField]?.pairKey))) {
      h += renderPairAlign(c, chanById[c.pairWith]);
    }

    h += `<div class="sec-title"><span>收发与消费源码</span><span class="ef-field">基线 ${esc(meta.gitCommit || '')}</span></div>`;
    const epBox = (role, end, data, extraLabel, extraRefs, roleBoardText) => {
      const isCur = state.focusEnd === end;
      return `<div style="border:${isCur ? '2px solid var(--ef-ink)' : '1px solid var(--ef-rule)'};padding:8px;margin-bottom:8px;background:var(--ef-panel)">
        <div style="display:flex;justify-content:space-between;align-items:center">
          <span class="ef-field" style="font-weight:700">${role}</span>
          ${isCur ? `<span class="state-tag warn">当前视点端</span>` : `<button type="button" class="cbtn small" data-traced="${end}">${end === 'rx' ? '追到本端' : '回看发送端'}</button>`}
        </div>
        <div class="prose" style="margin:5px 0;font-size:12px">${esc(data.note || '')}</div>
        ${srcBtnHtml(data, extraLabel)}
        ${extraRefs && extraRefs.length ? `<div style="margin-top:4px">${extraRefs.map(r => srcBtnHtml(r, r.roleLabel || '下游函数')).join('')}</div>` : ''}
        <div class="ef-field" style="font-size:10.5px">${esc(roleBoardText || '')}</div>
      </div>`;
    };
    h += epBox('TX 发送端', 'tx', c.tx, '发送函数', c.tx.extraRefs, fromName);
    h += epBox('RX 接收端', 'rx', c.rx, '接收回调', c.rx.consumerRefs, toName);

    if (state.showConditions) {
      h += `<div class="sec-title"><span>条件与回退路径</span><span class="state-tag dashed">条件示意</span></div>`;
      h += `<div class="notice" data-flag="静态">以下均为静态条件分支说明，剖面虚线是回退路径示意，不表示设备刚刚丢包、错序或未使能。</div>`;
      c.conditions.forEach((cond, ci) => {
        const fb = cond.tone === 'fallback' || cond.kind === 'fallback';
        const active = cond.visual && state.condVisual === cond.visual;
        const btnOpen = cond.visual ? `data-condvis="${esc(cond.visual)}"` : '';
        h += `<${cond.visual ? 'button type="button"' : 'div'} class="field-card" ${btnOpen} aria-pressed="${active}" style="cursor:${cond.visual ? 'pointer' : 'default'}"><div class="fc-top"><b>${esc(cond.title || cond.when || '')}</b><span class="state-tag ${fb ? 'warn' : 'dashed'}">${fb ? '回退分支' : '条件'}</span></div>
          <div class="fc-sub">${esc(cond.effect || cond.note || '')}</div>
          ${cond.visual ? `<div class="fc-sub" style="margin-top:4px;font-weight:700;color:inherit">${active ? '✓ 已在剖面演示线型变化（再点恢复）' : '点此处演示线型变化：角度实线保留 / 前馈改虚线'}</div>` : ''}
        </${cond.visual ? 'button' : 'div'}>`;
        for (const r of cond.refs || []) h += srcBtnHtml(r, r.roleLabel || '条件源码');
      });
      if (!c.conditions.length) h += `<p class="prose">该帧暂未整理独立条件分支，触发条件见上方收发说明。</p>`;
    }

    if (state.showCompare && c.compare) {
      h += `<div class="sec-title"><span>正式 / 台架差异</span><span class="ef-field">仅四项</span></div>`;
      for (const row of c.compare) {
        h += `<div class="field-card" style="cursor:default"><div class="fc-top"><b>${esc(row.item)}</b></div>
          <div class="fc-sub"><b>正式</b> │ ${esc(row.formal)}</div><div class="fc-sub"><b>台架</b> │ ${esc(row.bench)}</div></div>`;
      }
    }

    h += `<div class="sec-title"><span>信号经过的根模块</span><span class="ef-field">${c.routeModules.length}</span></div><div class="btn-row">
      ${c.routeModules.map(id => `<button type="button" class="cbtn small" data-selectmodule="${esc(id)}">${esc(shortModLabel(id))}</button>`).join('')}
    </div>`;
    return h;
  }

  function renderPairAlign(a, b) {
    const keys = [];
    const pushKey = k => { if (k && !keys.includes(k)) keys.push(k); };
    a.fields.forEach(f => pushKey(f.pairKey || f.name));
    b.fields.forEach(f => pushKey(f.pairKey || f.name));
    const selF = state.selectedField != null ? a.fields[state.selectedField] : null;
    const selKey = selF ? (selF.pairKey || selF.name) : null;
    let h = `<div style="margin:10px 0 8px;padding:8px;border:1px solid var(--ef-ink);background:var(--ef-panel)">
      <div class="ef-field" style="margin-bottom:6px">配对字段对齐：0x${esc(a.id)} ↔ 0x${esc(b.id)}</div>`;
    for (const k of keys) {
      const fa = a.fields.find(f => (f.pairKey || f.name) === k);
      const fb = b.fields.find(f => (f.pairKey || f.name) === k);
      const hl = selKey && selKey === k;
      h += `<div style="display:grid;grid-template-columns:1fr 22px 1fr;align-items:center;gap:4px;margin:4px 0;padding:4px;${hl ? 'background:var(--ef-signal);color:#161616;' : 'border-bottom:1px solid var(--ef-rule)'}">
        <div style="font-size:11px"><b>${esc(fa ? fa.name : '—')}</b><br><span class="mono" style="font-size:10px">${esc(fa ? (state.viewMode === 'wire' ? fa.wire : fa.proto) : '')}</span></div>
        <div style="text-align:center;font-weight:800">${fa && fb ? '═' : '—'}</div>
        <div style="font-size:11px"><b>${esc(fb ? fb.name : '—')}</b><br><span class="mono" style="font-size:10px">${esc(fb ? (state.viewMode === 'wire' ? fb.wire : fb.proto) : '')}</span></div>
      </div>`;
    }
    h += `<p class="mode-caption" style="margin:6px 0 0">${esc(a.pairRule || '序号对齐后核对配对条件；失配分支见「查看条件」。')}</p></div>`;
    return h;
  }

  function renderModulePanel(m) {
    const ex = m.metadata?.explanation || {};
    const board = boardOfModule[m.id];
    const modAvail = isModAvailable(m.id);
    const inScene = m.detailSceneId;
    const internalNodes = inScene ? Object.values(nodes).filter(n => n.sceneId === inScene && !n.kind.startsWith('boundary-')) : [];
    const relChans = channels.filter(c => c.routeModules.includes(m.id));
    let h = `<span class="ch-tag">${board === 1 ? 'GIMBAL' : board === -1 ? 'CHASSIS' : 'CAN 1'}</span> <span class="state-tag ${m.status === 'implemented' ? 'solid' : 'dashed'}">${m.status === 'implemented' ? '找到代码入口' : esc(m.status || '')}</span>`;
    h += `<h3 class="insp-h">${esc(m.label)}</h3>`;
    h += `<div class="ef-field">${board === 1 ? '云台板' : board === -1 ? '底盘板' : '板间通道'}${posCfg[m.id]?.meta ? ' │ ' + esc(posCfg[m.id].meta) : ''}</div>`;
    if (m.description) h += `<p class="prose">${esc(m.description)}</p>`;
    if (!modAvail) {
      const mu = (cfg.moduleUnavailable && cfg.moduleUnavailable[m.id]) || {};
      const altBtns = (mu.altFrames || []).filter(id => chanById[id]).map(fid => `<button type="button" class="cbtn small" data-selectframe="${fid}">查看 0x${fid}</button>`).join('');
      h += `<div class="notice" data-flag="未启用">${esc(mu[state.build] || '当前构建未启用此模块的运行任务。')}</div>`;
      if (altBtns) h += `<div class="btn-row">${altBtns}</div>`;
    }

    if (ex.receives || ex.process || ex.produces) {
      h += `<div class="sec-title"><span>功能说明</span></div><dl class="kv">
        ${ex.receives ? `<dt>接收</dt><dd>${esc(ex.receives)}</dd>` : ''}
        ${ex.process ? `<dt>处理</dt><dd>${esc(ex.process)}</dd>` : ''}
        ${ex.produces ? `<dt>输出</dt><dd>${esc(ex.produces)}</dd>` : ''}
      </dl>`;
      for (const d of ex.decisions || []) h += `<div class="notice" data-flag="判定">${esc(d)}</div>`;
    }

    h += `<div class="btn-row"><button type="button" class="cbtn small" data-backmod="">收起模块</button></div>`;

    if (relChans.length) {
      h += `<div class="sec-title"><span>关联通信帧</span></div><ul class="rows">`;
      for (const c of relChans) {
        const role = c.txModules.includes(m.id) ? '发送' : (c.rxModules.includes(m.id) ? '接收消费' : '途经');
        h += `<li><button type="button" class="row" data-selectframe="${c.id}"><span class="rt">0x${esc(c.id)}</span><span class="rn">${esc(c.label)}</span><span class="rs">${role}</span></button></li>`;
      }
      h += `</ul>`;
    }

    if (m.metadata?.modeCompare) {
      h += `<div class="sec-title"><span>两版差异</span></div>`;
      for (const row of m.metadata.modeCompare) {
        h += `<div class="field-card" style="cursor:default"><div class="fc-top"><b>${esc(row.item)}</b></div><div class="fc-sub"><b>正式</b> │ ${esc(row.formal)}</div><div class="fc-sub"><b>台架</b> │ ${esc(row.bench)}</div></div>`;
      }
    }

    if ((m.sourceRefs || []).length) {
      h += `<div class="sec-title"><span>源码定位</span><span class="ef-field">${m.sourceRefs.length}</span></div>`;
      for (const r of m.sourceRefs) h += srcBtnHtml(r, r.roleLabel || '源码位置');
    }

    if (inScene && internalNodes.length) {
      h += `<div class="sec-title"><span>子视图内部块</span><span class="ef-field">${internalNodes.length} 块</span></div><ul class="rows">`;
      for (const sn of internalNodes) {
        h += `<li><button type="button" class="row" data-selectsub="${esc(sn.id)}" data-scene="${esc(inScene)}" data-mod="${esc(m.id)}">
          <span class="rt mono">${sn.kind === 'judgment' ? '判定' : '块'}</span>
          <span class="rn">${esc(sn.label)}</span>
          <span class="rs">${sn.sourceRefs && sn.sourceRefs[0]?.line ? 'L' + sn.sourceRefs[0].line : ''}</span>
        </button></li>`;
      }
      h += `</ul>`;
    }
    return h;
  }

  function renderSubNodePanel(s) {
    const sn = nodes[s.id];
    if (!sn) return renderOverviewPanel();
    const ex = sn.metadata?.explanation || {};
    const owner = rootNodeMap[s.moduleId];
    let h = `<span class="ch-tag">${esc(owner?.label || s.moduleId)}</span><h3 class="insp-h">${esc(sn.label)}</h3>`;
    if (sn.description) h += `<p class="prose">${esc(sn.description)}</p>`;
    if (ex.receives || ex.process || ex.produces) {
      h += `<dl class="kv">
        ${ex.receives ? `<dt>接收</dt><dd>${esc(ex.receives)}</dd>` : ''}
        ${ex.process ? `<dt>处理</dt><dd>${esc(ex.process)}</dd>` : ''}
        ${ex.produces ? `<dt>输出</dt><dd>${esc(ex.produces)}</dd>` : ''}
      </dl>`;
      for (const d of ex.decisions || []) h += `<div class="notice" data-flag="判定">${esc(d)}</div>`;
    }
    h += `<div class="btn-row"><button type="button" class="cbtn small" data-selectmodule="${esc(s.moduleId)}">返回 ${esc(shortModLabel(s.moduleId))}</button></div>`;
    if ((sn.sourceRefs || []).length) {
      h += `<div class="sec-title"><span>源码定位</span></div>`;
      for (const r of sn.sourceRefs) h += srcBtnHtml(r, '源码位置');
    }
    return h;
  }

  function renderCodePanel(s) {
    const r = s.ref;
    let h = `<span class="ch-tag">源码 / L${r.line}${r.endLine && r.endLine !== r.line ? '–' + r.endLine : ''}</span>`;
    h += `<h3 class="insp-h" style="font-size:17px">${esc(s.label || r.symbol || '')}</h3>`;
    h += `<div class="btn-row"><button type="button" class="cbtn small primary" id="btn-code-back">返回上一层</button><button type="button" class="cbtn small" data-copy="${esc(r.path + ':' + r.line)}">复制位置</button></div>`;
    h += excerptHtml(r);
    h += `<p class="prose" style="font-size:12px;color:var(--ef-ink-2)">摘录在生成时从本地工作区逐行读取（基线 ${esc(meta.gitCommit || '')}），高亮行为目标范围。展开源码不改变当前空间深度 D。</p>`;
    return h;
  }

  function renderPanel() {
    const s = state.selected;
    let html = '';
    if (s.type === 'frame' && chanById[s.id]) html = renderFramePanel(chanById[s.id]);
    else if (s.type === 'module' && rootNodeMap[s.id]) html = renderModulePanel(rootNodeMap[s.id]);
    else if (s.type === 'subnode') html = renderSubNodePanel(s);
    else if (s.type === 'code') html = renderCodePanel(s);
    else html = renderOverviewPanel();
    const panel = $('panel');
    panel.innerHTML = html;
    $('insp-scroll').scrollTop = 0;
    bindPanelEvents(panel);
    const curFrame = state.selected.type === 'frame' ? state.selected.id : null;
    $('drawer-label').textContent = curFrame ? `检查器 │ 0x${curFrame} ${chanById[curFrame].label}` : (state.selected.type === 'module' && rootNodeMap[state.selected.id] ? `检查器 │ ${rootNodeMap[state.selected.id].label}` : '检查器 │ 拖动调整高度');
  }

  function bindPanelEvents(panel) {
    panel.querySelectorAll('[data-selectframe]').forEach(b => b.addEventListener('click', () => selectFrame(b.dataset.selectframe, b.id || null)));
    panel.querySelectorAll('[data-selectmodule]').forEach(b => b.addEventListener('click', () => selectModule(b.dataset.selectmodule, b.id || null)));
    panel.querySelectorAll('[data-selectsub]').forEach(b => b.addEventListener('click', () => {
      pushHistory();
      state.selected = { type: 'subnode', id: b.dataset.selectsub, scene: b.dataset.scene, moduleId: b.dataset.mod };
      renderAll();
    }));
    panel.querySelectorAll('[data-vm]').forEach(b => b.addEventListener('click', () => { state.viewMode = b.dataset.vm; renderAll(); }));
    panel.querySelectorAll('[data-fieldidx]').forEach(b => b.addEventListener('click', () => {
      const idx = Number(b.dataset.fieldidx);
      state.selectedField = state.selectedField === idx ? null : idx;
      renderAll();
    }));
    panel.querySelectorAll('[data-traced]').forEach(b => b.addEventListener('click', () => traverseToEnd(b.dataset.traced)));
    panel.querySelectorAll('[data-openref]').forEach(b => b.addEventListener('click', () => {
      const ref = JSON.parse(b.dataset.openref);
      openCode(ref, ref.symbol, state.selected, null);
    }));
    panel.querySelectorAll('[data-copy]').forEach(b => b.addEventListener('click', async () => {
      try { await navigator.clipboard.writeText(b.dataset.copy); b.textContent = '已复制'; }
      catch { prompt('复制源码位置', b.dataset.copy); }
      setTimeout(() => { b.textContent = '复制位置'; }, 1400);
    }));
    const back = $('btn-code-back'); if (back) back.addEventListener('click', goBack);
    const retPrev = $('btn-return-prev'); if (retPrev) retPrev.addEventListener('click', () => { if (state.history.length) restoreSnapshot(state.history.pop()); else goBack(); });
    const cond = $('btn-cond'); if (cond) cond.addEventListener('click', () => { state.showConditions = !state.showConditions; if (!state.showConditions) state.condVisual = null; renderAll(); });
    panel.querySelectorAll('[data-condvis]').forEach(b => b.addEventListener('click', () => {
      const v = b.dataset.condvis;
      state.condVisual = state.condVisual === v ? null : v;
      // 演示时联动 0x317 角度实线：临时把 0x317 纳入高亮绘制由 drawLinks 的 ffFallback 处理；同时在预览非帧集合时取消干扰
      if (state.condVisual) state.selectedField = null;
      renderAll();
    }));
    const cmp = $('btn-compare'); if (cmp) cmp.addEventListener('click', () => { state.showCompare = !state.showCompare; renderPanel(); });
    const pa = $('btn-pairalign'); if (pa) pa.addEventListener('click', () => { state.pairAlignOpen = !state.pairAlignOpen; renderPanel(); });
    panel.querySelectorAll('[data-backmod]').forEach(b => b.addEventListener('click', () => { state.selected = { type: 'none' }; renderAll(); }));
    panel.querySelectorAll('[data-switchgo]').forEach(b => b.addEventListener('click', () => {
      const targetBuild = b.dataset.switchgo, frame = b.dataset.switchframe;
      if (state.build !== targetBuild) switchBuild(targetBuild);
      if (frame) selectFrame(frame, null);
    }));
  }

  // 字段条停靠在剖面顶部（不与线路、模块、右侧抽屉重叠）
  function renderRibbon() {
    const rib = $('field-ribbon');
    if (state.selected.type !== 'frame' || !chanById[state.selected.id]) {
      rib.classList.remove('open');
      $('stage').classList.remove('ribbon-open');
      rib.innerHTML = '';
      return;
    }
    const c = chanById[state.selected.id];
    rib.classList.add('open');
    $('stage').classList.add('ribbon-open');
    rib.style.top = '10px'; rib.style.bottom = 'auto';

    let h = `<div class="ribbon-head">
      <span class="ch-tag">0x${esc(c.id)}</span>
      <strong>${state.viewMode === 'proto' ? '发送端变量原型' : state.viewMode === 'wire' ? '线上帧封装字段' : '接收端解释与去向'}</strong>
      <div class="ribbon-modes" role="group" aria-label="字段条形态">
        <button type="button" data-rvm="proto" aria-pressed="${state.viewMode === 'proto'}">变量原型</button>
        <button type="button" data-rvm="wire" aria-pressed="${state.viewMode === 'wire'}">帧封装</button>
        <button type="button" data-rvm="sink" aria-pressed="${state.viewMode === 'sink'}">接收析出</button>
      </div>
      <button type="button" class="ribbon-close" id="ribbon-close" aria-label="收起字段条">×</button>
    </div><div class="ribbon-fields">`;
    c.fields.forEach((f, i) => {
      const on = state.selectedField === i;
      const val = state.viewMode === 'proto' ? (f.proto || f.name) : state.viewMode === 'wire' ? (f.wire || f.unit || '') : (f.sink || '');
      const shortVal = String(val).length > 20 ? String(val).slice(0, 20) + '…' : String(val);
      const flexStyle = state.viewMode === 'wire' && c.bytesVerified && f.bytes ? `style="flex:${f.bytes} 1 0;min-width:44px"` : '';
      h += `<button type="button" class="fchip ${state.selectedField != null && !on ? 'is-muted' : ''}" data-rfield="${i}" aria-pressed="${on}" ${flexStyle} title="${esc(f.name)}：${esc(val)}"><b>${esc(f.name)}</b><span>${esc(shortVal)}</span></button>`;
    });
    h += `</div><div class="ribbon-note">${state.viewMode === 'wire' ? (c.bytesVerified ? '字段宽度按核准字节数比例绘制' : '逻辑字段顺序示意（非字节比例）') : (state.viewMode === 'proto' ? '原型：打包前的发送变量含义' : '析出：接收端解释后的用途，点字段只看对应支路')}</div>`;
    rib.innerHTML = h;

    rib.querySelectorAll('[data-rvm]').forEach(b => b.addEventListener('click', () => { state.viewMode = b.dataset.rvm; renderAll(); }));
    rib.querySelectorAll('[data-rfield]').forEach(b => b.addEventListener('click', () => {
      const i = Number(b.dataset.rfield);
      state.selectedField = state.selectedField === i ? null : i;
      renderAll();
    }));
    $('ribbon-close').addEventListener('click', () => { state.selected = { type: 'none' }; renderAll(); });
  }

  function renderAll() {
    applySpatial();
    positionNodes();
    renderBreadcrumb();
    renderPanel();
    renderRibbon();
    updateNodeClasses();
    drawLinks();
    updateDepthReadout();
  }

  function renderDynamicOnly() {
    applySpatial();
    positionNodes();
    drawLinks();
    updateDepthReadout();
  }

  function announce(msg) { $('live-region').textContent = msg; }

  function bindGlobal() {
    $('btn-formal').addEventListener('click', () => switchBuild('formal'));
    $('btn-bench').addEventListener('click', () => switchBuild('bench'));
    $('btn-calm').addEventListener('click', () => {
      state.calmManual = !state.calmManual;
      $('btn-calm').setAttribute('aria-pressed', state.calmManual ? 'true' : 'false');
      document.documentElement.dataset.calm = state.calmManual ? 'true' : 'false';
    });
    mediaReduce.addEventListener?.('change', () => { if (isCalm()) { animState = null; state.depthD = state.targetD; renderDynamicOnly(); } });

    const dlg = $('about-dialog');
    $('btn-about').addEventListener('click', () => { renderAbout(); if (!dlg.open) dlg.showModal(); });
    $('about-close').addEventListener('click', () => dlg.close());
    dlg.addEventListener('click', e => { if (e.target === dlg) dlg.close(); });

    window.addEventListener('keydown', e => {
      if (e.key === 'Escape') {
        if (dlg.open) { dlg.close(); return; }
        e.preventDefault(); goBack(); return;
      }
      if (dlg.open) return;
      const inInsp = e.target && e.target.closest && e.target.closest('#inspector');
      if ((e.key === 'ArrowUp' || e.key === 'ArrowDown') && !inInsp) {
        if (e.target && e.target.classList && e.target.classList.contains('frame-chip')) return;
        e.preventDefault();
        animateD(clamp(Math.round(state.targetD) + (e.key === 'ArrowUp' ? 1 : -1), -3, 3), 300);
      }
    });

    let resizeT = 0;
    window.addEventListener('resize', () => {
      clearTimeout(resizeT);
      resizeT = setTimeout(() => { renderDynamicOnly(); }, 80);
    });
  }

  function renderAbout() {
    const c = cfg.about || {};
    let h = `<h3>怎么读这张图</h3><p>${esc(c.intro || '上半幅是云台板，下半幅是底盘板，中间 CAN1 是板间接口零截面。实线连到真实模块与收发函数；箭头与 ↓↑ 表示信号方向。')}</p>`;
    h += `<h3>两个独立的量：空间深度 D 与 信息层级</h3><p>右侧大号读数 <b>D（−3.00 ～ +3.00）</b> 是视点位置：+ 偏云台侧，− 偏底盘侧，0.00 是双板零截面。滚轮、拖动右缘标尺、点标尺刻度或按 ↑↓ 都能移动它，松手后吸附到最近整数层。正/负只表示相对位置，不表示优先级或真实高度。</p><p>面包屑上的 <b>00 总览 → 01 模块 → 02 帧与字段 → 03 源码</b> 是信息展开层级。展开源码只改变信息层级，不会把镜头从当前板卡拉回另一块板。Esc 逐级退出（先收源码/条件/字段，再取消选中，最后回零截面）；「一键总览」随时恢复全图。</p>`;
    h += `<h3>三态字段对照：变量原型 / 帧封装 / 接收析出</h3><p>一条 CAN 帧在发送端是本地变量，在总线上是带序号、长度与换算的字节封装，到了接收端被解包成另一组变量并交给具体消费者。这三者不是同一个东西：同一个字段在两端含义可能不同（例如累计目标角与角速度复用），配对帧还可能把字段拆在两帧里。切换这三种形态，可以直接对照同一位信息在三处的样子。</p>`;
    h += `<h3>世界观借引（区分出处与个人解释）</h3>${c.loreHtml || ''}`;
    h += `<h3>线条、颜色与静态边界</h3><ul><li>黄色填充只表示「当前选中 / 可执行下一步 / 需要注意」；浅色纸面上高亮路径线用墨色，深色岩层上用亮色线。</li><li>切角块可以按；直角色块只作展示。虚线框表示「当前构建未启用」或「条件分支」。</li><li>本页完全离线，不连接任何板卡。静止画面不跑粒子；锁定信号时的一次短脉冲只是方向指示，不代表设备在线、流量大小或健康度。「查看条件」里的虚线均标注「条件示意」。</li></ul>`;
    h += `<h3>数据来源与复现</h3><p class="mono" style="font-size:12px">工程数据：双板工程地图.graph.json（rev ${project.revision}，projectId ${esc(project.projectId)}）<br>源码基线：${esc(meta.gitFull || meta.gitCommit || '')}<br>快照生成：${esc(meta.generatedAt || '')} │ 内嵌源码摘录 ${meta.excerptCount || 0} 段</p><p style="font-size:12px;color:var(--ef-ink-2)">重新同步命令：先用 graph-cli 导出 graph.json，再在 FF_Wheelleg_C 执行 <code>node engineering-map/tools/build-map.mjs</code>。Saira 字体采用 SIL Open Font License 1.1（许可证已附于本 HTML 注释与工具目录）。本图未使用任何游戏官方字体、图标、截图或文案素材。</p>`;
    $('about-body').innerHTML = h;
  }

  function init() {
    $('cmd-meta').innerHTML = `<span>基线 ${esc(meta.gitCommit || '')}</span><span>地图 REV ${project.revision}</span><span>${channels.length} 条 CAN 帧</span>`;
    $('status-left').innerHTML = `<b>FF_Wheelleg_C</b><span class="sep">│</span>${esc(meta.gitCommit || '')}<span class="sep">│</span>REV ${project.revision}<span class="sep">│</span>${meta.scenes || 0} 视图 / ${meta.edges || 0} 连线`;
    syncModeButtons();
    buildScene();
    renderBus();
    renderAll();
    bindGlobal();
    kick();
    window.__mapApp = { state, channels, nodes, project, meta, goOverview, selectFrame, selectModule, switchBuild, animateD, traverseToEnd };
  }

  init();
})();
