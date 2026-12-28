/* 工具栏、键盘、图层与启动。无开屏、无网络、无持续循环动画。 */
function renderLayersPop() {
  const pop = $('layers-pop');
  pop.innerHTML = `<div class="panel-eyebrow">// LAYERS & DISPLAY</div>` +
    Object.keys(layers).map(k => `<label><span>${k}</span><input type="checkbox" data-layer-key="${k}" ${layers[k] ? 'checked' : ''}></label>`).join('') +
    `<label><span>布线方式</span><select id="route-style-select"><option value="orthogonal" ${routeStyle === 'orthogonal' ? 'selected' : ''}>正交避障</option><option value="bezier" ${routeStyle === 'bezier' ? 'selected' : ''}>贝塞尔</option><option value="straight" ${routeStyle === 'straight' ? 'selected' : ''}>直线</option></select></label>` +
    `<label><span>减弱动效</span><input type="checkbox" data-manual-still ${manualStill ? 'checked' : ''}></label>` +
    `<p class="search-meta">线型图例：细实线=数据，粗实线=控制，虚线=条件/迁移；黄色只做当前标记，线色随明暗主题使用墨线或黄线（trace）。</p>`;
}
function bindToolbar() {
  $('tree-toggle').onclick = () => {
    if (innerWidth <= 960) $('tree-panel').classList.toggle('open');
    else $('tree-panel').hidden = !$('tree-panel').hidden;
    applyCamera(false);
  };
  for (const btn of document.querySelectorAll('[data-mode-btn]')) btn.onclick = () => setMode(btn.dataset.modeBtn);
  $('edit-toggle').onclick = () => toggleEditMode();
  $('import-btn').onclick = () => $('file-input').click();
  $('export-package').onclick = exportPackage;
  $('export-graph').onclick = exportStandardGraph;
  $('still-toggle').onclick = () => { manualStill = !manualStill; document.body.classList.toggle('still', manualStill); $('still-toggle').classList.toggle('active', manualStill); $('still-toggle').setAttribute('aria-pressed', String(manualStill)); };
  $('undo').onclick = undo; $('redo').onclick = redo; $('back').onclick = backOneLevel; $('nav-back').onclick = goViewBack;
  $('new-node').onclick = doNewNode; $('new-subgraph').onclick = doNewSubgraph; $('duplicate-node').onclick = doDuplicate; $('delete-node').onclick = () => doDeletePrompt();
  $('select-all').onclick = () => { selected = new Set(worldItems.filter(i => !i.isProxy).map(i => i.id)); markSelectionDOM(); };
  $('align').onclick = () => {
    const ids = [...selected].filter(id => layoutState.pos[id]); if (ids.length < 2) { toast('至少选择 2 个节点再对齐'); return; }
    const b = makeSnap(false), x = Math.min(...ids.map(id => layoutState.pos[id].x)); ids.forEach(id => layoutState.pos[id].x = x); commitLayout(b, '左对齐'); renderWorld();
  };
  $('distribute').onclick = () => {
    const ids = [...selected].filter(id => layoutState.pos[id]).sort((a, b) => layoutState.pos[a].x - layoutState.pos[b].x); if (ids.length < 3) { toast('至少选择 3 个节点做水平等距'); return; }
    const b = makeSnap(false), first = layoutState.pos[ids[0]].x, last = layoutState.pos[ids[ids.length - 1]].x, step = (last - first) / (ids.length - 1);
    ids.forEach((id, i) => layoutState.pos[id].x = first + step * i); commitLayout(b, '水平等距'); renderWorld();
  };
  $('lock-selection').onclick = () => {
    const ids = [...selected]; if (!ids.length) { toast('请先选择节点'); return; }
    const b = makeSnap(false), anyUnlocked = ids.some(id => !layoutState.locked[id]); ids.forEach(id => layoutState.locked[id] = anyUnlocked); commitLayout(b, anyUnlocked ? '锁定节点' : '解锁节点'); toast(anyUnlocked ? '已锁定选中节点' : '已解锁选中节点');
  };
  $('group').onclick = () => doGroup(false); $('ungroup').onclick = () => doGroup(true);
  $('bookmark-btn').onclick = () => {
    const label = focusNode && N[focusNode] && selected.has(focusNode) ? N[focusNode].label : S[scene].label;
    bookmarks.unshift({ scene, nodeId: focusNode && N[focusNode] ? focusNode : null, label }); bookmarks = bookmarks.slice(0, 30); renderQuickLists(); saveNow(); toast('已添加书签：' + label);
  };
  $('return-search').onclick = () => { if (!lastSearchContext) return; $('search').value = lastSearchContext.q; visitScene(lastSearchContext.scene, { noAnim: true }); cam = lastSearchContext.cam; applyCamera(); renderTree(); };
  $('layers-btn').onclick = e => { e.stopPropagation(); const pop = $('layers-pop'); pop.hidden = !pop.hidden; $('layers-btn').setAttribute('aria-expanded', String(!pop.hidden)); if (!pop.hidden) renderLayersPop(); };
  $('layers-pop').addEventListener('change', e => {
    const el = e.target;
    if (el.dataset.layerKey) { layers[el.dataset.layerKey] = el.checked; $('art-far').hidden = $('art-mid').hidden = !layers.线稿; $('art-far').style.display = layers.背景 ? '' : 'none'; $('grid').style.display = layers.背景 ? '' : 'none'; renderWorld(); }
    if (el.id === 'route-style-select') { routeStyle = el.value; renderWorld(); }
    if (el.hasAttribute('data-manual-still')) { manualStill = el.checked; document.body.classList.toggle('still', manualStill); }
  });
  document.addEventListener('click', e => { if (!e.target.closest('#layers-pop') && !e.target.closest('#layers-btn')) { $('layers-pop').hidden = true; $('layers-btn').setAttribute('aria-expanded', 'false'); } });
  $('zoom-in').onclick = () => zoomAt(1.22); $('zoom-out').onclick = () => zoomAt(1 / 1.22);
  $('fit').onclick = () => fitCamera(); $('fit-selection').onclick = () => selected.size ? fitCamera([...selected]) : fitCamera();
  $('snap-toggle').onclick = () => { snapEnabled = !snapEnabled; $('snap-toggle').classList.toggle('active', snapEnabled); $('snap-toggle').setAttribute('aria-pressed', String(snapEnabled)); };
  $('reset-layout').onclick = () => {
    const b = makeSnap(false); for (const n of vals(N).filter(n => n.sceneId === scene)) { const d = defaultLayoutFor(scene)[n.id]; if (d) layoutState.pos[n.id] = { ...d }; }
    commitLayout(b, '恢复本层默认布局'); renderWorld(); toast('已恢复本层默认节点位置（镜头未重置；适应画布请点“适应”）');
  };
  document.querySelectorAll('[data-depth-focus]').forEach(btn => btn.onclick = () => focusDepth(btn.dataset.depthFocus));
  $('search').addEventListener('input', renderTree);
  window.addEventListener('resize', () => { applyCamera(false); renderBreadcrumbs(); });
  window.addEventListener('keydown', e => {
    const modal = $('modal');
    if (modal.open) { if (e.key === 'Escape') { e.preventDefault(); closeModal(); } return; }
    const typing = e.target.matches?.('input,textarea,select,[contenteditable="true"]');
    if (typing) { if (e.key === 'Escape') e.target.blur(); return; }
    if (e.code === 'Space') { spaceDown = true; if (!e.target.closest?.('.matrix-cell')) e.preventDefault(); return; }
    if (e.key === 'Escape') {
      if (!$('layers-pop').hidden) { $('layers-pop').hidden = true; return; }
      if (simulation) { simulation = null; renderWorld(); if (inspectorSubject) renderInspector(); return; }
      backOneLevel(); return;
    }
    if (e.key === 'Home') { e.preventDefault(); visitScene('root'); return; }
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'f') { e.preventDefault(); $('tree-panel').hidden = false; $('tree-panel').classList.add('open'); $('search').focus(); $('search').select(); return; }
    if (e.ctrlKey || e.metaKey) {
      const k = e.key.toLowerCase();
      if (k === 'z') { e.preventDefault(); e.shiftKey ? redo() : undo(); }
      else if (k === 'y') { e.preventDefault(); redo(); }
      else if (k === 's') { e.preventDefault(); exportPackage(); }
      else if (k === 'a') { e.preventDefault(); selected = new Set(worldItems.filter(i => !i.isProxy).map(i => i.id)); markSelectionDOM(); }
      else if (k === 'd') { e.preventDefault(); doDuplicate(); }
      return;
    }
    if (e.key === 'f' || e.key === 'F') { selected.size ? fitCamera([...selected]) : fitCamera(); }
  });
  window.addEventListener('keyup', e => { if (e.code === 'Space') spaceDown = false; });
}

function startApp() {
  loadSaved();
  ensureAllLayouts();
  renderDepthRulerStatic(); initArt(); bindStageEvents(); bindPanelEvents(); bindToolbar();
  scene = 'root'; cam = cameras.root ? { ...cameras.root } : computeInitialCamera('root'); if (!cameras.root) cam.y = H() / 2;
  $('art-far').style.display = layers.背景 ? '' : 'none'; $('grid').style.display = layers.背景 ? '' : 'none';
  renderAll(); applyCamera(false); setSaveStatus(storageFailed ? '保存失败 · 请导出' : '本地已保存', storageFailed);
  MapModel.validateModel(model);
  window.mapApp = {
    state: () => ({ scene, mode, cam: { ...cam }, depth: currentDepth(), selected: [...selected], lockedChannel, selectedField, editMode, routeCount: Object.values(layoutState.routes).reduce((n, a) => n + a.length, 0), layout: structuredClone(layoutState), cameras: structuredClone(cameras), items: worldItems.map(i => i.id) }),
    model: () => model,
    validate: () => MapModel.validateModel(model),
    sceneIds: () => Object.keys(S),
    channel: id => channelById[id]
  };
}
startApp();
