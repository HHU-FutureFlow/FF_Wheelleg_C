/* 工程树、检查器、矩阵示范件、跨板通道与源码证据、编辑对话框、导入导出。 */
function toast(msg, ms = 3200) {
  const el = $('toast'); el.textContent = msg; el.classList.add('show');
  clearTimeout(toastTimer); toastTimer = setTimeout(() => el.classList.remove('show'), ms);
}
function openModal(title, html, eyebrow = '// DETAIL') {
  $('modal-title').textContent = title; $('modal-eyebrow').textContent = eyebrow; $('modal-body').innerHTML = html;
  const d = $('modal'); if (!d.open) d.showModal();
  return d;
}
function closeModal() { const d = $('modal'); if (d.open) d.close(); $('modal-body').innerHTML = ''; pendingImport = null; }
let pendingImport = null, lastModalTrigger = null;

/* ---------------- 树、面包屑、搜索、快捷列表 ---------------- */
function renderTree() {
  const q = $('search').value.trim();
  const railIds = ['312', '315', '317', '319', '31B', '31D'];
  $('channel-rail').innerHTML = railIds.map(id => {
    const c = channelById[id]; return `<button data-channel-chip="${id}" class="${lockedChannel === id ? 'locked' : ''} ${c.builds[mode] ? '' : 'unavailable'}" aria-pressed="${lockedChannel === id}" title="${esc(c.label)}：${esc(c.builds[mode] ? '当前构建启用' : '当前构建未启用（仍可锁定查看说明）')}"><span>0x${id}</span><small>${c.direction === 'up' ? '↑' : '↓'}</small></button>`;
  }).join('');
  if (q) { renderSearchResults(q); return; }
  $('search-meta').textContent = '输入关键词定位到真实路径，不自动改变固件模式';
  const sceneBtn = (sid, label, child = false) => `<div class="tree-row"><button class="tree-btn ${child ? 'child' : ''} ${scene === sid ? 'active' : ''}" ${scene === sid ? 'aria-current="true"' : ''} data-open-scene="${sid}">${esc(label)}</button></div>`;
  const sceneChildren = sid => vals(N).filter(n => n.sceneId === sid && n.detailSceneId && !n.id.startsWith('multiply_') && n.id !== 'matrix').map(n => sceneBtn(n.detailSceneId, n.label, true)).join('');
  $('tree').innerHTML =
    `<div class="tree-group-label">// WORKSPACE · 场景树</div>` +
    sceneBtn('root', '00 │ 整机总览') +
    `<div class="tree-group-label">+ GIMBAL · 云台板</div>` + sceneBtn('d_upper', '01 │ 云台板内部') + sceneChildren('d_upper') +
    `<div class="tree-group-label">− CHASSIS · 底盘板</div>` + sceneBtn('d_lower', '02 │ 底盘板内部') + sceneChildren('d_lower') +
    `<div class="tree-group-label">◎ SYSTEM · 任务与协议</div>` + sceneBtn('docs', '资料页与说明板') + sceneBtn('s_tasks', '启动与任务调度', true) + sceneBtn('s_modes', '正式与台架入口', true) +
    `<div class="tree-group-label">▣ LQR · 直接深入</div>` + sceneBtn('feedback', 'LQR · 反馈总览', true) + sceneBtn('multiply', '4 × 10 矩阵与列权重', true) +
    `<div class="tree-group-label">// ALL SEMANTIC SCENES (${Object.keys(S).length})</div>` + Object.keys(S).map((sid, i) => sceneBtn(sid, String(i).padStart(2, '0') + ' │ ' + (S[sid].label || sid), true)).join('');
}
function computeSearch(q) {
  const s = q.toLowerCase().replace(/^0x/, '');
  const chs = channels.filter(c => ('0x' + c.id).toLowerCase().includes(s.toLowerCase()) || c.id.toLowerCase() === s || c.label.toLowerCase().includes(q.toLowerCase()) || JSON.stringify(c.fields.map(f => f.name + ' ' + f.proto + ' ' + f.sink)).toLowerCase().includes(q.toLowerCase()));
  const ns = vals(N).filter(n => {
    const ps = portList(n.id).map(p => p.label).join(' ');
    const refs = (n.sourceRefs || []).map(r => r.symbol + ' ' + r.path).join(' ');
    return [n.id, n.label, n.description, ps, refs, JSON.stringify(n.metadata?.explanation || '')].join(' ').toLowerCase().includes(q.toLowerCase());
  });
  return { chs: chs.slice(0, 12), ns: ns.slice(0, 80), totalNodes: ns.length };
}
function boardTagForScene(sid) {
  const p = scenePath(sid); if (p.includes('d_upper')) return '云台'; if (p.includes('d_lower')) return '底盘'; return sid === 'root' ? '整机' : '通用';
}
function renderSearchResults(q) {
  const { chs, ns, totalNodes } = computeSearch(q);
  $('search-meta').textContent = `命中 ${ns.length + chs.length} 项（节点最多列 80）│ 当前模式 ${mode === 'formal' ? '正式固件' : 'bench-gimbal'}`;
  const chHtml = chs.map(c => `<div class="tree-row"><button class="tree-btn" data-find-channel="${c.id}">0x${c.id} ${c.direction === 'up' ? '↑' : '↓'} ${esc(c.label)}</button><span class="tree-tag">CAN1 ${c.builds[mode] ? '' : '虚'}</span></div>`).join('');
  const nHtml = ns.map(n => `<div class="tree-row"><button class="tree-btn" data-find-node="${n.id}" title="${esc(n.description)}">${esc(n.label)}</button><span class="tree-tag">${boardTagForScene(n.sceneId)}${nodeOff(n) ? '·虚' : ''}</span></div>`).join('');
  $('tree').innerHTML = (chHtml ? `<div class="tree-group-label">// CAN CHANNELS</div>${chHtml}` : '') + (nHtml ? `<div class="tree-group-label">// NODES / PORTS / SYMBOLS</div>${nHtml}` : '') || '<p class="search-meta">没有匹配项；可尝试函数名、0x315 或端口名。</p>';
  void totalNodes;
}
function renderBreadcrumbs() {
  const p = scenePath(scene);
  $('breadcrumbs').innerHTML = p.map((sid, i) => `${i ? '<span class="crumb-sep">/</span>' : ''}<button data-open-scene="${sid}" class="${i === p.length - 1 ? 'current' : ''}" ${i === p.length - 1 ? 'aria-current="page"' : ''}>${esc(S[sid]?.label || sid)}</button>`).join('');
  $('nav-back').disabled = !viewBackStack.length;
}
function renderQuickLists() {
  const bHtml = bookmarks.map((b, i) => `<button data-open-bookmark="${i}" title="打开书签">★ ${esc(b.label)}</button>`).join('');
  const rHtml = recent.slice(0, 6).map(sid => `<button data-open-scene="${sid}">${esc(S[sid]?.label || sid)}</button>`).join('');
  $('quick-lists').innerHTML = `<div style="margin-bottom:3px">${bHtml || '<span class="search-meta">暂无书签</span>'}</div><div>${rHtml}</div>`;
  $('project-stat').textContent = `REV ${baseGraph.revision} │ ${Object.keys(S).length} 视图 │ ${Object.keys(N).length} 节点`;
}
function renderAll() { renderWorld(); renderTree(); renderBreadcrumbs(); renderQuickLists(); updateModeUI(); if (inspectorSubject && !$('detail').hidden) renderInspector(); }

function locateNodeOnCanvas(id, keepInspector = true) {
  const n = N[id]; if (!n) { toast('节点不存在：' + id); return; }
  const g = groupForNode(id); if (g?.collapsed) { g.collapsed = false; }
  if (scene !== n.sceneId) visitScene(n.sceneId, { keepInspector: true, noAnim: true });
  selected = new Set([id]); markSelectionDOM(); focusCameraOnNode(id, Math.max(cam.z, .92));
  if (!keepInspector) selectNodePreview(id);
}
function handleFindChannel(id) {
  lastSearchContext = { q: $('search').value, scene, cam: { ...cam } }; $('return-search').hidden = false;
  selectChannel(id, true); visitScene('root', { keepInspector: true, keepSelection: true });
  const busNode = N[channelById[id].owner]; if (busNode) focusCameraOnNode(busNode.id, Math.max(cam.z, .85), false);
  applyChannelHighlights();
}

/* ---------------- 模式与可用性 ---------------- */
function updateModeUI() {
  document.documentElement.dataset.theme = mode === 'bench' ? 'dark' : 'light';
  $('mode-formal').classList.toggle('active', mode === 'formal'); $('mode-formal').setAttribute('aria-pressed', String(mode === 'formal'));
  $('mode-bench').classList.toggle('active', mode === 'bench'); $('mode-bench').setAttribute('aria-pressed', String(mode === 'bench'));
  const c = lockedChannel ? channelById[lockedChannel] : null;
  const notice = $('mode-notice');
  if (c && !c.builds[mode]) {
    notice.hidden = false;
    notice.innerHTML = `<b>当前构建未启用 0x${c.id}</b><span>保持原位、锁定与镜头；未自动切换到相似帧。</span><br><button data-action="travel-disabled-info">查看缺失原因</button>${mode === 'formal' ? '<button data-action="switch-bench">切到云台调试查看</button>' : ''}`;
  } else notice.hidden = true;
}
function setMode(next) {
  if (!['formal', 'bench'].includes(next) || next === mode) return;
  cancelCameraMotion();
  const applyModeInPlace = () => {
    mode = next; document.body.classList.toggle('bench', mode === 'bench');
    // 原地更新类与主题，不重建节点 DOM，让 CSS 平滑过渡纸面/墨色，镜头与位置像素不动。
    for (const el of $('nodes-layer').querySelectorAll('.node[data-id]')) {
      const n = N[el.dataset.id]; if (!n) continue;
      const off = nodeOff(n); el.classList.toggle('unavailable', off);
      const tag = el.querySelector('.node-head .tag');
      if (tag && n.kind !== 'matrix') tag.textContent = off ? '本构建未启用' : (n.status === 'implemented' ? '源码已实现' : '待核');
    }
    for (const chip of $('nodes-layer').querySelectorAll('.bus-frames [data-channel-chip]')) {
      const c = channelById[chip.dataset.channelChip]; chip.classList.toggle('disabled', !c.builds[mode]);
    }
    for (const item of worldEdges) {
      const line = $('wires').querySelector(`path.edge-line[data-edge-line="${CSS.escape(item.e.id)}"]`);
      if (line) line.classList.toggle('inactive', !edgeEnabled(item.e));
    }
    renderTree(); updateModeUI(); renderQuickLists();
    if (inspectorSubject && !$('detail').hidden) renderInspector();
    saveNow();
  };
  if (isReduced()) { applyModeInPlace(); applyCamera(false); toast(next === 'bench' ? '已切换到云台调试视图（bench-gimbal），仅改变文档呈现' : '已切换到正式固件视图，仅改变文档呈现'); return; }

  const strip = document.createElement('div'); strip.className = 'mode-curtain';
  strip.innerHTML = `<div class="mode-scan-label">${mode === 'formal' ? '正式固件' : '云台调试'} → ${next === 'bench' ? '云台调试' : '正式固件'}</div><i></i>`;
  $('stage').append(strip);
  let switched = false;
  runTimeline(520, (e, t) => {
    const x = -130 + (W() + 180) * easeMech(t);
    strip.style.transform = `translateX(${x.toFixed(1)}px)`;
    if (!switched && t >= .42) { switched = true; applyModeInPlace(); applyCamera(false); }
  }, () => { strip.remove(); applyCamera(false); });
  toast(next === 'bench' ? '正在切换到云台调试视图（bench-gimbal），仅改变文档呈现' : '正在切换到正式固件视图，仅改变文档呈现');
}

/* ---------------- 检查器框架 ---------------- */
function inspectorOpen(show) { $('detail').hidden = !show; }
function openInspectorForSubject() { inspectorOpen(true); renderInspector(); }
function panelTabs(tabs) { return `<div class="ins-tabs">${tabs.map(([id, label]) => `<button data-ins-tab="${id}" class="${inspectorTab === id ? 'active' : ''}" aria-selected="${inspectorTab === id}">${label}</button>`).join('')}</div>`; }
function detailHeader(title, eyebrow = '// INSPECTOR') {
  return `<div class="detail-top"><div class="detail-top-row"><span class="panel-eyebrow">${esc(eyebrow)}</span><div><button data-action="toggle-pin" title="固定或临时覆盖">${inspectorPinned ? '已固定' : '固定'}</button><button data-action="close-inspector" aria-label="关闭检查器">×</button></div></div><h2>${esc(title)}</h2></div>`;
}
function statusFactsHTML(n) {
  const ba = n.metadata?.buildAvailability || {};
  const driftRefs = (n.sourceRefs || []).filter(r => (data.refDrift || {})[`${r.path}@${r.line}-${r.endLine || r.line}`]).length;
  return `<dl class="kv"><dt>实现状态</dt><dd>${n.status === 'implemented' ? '源码已实现（非正在运行）' : esc(n.status || '待核')}</dd><dt>构建可用</dt><dd>formal ${ba.formal === false ? '×' : '✓'} │ bench ${ba.bench === false ? '×' : '✓'}</dd><dt>源码基线</dt><dd>${esc(buildInfo.gitHeadShort)} │ rev ${baseGraph.revision}</dd><dt>硬件实测</dt><dd>本轮未实测（静态地图）</dd>${driftRefs ? `<dt>工作区漂移</dt><dd>${driftRefs} 处行段在 HEAD 后被改，主框展示基线并附工作区对照</dd>` : ''}</dl>`;
}
function renderInspector() {
  if (!inspectorSubject) return;
  const el = $('detail');
  if (inspectorSubject.type === 'node') {
    const n = N[inspectorSubject.id]; if (!n) { inspectorOpen(false); return; }
    const tabs = [['overview', '概览'], ['ports', '端口'], ['conditions', '条件'], ['source', '源码'], ['appearance', '外观']];
    let body = '';
    const reason = nodeUnavailableReason(n.id);
    const ex = n.metadata?.explanation;
    if (inspectorTab === 'overview') {
      body = (reason ? `<div class="flag-note"><b>本构建未启用</b><br>${esc(reason)}</div>` : '') + statusFactsHTML(n) +
        (ex ? `<div class="ins-sec"><h3>结构化说明</h3><p><b>接收</b>：${esc(ex.receives || '待补')}</p><p><b>处理</b>：${esc(ex.process || '待补')}</p><p><b>输出</b>：${esc(ex.produces || '待补')}</p>${ex.decisions?.length ? `<h3>判断与边界</h3><ul>${ex.decisions.map(d => `<li>${esc(d)}</li>`).join('')}</ul>` : ''}</div>` : `<div class="ins-sec"><h3>说明</h3><p>${esc(n.description || '待补充')}</p></div>`) +
        `<div class="action-list">${n.detailSceneId ? `<button class="go-btn" data-action="enter-scene" data-scene-id="${n.detailSceneId}">进入子图 ↗</button>` : ''}<button data-action="locate-node">适应此节点</button><button data-action="create-subgraph">新建子图</button></div>` +
        (editMode ? `<div class="ins-sec edit-form"><h3>编辑节点属性（本地语义）</h3><label>名称</label><input id="edit-node-label" value="${esc(n.label)}"><label>类型 kind</label><select id="edit-node-kind">${['algorithm','input','control','compute','decision','state','comm','interface','annotation'].map(k => `<option value="${k}" ${n.kind === k ? 'selected' : ''}>${k}</option>`).join('')}</select><label>单位 metadata.unit</label><input id="edit-node-unit" value="${esc(n.metadata?.unit || '')}"><label>坐标系 metadata.frame</label><input id="edit-node-frame" value="${esc(n.metadata?.frame || '')}"><label>说明</label><textarea id="edit-node-desc" rows="4">${esc(n.description || '')}</textarea><label>来源源码路径（相对仓库根）</label><input id="edit-node-srcpath" value="${esc(n.sourceRefs?.[0]?.path || '')}" placeholder="chassis/application/..."><label>起始行 │ 结束行</label><div style="display:flex;gap:6px"><input id="edit-node-srcline" type="number" min="1" value="${n.sourceRefs?.[0]?.line || ''}"><input id="edit-node-srcline2" type="number" min="1" value="${n.sourceRefs?.[0]?.endLine || ''}"></div><button data-action="save-node" data-node-id="${n.id}" class="go-btn" style="margin-top:10px">保存节点属性</button></div>` : `<div class="flag-note">浏览态只读语义。点顶栏「浏览模式」切到编辑模式可改说明、端口、接线与子图。</div>`);
    } else if (inspectorTab === 'ports') {
      body = `<div class="ins-sec"><h3>端口清单（${portList(n.id).length}）</h3>${portList(n.id).map(p => `<div class="field-row"><b>${p.direction === 'input' ? '← IN' : 'OUT →'} │ ${esc(p.label)}</b><small>${esc(p.unit || '')} ${p.parentPortId ? '│ 映射 ' + esc(p.parentPortId) : ''}</small><div class="action-list"><button data-trace-port="${p.id}" data-trace-dir="up">追上游</button><button data-trace-port="${p.id}" data-trace-dir="down">追下游</button>${editMode ? `<button data-action="delete-port" data-port-id="${p.id}">删除端口</button>` : ''}</div></div>`).join('') || '<p>此节点无端口（说明板或矩阵交互台）。</p>'}</div>` +
        (editMode ? `<div class="edit-form ins-sec"><h3>新增端口</h3><label>方向</label><select id="new-port-dir"><option value="input">input（输入）</option><option value="output">output（输出）</option></select><label>名称与单位</label><input id="new-port-label" placeholder="例如 target [rad]"><button data-action="add-port" data-node-id="${n.id}" class="go-btn" style="margin-top:8px">添加端口</button></div>` : '');
    } else if (inspectorTab === 'conditions') {
      const relatedEdges = vals(E).filter(e => P[e.sourcePortId]?.nodeId === n.id || P[e.targetPortId]?.nodeId === n.id);
      body = `<div class="ins-sec"><h3>判断与触发条件</h3><ul>${(ex?.decisions || []).map(d => `<li>${esc(d)}</li>`).join('') || '<li>未单独列出结构化判断，见说明与源码。</li>'}</ul></div><div class="ins-sec"><h3>相连线路条件</h3>${relatedEdges.map(e => `<p><b>${esc(P[e.sourcePortId]?.label || e.id)}</b>：${esc(e.condition || '常规数据流（未声明额外门控）')}</p>`).join('')}</div>` + channelSimQuickButtons(n);
    } else if (inspectorTab === 'source') {
      body = `<div class="ins-sec"><h3>源码引用（${(n.sourceRefs || []).length}）</h3>${(n.sourceRefs || []).map((r, i) => `<div class="field-row" data-open-ref-node="${n.id}" data-ref-index="${i}" role="button" tabindex="0"><b>${esc(r.symbol || '源码段')}</b><small>${esc(r.path)} │ L${r.line}–${r.endLine || r.line}</small></div>`).join('') || '<p>该派生说明或交互对象无独立源码段，查看其关联模块源码。</p>'}</div>` + (n.sourceRefs?.[0] ? inlineCodeHTML(n.sourceRefs[0]) : '');
    } else if (inspectorTab === 'appearance') {
      const a = layoutState.appearance[n.id] || {};
      body = `<div class="edit-form ins-sec"><h3>外观与尺寸</h3><label>节点宽度（px）</label><input id="appearance-w" type="number" min="200" max="1800" value="${Math.round(layoutState.pos[n.id]?.w || 300)}"><label>说明字号强调</label><select id="appearance-tone"><option value="plain" ${a.tone !== 'signal' ? 'selected' : ''}>标准纸面</option><option value="signal" ${a.tone === 'signal' ? 'selected' : ''}>重要关注（小面积标记）</option></select><button data-action="save-appearance" data-node-id="${n.id}" class="go-btn" style="margin-top:10px">应用外观</button><p>节点样式直角、细线、无阴影；切角保留给可操作按钮。</p></div>`;
    }
    el.innerHTML = detailHeader(n.label, '// NODE PROFILE') + panelTabs(tabs) + body;
  } else if (inspectorSubject.type === 'matrix') {
    el.innerHTML = detailHeader('矩阵单元乘加解释', '// MATRIX TERM') + renderMatrixInspectorBody();
  } else if (inspectorSubject.type === 'channel') {
    el.innerHTML = renderChannelInspector();
  } else if (inspectorSubject.type === 'edge') {
    const e = E[inspectorSubject.id];
    if (!e) { inspectorOpen(false); return; }
    const wps = layoutState.routes[e.id] || [];
    el.innerHTML = detailHeader(e.label || P[e.sourcePortId]?.label || '连线', '// CONNECTION') +
      `<div class="ins-sec"><dl class="kv"><dt>起点</dt><dd>${esc(N[P[e.sourcePortId].nodeId]?.label)}</dd><dt>终点</dt><dd>${esc(N[P[e.targetPortId].nodeId]?.label)}</dd><dt>类型</dt><dd>${esc(e.kind || 'data')}</dd><dt>当前折点</dt><dd>${wps.length} 个</dd></dl><p>${esc(e.description || '')}</p><p><b>条件</b>：${esc(e.condition || '未声明额外门控')}</p></div>` +
      `<div class="action-list"><button data-action="edge-insert-wp" data-edge-id="${e.id}">插入折点</button><button data-action="edge-reset-auto" data-edge-id="${e.id}">恢复自动布线</button><button data-action="edge-toggle-lock" data-edge-id="${e.id}">${layoutState.routeLocked[e.id] ? '解锁折点' : '锁定折点'}</button></div>` +
      (editMode ? `<div class="edit-form ins-sec"><h3>编辑连线（编辑模式）</h3><label>线型类型（来自数据 kind）</label><select id="edit-edge-kind"><option value="data" ${e.kind === 'data' ? 'selected' : ''}>data · 细实线</option><option value="control" ${e.kind === 'control' ? 'selected' : ''}>control · 粗控制线</option><option value="state" ${e.kind === 'state' ? 'selected' : ''}>state · 虚线迁移</option></select><label>线路标签</label><input id="edit-edge-label" value="${esc(e.label || '')}"><label>条件说明</label><textarea id="edit-edge-condition" rows="3">${esc(e.condition || '')}</textarea><button data-action="save-edge" data-edge-id="${e.id}" class="go-btn" style="margin-top:8px">保存连线属性</button><button data-action="delete-edge" data-edge-id="${e.id}" class="danger-btn" style="margin-top:8px">删除此连线</button></div>` : '<div class="flag-note">拖连线中段可插入并移动折点；双击连线添加折点。开启编辑模式可改类型、标签与条件。</div>');
  } else if (inspectorSubject.type === 'trace') {
    const r = inspectorSubject.result;
    el.innerHTML = detailHeader(P[inspectorSubject.pinId]?.label || '端口追踪', '// PORT TRACE') +
      `<div class="flag-note"><b>${inspectorSubject.direction === 'up' ? '向上游反查' : '向下游追踪'}</b>：沿显式 edge 与 parentPortId 边界映射；遇到普通模块边界停止并列出，未假定任意输入点亮全部输出。</div>` +
      `<div class="ins-sec"><h3>到达节点（${r.nodes.length}）</h3><div class="action-list">${r.nodes.map(id => `<button data-locate-node="${id}">${esc(N[id]?.label || id)}</button>`).join('')}</div></div>` +
      `<div class="ins-sec"><h3>模块边界截停（${r.stops.length}）</h3><p>精确跨模块字段映射请结合右侧源码与结构化说明核对。</p></div><div class="action-list"><button data-action="clear-trace">清除追踪高亮</button></div>`;
  }
}

function channelSimQuickButtons(n) {
  const map = { cmd: '312', att: '315', ff: '319', aux: '31B', imu: '315', yaw: '315' };
  const cid = n.channelId || map[n.id];
  if (!cid) return '';
  return `<div class="ins-sec"><h3>关联 CAN 通道条件示意</h3><div class="action-list"><button data-channel-chip="${cid}">锁定 0x${cid} 字段对照</button>${cid === '319' ? '<button data-action="pair-mismatch">失配线型示意</button>' : ''}</div></div>`;
}

/* ---------------- 源码证据 ---------------- */
function refKey(r) { return `${r.path}@${r.line}-${r.endLine || r.line}`; }
function inlineCodeHTML(r, maxLines = 80) {
  const lines = code[refKey(r)] || [];
  return `<pre class="inline-code-block">${lines.slice(0, maxLines).map((l, i) => `<span class="source-line"><span class="line-no">${r.line + i}</span>${esc(l)}</span>`).join('')}</pre>`;
}
function openSourceRef(r, title = '') {
  if (!r) { toast('没有源码引用'); return; }
  const lines = code[refKey(r)];
  if (!lines) { toast('该源码段未在离线构建包内'); return; }
  lastModalTrigger = document.activeElement;
  const drift = (data.refDrift || {})[refKey(r)];
  const workLines = (data.codeWork || {})[refKey(r)] || []
  const body = `<div class="source-meta"><span>${esc(r.path)}</span><span>${esc(r.symbol || '')}</span><span>L${r.line}–${r.endLine || r.line}</span><span>主框基线 HEAD ${esc(buildInfo.gitHeadShort)}</span><span>${drift ? '工作区有未提交改动：本页附对照，需重核' : '工作区此行段与 HEAD 一致'}</span></div>` +
    `<div class="action-list"><button data-action="copy-source" data-copy-key="${esc(refKey(r))}">复制源码文本</button>${r.roleLabel ? `<span class="matrix-tag">${esc(r.roleLabel)}</span>` : ''}</div>` +
    `<pre class="source-code" id="source-code-pre">${lines.map((l, i) => `<span class="source-line"><span class="ln">${r.line + i}</span>${esc(l)}</span>`).join('\n')}</pre>` + (drift ? `<details class="drift-worktree" style="margin-top:12px"><summary class="flag-note" style="cursor:pointer"><b>需重核 · 当前工作区同行号片段（含未提交固件改动）</b>：展开对照当前文件 L${r.line}–${r.endLine || r.line} 现状；因上游增删行，这里可能已不是原符号所在位置，切勿把基线行号直接用于当前工作区跳转。</summary><pre class="source-code">${workLines.map((l, i) => `<span class="source-line"><span class="ln">${r.line + i}</span>${esc(l)}</span>`).join('\n')}</pre></details>` : '');
  openModal(title || r.symbol || '源码证据', body, '// SOURCE EVIDENCE');
}
function openNodeSource(id) {
  const n = N[id]; if (!n) return;
  if (n.sourceRefs?.length) openSourceRef(n.sourceRefs[0], n.label + ' · 源码');
  else if (n.detailSceneId) visitScene(n.detailSceneId, { originNodeId: id });
  else toast('该对象没有绑定源码引用');
}
function allChannelRefs(c) {
  const out = [{ ...c.tx, roleLabel: 'TX 发送入口' }, { ...c.rx, roleLabel: 'RX 接收解析' }];
  for (const r of c.tx?.extraRefs || []) out.push(r);
  for (const r of c.rx?.consumerRefs || []) out.push(r);
  return out.filter(r => r.path && r.line);
}
function openChannelRef(c, which, extraIdx = -1) {
  let r = which === 'tx' ? c.tx : c.rx;
  if (extraIdx >= 0) { const list = which === 'tx' ? c.tx.extraRefs || [] : c.rx.consumerRefs || []; r = list[extraIdx]; }
  openSourceRef(r ? { ...r, roleLabel: r.roleLabel || (which === 'tx' ? '发送端' : '接收端') } : null, `0x${c.id} · ${r?.symbol || ''}`);
}

/* ---------------- 交互式 4 × 10 K 矩阵 ---------------- */
function fmtK(v) { return Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(3).replace('-', '−'); }
function renderMatrixBoard() {
  const st = matrixState, b = lqr.bands[st.band];
  const active = (st.mask || 0) ? `first_col = 4（屏蔽位 ${st.mask}）` : 'first_col = 0（双支撑）';
  const cell = (i, j) => {
    const c = MapEng.cellInfo(lqr, st, i, j), sel = st.selRow === i && st.selCol === j;
    return `<td class="${st.selRow === i ? 'row-active' : ''} ${st.selCol === j ? 'col-active' : ''}"><button type="button" class="matrix-cell ${c.status !== 'participates' ? 'skip' : ''} ${sel ? 'selected' : ''}" data-cell-row="${i}" data-cell-col="${j}" aria-selected="${sel}" tabindex="${sel ? 0 : -1}" title="K[${i}][${j}] = ${c.k}；${esc(c.label)}">${fmtK(c.k)}</button></td>`;
  };
  return `<div class="matrix-board">
    <div class="matrix-toolbar">
      <label>K 档位<select data-m-field="band">${lqr.bands.map((x, i) => `<option value="${i}" ${st.band === i ? 'selected' : ''}>${i} · ${x.lengthMm} mm</option>`).join('')}</select></label>
      <label>支撑条件<select data-m-field="mask"><option value="0" ${st.mask === 0 ? 'selected' : ''}>双支撑 mask=0</option><option value="1" ${st.mask === 1 ? 'selected' : ''}>左封锁 mask=1</option><option value="2" ${st.mask === 2 ? 'selected' : ''}>右封锁 mask=2</option><option value="3" ${st.mask === 3 ? 'selected' : ''}>双封锁 mask=3</option></select></label>
      <label class="matrix-check"><input type="checkbox" data-m-field="stepMask" ${st.stepMask ? 'checked' : ''}>摆腿参考</label>
      <label>轮 θ 缩放<input type="number" step="0.05" data-m-field="wheelThetaScale" value="${st.wheelThetaScale}"></label>
      <label>髋 φ 缩放<input type="number" step="0.05" data-m-field="hipPitchScale" value="${st.hipPitchScale}"></label>
      <label>离线 x 示意<select data-m-preset-select class="matrix-preset-select"><option value="">参考输入…</option><option value="nominal">非零离线示意 x</option><option value="zero">全零 x</option></select></label>
      <button data-m-preset="reset" type="button">源码默认</button>
    </div>
    <div class="matrix-table-wrap"><table class="k-matrix" role="grid" aria-label="LQR 4 乘 10 增益矩阵">
      <thead><tr><th class="corner">K[i][j]<small>行 ↓ 力矩 / 列 → 误差</small></th>${MapEng.COLS.map((c, j) => `<th class="${st.selCol === j ? 'col-active' : ''}" data-col-head="${j}">${esc(c.sym)}<small>${esc(c.label)} ${esc(c.unit)}</small></th>`).join('')}</tr></thead>
      <tbody>${MapEng.ROWS.map((r, i) => `<tr><th class="row-head ${st.selRow === i ? 'row-active' : ''}" data-row-head="${i}">${r.sym} [${i}]<small>${r.label}${(st.mask & (i % 2 === 0 ? 1 : 2)) ? (i < 2 ? ' · Tw=0 跳过' : ' · air_pid') : ''}</small></th>${MapEng.COLS.map((_, j) => cell(i, j)).join('')}</tr>`).join('')}</tbody>
    </table></div>
    <div class="matrix-inline-detail" id="matrix-inline-detail"><span><b>[${st.selRow},${st.selCol}]</b> ${esc(MapEng.cellInfo(lqr, st, st.selRow, st.selCol).formula)}</span><span class="matrix-tag ${MapEng.cellInfo(lqr, st, st.selRow, st.selCol).status === 'participates' ? 'yellow' : ''}">${active}</span></div>
  </div>`;
}
function animateMatrixSweep() {
  if (isReduced()) return;
  document.querySelectorAll('.matrix-cell').forEach(cell => {
    const col = Number(cell.dataset.cellCol) || 0;
    waapi(cell, [{ opacity: .45, transform: 'translateX(3px)' }, { opacity: 1, transform: 'none' }], 170, 'cubic-bezier(.16,1,.3,1)', col * 16, false, 'backwards');
  });
}
function refreshMatrixBoardDOM() {
  const board = document.querySelector('.matrix-board'); if (!board) return;
  const oldScroll = board.querySelector('.matrix-table-wrap')?.scrollLeft || 0;
  const html = renderMatrixBoard(), tmp = document.createElement('div'); tmp.innerHTML = html;
  const newBoard = tmp.firstElementChild;
  board.replaceWith(newBoard);
  newBoard.querySelector('.matrix-table-wrap').scrollLeft = oldScroll;
  if (inspectorSubject?.type === 'matrix' && !$('detail').hidden) renderInspector();
}
function selectMatrixCell(i, j, openPanel = true) {
  const wasHidden = $('detail').hidden;
  matrixState.selRow = clamp(i, 0, 3); matrixState.selCol = clamp(j, 0, 9);
  refreshMatrixBoardDOM();
  inspectorSubject = { type: 'matrix' }; inspectorTab = 'overview';
  if (openPanel) { openInspectorForSubject(); if (wasHidden) fitMatrixLabIntoStage(); }
}
function fitMatrixLabIntoStage() {
  const r = displayRect('matrix_lab'); if (!r) return;
  const z = clamp(Math.min(cam.z, (W() - 54) / r.w, (H() - 110) / r.h), .2, 1.4);
  cam = { z, x: W() / 2 - (r.x + r.w / 2) * z, y: H() / 2 - (r.y + r.h / 2) * z + 8 };
  applyCamera(false);
}
function applyMatrixPreset(name) {
  const st = matrixState, before = st;
  if (name === 'nominal') { st.x = [0.12, -0.08, 0.05, -0.1, 0.03, 0.2, -0.02, -0.15, 0.04, 0.1]; st.manualInput = true; }
  else if (name === 'zero') { st.x = Array(10).fill(0); st.manualInput = true; }
  else if (name === 'reset') { matrixState = Object.assign(MapEng.defaultMatrixState(), { selRow: st.selRow, selCol: st.selCol }); }
  void before; refreshMatrixBoardDOM();
}
function renderMatrixInspectorBody() {
  const st = matrixState, c = MapEng.cellInfo(lqr, st, st.selRow, st.selCol), band = lqr.bands[st.band], row = MapEng.rowSummary(lqr, st, st.selRow);
  const scaleSrc = c.scaleName === 'wheel_theta_scale' ? '轮行第 4–7 列读取 options->wheel_theta_scale（L293–295；常规 balance 传入 1.0，跳跃参考可覆盖，见 chassis.c L1264/L1298）。' : c.scaleName === 'hip_pitch_scale' ? '髋行第 8–9 列读取 options->hip_pitch_scale（L296–297；常规 balance 传入 1.0，跳跃参考可覆盖）。' : '本行或本列不属于上述两类缩放分支，scale 初值为 1.0f（L292）。';
  return `<div style="margin:6px 0 4px"><span class="matrix-tag yellow">离线条件示意 · 非实时力矩</span>${st.manualInput ? '<span class="matrix-tag">手动参考输入已启用</span>' : '<span class="matrix-tag">默认显示符号与源码常量</span>'}${st.stepMask ? '<span class="matrix-tag">含摆腿参考分支</span>' : ''}</div><div class="flag-note"><b>${esc(c.label)}</b><br>${c.status !== 'participates' ? '注意：界面上的 K 常数仍是源码表值，但本次控制律没有把它乘进 u；不能把“跳过”显示成“增益为零”。' : '当前项参与内积；x 数值为离线条件示意，不能单独推断最终执行器力矩。'}</div>
    <div class="ins-sec"><h3>行列定位</h3><dl class="kv"><dt>行 i=${c.i}</dt><dd>${esc(c.row.sym)} · ${c.row.label}（模型中间量 u[${c.i}]）</dd><dt>列 j=${c.j}</dt><dd>${esc(c.col.sym)} · ${c.col.label} [${c.col.unit}]</dd><dt>当前档位</dt><dd>K #${st.band} · L=${band.lengthMm} mm（K 表源码行约 L${band.lineStart} 起）</dd><dt>支撑 / first_col</dt><dd>mask=${st.mask} │ first_col=${c.firstCol}${c.sideBlocked ? ' │ 本行被封锁' : ''}</dd></dl></div>
    <div class="ins-sec"><h3>源码乘式</h3><pre class="inline-code-block">${esc(c.formula)}</pre>${c.term !== null ? `<p><b>离线单项示意</b>：rate × K × x(${st.x[c.j]}) × scale = <code>${c.term.toFixed(6)}</code>。当前行 ${row.count} 个参与列之和 <code>${row.partial.toFixed(5)}</code>（非最终力矩）。</p>` : '<p>本项不产生 LQR 乘加项。</p>'}</div>
    <div class="ins-sec"><h3>缩放从哪里来</h3><p>${esc(scaleSrc)}</p><p>腿长选档迟滞：L_avg 升过 band_edge[b] + 0.01 m 升档，低于 band_edge[b−1] − 0.01 m 降档（L236–244）。可在顶栏「条件」或输入 L_avg 核对。</p><div class="edit-form"><label>离线输入 L_avg [m]（应用迟滞选档）</label><input type="number" step="0.005" id="lavg-sim-input" value="${st.lAvg}"><button data-action="apply-lavg" style="margin-top:6px">按 ±0.01 m 迟滞选档</button></div></div>
    <div class="ins-sec"><h3>源码证据</h3><div class="action-list"><button data-action="open-lqr-mac-source">L291–300 乘加源码</button><button data-action="open-lqr-write-source">L370–373 写回源码</button><button data-action="open-k-table-source">本档 K 表源码</button></div><pre class="inline-code-block">${(()=>{const rl=band.rowLines[c.i]||{line:band.lineStart,text:''};return `<span class="source-line"><span class="line-no">${rl.line}</span>${esc(rl.text)}</span>`})()}</pre></div>
    <div class="ins-sec"><h3>下游去向与最终负号</h3><p>${esc(c.downstream)}</p><p>LESO 补偿仅在 wheel_block_mask==0、prone_rec_state==PRS_DONE 且观测器 inited 时使 les_gain 非零（L303、L366–369），默认 leso_comp_gain = 0.6（L190）。</p></div>`;
}

/* ---------------- 跨板通道三态字段 ---------------- */
function physicalFragments(c) {
  if (c.id !== '312') return '';
  const names = ['头 s + len + 载荷0–5', '载荷6–13', '载荷14–21', '载荷22–29', '载荷30–35 + CRC 起始', '剩余 CRC + 尾 e'];
  // 42B 包按 8,8,8,8,8,2 精确切片；每片标出包内偏移，逻辑字段 k 位于包内 k+2。
  const ranges = [[0, 7], [8, 15], [16, 23], [24, 31], [32, 39], [40, 41]];
  return `<div class="byte-strip-label">物理封装：42 B 包 → 6 片标准帧（全部 StdId=0x312，无分包索引）</div><div class="fragment-strip">${ranges.map((r, i) => `<div><b>片${i + 1}</b><br>DLC ${r[1] - r[0] + 1}<br>包内 ${r[0]}–${r[1]}</div>`).join('')}</div><p style="font-size:11px;color:var(--ef-ink-2)">${esc(c.packetNote || '')}</p>`;
}
function renderChannelInspector() {
  const c = channelById[lockedChannel];
  if (!c) return detailHeader('选择一条 CAN 通道', '// CAN1') + '<p>从左侧 6 条帧号或画布总线节点选择。</p>';
  selectedField = clamp(selectedField, 0, Math.max(0, c.fields.length - 1));
  const f = c.fields[selectedField], consumers = MapEng.consumersForField(c, selectedField, mode);
  const enabled = c.builds[mode], dirArrow = c.direction === 'up' ? '↑ 底盘 → 云台' : '↓ 云台 → 底盘';
  const pairFrame = c.id === '317' ? channelById['319'] : c.id === '319' ? channelById['317'] : null;
  const tabs = [['proto', '变量原型'], ['wire', '帧封装'], ['sink', '接收析出']];
  const stateRow = (key, title, content) => `<div class="field-row ${channelTab === key ? 'active' : ''}" data-state-row="${key}"><b>${title}</b><small>${esc(content || '待核')}</small></div>`;
  const byteBand = label => `<div class="byte-strip-label">${label}</div><div class="byte-band">${c.fields.map((x, i) => `<button class="byte-seg ${i === selectedField ? 'field-active' : ''}" data-field-index="${i}" style="flex:${x.bytes} 1 0" title="${esc(x.name)}：字节 ${x.byteOffset}–${x.byteOffset + x.bytes - 1}">${esc(x.name.slice(0, 9))}<small>${x.bytes}B</small></button>`).join('')}</div>`;
  return detailHeader(`0x${c.id} · ${c.label}`, '// CAN1 CHANNEL LOCK') +
    `<div style="margin-top:8px"><span class="matrix-tag ${enabled ? '' : 'yellow'}">${enabled ? '当前构建启用' : '当前构建未启用'}</span> <span class="matrix-tag">${esc(dirArrow)}</span> <span class="matrix-tag">逻辑 ${c.logicalBytes} B</span></div>` +
    (!enabled ? `<div class="flag-note"><b>当前构建未启用此通道</b><br>${esc(c.unavailableNote || (mode === 'formal' ? '该台架通道只在 bench-gimbal 编译启用；正式鼠标 Yaw 使用 0x312 复用字段，不把两者自动等价。' : '当前构建说明见条件表。'))}<br>镜头、锁定和方位保持不变。<button data-action="switch-bench" style="margin-top:6px">切换到云台调试</button></div>` : '') +
    `<div class="ins-sec"><h3>发送 → 帧 → 接收 → 使用者</h3><div class="tx-rx-chain"><div class="chain-box chain-tx"><small>TX 发送函数</small><b>${esc(c.tx.symbol)}</b></div><div class="chain-arrow">${c.direction === 'up' ? '↑' : '↓'}</div><div class="chain-box" style="grid-column:3/4"><small>CAN1 物理帧</small><b>0x${c.id}</b></div><div class="chain-box chain-rx"><small>RX 接收 / 解析</small><b>${esc(c.rx.symbol)}</b></div></div><p style="font-size:11px">${esc(c.consumersSummary)}</p><div class="action-list"><button data-action="channel-source" data-end="tx">TX 源码</button><button data-action="channel-source" data-end="rx">RX 源码</button></div></div>` +
    `<div class="action-list"><button class="go-btn" data-action="travel-forward">${c.direction === 'up' ? '沿信号向上（TX→RX）' : '沿信号前进（TX→RX）'}</button><button data-action="travel-reverse">逆信号回溯（RX→TX）</button>${travelSession ? '<button data-action="return-travel">返回原视角</button>' : ''}</div>` +
    (pairFrame ? `<div class="ins-sec"><h3>关联帧配对 0x${pairFrame.id}</h3><div class="action-list"><button data-action="pair-align" class="${pairAlign ? 'go-btn' : ''}">${pairAlign ? '收起配对对齐' : '字段配对对齐（0x317 / 0x319）'}</button><button data-action="pair-mismatch">失配条件示意</button></div>${pairAlign ? renderPairTable(c, pairFrame) : ''}${simulation === 'pair-mismatch' ? renderMismatchLab() : ''}</div>` : simulation ? `<div class="ins-sec">${renderMismatchLab()}</div>` : '') +
    `<div class="ins-sec"><h3>三态字段对照 · 字节与变量同步</h3><div class="seg-tabs">${tabs.map(([id, label]) => `<button data-channel-tab="${id}" class="${channelTab === id ? 'active' : ''}">${label}</button>`).join('')}</div><div class="byte-ruler"><span>byte 0</span><span>${c.logicalBytes} B（比例按核准字节数）</span></div>${byteBand('TX 封装 / 帧内字节带')}${byteBand('RX 析出 / 对应字段带')}${physicalFragments(c)}` +
      `<div style="margin-top:8px">${stateRow('proto', '变量原型', f.proto)}${stateRow('wire', '帧封装', f.wire)}${stateRow('sink', '接收析出', f.sink)}</div>` +
      `<div class="kv"><dt>字段单位</dt><dd>${esc(f.unit || '无量纲 / uint16')}</dd><dt>字段条件</dt><dd>${esc(f.note || '见条件列表')}</dd><dt>本构建消费者</dt><dd>${consumers.length ? consumers.map(id => esc(N[id]?.label || id)).join(' │ ') : '无控制消费者（未连接虚假消费支路）'}</dd></div>` +
      `<div class="action-list">${consumers.map(id => `<button data-channel-consumer="${id}">定位消费者 ${esc(N[id]?.label || id)}</button>`).join('')}<button data-action="trace-from-rx">由接收端回溯</button></div>` +
      `<h3>字段列表（${c.fields.length}，悬停同步亮两端字节）</h3>${c.fields.map((x, i) => `<button class="field-row ${i === selectedField ? 'active' : ''}" data-select-field="${i}"><b>${esc(x.name)}</b> · ${x.bytes}B @${x.byteOffset}<small>${esc(x.wire)}</small></button>`).join('')}</div>` +
    `<div class="ins-sec"><h3>模式差异（正式 vs 台架）</h3>${(c.compare || []).map(x => `<dl class="kv"><dt>${esc(x.item)}</dt><dd>正式：${esc(x.formal)}<br>台架：${esc(x.bench)}</dd></dl>`).join('')}</div>` +
    `<div class="ins-sec"><h3>条件与回退</h3>${(c.conditions || []).map((x, i) => `<div class="field-row" data-channel-cond="${i}" role="button" tabindex="0"><b>${esc(x.short || x.title)}</b><small>${esc(x.when)}</small></div>`).join('')}</div>` +
    `<div class="ins-sec"><h3>消费者与周期证据源码</h3><div class="action-list">${(c.tx.extraRefs || []).map((r, i) => `<button data-action="channel-extra-ref" data-end="tx" data-ref-i="${i}">${esc(r.roleLabel || r.symbol)}</button>`).join('')}${(c.rx.consumerRefs || []).map((r, i) => `<button data-action="channel-extra-ref" data-end="rx" data-ref-i="${i}">${esc(r.roleLabel || r.symbol)}</button>`).join('')}</div><div class="action-list">${Object.keys(c.builds).map(b => `<button data-action="enter-frame-scene">${esc(c.owner ? (N[c.owner]?.label || c.owner) : '帧子图')}</button>`).slice(0, 1)}</div></div>`;
}
function renderPairTable(a, b) {
  const keys = [...new Set([...a.fields.map(f => f.pairKey || f.name), ...b.fields.map(f => f.pairKey || f.name)])];
  const selObj = a.fields[selectedField] || b.fields[selectedField], selKey = selObj ? (selObj.pairKey || selObj.name) : null;
  return `<table class="pair-table"><thead><tr><th>语义对齐键</th><th>0x317 字节</th><th>0x319 字节</th></tr></thead><tbody>${keys.map(k => {
    const fa = a.fields.find(f => (f.pairKey || f.name) === k), fb = b.fields.find(f => (f.pairKey || f.name) === k);
    const active = k === selKey;
    return `<tr class="${active ? 'active' : ''}"><td>${esc(k)}</td><td>${fa ? `@${fa.byteOffset}–${fa.byteOffset + fa.bytes - 1} (${fa.bytes}B)` : '—'}</td><td>${fb ? `@${fb.byteOffset}–${fb.byteOffset + fb.bytes - 1} (${fb.bytes}B)` : '—（心跳期不重发）'}</td></tr>`;
  }).join('')}</tbody></table><p style="font-size:11px">seq 按同一语义序号对齐：0x317 在字节 4–5，0x319 在字节 0–1；序号是发送端从刚发出的 0x317 拷贝，不表示两帧字节偏移相同。</p>`;
}
function renderMismatchLab() {
  return `<div class="flag-note"><b>条件示意 · 非设备刚刚失配</b><br>演示 seq 不等 / 0x319 ≥80 ms / ff_valid=0：仅前馈支路切到本地估算，0x317 角度路径实线保留，绝不因此整机撤力。</div><div class="signal-lab"><i></i><span>0x317 角度路径：实线保留 → Yaw 继续闭环</span></div><div class="signal-lab"><i class="dash"></i><span>0x319 前馈路径：虚线 → 本地 YawRateFFUpdate / 本地加速度估算接管</span></div><p style="font-size:11px">真正撤 Yaw 力需 VisionBenchEnabled 与 MouseYawLinkActive 同时失效（或 0x315 20 ms 离线）；0x315 20 ms 离线撤的是 Yaw，不是 LQR 轮腿环。</p><button data-action="sim-clear">结束条件示意</button>`;
}
function selectChannel(id, openPanel = true) {
  if (!channelById[id]) return;
  const changed = lockedChannel !== id;
  lockedChannel = id;
  if (changed) { selectedField = 0; pairAlign = false; simulation = null; channelEnd = 'tx'; }
  inspectorSubject = { type: 'channel', id }; inspectorTab = 'overview';
  renderTree(); renderWorld(); markSelectionDOM(); updateModeUI(); applyChannelHighlights();
  if (scene === 'root' && N[channelById[id].owner]) pulseFromNode(N[channelById[id].owner].id, { maxDepth: 1 });
  if (openPanel) openInspectorForSubject();
  else if (!$('detail').hidden) renderInspector();
  if (changed && !isReduced()) document.querySelectorAll('#detail .byte-seg').forEach((seg, i) => waapi(seg, [{ opacity: .2, transform: 'translateY(4px)' }, { opacity: 1, transform: 'none' }], 180, 'cubic-bezier(.16,1,.3,1)', Math.min(i, 10) * 22, false, 'backwards'));
}
function applyChannelHighlights(fieldIdx = selectedField, preview = false) {
  fieldHighlightClear();
  document.querySelectorAll(`[data-field-index="${fieldIdx}"]`).forEach(el => el.classList.add(preview ? 'field-preview' : 'field-active'));
  if (!lockedChannel) return;
  const c = channelById[lockedChannel], cons = MapEng.consumersForField(c, fieldIdx, mode);
  for (const id of cons) {
    const n = N[id]; if (!n) continue;
    document.querySelectorAll(`#world [data-id="${CSS.escape(id)}"],#world [data-board-child="${CSS.escape(id)}"]`).forEach(el => el.classList.add('field-consumer-hit'));
  }
}

/* ---------------- 跨板镜头与双向追踪 ---------------- */
function camCenterOn(wx, wy, z) { return { x: W() / 2 - wx * z, y: H() / 2 - wy * z, z }; }
function interpKeys(keys, p) {
  if (keys.length === 1) return keys[0];
  const lens = []; let sum = 0;
  for (let i = 0; i < keys.length - 1; i++) { const l = Math.hypot(keys[i + 1].x - keys[i].x, keys[i + 1].y - keys[i].y) + Math.abs(keys[i + 1].z - keys[i].z) * 300; lens.push(l); sum += l; }
  let target = p * (sum || 1);
  for (let i = 0; i < lens.length; i++) {
    if (target <= lens[i] || i === lens.length - 1) { const t = lens[i] ? clamp(target / lens[i], 0, 1) : 1; return { x: keys[i].x + (keys[i + 1].x - keys[i].x) * t, y: keys[i].y + (keys[i + 1].y - keys[i].y) * t, z: keys[i].z + (keys[i + 1].z - keys[i].z) * t }; }
    target -= lens[i];
  }
  return keys[keys.length - 1];
}
function renderTravelBanner(text) {
  const el = $('travel-banner'); el.hidden = false;
  el.innerHTML = `<b>锁定 0x${lockedChannel}</b><span>${esc(text || '跨板镜头运行中，可随时拖动或滚轮接管')}</span><br><button data-action="return-travel">返回原视角</button>${travelSession?.stack?.length ? '<button data-action="travel-pop">返回上一端</button>' : ''}`;
}
function interruptTravelByUser() {
  if (!travelSession?.running) return;
  travelSession.running = false; travelSession.phase = 'interrupted'; cancelCameraMotion();
  renderTravelBanner('动画已被手动操作接管：镜头保持当前位置，0x' + lockedChannel + ' 仍锁定');
}
function travelChannel(kind = 'forward') {
  const c = channelById[lockedChannel]; if (!c) { toast('请先选择一条 CAN 帧'); return false; }
  cancelCameraMotion();
  if (!c.builds[mode]) { toast(`0x${c.id} 在当前构建未启用：保留镜头与锁定，未跳转到其他帧`, 4200); updateModeUI(); return false; }
  const forward = kind === 'forward';
  const txSideBoard = forward ? c.fromBoard : c.toBoard, rxSideBoard = forward ? c.toBoard : c.fromBoard;
  if (!travelSession) travelSession = { origin: { scene, cam: { ...cam }, selected: [...selected] }, stack: [], channelId: c.id, running: false };
  travelSession.stack.push({ scene, cam: { ...cam }, selected: [...selected] });
  travelSession.running = true; travelSession.channelId = c.id;
  const cons = forward ? MapEng.consumersForField(c, selectedField, mode) : (c.txModules || []);
  let destScene, targetIds = [], destNodeId = null, note = '';
  if (forward) {
    if (cons.length === 1 && N[cons[0]]) { destNodeId = cons[0]; destScene = N[destNodeId].sceneId; targetIds = [destNodeId]; }
    else if (cons.length > 1) {
      const valid = cons.filter(id => N[id]); targetIds = valid; destNodeId = valid[0]; destScene = destNodeId ? N[destNodeId].sceneId : (rxSideBoard > 0 ? 'd_upper' : 'd_lower');
      note = `存在 ${valid.length} 个真实消费者，镜头停在分叉处由你选择`;
    } else {
      destScene = rxSideBoard > 0 ? 'd_upper' : 'd_lower'; note = mode === 'bench' && c.id === '312' ? '0x312 在台架仅解包刷新快照：停于接收侧说明，无执行消费者' : '所选字段在接收端无控制消费者（或仅观测），不虚构消费支路';
    }
  } else {
    const srcMods = (c.txModules || []).filter(id => N[id]); destScene = srcMods[0] ? N[srcMods[0]].sceneId : (txSideBoard > 0 ? 'd_upper' : 'd_lower');
    targetIds = srcMods.slice(0, 1); destNodeId = targetIds[0] || null; note = '回到真实发送模块，信号箭头仍按发送方向';
  }
  if (!S[destScene]) { destScene = rxSideBoard > 0 ? 'd_upper' : 'd_lower'; targetIds = []; destNodeId = null; }

  // 阶段 1：回到根层沿选中通道车道穿过 CAN1 零截面。
  const prevRootScene = scene;
  if (scene !== 'root') { cameras[scene] = { ...cam }; scene = 'root'; cam = cameras.root ? { ...cameras.root } : computeInitialCamera('root'); renderWorld(); renderTree(); renderBreadcrumbs(); }
  const busPos = layoutState.pos[c.owner] || { x: 0, y: 0, w: 180, h: 64 };
  const laneX = busPos.x + busPos.w / 2, zeroCam = camCenterOn(laneX, 0, 1.06);
  const txWorldY = txSideBoard > 0 ? -150 : 95;
  const keys = [camCenterOn((W() / 2 - cam.x) / cam.z, (H() / 2 - cam.y) / cam.z, cam.z), camCenterOn(laneX, txWorldY * .55, .98), zeroCam];
  if (Math.hypot(keys[0].x - keys[1].x, keys[0].y - keys[1].y) < 30) keys.shift();
  renderTravelBanner(`发送支路汇束 → 穿过 CAN1 零截面（0x${c.id}）`);
  if (N[c.owner]) pulseFromNode(c.owner, { maxDepth: 1 });
  selected = new Set(targetIds); traceState = null;

  const finishLanding = () => {
    if (scene !== destScene) { scene = destScene; selected = new Set(targetIds); renderWorld(); renderTree(); renderBreadcrumbs(); applyCamera(false); }
    const r = destNodeId ? displayRect(destNodeId) : boundsForNodes([]);
    const wx = r.x + r.w / 2, wy = r.y + r.h / 2;
    const z = clamp(Math.max(cameras[destScene]?.z || .95, .88), .6, 1.35);
    const upward = rxSideBoard > txSideBoard; // 目标在上方 → 镜头向上行进
    const entry = { x: W() / 2 - wx * z, y: H() * (upward ? .18 : .82) - wy * z, z };
    const end = camCenterOn(wx, wy, z);
    cam = entry; applyCamera(false);
    runTimeline(260, p => { cam = { x: entry.x + (end.x - entry.x) * p, y: entry.y + (end.y - entry.y) * p, z }; applyCamera(false); }, () => {
      if (!travelSession) return;
      travelSession.running = false; travelSession.phase = 'done'; channelEnd = forward ? 'rx' : 'tx';
      selected = new Set(targetIds); markSelectionDOM(); flashNodes(targetIds); if (destNodeId) pulseFromNode(destNodeId, { maxDepth: 1 });
      renderTravelBanner(note || (destNodeId ? `抵达 ${N[destNodeId]?.label || destNodeId}，保留来源标签与返回入口` : '停在接收板边界，未虚构单一消费者'));
      inspectorSubject = { type: 'channel', id: c.id }; openInspectorForSubject(); applyChannelHighlights();
      saveNow();
    });
  };
  runTimeline(430, p => { cam = interpKeys(keys, p); applyCamera(false); }, finishLanding);
  void prevRootScene;
  return true;
}
function returnFromTravel() {
  const s = travelSession; if (!s) { backOneLevel(); return; }
  const target = s.stack.length ? s.stack.pop() : s.origin;
  cancelMotion(); travelSession = null; $('travel-banner').hidden = true;
  scene = target.scene; selected = new Set(target.selected || []); cam = { ...target.cam };
  renderAll(); applyCamera(false); saveNow();
  if (lockedChannel) { inspectorSubject = { type: 'channel', id: lockedChannel }; openInspectorForSubject(); }
}
function traceFromRx() {
  const c = channelById[lockedChannel]; if (!c) return;
  // 从真实接收函数所属节点反查，切到含接收侧的板内视图并保持锁定。
  const dest = MapEng.consumersForField(c, selectedField, mode)[0] || c.rxModules?.[0];
  if (dest && N[dest]) { locateNodeOnCanvas(dest, true); traceFromPort(portList(dest).find(p => p.direction === 'input')?.id || Object.keys(P).find(k => P[k].nodeId === dest), 'up'); }
  else toast('接收端映射位于函数源码层，使用“RX 源码”核对');
}

/* ---------------- 语义编辑操作 ---------------- */
function selectedTargetNodeId() { return focusNode && selected.has(focusNode) ? focusNode : [...selected][0] || focusNode; }
function doNewNode() {
  if (!editMode) toggleEditMode(true);
  const before = makeSnap(true), p = toWorld($('stage').getBoundingClientRect().left + W() / 2, $('stage').getBoundingClientRect().top + H() / 2);
  const peers = vals(N).filter(x => x.sceneId === scene);
  const n = MapModel.createNode(model, scene, { label: '新建功能块 ' + (peers.length + 1) });
  ensureSceneLayout(scene);
  const maxX = peers.length ? Math.max(...peers.map(x => layoutState.pos[x.id].x + layoutState.pos[x.id].w)) : p.x - 150;
  const minY = peers.length ? Math.min(...peers.map(x => layoutState.pos[x.id].y)) : p.y - 90;
  layoutState.pos[n.id] = { x: Math.round(maxX + (peers.length ? 60 : 0)), y: Math.round(minY), w: 300, h: 230 };
  commitSemantic(before, '新建节点'); selected = new Set([n.id]); focusNode = n.id; selectNodePreview(n.id);
}
function doNewSubgraph() {
  const id = selectedTargetNodeId(); if (!id || !N[id]) { toast('请先单击选择一个节点，再创建子图'); return; }
  const n = N[id];
  if (n.detailSceneId) { visitScene(n.detailSceneId, { originNodeId: id }); return; }
  if (!editMode) toggleEditMode(true);
  const before = makeSnap(true);
  try { const sid = MapModel.createSubgraph(model, id); semanticModified = true; commitSemantic(before, '创建语义子图'); visitScene(sid, { originNodeId: id, noAnim: true }); toast('已创建并进入子图：' + sid); }
  catch (err) { toast('创建子图失败：' + err.message); }
}
function doDuplicate() {
  const ids = [...selected].filter(id => N[id]);
  if (!ids.length) { toast('请先选择要复制的节点'); return; }
  const before = makeSnap(true), mapN = new Map(), mapP = new Map();
  const cloneSceneRec = (srcSid, parentMap) => {
    const dstSid = MapModel.createNode ? uniqueLocalId('sc_' + srcSid, S) : 'sc_' + Date.now();
    S[dstSid] = { ...structuredClone(S[srcSid]), id: dstSid, ownerNodeId: parentMap[N[S[srcSid].ownerNodeId].id] || parentMap.ownerId, label: (S[srcSid].label || '') + ' 副本', userCreated: true };
    const kids = vals(N).filter(n => n.sceneId === srcSid);
    for (const k of kids) cloneNodeRec(k, dstSid, true);
    return dstSid;
  };
  const clonedInternalEdges = [];
  const cloneNodeRec = (src, dstSceneId, internal) => {
    const id = uniqueLocalId('copy_' + src.id, N), n = structuredClone(src); n.id = id; n.sceneId = dstSceneId; n.label = internal ? src.label : src.label + '（副本）'; n.detailSceneId = null;
    N[id] = n; mapN.set(src.id, id);
    for (const p of portList(src.id)) {
      const pid = uniqueLocalId('p_' + id + '_', P), np = { ...structuredClone(p), id: pid, nodeId: id }; delete np.parentPortId;
      P[pid] = np; mapP.set(p.id, pid);
    }
    if (src.detailSceneId && S[src.detailSceneId]) {
      const parentMap = { ownerId: id };
      for (const [oldNodeId, newNodeId] of mapN) parentMap[oldNodeId] = newNodeId;
      // 先记录占位避免循环，再递归填充子节点映射
      const dstSid = uniqueLocalId('sc_' + src.detailSceneId, S);
      S[dstSid] = { ...structuredClone(S[src.detailSceneId]), id: dstSid, ownerNodeId: id, label: (src.label || '') + ' 副本', userCreated: true };
      n.detailSceneId = dstSid;
      const kids = vals(N).filter(x => x.sceneId === src.detailSceneId);
      for (const k of kids) cloneNodeRec(k, dstSid, true);
      // 子图内部连线映射（若两端均已被复制）
      for (const e of vals(E).filter(e => kids.some(k => P[e.sourcePortId]?.nodeId === k.id || k.id === P[e.sourcePortId]?.nodeId) && P[e.targetPortId]?.nodeId && kids.some(k => k.id === P[e.targetPortId].nodeId))) {
        if (mapP.has(e.sourcePortId) && mapP.has(e.targetPortId)) { const eid = uniqueLocalId('ce_', E); E[eid] = { ...structuredClone(e), id: eid, sourcePortId: mapP.get(e.sourcePortId), targetPortId: mapP.get(e.targetPortId) }; clonedInternalEdges.push(eid); }
      }
      void cloneSceneRec;
    }
  };
  for (const id of ids) cloneNodeRec(N[id], scene, false);
  // 当前层选中集合内部的连接随副本走；外部连接不复制。
  for (const e of vals(E).filter(e => ids.includes(P[e.sourcePortId]?.nodeId) && ids.includes(P[e.targetPortId]?.nodeId))) {
    const eid = uniqueLocalId('e_copy_', E); E[eid] = { ...structuredClone(e), id: eid, sourcePortId: mapP.get(e.sourcePortId), targetPortId: mapP.get(e.targetPortId) };
  }
  for (const id of ids) { const nid = mapN.get(id); if (layoutState.pos[id]) layoutState.pos[nid] = { ...layoutState.pos[id], x: layoutState.pos[id].x + 44, y: layoutState.pos[id].y + 44 }; }
  ensureAllLayouts();
  try { MapModel.validateModel(model); semanticModified = true; commitSemantic(before, '复制节点与子图'); selected = new Set([...mapN.values()].filter(id => N[id].sceneId === scene)); markSelectionDOM(); toast('已复制 ' + ids.length + ' 个节点（外部连接未复制）'); }
  catch (err) { toast('复制失败：' + err.message); }
}
function uniqueLocalId(base, obj) { let s = String(base).replace(/[^\w-]+/g, '_'), i = 1, out = s; while (obj[out]) out = s + '_' + (++i); return out; }

function doDeletePrompt(ids) {
  ids = (ids || [...selected]).filter(id => N[id]); if (!ids.length) { toast('请先选择要删除的节点'); return; }
  // 预估影响而不修改当前模型。
  const affectedEdges = new Set(), portIds = new Set(ids.flatMap(id => portList(id).map(p => p.id)));
  for (const e of vals(E)) if (portIds.has(e.sourcePortId) || portIds.has(e.targetPortId)) affectedEdges.add(e.id);
  const childScenes = ids.map(id => N[id].detailSceneId).filter(Boolean);
  openModal('删除前确认影响', `<div class="flag-note danger"><b>不可忽略的关联</b>：删除可撤销，但会原子移除所选节点、关联连线及下级语义子图，并解除其他端口对它的 parentPortId 引用。</div><dl class="kv"><dt>节点数</dt><dd>${ids.length}</dd><dt>直接受影响连线</dt><dd>${affectedEdges.size}</dd><dt>下级子图</dt><dd>${childScenes.map(s => esc(S[s]?.label || s)).join('、') || '无'}</dd><dt>布局编辑</dt><dd>对应坐标、折点与分组引用一并清理</dd></dl><button class="danger-btn" data-action="confirm-delete" data-ids="${esc(ids.join(','))}" style="padding:9px 16px">确认删除（可 Ctrl Z 撤销）</button><button data-action="close-modal" style="margin-left:8px">取消</button>`, '// DELETE IMPACT');
}
function executeDelete(ids) {
  const before = makeSnap(true);
  try {
    const res = MapModel.deleteNodesCascade(model, ids);
    for (const id of res.nodes) { delete layoutState.pos[id]; delete layoutState.locked[id]; selected.delete(id); }
    for (const eid of Object.keys(layoutState.routes)) if (!E[eid]) delete layoutState.routes[eid];
    layoutState.groups = layoutState.groups.map(g => ({ ...g, nodeIds: g.nodeIds.filter(id => N[id]) })).filter(g => g.nodeIds.length);
    semanticModified = true; commitSemantic(before, '删除节点'); closeModal();
    if (!S[scene]) visitScene('root', { noAnim: true });
    toast(`已删除 ${res.nodes.length} 个节点、${res.scenes.length} 个子图、${res.edges} 条连线（可撤销）`);
  } catch (err) { toast('删除失败：' + err.message); }
}
function doSaveNode(id) {
  const n = N[id]; if (!n) return; const before = makeSnap(true);
  n.label = $('edit-node-label').value.trim() || n.label; n.kind = $('edit-node-kind').value; n.description = $('edit-node-desc').value;
  n.metadata = n.metadata || {}; n.metadata.unit = $('edit-node-unit').value.trim(); n.metadata.frame = $('edit-node-frame').value.trim();
  const sp = $('edit-node-srcpath').value.trim(), ln = Number($('edit-node-srcline').value);
  if (sp && ln > 0) { const ref = { path: sp, line: ln, endLine: Number($('edit-node-srcline2').value) || ln, symbol: n.sourceRefs?.[0]?.symbol || 'user_ref', revision: String(baseGraph.revision) }; n.sourceRefs = [ref, ...(n.sourceRefs || []).slice(1)]; toast('源码引用已记录；构建外新路径需重新构建后才能内嵌代码'); }
  commitSemantic(before, '修改节点属性'); selectNodePreview(id); toast('节点属性已保存到本地工程');
}
function doAddPort(id) { const label = $('new-port-label').value.trim() || '新端口', dir = $('new-port-dir').value, before = makeSnap(true); try { MapModel.addPortToNode(model, id, dir, label); commitSemantic(before, '新增端口'); selectNodePreview(id); inspectorTab = 'ports'; renderInspector(); renderWorld(); } catch (e) { toast(e.message); } }
let pendingPortDelete = null;
function doDeletePort(pid) { const imp = MapModel.portImpact(model, pid); pendingPortDelete = pid; openModal('删除端口影响', `<p>删除端口将原子移除 <b>${imp.edges.length}</b> 条相连线路，并解除 <b>${imp.mapped.length}</b> 个映射端口的 parentPortId。可 Ctrl Z 撤销。</p><button class="danger-btn" data-action="confirm-delete-port">确认删除端口</button><button data-action="close-modal" style="margin-left:8px">取消</button>`, '// PORT IMPACT'); }
function doGroup(ungroup = false) {
  const ids = [...selected].filter(id => N[id]);
  const before = makeSnap(false);
  layoutState.groups = layoutState.groups.filter(g => !g.nodeIds.some(id => ids.includes(id)));
  if (!ungroup && ids.length >= 2) layoutState.groups.push({ id: 'grp_' + Date.now().toString(36), name: '分组 ' + (layoutState.groups.length + 1), nodeIds: ids, color: 'plain', collapsed: false });
  commitLayout(before, ungroup ? '解组' : '编组'); renderWorld();
}
function toggleEditMode(force) {
  editMode = typeof force === 'boolean' ? force : !editMode;
  document.body.classList.toggle('edit-mode', editMode); $('edit-toggle').classList.toggle('active', editMode); $('edit-toggle').textContent = editMode ? '编辑模式' : '浏览模式'; $('edit-toggle').setAttribute('aria-pressed', String(editMode));
  renderWorld(); if (inspectorSubject) renderInspector(); toast(editMode ? '已进入编辑模式：可改说明、增删端口、拖端口接线、多折点与递归子图' : '已回到浏览模式');
}

/* ---------------- 导入、迁移与导出 ---------------- */
function toDict(v) { const o = {}; if (Array.isArray(v)) for (const x of v) o[x.id] = structuredClone(x); else for (const [k, x] of Object.entries(v || {})) o[x.id || k] = structuredClone({ ...x, id: x.id || k }); return o; }
function downloadJson(obj, filename) {
  const blob = new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json;charset=utf-8' }), url = URL.createObjectURL(blob), a = document.createElement('a');
  a.href = url; a.download = filename; document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 1500);
}
function exportPackage() {
  const pkg = { format: 'wheelleg-engineering-package', version: 2, projectId: baseGraph.projectId, exportedAt: new Date().toISOString(), baseRevision: baseGraph.revision, graphRevision: baseGraph.revision, sourceCommit: buildInfo.gitHeadShort, model: { nodes: model.N, ports: model.P, edges: model.E, scenes: model.S, groups: model.G }, layout: layoutState, cameras, scene, mode, bookmarks, migrations: { sourceSchemaVersion: baseGraph.schemaVersion, derivedViews: ['d_upper', 'd_lower', 'docs', 'feedback', 'multiply', 'mac'], macDetailScene: S.mac ? 'mac' : null }, extensions: { lqrMatrixSemantics: true, interactiveChannels: 6 } };
  downloadJson(pkg, `wheelleg-dual-board-full-r${baseGraph.revision}.json`); dirtySinceExport = false; saveNow(); toast('已导出完整工程包（模型 + 布局 + 折点 + 相机 + 迁移记录）');
}
function exportStandardGraph() {
  const std = MapModel.toStandardGraph(baseGraph, model, layoutState, cameras)
  downloadJson(std.graph, `wheelleg-standard-graph-r${baseGraph.revision}.json`)
  openModal('标准图已导出 · 官方 v2 Schema 格式', `<p>导出的 JSON 严格遵循 v2 Schema：折点写入 <code>view.edges.waypoints</code>，各层镜头写入 <code>view.scenes</code>，分组折叠写入 <code>view.groups</code>，节点自定义扩展保留在 <code>metadata</code>。</p><p>仅运行期状态（当前追踪集合、悬停字节、测试鼠标轨迹、localStorage 缓存键）不写入标准图；若需完整恢复本地编辑会话，请使用「导出工程包」。</p><pre class="inline-code-block">${esc(JSON.stringify(std.report, null, 2))}</pre>`, '// EXPORT REPORT')
}
function normalizeModelFromGraphModel(m) {
  const norm = { N: toDict(m.nodes || m.N), P: toDict(m.ports || m.P), E: toDict(m.edges || m.E), S: toDict(m.scenes || m.S), G: toDict(m.groups || m.G || {}) };
  if (!norm.S.d_upper && norm.N.drive && norm.N.input) {
    const g = structuredClone(baseGraph); g.model = { nodes: norm.N, ports: norm.P, edges: norm.E, scenes: norm.S, groups: norm.G };
    return MapModel.build(g);
  }
  MapModel.validateModel(norm); return norm;
}
function analyzeImport(v) {
  if (!v || typeof v !== 'object') throw new Error('文件不是 JSON 对象');
  let nextModel = null, nextLayout = structuredClone(layoutState), nextCameras = structuredClone(cameras), kind = '', warnings = [], modeChoice = 'package';
  if (v.format === 'wheelleg-engineering-package') {
    kind = '完整工程包'; nextModel = normalizeModelFromGraphModel(v.model || v.graph?.model || v.graph?.model);
    nextLayout = sanitizeLayout(v.layout || {});
    if (v.cameras) for (const [sid, c] of Object.entries(v.cameras)) if (nextModel.S[sid] && Number.isFinite(c.x) && c.z > .02) nextCameras[sid] = { x: c.x, y: c.y, z: c.z };
    if (v.baseRevision !== baseGraph.revision) warnings.push(`包基于 revision ${v.baseRevision}，当前原图 revision ${baseGraph.revision}：按稳定 ID 合并，请核对新增/缺失对象。`);
  } else if (v.edits || (v.pos && v.routes)) {
    kind = '旧版 depth 布局包'; const ed = v.edits || v;
    nextLayout = sanitizeLayout({ pos: ed.pos || {}, routes: ed.routes || {}, groups: ed.groups || [], views: ed.views || {} });
    nextCameras = {}; for (const [sid, c] of Object.entries(ed.views || {})) if (S[sid] && Number.isFinite(c.x) && c.z >= .05 && c.z <= 3) nextCameras[sid] = { x: c.x, y: c.y, z: c.z };
    warnings.push('仅迁移原 depth 布局与视口；不支持的原图对象已放入孤儿布局记录，不污染当前工程。');
  } else if (v.model && (v.schemaVersion || v.nodes || v.model.nodes)) {
    kind = '标准图 v2 JSON'; nextModel = normalizeModelFromGraphModel(v.model);
    nextLayout = { pos: {}, routes: {}, groups: [], locked: {}, appearance: {}, routeLocked: {}, orphans: {} };
    for (const [id, vn] of Object.entries(v.view?.nodes || {})) if (nextModel.N[id] && vn?.position && Number.isFinite(vn.position.x)) nextLayout.pos[id] = { x: vn.position.x, y: vn.position.y, w: vn.width || 300, h: 220 };
    nextLayout = sanitizeLayout(nextLayout);
    const stdRoutes = {};
    for (const [id, ev] of Object.entries(v.view?.edges || {})) if (Array.isArray(ev?.waypoints) && ev.waypoints.length) stdRoutes[id] = ev.waypoints.map(p => ({ x: p.x, y: p.y }));
    nextLayout.routes = { ...stdRoutes, ...nextLayout.routes };
    if (v.view?.routes) Object.assign(nextLayout.routes, v.view.routes);
    nextLayout = sanitizeLayout(nextLayout);
    if (v.projectId && v.projectId !== baseGraph.projectId) warnings.push('导入图的 projectId 与本项目不同：作为本地独立副本导入，不覆盖外部编辑器项目。');
    if (v.revision !== baseGraph.revision) warnings.push(`图 revision=${v.revision}，当前基线=${baseGraph.revision}；请确认后应用。`);
  } else throw new Error('无法识别的包格式（支持标准图 v2、完整工程包、旧 depth 布局包）');
  if (!nextModel) nextModel = model;
  MapModel.validateModel(nextModel);
  nextLayout = sanitizeLayout(nextLayout);
  let common = 0, conflicts = 0, added = 0;
  const nextIds = new Set(Object.keys(nextModel.N));
  for (const id of Object.keys(nextModel.N)) {
    if (!N[id]) added++;
    else { common++; const a = nextLayout.pos[id], b = layoutState.pos[id]; if (a && b && Math.hypot(a.x - b.x, a.y - b.y) > 1) conflicts++; }
  }
  for (const id of Object.keys(N)) if (!nextIds.has(id) && !id.startsWith('bind_')) warnings.push(`当前节点 ${id} 在新包中不存在（若选“仅继承位置”则当前语义保留）。`);
  return { kind, nextModel, nextLayout, nextCameras, warnings: warnings.slice(0, 12), stats: { nodes: nextIds.size, added, common, conflicts, orphans: Object.keys(nextLayout.orphans).length } };
}
function handleImportFile(file) {
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const v = JSON.parse(String(reader.result)); pendingImport = analyzeImport(v);
      const s = pendingImport.stats;
      openModal('导入预览 · 未写入当前工程', `<p><b>识别类型</b>：${esc(pendingImport.kind)}</p><dl class="kv"><dt>包内节点</dt><dd>${s.nodes}</dd><dt>共有节点</dt><dd>${s.common}</dd><dt>新增节点</dt><dd>${s.added}</dd><dt>坐标冲突</dt><dd>${s.conflicts} 处</dd><dt>孤儿位置</dt><dd>${s.orphans} 项（保留记录）</dd></dl>${pendingImport.warnings.length ? `<div class="flag-note">${pendingImport.warnings.map(w => `<div>${esc(w)}</div>`).join('')}</div>` : '<p>未发现 revision 或位置冲突。</p>'}<div class="ins-sec"><label><input type="radio" name="import-apply" value="package" checked> 使用包内语义与布局（冲突位置以包内为准，可撤销）</label><br><label><input type="radio" name="import-apply" value="positions"> 仅继承共有对象的位置，保留当前语义与其他布局</label></div><button class="go-btn" data-action="confirm-import">确认导入</button><button data-action="close-modal" style="margin-left:8px">取消</button>`, '// IMPORT PREVIEW');
    } catch (err) { pendingImport = null; openModal('导入失败 · 当前工程未改变', `<div class="flag-note">非法或损坏的包已整笔拒绝，未修改任何节点、端口、折点或镜头。</div><pre class="inline-code-block">${esc(err.message)}</pre>`, '// IMPORT REJECTED'); }
  };
  reader.readAsText(file, 'utf-8');
}
function applyPendingImport() {
  if (!pendingImport) return;
  const choice = document.querySelector('input[name="import-apply"]:checked')?.value || 'package', p = pendingImport, before = makeSnap(true);
  try {
    if (choice === 'package') {
      const m = structuredClone(p.nextModel); rebindModel(m); layoutState = sanitizeLayout(p.nextLayout); cameras = structuredClone(p.nextCameras); semanticModified = true;
      // 补齐包内未提供坐标的节点默认位置。
      ensureAllLayouts();
    } else {
      const merged = structuredClone(layoutState);
      for (const [id, pos] of Object.entries(p.nextLayout.pos)) if (N[id]) merged.pos[id] = pos;
      layoutState = merged;
    }
    commitSemantic(before, '导入工程包'); closeModal(); scene = S[scene] ? scene : 'root'; cam = cameras[scene] || computeInitialCamera(scene); renderAll(); applyCamera(false); toast('导入完成；可用 Ctrl Z 回退到导入前');
  } catch (err) { toast('导入应用失败，当前工程保持不变：' + err.message, 4500); }
}

/* ---------------- 统一动作分发 ---------------- */
function handleAction(action, el) {
  const id = focusNode || [...selected][0];
  if (action === 'close-inspector') { inspectorSubject = null; inspectorOpen(false); markSelectionDOM(); }
  else if (action === 'toggle-pin') { inspectorPinned = !inspectorPinned; renderInspector(); }
  else if (action === 'close-modal') { closeModal(); if (lastModalTrigger?.isConnected) lastModalTrigger.focus(); }
  else if (action === 'enter-scene') visitScene(el.dataset.sceneId, { originNodeId: el.closest('[data-id]')?.dataset.id || id });
  else if (action === 'locate-node') focusCameraOnNode(id);
  else if (action === 'create-subgraph') doNewSubgraph();
  else if (action === 'save-node') doSaveNode(el.dataset.nodeId);
  else if (action === 'add-port') doAddPort(el.dataset.nodeId);
  else if (action === 'delete-port') doDeletePort(el.dataset.portId);
  else if (action === 'save-appearance') {
    const nid = el.dataset.nodeId, w = clamp(Number($('appearance-w').value) || 300, 200, 1800), before = makeSnap(false);
    layoutState.pos[nid].w = w; layoutState.appearance[nid] = { tone: $('appearance-tone').value }; commitLayout(before, '外观调整'); renderWorld(); renderInspector();
  } else if (action === 'open-lqr-mac-source') openSourceRef({ path: 'chassis/application/chassis/LQR.c', line: 291, endLine: 300, symbol: 'LQR_calc · 逐列乘加' }, 'L291–300 逐列乘加');
  else if (action === 'open-lqr-write-source') openSourceRef({ path: 'chassis/application/chassis/LQR.c', line: 366, endLine: 374, symbol: 'LQR_calc · LESO 与负号写回' }, 'L366–374 LESO 补偿与写回');
  else if (action === 'open-k-table-source') { const b = lqr.bands[matrixState.band]; openSourceRef({ path: 'chassis/application/chassis/LQR.c', line: b.lineStart, endLine: b.endLine, symbol: b.name }, b.name + ' 源码系数'); }
  else if (action === 'apply-lavg') { matrixState.lAvg = Number($('lavg-sim-input').value); matrixState.band = MapEng.selectBand(lqr, matrixState.lAvg, matrixState.band); refreshMatrixBoardDOM(); }
  else if (action === 'channel-source') openChannelRef(channelById[lockedChannel], el.dataset.end);
  else if (action === 'channel-extra-ref') openChannelRef(channelById[lockedChannel], el.dataset.end, Number(el.dataset.refI));
  else if (action === 'enter-frame-scene') { const c = channelById[lockedChannel], n = N[c?.owner]; if (n?.detailSceneId) visitScene(n.detailSceneId, { originNodeId: n.id }); }
  else if (action === 'travel-forward') travelChannel('forward');
  else if (action === 'travel-reverse') travelChannel('reverse');
  else if (action === 'return-travel') returnFromTravel();
  else if (action === 'travel-pop') { if (travelSession?.stack.length) { const prev = travelSession.stack.pop(); cancelMotion(); travelSession.running = false; scene = prev.scene; selected = new Set(prev.selected); cam = prev.cam; renderAll(); applyCamera(false); } }
  else if (action === 'switch-bench') setMode('bench');
  else if (action === 'travel-disabled-info') { inspectorSubject = { type: 'channel', id: lockedChannel }; openInspectorForSubject(); toast(channelById[lockedChannel]?.unavailableNote || '当前构建未启用该通道'); }
  else if (action === 'pair-align') { pairAlign = !pairAlign; renderInspector(); if (pairAlign) toast('已按 pairKey / seq 对齐 0x317 与 0x319，保留各自真实字节偏移'); }
  else if (action === 'pair-mismatch') { simulation = 'pair-mismatch'; pairAlign = true; renderWorld(); renderInspector(); markSelectionDOM(); }
  else if (action === 'sim-clear') { simulation = null; renderWorld(); renderInspector(); }
  else if (action === 'trace-from-rx') traceFromRx();
  else if (action === 'edge-insert-wp') {
    const eid = el.dataset.edgeId, e = E[eid]; if (!e) return
    const b = makeSnap(false), r = edgeRoute(e), cur = structuredClone(layoutState.routes[eid] || [])
    const seg = r.pts.length >= 2 ? r.pts.slice(0, -1).map((a, i) => ({ a, b: r.pts[i + 1], len: Math.hypot(r.pts[i + 1].x - a.x, r.pts[i + 1].y - a.y) })).sort((x, y) => y.len - x.len)[0] : null
    const p = seg ? { x: (seg.a.x + seg.b.x) / 2 + cur.length * 14, y: (seg.a.y + seg.b.y) / 2 - cur.length * 10 } : r.mid
    cur.push(p); layoutState.routes[eid] = cur
    commitLayout(b, '插入折点'); renderWorld(); renderInspector()
  }
  else if (action === 'edge-reset-auto') { const eid = el.dataset.edgeId, b = makeSnap(false); delete layoutState.routes[eid]; commitLayout(b, '恢复自动布线'); renderWorld(); renderInspector(); }
  else if (action === 'edge-toggle-lock') { const eid = el.dataset.edgeId, b = makeSnap(false); layoutState.routeLocked[eid] = !layoutState.routeLocked[eid]; commitLayout(b, '切换折点锁定'); renderWorld(); renderInspector(); }
  else if (action === 'save-edge') { const e = E[el.dataset.edgeId]; if (!e) return; const b = makeSnap(true); e.kind = $('edit-edge-kind').value; e.label = $('edit-edge-label').value; e.condition = $('edit-edge-condition').value; commitSemantic(b, '修改连线属性'); selectEdgeById(e.id); }
  else if (action === 'delete-edge') { const eid = el.dataset.edgeId, b = makeSnap(true); delete E[eid]; delete layoutState.routes[eid]; commitSemantic(b, '删除连线'); inspectorSubject = null; inspectorOpen(false); renderWorld(); }
  else if (action === 'clear-trace') { traceState = null; inspectorSubject = null; inspectorOpen(false); markSelectionDOM(); }
  else if (action === 'toggle-group') { const g = layoutState.groups.find(x => x.id === el.dataset.groupId); if (g) { const b = makeSnap(false); g.collapsed = !g.collapsed; commitLayout(b, g.collapsed ? '折叠分组' : '展开分组'); renderWorld(); } }
  else if (action === 'confirm-import') applyPendingImport();
  else if (action === 'confirm-delete-port') { const pid = pendingPortDelete, b = makeSnap(true); pendingPortDelete = null; MapModel.deletePortFromNode(model, pid); commitSemantic(b, '删除端口'); closeModal(); renderAll(); }
  else if (action === 'confirm-delete') executeDelete((el.dataset.ids || '').split(',').filter(Boolean));
  else if (action === 'copy-source') { const txt = (code[el.dataset.copyKey] || []).join('\n'); copyText(txt); }
}
function copyText(txt) {
  if (navigator.clipboard?.writeText) navigator.clipboard.writeText(txt).then(() => toast('源码已复制到剪贴板'), () => fallbackCopy(txt)); else fallbackCopy(txt);
}
function fallbackCopy(txt) { const ta = document.createElement('textarea'); ta.value = txt; ta.style.position = 'fixed'; ta.style.left = '-9999px'; document.body.append(ta); ta.select(); try { document.execCommand('copy'); toast('源码已复制'); } catch { toast('浏览器限制自动复制，请手动全选复制'); } ta.remove(); }

function bindPanelEvents() {
  document.addEventListener('click', e => {
    const t = e.target;
    if (!t.isConnected || t.closest('#world')) return; // 已脱离 DOM 或画布内部按钮由 world 委托处理
    const ch = t.closest('[data-channel-chip]'); if (ch) { selectChannel(ch.dataset.channelChip, true); return; }
    const sc = t.closest('[data-open-scene]'); if (sc) { const sid = sc.dataset.openScene; if (innerWidth <= 960) $('tree-panel').classList.remove('open'); lastSearchContext = $('search').value ? { q: $('search').value, scene, cam: { ...cam } } : lastSearchContext; $('return-search').hidden = !lastSearchContext; visitScene(sid); return; }
    const fn = t.closest('[data-find-node]'); if (fn) { lastSearchContext = { q: $('search').value, scene, cam: { ...cam } }; $('return-search').hidden = false; locateNodeOnCanvas(fn.dataset.findNode, false); if (innerWidth <= 960) $('tree-panel').classList.remove('open'); return; }
    const fc = t.closest('[data-find-channel]'); if (fc) { handleFindChannel(fc.dataset.findChannel); return; }
    const loc = t.closest('[data-locate-node]'); if (loc) { locateNodeOnCanvas(loc.dataset.locateNode, false); return; }
    const cc = t.closest('[data-channel-consumer]'); if (cc) { locateNodeOnCanvas(cc.dataset.channelConsumer, true); applyChannelHighlights(); return; }
    const tp = t.closest('[data-trace-port]'); if (tp) { traceFromPort(tp.dataset.tracePort, tp.dataset.traceDir); return; }
    const rf = t.closest('[data-open-ref-node]'); if (rf) { const n = N[rf.dataset.openRefNode]; openSourceRef(n?.sourceRefs?.[Number(rf.dataset.refIndex)], n?.label); return; }
    const sf = t.closest('[data-select-field]'); if (sf) { selectedField = Number(sf.dataset.selectField); renderInspector(); applyChannelHighlights(); return; }
    const ct = t.closest('[data-channel-tab]'); if (ct) { channelTab = ct.dataset.channelTab; renderInspector(); return; }
    const ins = t.closest('[data-ins-tab]'); if (ins) { inspectorTab = ins.dataset.insTab; renderInspector(); return; }
    const mc = t.closest('.matrix-cell'); if (mc) { selectMatrixCell(Number(mc.dataset.cellRow), Number(mc.dataset.cellCol)); return; }
    const mp = t.closest('[data-m-preset]'); if (mp) { applyMatrixPreset(mp.dataset.mPreset); return; }
    const cond = t.closest('[data-channel-cond]'); if (cond) { const c = channelById[lockedChannel], x = c?.conditions?.[Number(cond.dataset.channelCond)]; if (x) { simulation = x.visual === 'ff_fallback' || c.id === '319' ? 'pair-mismatch' : 'generic'; openModal('条件详情 · 离线静态说明', `<div class="flag-note"><b>${esc(x.title)}</b></div><p><b>触发条件</b>：${esc(x.when)}</p><p><b>源码行为</b>：${esc(x.effect)}</p>${x.visual === 'ff_fallback' ? renderMismatchLab() : ''}<div class="action-list">${(x.refs || []).map((r, i) => `<button data-action="cond-ref" data-cond-i="${i}">源码：${esc(r.symbol || r.path)}</button>`).join('')}</div>`); window._activeCond = x; } return; }
    const cr = t.closest('[data-action="cond-ref"]'); if (cr) { openSourceRef(window._activeCond?.refs?.[Number(cr.dataset.condI)]); return; }
    const bm = t.closest('[data-open-bookmark]'); if (bm) { const b = bookmarks[Number(bm.dataset.openBookmark)]; if (b) { visitScene(b.scene); if (b.nodeId && N[b.nodeId]) focusCameraOnNode(b.nodeId, 1, false); } return; }
    const dAct = t.closest('[data-action]'); if (dAct) handleAction(dAct.dataset.action, dAct);
  });
  document.addEventListener('change', e => {
    const el = e.target;
    if (el.matches('[data-m-field]')) {
      const k = el.dataset.mField, v = el.type === 'checkbox' ? (el.checked ? 1 : 0) : el.type === 'number' ? Number(el.value) : (k === 'band' || k === 'mask' ? Number(el.value) : el.value);
      matrixState[k] = v; refreshMatrixBoardDOM(); animateMatrixSweep(); return;
    }
    if (el.matches('.matrix-preset-select') && el.value) { applyMatrixPreset(el.value); el.value = ''; }
    if (el.id === 'file-input' && el.files?.[0]) { handleImportFile(el.files[0]); el.value = ''; }
  });
  document.addEventListener('pointerover', e => { const seg = e.target.closest?.('[data-field-index]'); if (seg && lockedChannel) applyChannelHighlights(Number(seg.dataset.fieldIndex), true); });
  document.addEventListener('pointerout', e => { if (e.target.closest?.('[data-field-index]') && lockedChannel) applyChannelHighlights(); });
  document.addEventListener('keydown', e => {
    const cell = e.target.closest?.('.matrix-cell'); if (!cell) return;
    let r = Number(cell.dataset.cellRow), c = Number(cell.dataset.cellCol);
    if (e.key === 'ArrowRight') c = Math.min(9, c + 1); else if (e.key === 'ArrowLeft') c = Math.max(0, c - 1); else if (e.key === 'ArrowDown') r = Math.min(3, r + 1); else if (e.key === 'ArrowUp') r = Math.max(0, r - 1); else if (e.key === 'Home') c = 0; else if (e.key === 'End') c = 9; else return;
    e.preventDefault(); e.stopPropagation(); selectMatrixCell(r, c); document.querySelector(`.matrix-cell[data-cell-row="${r}"][data-cell-col="${c}"]`)?.focus();
  }, true);
  $('modal').addEventListener('close', () => { pendingImport = null; $('modal-body').innerHTML = ''; });
}
