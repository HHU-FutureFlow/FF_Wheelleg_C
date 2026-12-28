/* 工程语义辅助：LQR 矩阵真实系数与条件、字段消费者、端口追踪、安全 Markdown。 */
(function (global) {
  'use strict';
  const COLS = [
    { sym: 's', label: '位移', unit: 'm' }, { sym: 'ds', label: '速度', unit: 'm/s' },
    { sym: 'yaw', label: '航向', unit: 'rad' }, { sym: 'dyaw', label: '航向角速度', unit: 'rad/s' },
    { sym: 'lθ', label: '左腿角', unit: 'rad' }, { sym: 'ldθ', label: '左腿角速度', unit: 'rad/s' },
    { sym: 'rθ', label: '右腿角', unit: 'rad' }, { sym: 'rdθ', label: '右腿角速度', unit: 'rad/s' },
    { sym: 'φ', label: '机身俯仰角', unit: 'rad' }, { sym: 'dφ', label: '机身俯仰角速度', unit: 'rad/s' }
  ];
  const ROWS = [
    { sym: 'l_Tw', label: '左轮', out: 'l_Tw' }, { sym: 'r_Tw', label: '右轮', out: 'r_Tw' },
    { sym: 'l_Tp', label: '左髋', out: 'l_Tp' }, { sym: 'r_Tp', label: '右髋', out: 'r_Tp' }
  ];

  function defaultMatrixState() {
    return { band: 5, lAvg: 0.30, useLengthHysteresis: false, mask: 0, stepMask: 0, wheelThetaScale: 1, hipPitchScale: 1, deadband: 0, rate: 1, x: Array(10).fill(0), manualInput: false };
  }

  function selectBand(lqr, lAvg, currentBand) {
    let b = Math.max(0, Math.min(7, currentBand | 0));
    const edges = lqr.bandEdges;
    while (b < 7 && lAvg > edges[b] + 0.01) b++;
    while (b > 0 && lAvg < edges[b - 1] - 0.01) b--;
    return b;
  }

  function cellInfo(lqr, st, i, j) {
    const b = lqr.bands[st.band], k = b.values[i][j];
    const row = ROWS[i], col = COLS[j];
    const rowBit = i % 2 === 0 ? 1 : 2; // GRF_AIR_LEFT=1 对应 i=0,2；GRF_AIR_RIGHT=2 对应 i=1,3（LQR.c L266）。
    const sideBlocked = (st.mask & rowBit) !== 0;
    const firstCol = st.mask ? 4 : 0;
    const scaleName = i < 2 && j >= 4 && j < 8 ? 'wheel_theta_scale' : i >= 2 && j >= 8 ? 'hip_pitch_scale' : '1';
    const scale = scaleName === 'wheel_theta_scale' ? st.wheelThetaScale : scaleName === 'hip_pitch_scale' ? st.hipPitchScale : 1;
    let status = 'participates', label = '参与乘加';
    if (sideBlocked && i < 2) { status = 'skip-wheel'; label = '封锁侧跳过乘加：轮力矩 u[' + i + '] 保持 0（不是 K 增益为 0）'; }
    else if (sideBlocked && i >= 2) { status = 'skip-hip'; label = '封锁侧跳过矩阵乘加：髋改走独立 air_pid（不是 K 增益为 0）'; }
    else if (j < firstCol) { status = 'skip-column'; label = '任一车轮封锁时 first_col=' + firstCol + '，本列不参与支撑侧乘加（不是增益为 0）'; }
    const formula = status === 'participates'
      ? 'u[' + i + '] += rate(' + st.rate + ') × K[' + i + '][' + j + '](' + k + ') × x[' + j + '] × ' + scaleName + '(' + scale + ')'
      : status === 'skip-wheel'
        ? 'u[' + i + '] 保持初值 0（continue 跳过 for(j) 循环；K[' + i + '][' + j + '] 本身仍为 ' + k + '）'
        : status === 'skip-hip'
          ? 'u[' + i + '] = PIDCalculateWithRate(air_pid, 0, WrapPi(theta), dtheta)（跳过 LQR 内积；使用摆腿参考由 step_leg_mask 决定）'
          : '跳过 j=' + j + '：for (j = first_col=' + firstCol + '; j < 10; j++) 从第 4 列起算';
    const term = status === 'participates' ? st.rate * k * (st.x[j] || 0) * scale : null;
    const downstream = row.sym + ' 模型中间量 u[' + i + '] → 函数末尾写回 control_datas->' + row.out + ' = −u[' + i + '] − les_d[' + i + '] × les_gain × leso_comp_gain（L370–373）→ 后续 VMC 映射、Recovery 覆盖与输出门控（本项不能单独推断最终电机力矩）。';
    return { i, j, k, row, col, scaleName, scale, status, label, formula, term, downstream, sideBlocked, firstCol, tableLine: b.lineStart + Math.min(i, (b.endLine - b.lineStart) / 5) };
  }

  function rowSummary(lqr, st, i) {
    let partial = 0, count = 0;
    for (let j = 0; j < 10; j++) { const c = cellInfo(lqr, st, i, j); if (c.term !== null) { partial += c.term; count++; } }
    return { partial, count };
  }

  function esc(s) {
    return String(s ?? '').replaceAll('&', '&amp;').replaceAll('<', '&lt;').replaceAll('>', '&gt;').replaceAll('"', '&quot;').replaceAll("'", '&#39;');
  }
  function inlineMd(s) {
    let out = esc(s);
    out = out.replace(/`([^`]+)`/g, '<code>$1</code>');
    out = out.replace(/\*\*([^*]+)\*\*/g, '<strong>$1</strong>');
    out = out.replace(/\[([^\]]+)\]\((https?:\/\/[^\s)]+)\)/g, '<a href="$2" target="_blank" rel="noopener noreferrer">$1</a>');
    return out;
  }
  // 先整体 HTML 转义，仅生成白名单结构；脚本、事件属性与危险 URL 永远不会成为标签。
  function markdown(src) {
    const lines = String(src || '').replace(/\r/g, '').split('\n');
    const out = [];
    let i = 0;
    while (i < lines.length) {
      const line = lines[i];
      if (!line.trim()) { i++; continue; }
      if (/^```/.test(line.trim())) {
        const buf = []; i++;
        while (i < lines.length && !/^```/.test(lines[i].trim())) buf.push(lines[i++]);
        i++;
        out.push('<pre class="md-code"><code>' + esc(buf.join('\n')) + '</code></pre>'); continue;
      }
      if (/^\s*\|/.test(line) && i + 1 < lines.length && /^\s*\|[\s:|-]+\|?\s*$/.test(lines[i + 1])) {
        const cells = s => s.trim().replace(/^\||\|$/g, '').split('|').map(x => x.trim());
        const head = cells(line); i += 2;
        const rows = [];
        while (i < lines.length && /^\s*\|/.test(lines[i])) rows.push(cells(lines[i++]));
        out.push('<div class="md-table-wrap"><table class="ef-table"><thead><tr>' + head.map(h => '<th>' + inlineMd(h) + '</th>').join('') + '</tr></thead><tbody>' + rows.map(r => '<tr>' + head.map((_, k) => '<td>' + inlineMd(r[k] || '') + '</td>').join('') + '</tr>').join('') + '</tbody></table></div>');
        continue;
      }
      const h = line.match(/^(#{1,3})\s+(.+)$/);
      if (h) { out.push((h[1].length === 1 ? '<h4>' : '<h5>') + inlineMd(h[2]) + (h[1].length === 1 ? '</h4>' : '</h5>')); i++; continue; }
      if (/^>\s?/.test(line)) { out.push('<blockquote>' + inlineMd(line.replace(/^>\s?/, '')) + '</blockquote>'); i++; continue; }
      if (/^\s*[-*]\s+/.test(line)) {
        const items = [];
        while (i < lines.length && /^\s*[-*]\s+/.test(lines[i])) items.push('<li>' + inlineMd(lines[i++].replace(/^\s*[-*]\s+/, '')) + '</li>');
        out.push('<ul>' + items.join('') + '</ul>'); continue;
      }
      if (/^\s*\d+\.\s+/.test(line)) {
        const items = [];
        while (i < lines.length && /^\s*\d+\.\s+/.test(lines[i])) items.push('<li>' + inlineMd(lines[i++].replace(/^\s*\d+\.\s+/, '')) + '</li>');
        out.push('<ol>' + items.join('') + '</ol>'); continue;
      }
      out.push('<p>' + inlineMd(line) + '</p>'); i++;
    }
    return out.join('');
  }

  function consumersForField(c, fieldIndex, mode) {
    const f = c?.fields?.[fieldIndex];
    if (!c || !f || !c.builds?.[mode]) return [];
    if (mode === 'bench' && Array.isArray(f.benchConsumers)) return f.benchConsumers;
    return Array.isArray(f.consumers) ? f.consumers : [];
  }

  // 端口拓扑追踪：沿边与 parentPortId 双向边界映射走，记录已访问端口终止反馈环；不跨普通模块输入跳到全部输出。
  function tracePorts(model, startPinId, direction) {
    const { N, P, E } = model;
    if (!P[startPinId]) throw new Error('端口不存在');
    const queue = [startPinId], seen = new Set(), pins = new Set(), nodes = new Set(), edges = new Set(), stops = [];
    const forward = direction !== 'up';
    while (queue.length) {
      const k = queue.shift();
      if (seen.has(k) || !P[k]) continue;
      seen.add(k); pins.add(k);
      const p = P[k], n = N[p.nodeId];
      nodes.add(n.id);
      if (p.parentPortId) queue.push(p.parentPortId);
      for (const q of Object.values(P)) if (q.parentPortId === k) queue.push(q.id);
      for (const e of Object.values(E)) {
        if ((forward ? e.sourcePortId : e.targetPortId) === k) { edges.add(e.id); queue.push(forward ? e.targetPortId : e.sourcePortId); }
      }
      const isBoundary = n.kind === 'boundary-input' || n.kind === 'boundary-output';
      if (!isBoundary) stops.push({ nodeId: n.id, portId: k, reason: '到达模块边界；跨模块内部传递需查看 receives/process/produces 或源码，未假定全部输入点亮全部输出。' });
    }
    return { pins: [...pins], nodes: [...nodes], edges: [...edges], stops };
  }

  global.MapEng = { COLS, ROWS, defaultMatrixState, selectBand, cellInfo, rowSummary, esc, markdown, consumersForField, tracePorts };
})(window);
