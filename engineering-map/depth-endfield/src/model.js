/* 双板工程地图候选版：模型投影、递归边界、校验与语义操作（纯数据，不碰相机）。 */
(function (global) {
  'use strict';
  const clone = v => structuredClone(v);
  const dict = v => {
    const out = {};
    if (Array.isArray(v)) for (const x of v) out[x.id] = clone(x);
    else for (const [k, x] of Object.entries(v || {})) out[x.id || k] = clone({ ...x, id: x.id || k });
    return out;
  };
  const vals = o => Object.values(o || {});

  function build(originalGraph) {
    const src = originalGraph.model || originalGraph;
    const N = dict(src.nodes), P = dict(src.ports), E = dict(src.edges), S = dict(src.scenes), G = dict(src.groups || {});
    const metaDerived = extra => ({ derived: true, ...extra });

    // 根层板级包装：内部节点保留原 ID 移入板内场景，跨板边通过带 parentPortId 的边界端口双向映射。
    const groups = { upper: ['input', 'imu', 'pitch', 'vision'], lower: ['drive', 'recovery', 'yaw'] };
    const sideOf = id => groups.upper.includes(id) ? 'upper' : groups.lower.includes(id) ? 'lower' : 'root';
    const rootNodesBefore = new Set(vals(N).filter(n => n.sceneId === 'root').map(n => n.id));
    const docsIds = ['tasks', 'modes', 'board_can_protocol', 'board_placeholder_ids'].filter(id => N[id]);
    if (!N.docs_nav) N.docs_nav = { sceneId: 'root', id: 'docs_nav', label: '任务与协议资料', description: '任务调度、正式与台架入口、协议速查与占位 ID 说明的集合视图。', kind: 'interface', status: 'implemented', detailSceneId: 'docs', sourceRefs: [], metadata: { derived: true, navigationOnly: true } };
    if (!S.docs) S.docs = { id: 'docs', label: '任务、构建与协议资料', description: '原根层任务、构建模式与协议说明板。', derived: true };
    S.docs.ownerNodeId = 'docs_nav';
    for (const id of docsIds) N[id].sceneId = 'docs';

    for (const [side, title, children] of [['upper', '云台板', groups.upper], ['lower', '底盘板', groups.lower]]) {
      const boardId = side;
      if (!N[boardId]) N[boardId] = {
        sceneId: 'root', id: boardId, label: title,
        description: side === 'upper' ? '云台板：BMI088 姿态采集、遥控输入、Pitch 本地闭环与视觉源。双击进入板内子图。' : '底盘板：轮腿 LQR/VMC、Yaw 闭环、起立与保护。双击进入板内子图。',
        kind: 'subsystem', status: 'implemented', detailSceneId: 'd_' + side, metadata: metaDerived({ board: side === 'upper' ? 1 : -1 })
      };
      N[boardId].detailSceneId = 'd_' + side;
      if (!S['d_' + side]) S['d_' + side] = { id: 'd_' + side, ownerNodeId: boardId, label: title, derived: true, description: '板级包装子图，保留原始模块 ID 与跨层端口映射。' };
      for (const c of children) if (N[c] && rootNodesBefore.has(c)) N[c].sceneId = 'd_' + side;
    }

    const boundaryCache = new Map();
    function boundary(sceneId, parentPort) {
      const input = parentPort.direction === 'input';
      const kind = input ? 'boundary-input' : 'boundary-output';
      const nodeId = sceneId + (input ? '_in' : '_out');
      const key = sceneId + ':' + parentPort.id;
      if (boundaryCache.has(key)) return boundaryCache.get(key);
      if (!N[nodeId]) N[nodeId] = { sceneId, id: nodeId, label: input ? '上层输入' : '返回上层', kind, status: 'implemented', description: '与父层同名边界端口通过 parentPortId 双向映射。', metadata: metaDerived({ boundaryFor: parentPort.nodeId }) };
      const pid = 'bind_' + parentPort.id;
      if (!P[pid]) P[pid] = { id: pid, nodeId, direction: input ? 'output' : 'input', label: parentPort.label || parentPort.id, parentPortId: parentPort.id, order: Object.keys(P).length };
      const res = { nodeId, portId: pid };
      boundaryCache.set(key, res);
      return res;
    }
    function addPort(id, nodeId, direction, label, extra) {
      if (!P[id]) P[id] = { id, nodeId, direction, label: label || id, order: vals(P).filter(p => p.nodeId === nodeId).length, ...(extra || {}) };
      return id;
    }
    function addEdge(id, sourcePortId, targetPortId, extra) {
      if (E[id]) id = id + '_' + Object.keys(E).length;
      E[id] = { id, sourcePortId, targetPortId, kind: 'data', label: '', ...extra };
      return id;
    }

    const originalEdges = vals(E).map(e => ({ ...e }));
    for (const orig of originalEdges) {
      const op = P[orig.sourcePortId], tp = P[orig.targetPortId];
      if (!op || !tp) continue;
      let sp = orig.sourcePortId, ep = orig.targetPortId;
      const sa = sideOf(op.nodeId), sb = sideOf(tp.nodeId);
      if ((sa === 'upper') !== (sb === 'upper')) {
        const out = sa === 'upper';
        const internalPort = out ? op : tp;
        const boardPortId = 'board_' + internalPort.id;
        addPort(boardPortId, 'upper', internalPort.direction, internalPort.label, { metadata: metaDerived({ side: 'upper' }) });
        const b = boundary('d_upper', P[boardPortId]);
        addEdge('inner_' + orig.id + '_upper', out ? internalPort.id : b.portId, out ? b.portId : internalPort.id, { kind: orig.kind || 'data', label: orig.label || '', derived: true });
        if (out) sp = boardPortId; else ep = boardPortId;
      }
      if ((sa === 'lower') !== (sb === 'lower')) {
        const out = sa === 'lower';
        const internalPort = out ? op : tp;
        const boardPortId = 'board_' + internalPort.id;
        addPort(boardPortId, 'lower', internalPort.direction, internalPort.label, { metadata: metaDerived({ side: 'lower' }) });
        const b = boundary('d_lower', P[boardPortId]);
        addEdge('inner_' + orig.id + '_lower', out ? internalPort.id : b.portId, out ? b.portId : internalPort.id, { kind: orig.kind || 'data', label: orig.label || '', derived: true });
        if (out) sp = boardPortId; else ep = boardPortId;
      }
      if (sp !== orig.sourcePortId || ep !== orig.targetPortId) {
        E[orig.id] = { ...E[orig.id], sourcePortId: sp, targetPortId: ep, crossBoard: sa !== sb, originalPorts: [orig.sourcePortId, orig.targetPortId] };
      }
    }

    // LQR 语义纵深：由真实源码复核后作为版本化派生扩展写入模型，原始书签 ID 保持兼容。
    if (N.s_drive_lqr) {
      N.s_drive_lqr.label = 'LQR 十维反馈';
      N.s_drive_lqr.detailSceneId = 'feedback';
      S.feedback = S.feedback || { id: 'feedback', ownerNodeId: 's_drive_lqr', label: 'LQR · 误差、增益调度与反馈', derived: true };
      const lqrNode = (id, label, description, range, extra) => {
        if (!N[id]) N[id] = {
          sceneId: 'feedback', id, label, description, kind: (extra && extra.kind) || 'algorithm', status: 'implemented',
          sourceRefs: range ? [{ path: 'chassis/application/chassis/LQR.c', line: range[0], endLine: range[1], symbol: 'LQR_calc', revision: String(originalGraph.model?.revision || originalGraph.revision || '3663836'), sourceKind: 'derived-extension' }] : [],
          metadata: metaDerived({ lqr: true, ...(extra?.metadata || {}) })
        };
        return N[id];
      };
      lqrNode('gain', '腿长增益调度', 'L_avg = 0.5 × (左腿长 + 右腿长)，在 8 张 K 表间切换，带间迟滞 ±0.01 m。', [232, 245]);
      lqrNode('error10', '十维状态误差', 'x = 实测 − 目标。顺序 s(m)、ds(m/s)、yaw(rad)、dyaw(rad/s)、左腿角/角速度、右腿角/角速度、机身俯仰角/角速度；x[0] 先过位置死区。', [246, 261]);
      const matrixNode = lqrNode('matrix', '矩阵运算', '支撑侧按列累加 K[i][j] × x[j] × scale；左侧屏蔽时从第 4 列开始。点击查看 4 × 10 增益矩阵。', [263, 300]);
      matrixNode.detailSceneId = 'multiply';
      lqrNode('leso', 'LESO 与力矩写回', '仅双支撑且 PRS_DONE 更新 14 维观测器；最终写回 −u − les_d × les_gain × leso_comp_gain，四路单位 N·m。', [302, 375]);

      const parentPorts = vals(P).filter(p => p.nodeId === 's_drive_lqr' && p.direction);
      const inputParents = parentPorts.filter(p => p.direction === 'input');
      const outputParents = parentPorts.filter(p => p.direction === 'output');
      const bports = parentPorts.map(p => boundary('feedback', p));
      const findB = (id, dirIdx) => {
        const found = bports.find(b => b.portId === 'bind_' + id);
        return found || bports.filter(b => P[b.portId].direction === (dirIdx === 'in' ? 'output' : 'input'))[0];
      };
      const obsB = findB('p_s_drive_i_4', 'in') || bports.find(b => P[b.portId].direction === 'output');
      const targetB = findB('p_s_drive_i_5', 'in') || bports.filter(b => P[b.portId].direction === 'output')[1] || obsB;
      const outB = findB('p_s_drive_o_6', 'out') || bports.find(b => P[b.portId].direction === 'input');
      const link = (id, a, b, label) => addEdge(id, a, b, { label: label || '', kind: 'data', derived: true });
      const ownIn = (nodeId, label) => addPort(nodeId + '_i_' + label, nodeId, 'input', label);
      const ownOut = (nodeId, label) => addPort(nodeId + '_o_' + label, nodeId, 'output', label);
      if (obsB) {
        link('lqr_obs_gain', obsB.portId, ownIn('gain', 'leg'), '左右腿长 [m]');
        link('lqr_obs_err', obsB.portId, ownIn('error10', 'obs'), '观测 x_obs [10]');
      }
      if (targetB) link('lqr_tgt_err', targetB.portId, ownIn('error10', 'target'), '目标 x_ref [10]');
      link('lqr_k_mat', ownOut('gain', 'K'), ownIn('matrix', 'K'), 'K [4×10]');
      link('lqr_x_mat', ownOut('error10', 'x'), ownIn('matrix', 'x'), 'x [10]');
      link('lqr_u_leso', ownOut('matrix', 'u'), ownIn('leso', 'u'), 'u [4]（模型中间量）');
      if (outB) link('lqr_write_out', ownOut('leso', 'out'), outB.portId, 'Tw / Tp [N·m]（写回取负）');

      S.multiply = S.multiply || { id: 'multiply', ownerNodeId: 'matrix', label: '矩阵运算 · 支撑条件与列权重', derived: true };
      lqrNode('mask', '支撑与悬空分支', 'wheel_block_mask 任一侧封锁：first_col=4；封锁侧轮力矩保持 0（Tw 不走矩阵），髋行走独立 air_pid（含摆腿参考）。跳过不是增益为零。', [263, 290], { metadata: { lqrRole: 'mask' } });
      lqrNode('scale', '列权重 scale', '轮行 i<2 且列 j∈[4,7] 用 wheel_theta_scale；髋行 i≥2 且列 j≥8 用 hip_pitch_scale；其余列 scale=1。', [291, 297], { metadata: { lqrRole: 'scale' } });
      const macNode = lqrNode('mac_unit', '逐列乘加', 'u[i] += rate × K[i][j] × x[j] × scale。此处生成模型正方向中间量 u，最终执行器写回还需取负并叠加 LESO。', [291, 300], { metadata: { lqrRole: 'mac' } });
      macNode.detailSceneId = 'mac';
      lqrNode('matrix_lab', '4 × 10 增益矩阵 K · 逐列乘加', '交互示范件：键盘方向键遍历，点击单元格查看系数、缩放、条件、源码与下游去向。', [291, 300], { kind: 'matrix' });
      N.matrix_lab.sceneId = 'multiply';
      N.mask.sceneId = N.scale.sceneId = N.mac_unit.sceneId = 'multiply';
      // 将 feedback 派生节点正确挂回 feedback 场景（lqrNode 默认场景便于初始化，这里显式归位）。
      for (const id of ['gain', 'error10', 'matrix', 'leso']) N[id].sceneId = 'feedback';

      const mulParents = vals(P).filter(p => p.nodeId === 'matrix');
      const inB = mulParents.map(p => ({ p, b: boundary('multiply', p) }));
      const maskIn = ownIn('mask', 'in'), scaleIn = ownIn('scale', 'in'), macIn = ownIn('mac_unit', 'in');
      for (const { p, b } of inB) {
        if (p.direction === 'input') {
          link('mul_b_mask_' + p.id, b.portId, maskIn, p.label);
          link('mul_b_scale_' + p.id, b.portId, scaleIn, p.label);
          link('mul_b_mac_' + p.id, b.portId, macIn, p.label);
        }
      }
      link('mul_mask_scale', ownOut('mask', 'flag'), scaleIn, 'first_col / side');
      const maskOut = ownOut('mask', 'skip');
      // scale 的输出端口唯一，多条入边汇聚表达条件与权重汇合。
      for (const { p, b } of inB.filter(x => x.p.direction === 'output')) {
        link('mul_mac_b_' + p.id, ownOut('mac_unit', 'to_' + p.id), b.portId, p.label);
        link('mul_mask_b_' + p.id, maskOut, b.portId, '封锁分支说明');
      }

      // mac 自身也是一层可进入语义子图，稳定路径到 scene id = mac。
      S.mac = S.mac || { id: 'mac', ownerNodeId: 'mac_unit', label: '逐列乘加 · 四路求和', derived: true };
      const macParentPorts = vals(P).filter(p => p.nodeId === 'mac_unit');
      const macB = macParentPorts.map(p => ({ p, b: boundary('mac', p) }));
      const rowNames = ['l_Tw [0] 左轮模型力矩', 'r_Tw [1] 右轮模型力矩', 'l_Tp [2] 左髋模型力矩', 'r_Tp [3] 右髋模型力矩'];
      rowNames.forEach((label, i) => {
        const rid = 'mac_row' + i;
        lqrNode(rid, label, '模型中间量 u[' + i + '] 仅累加参与列；跳过行保持 Tw=0 或改走 air_pid。最终写回为 −u[i] − LESO 补偿，单位 N·m。', [291, 300], { metadata: { lqrRow: i } });
        N[rid].sceneId = 'mac';
        const rin = ownIn(rid, 'term'), rout = ownOut(rid, 'u');
        for (const x of macB.filter(x => x.p.direction === 'input')) link('mac_in_' + i + '_' + x.p.id, x.b.portId, rin, x.p.label);
        for (const x of macB.filter(x => x.p.direction === 'output')) link('mac_out_' + i + '_' + x.p.id, rout, x.b.portId, 'u[' + i + ']');
      });
      void inputParents; void outputParents;
    }

    // 初始语义关系一致性：所有边两端端口与节点必须同场景。
    for (const [id, e] of Object.entries(E)) {
      const a = P[e.sourcePortId], b = P[e.targetPortId];
      if (!a || !b || !N[a.nodeId] || !N[b.nodeId]) { delete E[id]; continue; }
      if (a.direction !== 'output' || b.direction !== 'input' || N[a.nodeId].sceneId !== N[b.nodeId].sceneId) delete E[id];
    }
    for (const n of Object.values(N)) if (n.groupId && (!G[n.groupId] || G[n.groupId].sceneId !== n.sceneId)) delete n.groupId;
    return { N, P, E, S, G };
  }

  function scenePath(S, N, id) {
    const out = [];
    const seen = new Set();
    let cur = id;
    while (cur && S[cur] && !seen.has(cur)) {
      seen.add(cur); out.unshift(cur);
      const owner = S[cur].ownerNodeId;
      cur = owner && N[owner] ? N[owner].sceneId : (S[cur].parentSceneId && S[cur].parentSceneId !== cur ? S[cur].parentSceneId : null);
    }
    if (!out.length || out[0] !== 'root') out.unshift('root');
    return [...new Set(out)];
  }

  function validateModel(model) {
    const { N, P, E, S } = model;
    if (!S.root) throw new Error('缺少 root 场景');
    for (const [id, s] of Object.entries(S)) {
      if (s.id !== id) throw new Error('场景 ID 不一致：' + id);
      if (s.ownerNodeId && !N[s.ownerNodeId]) throw new Error('场景拥有者不存在：' + id + ' → ' + s.ownerNodeId);
      let cur = s, guard = new Set();
      while (cur && cur.ownerNodeId) {
        if (guard.has(cur.id)) throw new Error('检测到层级所有权环：' + cur.id);
        guard.add(cur.id);
        const owner = N[cur.ownerNodeId];
        if (!owner || !owner.sceneId || !S[owner.sceneId]) throw new Error('拥有者场景无效：' + owner?.id);
        cur = S[owner.sceneId];
      }
    }
    for (const [id, n] of Object.entries(N)) {
      if (!S[n.sceneId]) throw new Error('节点所属场景不存在：' + id + ' → ' + n.sceneId);
      if (n.detailSceneId && (!S[n.detailSceneId] || S[n.detailSceneId].ownerNodeId !== id)) throw new Error('子图归属不一致：' + id);
    }
    for (const [id, p] of Object.entries(P)) {
      if (p.nodeId === id && N[p.nodeId] && p.id !== id) throw new Error('端口键冲突：' + id);
      if (!N[p.nodeId]) throw new Error('端口所属节点不存在：' + id);
      if (p.direction !== 'input' && p.direction !== 'output') throw new Error('端口方向无效：' + id);
      if (p.parentPortId && (!P[p.parentPortId] || p.parentPortId === id)) throw new Error('父端口映射无效：' + id);
    }
    for (const [id, e] of Object.entries(E)) {
      const a = P[e.sourcePortId], b = P[e.targetPortId];
      if (!a || !b) throw new Error('连线端点缺失：' + id);
      if (a.direction !== 'output' || b.direction !== 'input') throw new Error('连线方向必须 output → input：' + id);
      if (N[a.nodeId].sceneId !== N[b.nodeId].sceneId) throw new Error('连线跨场景未走边界端口：' + id);
    }
    return { valid: true, counts: { scenes: Object.keys(S).length, nodes: Object.keys(N).length, ports: Object.keys(P).length, edges: Object.keys(E).length } };
  }

  function uniqueId(base, obj) {
    let s = String(base || 'item').replace(/[^\w-]+/g, '_').replace(/^[^a-zA-Z_]+/, 'n_') || 'n_item', i = 1, out = s;
    while (obj[out]) out = s + '_' + (++i);
    return out;
  }

  function createNode(model, sceneId, props) {
    if (!model.S[sceneId]) throw new Error('目标场景不存在');
    const id = props?.id && !model.N[props.id] ? props.id : uniqueId(props?.id || 'node', model.N);
    const n = { sceneId, id, label: props?.label || '新建功能块', description: props?.description || '', kind: props?.kind || 'algorithm', status: 'implemented', sourceRefs: [], metadata: { userCreated: true, ...(props?.metadata || {}) } };
    model.N[id] = n;
    const pin = (pid, dir, label) => { model.P[pid] = { id: pid, nodeId: id, direction: dir, label, order: Object.values(model.P).filter(p => p.nodeId === id).length }; return pid; };
    pin(id + '_in', 'input', '输入');
    pin(id + '_out', 'output', '输出');
    return n;
  }

  function createSubgraph(model, nodeId) {
    const owner = model.N[nodeId];
    if (!owner) throw new Error('节点不存在');
    if (owner.detailSceneId) {
      if (scenePath(model.S, model.N, owner.detailSceneId).includes(nodeId) && owner.detailSceneId === nodeId) throw new Error('禁止自环子图');
      return owner.detailSceneId;
    }
    const sid = uniqueId('s_' + nodeId, model.S);
    model.S[sid] = { id: sid, ownerNodeId: nodeId, label: owner.label + ' · 子图', derived: false, userCreated: true, description: '由编辑器创建的语义子图。' };
    owner.detailSceneId = sid;
    const pins = Object.values(model.P).filter(p => p.nodeId === nodeId);
    const inputs = pins.filter(p => p.direction === 'input'), outputs = pins.filter(p => p.direction === 'output');
    const core = createNode(model, sid, { label: owner.label + ' · 内部处理', description: '新建子图的内部处理块，可继续编辑或新建下级子图。' });
    for (const p of inputs) {
      const bid = uniqueId('bind_node_' + p.id, model.N);
      model.N[bid] = { sceneId: sid, id: bid, label: '输入边界 · ' + p.label, kind: 'boundary-input', status: 'implemented', sourceRefs: [], metadata: { boundaryFor: nodeId } };
      const bp = p.id + '__b_' + sid;
      model.P[bp] = { id: bp, nodeId: bid, direction: 'output', label: p.label, parentPortId: p.id, order: 0 };
      const cp = uniqueId(p.id + '_ci', model.P);
      model.P[cp] = { id: cp, nodeId: core.id, direction: 'input', label: p.label, order: 0 };
      const eid = uniqueId('be_' + p.id, model.E);
      model.E[eid] = { id: eid, sourcePortId: bp, targetPortId: cp, kind: 'data', label: p.label };
    }
    for (const p of outputs) {
      const bid = uniqueId('bout_node_' + p.id, model.N);
      model.N[bid] = { sceneId: sid, id: bid, label: '输出边界 · ' + p.label, kind: 'boundary-output', status: 'implemented', sourceRefs: [], metadata: { boundaryFor: nodeId } };
      const bp = p.id + '__b_' + sid;
      model.P[bp] = { id: bp, nodeId: bid, direction: 'input', label: p.label, parentPortId: p.id, order: 0 };
      const cp = uniqueId(p.id + '_co', model.P);
      model.P[cp] = { id: cp, nodeId: core.id, direction: 'output', label: p.label, order: 0 };
      const eid = uniqueId('be_' + p.id, model.E);
      model.E[eid] = { id: eid, sourcePortId: cp, targetPortId: bp, kind: 'data', label: p.label };
    }
    validateModel(model);
    return sid;
  }

  function defaultLayout(model, sceneId) {
    const nodes = Object.values(model.N).filter(n => n.sceneId === sceneId);
    if (sceneId === 'root') {
      const pos = {
        upper: { x: -470, y: -315, w: 940, h: 200 },
        lower: { x: -470, y: 118, w: 940, h: 200 },
        cmd: { x: -405, y: -31, w: 174, h: 64 },
        att: { x: -190, y: -31, w: 174, h: 64 },
        ff: { x: 25, y: -31, w: 188, h: 64 },
        aux: { x: 256, y: -31, w: 174, h: 64 },
        docs_nav: { x: 488, y: -34, w: 232, h: 140 }
      };
      for (const n of nodes) if (!pos[n.id]) pos[n.id] = { x: -430 + Object.keys(pos).length * 40, y: 345, w: 290, h: 150 };
      return pos;
    }
    if (sceneId === 'multiply') {
      return {
        matrix_lab: { x: -575, y: -300, w: 1150, h: 500 },
        mask: { x: -575, y: 245, w: 340, h: 230 },
        scale: { x: -180, y: 245, w: 340, h: 230 },
        mac_unit: { x: 215, y: 245, w: 360, h: 230 },
        multiply_in: { x: -820, y: 260, w: 210, h: 180 },
        multiply_out: { x: 610, y: 260, w: 210, h: 180 }
      };
    }
    // 其余场景按有向依赖排层，保留用户自由拖动的后续编辑空间。
    const ids = new Set(nodes.map(n => n.id));
    const edges = Object.values(model.E).filter(e => { const a = model.P[e.sourcePortId], b = model.P[e.targetPortId]; return a && b && ids.has(a.nodeId) && ids.has(b.nodeId); });
    const pending = new Set(ids), rank = {};
    let guard = 0;
    while (pending.size && guard++ < 5000) {
      let ready = [...pending].filter(id => !edges.some(e => model.P[e.targetPortId].nodeId === id && pending.has(model.P[e.sourcePortId].nodeId)));
      if (!ready.length) ready = [[...pending][0]];
      for (const id of ready) {
        rank[id] = Math.max(0, ...edges.filter(e => model.P[e.targetPortId].nodeId === id).map(e => (rank[model.P[e.sourcePortId].nodeId] ?? -1) + 1));
        pending.delete(id);
      }
    }
    const ordered = [...nodes].sort((x, y) => (rank[x.id] || 0) - (rank[y.id] || 0) || String(x.label).localeCompare(String(y.label)));
    const colsN = Math.max(2, Math.min(6, Math.ceil(Math.sqrt(ordered.length * 1.55))));
    const out = {};
    ordered.forEach((n, i) => {
      const col = i % colsN, row = Math.floor(i / colsN);
      const h = n.kind === 'annotation' ? 300 : n.kind?.startsWith('boundary') ? 230 : 420;
      const w = n.kind?.startsWith('boundary') ? 230 : 300;
      out[n.id] = { x: col * 385 - ((colsN - 1) * 385) / 2, y: row * 458 - ((Math.ceil(ordered.length / colsN) - 1) * 458) / 2, w, h };
    });
    return out;
  }

  function modelToGraph(originalGraph, model, layout) {
    const out = clone(originalGraph);
    out.model = { nodes: model.N, ports: model.P, edges: model.E, scenes: model.S, groups: model.G };
    out.view = out.view || {};
    out.view.nodes = {};
    for (const n of Object.values(model.N)) {
      const d = (layout.pos[n.id] || {});
      out.view.nodes[n.id] = { position: { x: Math.round(d.x || 0), y: Math.round(d.y || 0) }, width: Math.round(d.w || 300) };
    }
    return out;
  }

  function addPortToNode(model, nodeId, direction, label) {
    if (!model.N[nodeId]) throw new Error('节点不存在');
    if (!['input', 'output'].includes(direction)) throw new Error('端口方向无效');
    const id = uniqueId(nodeId + '_' + (direction === 'input' ? 'in_' : 'out_') + label, model.P);
    model.P[id] = { id, nodeId, direction, label: label || id, order: Object.values(model.P).filter(p => p.nodeId === nodeId).length };
    const childScene = model.N[nodeId].detailSceneId;
    if (childScene && model.S[childScene]) {
      const input = direction === 'input';
      const bid = uniqueId((input ? 'b_in_' : 'b_out_') + id, model.N);
      model.N[bid] = { sceneId: childScene, id: bid, label: (input ? '输入边界 · ' : '输出边界 · ') + (label || id), kind: input ? 'boundary-input' : 'boundary-output', status: 'implemented', sourceRefs: [], metadata: { boundaryFor: nodeId, userCreated: true } };
      const bp = id + '__boundary';
      model.P[bp] = { id: bp, nodeId: bid, direction: input ? 'output' : 'input', label: label || id, parentPortId: id, order: 0 };
    }
    validateModel(model);
    return id;
  }

  function portImpact(model, portId) {
    const p = model.P[portId];
    if (!p) return { edges: [], mapped: [] };
    return {
      edges: Object.values(model.E).filter(e => e.sourcePortId === portId || e.targetPortId === portId).map(e => e.id),
      mapped: Object.values(model.P).filter(q => q.parentPortId === portId).map(q => q.id)
    };
  }

  function deletePortFromNode(model, portId) {
    const imp = portImpact(model, portId);
    for (const eid of imp.edges) delete model.E[eid];
    for (const pid of imp.mapped) delete model.P[pid].parentPortId;
    delete model.P[portId];
    validateModel(model);
    return imp;
  }

  function connectPorts(model, sourcePortId, targetPortId, props) {
    const a = model.P[sourcePortId], b = model.P[targetPortId];
    if (!a || !b) throw new Error('端口不存在');
    if (a.direction !== 'output' || b.direction !== 'input') throw new Error('只能从输出端口连到输入端口（方向相反请换向拖动）');
    if (a.nodeId === b.nodeId) throw new Error('暂不允许同一节点内部自连，请经子图边界连接');
    if (model.N[a.nodeId].sceneId !== model.N[b.nodeId].sceneId) throw new Error('两端不在同一场景；跨层连接请使用自动生成的边界端口');
    const dup = Object.values(model.E).find(e => e.sourcePortId === sourcePortId && e.targetPortId === targetPortId);
    if (dup) throw new Error('这两个端口之间已有连线 ' + dup.id);
    const id = uniqueId('e_' + a.nodeId + '_' + b.nodeId, model.E);
    model.E[id] = { id, sourcePortId, targetPortId, kind: props?.kind || 'data', label: props?.label || a.label || '', condition: props?.condition || '', description: props?.description || '', userCreated: true };
    validateModel(model);
    return id;
  }

  function deleteNodesCascade(model, ids) {
    const removeNodes = new Set(), removeScenes = new Set();
    const visitScene = sid => {
      if (!model.S[sid] || sid === 'root' || removeScenes.has(sid)) return;
      removeScenes.add(sid);
      for (const n of Object.values(model.N)) if (n.sceneId === sid) visitNode(n.id);
    };
    const visitNode = id => {
      if (!model.N[id] || removeNodes.has(id)) return;
      removeNodes.add(id);
      if (model.N[id].detailSceneId) visitScene(model.N[id].detailSceneId);
    };
    for (const id of ids) visitNode(id);
    const removePorts = new Set(Object.values(model.P).filter(p => removeNodes.has(p.nodeId)).map(p => p.id));
    const removeEdges = new Set(Object.values(model.E).filter(e => removePorts.has(e.sourcePortId) || removePorts.has(e.targetPortId)).map(e => e.id));
    const unmapped = Object.values(model.P).filter(p => !removePorts.has(p.id) && removePorts.has(p.parentPortId)).map(p => p.id);
    for (const eid of removeEdges) delete model.E[eid];
    for (const pid of removePorts) delete model.P[pid];
    for (const pid of unmapped) delete model.P[pid].parentPortId;
    for (const id of removeNodes) delete model.N[id];
    for (const [sid, s] of Object.entries(model.S)) if (s.ownerNodeId && removeNodes.has(s.ownerNodeId)) removeScenes.add(sid);
    for (const sid of removeScenes) delete model.S[sid];
    validateModel(model);
    return { nodes: [...removeNodes], scenes: [...removeScenes], edges: removeEdges.size, unmapped };
  }


  // 输出严格符合官方 schema/project.schema.json 的标准图；不能承载的扩展列入 report。
  function toStandardGraph(originalGraph, model, layout, cameras) {
    const { N, P, E, S } = model;
    const nodes = {}, ports = {}, edges = {}, scenes = {}, groups = {};
    const cleanRef = r => {
      const out = { rootId: r.rootId || 'ff', path: String(r.path).replaceAll('\\', '/'), revision: String(r.revision || '3663836') };
      if (r.symbol !== undefined) out.symbol = String(r.symbol);
      if (r.line !== undefined) out.line = Math.max(1, Math.round(r.line));
      if (r.endLine !== undefined) { out.endLine = Math.max(out.line || 1, Math.round(r.endLine)); if (!out.line) out.line = out.endLine; }
      return out;
    };
    for (const n of Object.values(N)) {
      const meta = structuredClone(n.metadata || {});
      if (meta.explanation) meta.explanation = {
        receives: String(meta.explanation.receives || '待补充'),
        process: String(meta.explanation.process || '待补充'),
        produces: String(meta.explanation.produces || '待补充'),
        decisions: Array.isArray(meta.explanation.decisions) ? meta.explanation.decisions.slice(0, 50).map(String) : []
      };
      if (meta.boardTone && !['amber', 'teal', 'slate'].includes(meta.boardTone)) delete meta.boardTone;
      const st = ['implemented', 'design', 'unverified'].includes(n.status) ? n.status : 'unverified';
      nodes[n.id] = { id: n.id, label: String(n.label || n.id).slice(0, 200), kind: String(n.kind || 'algorithm').slice(0, 80), status: st, description: String(n.description || ''), sourceRefs: (n.sourceRefs || []).map(cleanRef).filter(r => !r.path.includes('..')), metadata: meta, sceneId: n.sceneId };
      if (n.detailSceneId && S[n.detailSceneId]?.ownerNodeId === n.id) nodes[n.id].detailSceneId = n.detailSceneId;
      if (n.groupId && model.G[n.groupId]?.sceneId === n.sceneId) nodes[n.id].groupId = n.groupId;
    }
    for (const p of Object.values(P)) {
      const np = { id: p.id, nodeId: p.nodeId, direction: p.direction === 'output' ? 'output' : 'input', label: String(p.label || p.id).slice(0, 200), dataType: String(p.dataType || p.type || 'unknown'), unit: String(p.unit || ''), shape: String(p.shape || ''), coordinateFrame: String(p.coordinateFrame || ''), order: Number.isInteger(p.order) ? p.order : 0, description: String(p.description || ''), multiplicity: p.multiplicity === 'many' ? 'many' : 'one' };
      if (p.parentPortId && P[p.parentPortId]) np.parentPortId = p.parentPortId;
      ports[p.id] = np;
    }
    for (const e of Object.values(E)) {
      let kind = ['data', 'control', 'transition', 'force'].includes(e.kind) ? e.kind : (e.kind === 'state' ? 'transition' : 'data');
      if (kind === 'transition') { ports[e.sourcePortId].dataType = 'bool'; ports[e.targetPortId].dataType = 'bool'; }
      edges[e.id] = { id: e.id, sourcePortId: e.sourcePortId, targetPortId: e.targetPortId, label: String(e.label || ports[e.sourcePortId].label || ''), kind, condition: String(e.condition || ''), description: String(e.description || '') };
    }
    const inCount = {}; for (const e of Object.values(edges)) inCount[e.targetPortId] = (inCount[e.targetPortId] || 0) + 1;
    for (const [pid, nIn] of Object.entries(inCount)) if (ports[pid]?.direction === 'input' && nIn > 1) ports[pid].multiplicity = 'many';
    for (const s of Object.values(S)) {
      scenes[s.id] = { id: s.id, label: String(s.label || s.id).slice(0, 200), description: String(s.description || '') };
      if (s.ownerNodeId && nodes[s.ownerNodeId]) scenes[s.id].ownerNodeId = s.ownerNodeId;
    }
    for (const g of Object.values(model.G || {})) {
      if (!S[g.sceneId]) continue;
      groups[g.id] = { id: g.id, label: String(g.label || g.id), description: String(g.description || ''), sceneId: g.sceneId };
      if (g.parentGroupId && model.G[g.parentGroupId]?.sceneId === g.sceneId) groups[g.id].parentGroupId = g.parentGroupId;
    }
    // 用户视觉分组映射为 v2 group / groupId / view.groups；每节点至多归属一个组。
    for (const n of Object.values(nodes)) if (n.groupId && !groups[n.groupId]) delete n.groupId;
    const vGroups = {}, vNodes = {}, vEdges = {}, vScenes = {};
    for (const [id, n] of Object.entries(nodes)) {
      const lp = layout?.pos?.[id] || { x: 0, y: 0, w: 300, h: 260 };
      vNodes[id] = { position: { x: Number(lp.x) || 0, y: Number(lp.y) || 0 }, width: Math.max(180, Math.min(2000, Number(lp.w) || 300)), height: Math.max(80, Math.min(4000, Number(lp.h) || 260)) };
    }
    for (const g of Object.values(groups)) {
      const members = Object.values(nodes).filter(n => n.sceneId === g.sceneId && n.groupId === g.id);
      if (members.length) {
        const x = Math.min(...members.map(m => vNodes[m.id].position.x)), y = Math.min(...members.map(m => vNodes[m.id].position.y));
        const x2 = Math.max(...members.map(m => vNodes[m.id].position.x + vNodes[m.id].width)), y2 = Math.max(...members.map(m => vNodes[m.id].position.y + vNodes[m.id].height));
          vGroups[g.id] = { position: { x: x - 24, y: y - 40 }, width: Math.max(240, x2 - x + 48), height: Math.max(120, y2 - y + 64), collapsed: false };
      } else vGroups[g.id] = { position: { x: 0, y: 0 }, width: 600, height: 300, collapsed: false };
    }
    for (const ug of layout?.groups || []) {
      const members = ug.nodeIds.filter(id => nodes[id]);
      if (!members.length) continue;
      const sceneId = nodes[members[0]].sceneId, gid = uniqueId(String(ug.id || 'ug').replace(/[^A-Za-z0-9_-]/g, '_'), groups);
      groups[gid] = { id: gid, label: String(ug.name || '分组').slice(0, 100), description: '', sceneId };
      for (const mid of members) if (nodes[mid].sceneId === sceneId && !nodes[mid].groupId) nodes[mid].groupId = gid;
      const gm = members.filter(id => nodes[id].groupId === gid), x = Math.min(...gm.map(id => vNodes[id].position.x)), y = Math.min(...gm.map(id => vNodes[id].position.y));
      const x2 = Math.max(...gm.map(id => vNodes[id].position.x + vNodes[id].width)), y2 = Math.max(...gm.map(id => vNodes[id].position.y + vNodes[id].height));
      vGroups[gid] = { position: { x: x - 24, y: y - 40 }, width: Math.max(240, x2 - x + 48), height: Math.max(120, y2 - y + 64), collapsed: !!ug.collapsed };
    }
    for (const id of Object.keys(edges)) {
      const wps = (layout?.routes?.[id] || []).slice(0, 30).map(p => ({ x: Number(p.x) || 0, y: Number(p.y) || 0 }));
      vEdges[id] = { style: 'smoothstep', ...(wps.length ? { waypoints: wps } : {}) };
    }
    for (const id of Object.keys(scenes)) {
      const c = cameras?.[id] || { x: 0, y: 0, z: 1 };
      vScenes[id] = { viewport: { x: Number(c.x) || 0, y: Number(c.y) || 0, zoom: Math.max(.1, Math.min(4, Number(c.z) || 1)) } };
    }
    const graph = { schemaVersion: 2, projectId: String(originalGraph.projectId || 'project_wheelleg_local').replace(/[^A-Za-z0-9_-]/g, '_'), title: String(originalGraph.title || '轮腿双板工程地图').slice(0, 200), revision: Number.isInteger(originalGraph.revision) ? originalGraph.revision : 0, sourceRoots: structuredClone(originalGraph.sourceRoots || { ff: { label: 'FF_Wheelleg_C 双板工程根' } }), rootSceneId: 'root', model: { nodes, ports, edges, groups, scenes }, view: { nodes: vNodes, edges: vEdges, groups: vGroups, scenes: vScenes } };
    return { graph, report: { standardGroupsCount: Object.keys(groups).length, routesWrittenToViewEdgesWaypoints: true, camerasWrittenToViewScenes: true, omittedRuntimeOnlyFields: ['运行期轨迹追踪状态、悬停/字段预览状态、localStorage 内部键、测试鼠标轨迹', '节点自定义 metadata 已保留在 model.metadata（符合 v2 自由 metadata 约束）'] } };
  }

  global.MapModel = { build, scenePath, validateModel, createNode, createSubgraph, addPortToNode, portImpact, deletePortFromNode, connectPorts, deleteNodesCascade, defaultLayout, modelToGraph, toStandardGraph };
})(window);
