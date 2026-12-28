<!doctype html>
<html lang="zh-CN" data-ef-accent="yellow" data-ef-paper="cool" data-ef-cut="standard" data-ef-ground="grid" data-ef-density="standard" data-ef-motion="calm">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="color-scheme" content="light dark">
<title>双板工程地图 · 候选版 / WHEELLEG</title>
<style>/*CSS*/</style>
</head>
<body>
<div class="tri-strip" aria-hidden="true"><i></i><i></i><i></i></div>
<header id="commandbar">
  <button id="tree-toggle" class="cmd-btn" aria-label="打开或收起工程树" title="工程树">☰</button>
  <div class="brand"><b>WHEELLEG</b><span>双板工程地图</span><em>候选版</em></div>
  <div class="mode-switch" role="group" aria-label="固件文档视图">
    <button id="mode-formal" data-mode-btn="formal" class="active" aria-pressed="true">正式固件</button>
    <button id="mode-bench" data-mode-btn="bench" aria-pressed="false">云台调试</button>
  </div>
  <span id="save-state" class="save-state" role="status">本地已保存</span>
  <div class="cmd-spacer"></div>
  <button id="edit-toggle" class="cmd-btn" aria-pressed="false">浏览模式</button>
  <button id="import-btn" class="cmd-btn">导入</button>
  <button id="export-package" class="cmd-btn">导出工程包</button>
  <button id="export-graph" class="cmd-btn">标准图</button>
  <button id="still-toggle" class="cmd-btn" aria-pressed="false" title="减弱动效">稳</button>
  <input type="file" id="file-input" accept=".json,application/json" hidden>
</header>

<div id="workspace">
  <aside id="tree-panel" aria-label="工程树与搜索">
    <div class="panel-eyebrow">// PROJECT INDEX</div>
    <div class="search-box"><input id="search" type="search" placeholder="搜索节点、端口、函数、帧号" autocomplete="off" aria-label="全局搜索"><kbd>Ctrl F</kbd></div>
    <div id="search-meta" class="search-meta">输入关键词定位到真实路径，不自动改变固件模式</div>
    <div id="channel-section">
      <div class="section-label">// CAN1 FRAMES <span>6 条已核链路</span></div>
      <div id="channel-rail"></div>
    </div>
    <div id="tree" role="tree" aria-label="场景与节点"></div>
    <div class="tree-bottom">
      <div class="section-label">// BOOKMARKS & RECENT</div>
      <div id="quick-lists"></div>
      <div id="project-stat"></div>
    </div>
  </aside>

  <section id="center">
    <nav id="contextbar" aria-label="路径与编辑工具">
      <div class="crumb-tools">
        <button id="nav-back" class="icon-btn" title="返回上次镜头 / 浏览位置" aria-label="返回上次镜头">⇠</button>
        <button id="back" class="icon-btn" title="上一级（Esc）" aria-label="返回上一级">←</button>
        <div id="breadcrumbs"></div>
        <div id="depth-hud"><span class="hud-eyebrow">D</span><b id="depth-value">+0.00</b><span id="layer-value">L 00</span><div class="hud-actions"><button data-depth-focus="upper" title="聚焦云台">云台</button><button data-depth-focus="zero" title="回到零截面">0</button><button data-depth-focus="lower" title="聚焦底盘">底盘</button></div></div>
      </div>
      <div class="edit-tools">
        <button id="undo" title="撤销 Ctrl Z" disabled>撤销</button>
        <button id="redo" title="重做 Ctrl Y / Ctrl Shift Z" disabled>重做</button>
        <button id="new-node" class="edit-only-btn" title="在当前场景新建节点">新建</button>
        <button id="new-subgraph" title="为选中节点创建或进入语义子图">子图</button>
        <button id="duplicate-node" title="复制选中节点">复制</button>
        <button id="delete-node" class="danger-btn" title="删除前列出影响">删除</button>
        <span class="tool-sep"></span>
        <button id="select-all" title="全选当前层">全选</button>
        <button id="align" title="左对齐选中节点">对齐</button>
        <button id="distribute" title="水平等距选中节点">等距</button>
        <button id="lock-selection" title="锁定或解锁选中节点">锁定</button>
        <button id="group" title="将选中节点编组">编组</button>
        <button id="ungroup" title="解组">解组</button>
        <span class="tool-sep"></span>
        <button id="bookmark-btn" title="收藏当前场景或节点">书签</button>
        <button id="return-search" hidden>返回搜索</button>
        <button id="layers-btn" aria-expanded="false">图层 ▾</button>
      </div>
    </nav>

    <div id="body-split">
      <div id="stage" tabindex="0" aria-label="工程画布：空白左键拖动平移，滚轮缩放">
        <div id="sky"></div>
        <div id="art-far"></div>
        <div id="grid"></div>
        <div id="art-mid"></div>
        <div id="world">
          <svg id="wires" aria-hidden="true"></svg>
          <div id="groups-layer"></div>
          <div id="can-section"></div>
          <div id="nodes-layer"></div>
          <div id="waypoints-layer"></div>
        </div>
        <svg id="wire-preview" aria-hidden="true"></svg>
        <div id="marquee" hidden></div>

        <svg id="depth-ruler" viewBox="0 0 42 360" aria-label="空间深度标尺"></svg>

        <div id="travel-banner" hidden></div>
        <div id="sim-banner" hidden></div>
        <div id="mode-notice" hidden></div>

        <div id="zoom-controls" class="floating-bar">
          <button id="zoom-out" aria-label="缩小">−</button><output id="zoom">100%</output><button id="zoom-in" aria-label="放大">＋</button>
          <button id="fit" title="适应本层（F）">适应</button><button id="fit-selection" title="适应选中">选区</button>
          <button id="snap-toggle" title="8px 网格吸附，Alt 临时绕过" aria-pressed="false">8px</button>
          <button id="reset-layout" title="仅恢复默认节点布局，不重置镜头">恢复布局</button>
        </div>
        <div id="minimap-box"><div class="mini-label">// MINIMAP</div><svg id="minimap" viewBox="0 0 180 108" aria-label="缩略图与小地图视口"></svg></div>
        <div id="layers-pop" hidden></div>
        <div id="toast" role="status" aria-live="polite"></div>
      </div>
      <aside id="detail" aria-label="检查器" hidden></aside>
    </div>
    <footer id="statusbar">
      <span id="save-detail">本地已保存</span>
      <span id="scene-stat"></span>
      <span id="cursor-coord">X 0 │ Y 0</span>
      <span class="status-tip">空白拖动平移 │ 滚轮指针缩放 │ 双击进入 │ Esc 逐层退出</span>
    </footer>
  </section>
</div>

<dialog id="modal" aria-labelledby="modal-title">
  <div class="dialog-head"><div><div class="panel-eyebrow" id="modal-eyebrow">// SOURCE</div><h2 id="modal-title"></h2></div><button data-action="close-modal" class="icon-btn" aria-label="关闭弹窗">×</button></div>
  <div id="modal-body"></div>
</dialog>
<script>/*JS*/</script>
</body>
</html>
