<!doctype html><html lang="zh-CN" data-ef-accent="yellow" data-ef-ground="grid"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>双板工程地图 / WHEELLEG</title><style>/*CSS*/</style>
<body>
<header><button id="menu" aria-label="工程目录">☰</button><strong>WHEELLEG</strong><b>双板工程地图</b><div class="space"></div><button id="formal">正式固件</button><button id="bench">云台调试</button><button id="load">导入</button><button id="save">导出</button><input type="file" hidden id="file" accept=".json"></header>
<main><aside><small>// PROJECT INDEX</small><input id="search" placeholder="搜索节点、帧号、函数" aria-label="搜索"><div id="tree"></div><div id="stat"></div></aside>
<section><nav><button id="back" title="上一级 Esc">←</button><div id="crumb"></div><div class="space"></div><button id="undo" title="撤销 Ctrl Z">↶</button><button id="redo" title="重做 Ctrl Y">↷</button><button id="group">分组</button><button id="layers">图层</button></nav>
<div id="stage"><div id="sky"></div><div id="grid"></div><div id="art"></div><div id="ruler"></div>
<div id="world"></div><div id="box" hidden></div>
<div id="depth"></div><div id="palette" hidden></div><div id="detail" hidden></div>
<div id="controls"><button id="minus">−</button><output id="zoom"></output><button id="plus">＋</button><button id="fit">适应画布</button></div><svg id="mini" viewBox="0 0 160 92"></svg>
</div><footer><span id="status"></span><span>双击深入　/　拖动平移　/　Shift 框选　/　Esc 返回</span></footer>
</section></main><dialog><button id="close">关闭 ×</button><div id="source"></div></dialog>
<script>/*JS*/</script></body></html>
