/* 原创背景线稿与地层纹理：仅作空间定位装饰，不表示机械尺寸，不连接任何端口。 */
(function () {
  const NS = 'http://www.w3.org/2000/svg';
  function el(tag, attrs) {
    const n = document.createElementNS(NS, tag);
    for (const [k, v] of Object.entries(attrs || {})) n.setAttribute(k, v);
    return n;
  }

  // 开式等高线（从画布边界进、从边界出，不画闭合山丘）
  function openStrata(seed, lines, amp) {
    const g = el('g', { fill: 'none', stroke: 'currentColor', 'stroke-width': '1' });
    for (let i = 0; i < lines; i++) {
      const base = (i / (lines - 1)) * 1200;
      let d = '';
      for (let x = -60; x <= 1660; x += 24) {
        const y = base + Math.sin(x / 240 + i * 0.42 + seed) * amp + Math.cos(x / 97 - i * 0.21 + seed) * (amp * 0.32);
        d += (x === -60 ? 'M' : 'L') + x.toFixed(1) + ',' + y.toFixed(1);
      }
      g.appendChild(el('path', { d, 'stroke-opacity': i % 5 === 0 ? '1.8' : '1', style: i % 5 === 0 ? 'stroke-width:1.5px' : '' }));
    }
    return g;
  }

  function buildLineArt() {
    // 上层：云台俯仰轴与相机外壳原创线稿（裁出左缘，像铺在台面上的工程图）
    const up = document.createElementNS(NS, 'svg');
    up.setAttribute('viewBox', '0 0 1600 1000');
    up.setAttribute('preserveAspectRatio', 'xMidYMax slice');
    up.setAttribute('class', 'draft-svg');
    const gUp = el('g', { fill: 'none', stroke: 'currentColor', 'stroke-width': '1.3', 'stroke-opacity': '0.2' });
    // 左侧俯仰支架与相机轮廓（部分被画布左缘裁掉）
    const cam = el('g', { transform: 'translate(-40, 120)' });
    cam.appendChild(el('path', { d: 'M-60 210 H250 L320 260 V470 L250 520 H-60' }));
    cam.appendChild(el('path', { d: 'M40 210 V130 H290 V210' }));
    cam.appendChild(el('circle', { cx: 190, cy: 365, r: 118 }));
    cam.appendChild(el('circle', { cx: 190, cy: 365, r: 86 }));
    cam.appendChild(el('circle', { cx: 190, cy: 365, r: 58 }));
    // 俯仰轴刻度弧
    cam.appendChild(el('path', { d: 'M190 190 A175 175 0 0 1 365 365', 'stroke-dasharray': '4 6' }));
    for (let a = -90; a <= 15; a += 5) {
      const r1 = 175, r2 = a % 15 === 0 ? 193 : 183, rad = (a * Math.PI) / 180;
      const x1 = 190 + r1 * Math.cos(rad), y1 = 365 + r1 * Math.sin(rad);
      const x2 = 190 + r2 * Math.cos(rad), y2 = 365 + r2 * Math.sin(rad);
      cam.appendChild(el('line', { x1, y1, x2, y2 }));
    }
    // 云台旋转参考弧（右侧远处，大笔触低对比）
    cam.appendChild(el('path', { d: 'M720 640 A420 420 0 0 1 1560 640' }));
    cam.appendChild(el('path', { d: 'M760 640 A380 380 0 0 1 1520 640', 'stroke-opacity': '0.5' }));
    gUp.appendChild(cam);
    up.appendChild(gUp);

    // 下层：腿杆折线与车轮截面原创线稿（底盘右侧与左侧外缘）
    const down = document.createElementNS(NS, 'svg');
    down.setAttribute('viewBox', '0 0 1600 1000');
    down.setAttribute('preserveAspectRatio', 'xMidYMin slice');
    down.setAttribute('class', 'draft-svg');
    const gDn = el('g', { fill: 'none', stroke: 'currentColor', 'stroke-width': '1.4', 'stroke-opacity': '0.22' });
    for (const [cx, mirror] of [[1370, 1], [-120, -1]]) {
      const leg = el('g', { transform: `translate(${cx}, 0) scale(${mirror}, 1)` });
      // 五连杆/串联腿杆简化折线 + 轮毂截面
      leg.appendChild(el('path', { d: 'M-90 -20 L-60 180 L90 390 L20 610' }));
      leg.appendChild(el('path', { d: 'M110 -20 L110 165 L210 370 L20 610' }));
      leg.appendChild(el('path', { d: 'M-60 180 L110 165 M90 390 L210 370', 'stroke-opacity': '0.5' }));
      leg.appendChild(el('circle', { cx: -60, cy: 180, r: 26 }));
      leg.appendChild(el('circle', { cx: 110, cy: 165, r: 26 }));
      leg.appendChild(el('circle', { cx: 150, cy: 425, r: 74 }));
      leg.appendChild(el('circle', { cx: 20, cy: 610, r: 118 }));
      leg.appendChild(el('circle', { cx: 20, cy: 610, r: 92 }));
      leg.appendChild(el('circle', { cx: 20, cy: 610, r: 38 }));
      for (let a = 0; a < 360; a += 45) {
        const rad = (a * Math.PI) / 180;
        leg.appendChild(el('line', {
          x1: 20 + 38 * Math.cos(rad), y1: 610 + 38 * Math.sin(rad),
          x2: 20 + 92 * Math.cos(rad), y2: 610 + 92 * Math.sin(rad), 'stroke-opacity': '0.55'
        }));
      }
      gDn.appendChild(leg);
    }
    down.appendChild(gDn);

    // 坐标网与剖切纹（调试模式下显现）
    function gridOverlay() {
      const s = document.createElementNS(NS, 'svg');
      s.setAttribute('viewBox', '0 0 1600 1000');
      s.setAttribute('preserveAspectRatio', 'none');
      s.setAttribute('class', 'draft-svg bg-grid');
      s.style.opacity = '0';
      const g = el('g', { stroke: 'currentColor', 'stroke-width': '1', 'stroke-opacity': '0.12' });
      for (let x = 0; x <= 1600; x += 40) g.appendChild(el('line', { x1: x, y1: 0, x2: x, y2: 1000 }));
      for (let y = 0; y <= 1000; y += 40) g.appendChild(el('line', { x1: 0, y1: y, x2: 1600, y2: y }));
      s.appendChild(g);
      return s;
    }

    return { up, down, openStrata, gridOverlay };
  }

  window.MapLineArt = { buildLineArt };
})();
