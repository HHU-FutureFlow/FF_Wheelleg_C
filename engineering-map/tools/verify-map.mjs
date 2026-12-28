#!/usr/bin/env node
/**
 * 双板工程地图离线页自动验收脚本（Playwright + Edge/Chromium）
 * 用法（在 FF_Wheelleg_C 根目录执行）：
 *   node engineering-map/tools/verify-map.mjs              # 跑 39 项断言 + 多视口/场景截图
 *   node engineering-map/tools/verify-map.mjs --record     # 额外录制跨板追踪与模式切换视频
 * 说明：只打开本地 HTML（file:// 离线），不连接任何设备、不修改工程数据。
 */
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const mapDir = path.resolve(here, '..');
const repoRoot = path.resolve(here, '..', '..');

function loadPlaywright() {
  const req = createRequire(import.meta.url);
  const candidates = [
    'playwright',
    path.join(repoRoot, '..', 'wheelleg-graph-demo', 'node_modules', 'playwright'),
  ];
  for (const c of candidates) {
    try { return req(c); } catch {}
  }
  throw new Error('未找到 playwright，请在 wheelleg-graph-demo 目录 npm install 后重试');
}
const { chromium } = loadPlaywright();

const outDir = path.join(mapDir, '验收');
const shotDir = path.join(outDir, 'screenshots');
fs.mkdirSync(shotDir, { recursive: true });

const htmlPath = path.join(mapDir, '双板工程地图.html');
const url = 'file:///' + htmlPath.replace(/\\/g, '/').replace(/ /g, '%20').replace(/#/g, '%23');

const results = [];
function check(name, ok, detail = '') {
  results.push({ name, ok: !!ok, detail });
  console.log((ok ? 'PASS' : 'FAIL') + ' | ' + name + (detail ? ' | ' + detail : ''));
}

function attachErrorWatch(page) {
  const errs = [];
  page.on('pageerror', e => errs.push('pageerror: ' + e.message));
  page.on('console', m => { if (m.type() === 'error') errs.push('console.error: ' + m.text()); });
  return errs;
}

const dValue = page => page.evaluate(() => window.__mapApp.state.depthD);
async function waitDSettled(page) {
  await page.waitForFunction(() => {
    const s = window.__mapApp.state;
    return Math.abs(s.depthD - s.targetD) < 0.01;
  }, null, { timeout: 4000 });
  await page.waitForTimeout(80);
}

let browser;
try {
  browser = await chromium.launch({ channel: 'msedge', headless: true });
} catch {
  browser = await chromium.launch({ headless: true });
}

for (const [w, h] of [[1920, 1080], [1440, 900], [1366, 768], [390, 844]]) {
  const ctx = await browser.newContext({ viewport: { width: w, height: h }, hasTouch: w < 960, isMobile: w < 640 });
  const page = await ctx.newPage();
  const errs = attachErrorWatch(page);
  await page.goto(url);
  await page.waitForTimeout(600);
  const metrics = await page.evaluate(() => ({
    sw: document.documentElement.scrollWidth, iw: window.innerWidth,
    cmdH: document.getElementById('cmdbar').getBoundingClientRect().height,
    footH: document.getElementById('statusbar').getBoundingClientRect().height,
    inspW: document.getElementById('inspector').getBoundingClientRect().width,
  }));
  check(`视口 ${w}x${h} 无横向溢出`, metrics.sw <= metrics.iw + 1, JSON.stringify(metrics));
  check(`视口 ${w}x${h} 零 JS/控制台错误`, errs.length === 0, errs.join(' ; '));
  if (w === 1920 || w === 1366) await page.screenshot({ path: path.join(shotDir, `overview-formal-${w}x${h}.png`) });
  if (w === 390) {
    await page.tap('#frame-315');
    await page.waitForTimeout(400);
    await page.screenshot({ path: path.join(shotDir, 'mobile-390-frame315.png') });
    const drawerTxt = await page.locator('#inspector').innerText();
    check('手机端点选 0x315 后抽屉显示详情', drawerTxt.includes('0x315') && drawerTxt.includes('字段对照'), '');
  }
  await ctx.close();
}

{
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 } });
  const page = await ctx.newPage();
  const errs = attachErrorWatch(page);
  await page.goto(url);
  await page.waitForTimeout(500);
  const init = await page.evaluate(() => ({
    mode: document.documentElement.dataset.mode,
    sel: window.__mapApp.state.selected.type,
    d: window.__mapApp.state.depthD,
    guide: document.querySelector('.lead-guide')?.textContent,
  }));
  check('A-首次打开默认正式、无选择、D=0', init.mode === 'formal' && init.sel === 'none' && init.d === 0 && init.guide.includes('选一条帧'), JSON.stringify(init));

  const boards = await page.evaluate(() => {
    const pb = document.getElementById('node-pitch').getBoundingClientRect();
    const yb = document.getElementById('node-yaw').getBoundingClientRect();
    const bb = document.getElementById('bus-band').getBoundingClientRect();
    return { pitchAbove: (pb.top + pb.bottom) / 2 < bb.top, yawBelow: (yb.top + yb.bottom) / 2 > bb.bottom };
  });
  check('A-云台板控制 Pitch（上幅）、底盘板控制 Yaw（下幅）', boards.pitchAbove && boards.yawBelow, JSON.stringify(boards));

  await page.click('#node-yaw'); await page.waitForTimeout(150);
  check('A-点 Yaw 模块显示所属板与控制信息', (await page.locator('#panel').innerText()).includes('底盘板'));
  await page.keyboard.press('Escape'); await page.waitForTimeout(150);
  await page.click('#node-pitch'); await page.waitForTimeout(150);
  check('A-点 Pitch 模块显示云台板', (await page.locator('#panel').innerText()).includes('云台板'));
  await page.click('#btn-home'); await waitDSettled(page);

  await page.click('#frame-315'); await page.waitForTimeout(450);
  const f315 = await page.locator('#panel').innerText();
  check('A-选 0x315 同屏看到发送、接收与方向', f315.includes('云台板') && f315.includes('底盘板') && f315.includes('下行'), '');
  check('A-字段条在零截面旁展开', await page.locator('#field-ribbon.open').isVisible());
  await page.screenshot({ path: path.join(shotDir, 'A-frame-315-locked.png') });

  await page.click('[data-vm="wire"]'); await page.waitForTimeout(120);
  check('A-帧封装模式显示字节偏移', (await page.locator('#panel').innerText()).includes('@'));
  await page.click('[data-vm="sink"]'); await page.waitForTimeout(120);
  await page.locator('#panel [data-fieldidx="0"]').click(); await page.waitForTimeout(120);
  check('A-接收析出模式点字段只强调相关消费者', await page.evaluate(() => window.__mapApp.state.selectedField === 0));

  const dBeforeSrc = await dValue(page);
  await page.locator('#panel [data-traced="rx"]').first().click();
  await waitDSettled(page);
  const dAfterRx = await dValue(page);
  check('A-沿方向跨板追踪到底盘（D 变负）', dAfterRx < -0.8, `before=${dBeforeSrc.toFixed(2)} after=${dAfterRx.toFixed(2)}`);
  await page.screenshot({ path: path.join(shotDir, 'A-traced-to-chassis-RX.png') });
  const rxBtns = await page.locator('#panel .src-btn').count();
  check('A-检查器列出 TX/RX/消费源码入口', rxBtns >= 2, `count=${rxBtns}`);
  await page.locator('#panel .src-btn', { hasText: '接收回调' }).first().click();
  await page.waitForTimeout(250);
  const dAtCode = await dValue(page);
  const codeTxt = await page.locator('#panel').innerText();
  check('A-定位到接收函数源码且 D 不被拉回', codeTxt.includes('源码 / L') && Math.abs(dAtCode - dAfterRx) < 0.01, `dBefore=${dAfterRx.toFixed(2)} dCode=${dAtCode.toFixed(2)}`);
  check('A-源码摘录带真实行号高亮', await page.locator('.excerpt .ln.hl').count() > 0);
  await page.screenshot({ path: path.join(shotDir, 'A-source-code.png') });

  await page.keyboard.press('Escape'); await page.waitForTimeout(150);
  check('A-Esc 从源码退回帧层而非总览', await page.evaluate(() => window.__mapApp.state.selected.type === 'frame' && window.__mapApp.state.selected.id === '315'));
  await page.click('#btn-return-prev'); await page.waitForTimeout(150);
  check('A-返回上一端恢复先前视点', Math.abs(await dValue(page) - dBeforeSrc) < 0.05, `restored D=${(await dValue(page)).toFixed(2)}`);
  await page.click('#btn-home'); await waitDSettled(page);
  check('A-一键总览回 D=0 且无选中', Math.abs(await dValue(page)) < 0.01 && await page.evaluate(() => window.__mapApp.state.selected.type === 'none'));
  check('A-全程零 JS 错误', errs.length === 0, errs.join(' ; '));
  await ctx.close();
}

{
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 } });
  const page = await ctx.newPage();
  const errs = attachErrorWatch(page);
  await page.goto(url); await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(shotDir, 'overview-formal-1440x900.png') });

  await page.click('#btn-bench'); await page.waitForTimeout(700);
  check('B-切到调试固件 bench-gimbal 与明暗反转', await page.evaluate(() => document.documentElement.dataset.mode === 'bench' && document.getElementById('build-target-v').textContent === 'bench-gimbal'));
  await page.click('#bus-label-btn'); await page.waitForTimeout(500);
  await page.screenshot({ path: path.join(shotDir, 'overview-bench-1440x900.png') });

  await page.click('#frame-319'); await page.waitForTimeout(350);
  const p319 = await page.locator('#panel').innerText();
  check('B-选 0x319 旁浮出关联帧 0x317', p319.includes('0x317') && p319.includes('关联'), '');
  await page.click('#btn-pairalign');
  await page.locator('#panel .field-card', { hasText: 'seq' }).first().click().catch(() => {});
  await page.waitForTimeout(150);
  check('B-点序号字段触发配对对齐高亮', (await page.locator('#panel').innerText()).includes('配对字段对齐'));
  await page.click('#btn-cond'); await page.waitForTimeout(250);
  const condTxt = await page.locator('#panel').innerText();
  check('B-查看条件标注条件示意且说明角度保留与本地估算（非撤力）', condTxt.includes('条件示意') && condTxt.includes('本地估算') && condTxt.includes('角度'), '');
  await page.evaluate(() => { const el = document.querySelector('#panel .field-list'); if (el) document.getElementById('insp-scroll').scrollTop = Math.max(0, el.offsetTop - 60); });
  await page.waitForTimeout(150);
  await page.screenshot({ path: path.join(shotDir, 'B-bench-319-pair-align.png') });

  await page.locator('[data-condvis="ff_fallback"]').first().click();
  await page.waitForTimeout(300);
  await page.evaluate(() => { const el = document.getElementById('insp-scroll'); if (el) el.scrollTop = Math.max(0, el.scrollHeight - el.clientHeight - 120); });
  await page.waitForTimeout(200);
  await page.screenshot({ path: path.join(shotDir, 'B-bench-319-pair-conditions.png') });
  check('B-全程零 JS 错误', errs.length === 0, errs.join(' ; '));
  await ctx.close();
}

{
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 } });
  const page = await ctx.newPage();
  const errs = attachErrorWatch(page);
  await page.goto(url); await page.waitForTimeout(400);
  await page.click('#frame-315'); await page.waitForTimeout(150);
  await page.click('#btn-bench'); await page.waitForTimeout(650);
  check('C-共有帧 0x315 切构建保持锁定（同 ID）', await page.evaluate(() => window.__mapApp.state.selected.type === 'frame' && window.__mapApp.state.selected.id === '315'));

  await page.click('#frame-31D'); await page.waitForTimeout(250);
  const t31d = await page.locator('#panel').innerText();
  check('C-0x31D 为底盘向上发往云台', t31d.includes('上行') && t31d.includes('底盘板'));
  await page.locator('#panel [data-traced="rx"]').first().click();
  await waitDSettled(page);
  check('C-0x31D 自下向上追踪后 D>0 且焦点在 RX', await page.evaluate(() => window.__mapApp.state.depthD > 0.5 && window.__mapApp.state.focusEnd === 'rx'));
  const dAtUp = await dValue(page);
  await page.click('#btn-formal'); await page.waitForTimeout(650);
  const backFormal = await page.locator('#panel').innerText();
  check('C-切回正式留在同区域并提示当前路径未启用', backFormal.includes('当前构建未启用') && Math.abs(await dValue(page) - dAtUp) < 0.05 && await page.evaluate(() => window.__mapApp.state.selected.id === '31D'));
  await page.screenshot({ path: path.join(shotDir, 'C-unavailable-31D-in-formal.png') });

  await page.click('#frame-31B'); await page.waitForTimeout(150);
  check('C-正式下选 0x31B 不冒充成 0x312', await page.evaluate(() => window.__mapApp.state.selected.id === '31B'));
  await page.click('#btn-home'); await waitDSettled(page);
  check('C-一键总览随时恢复', await page.evaluate(() => window.__mapApp.state.selected.type === 'none' && Math.abs(window.__mapApp.state.depthD) < 0.01));
  check('C-全程零 JS 错误', errs.length === 0, errs.join(' ; '));
  await ctx.close();
}

{
  const ctx = await browser.newContext({ viewport: { width: 1366, height: 768 }, reducedMotion: 'reduce' });
  const page = await ctx.newPage();
  await page.goto(url); await page.waitForTimeout(200);
  await page.click('#btn-bench');
  await page.click('#frame-317');
  await page.locator('#panel [data-traced="rx"]').first().click();
  const dNow = await dValue(page);
  const animName = await page.locator('#links-svg path').first().evaluate(el => getComputedStyle(el).animationName).catch(() => 'none');
  check('减少动态效果：追踪瞬时完成且无脉冲动画', dNow < -0.5 && (animName === 'none' || animName === ''), `d=${dNow}`);
  await page.keyboard.press('Tab');
  const outline = await page.evaluate(() => {
    const el = document.activeElement;
    if (!el) return '';
    const s = getComputedStyle(el);
    return s.outlineStyle + ' ' + s.outlineWidth;
  });
  check('键盘焦点可见轮廓', outline.includes('solid') && !outline.startsWith('none'), outline);
  await ctx.close();
}

if (process.argv.includes('--record')) {
  const vidDir = fs.mkdtempSync(path.join(os.tmpdir(), 'wheelleg-map-vid-'));
  const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 }, recordVideo: { dir: vidDir, size: { width: 1440, height: 900 } } });
  const page = await ctx.newPage();
  await page.goto(url); await page.waitForTimeout(1200);
  await page.hover('#frame-315'); await page.waitForTimeout(700);
  await page.click('#frame-315'); await page.waitForTimeout(1000);
  await page.click('#field-ribbon [data-rvm="wire"]'); await page.waitForTimeout(1000);
  await page.click('#field-ribbon [data-rvm="sink"]'); await page.waitForTimeout(900);
  await page.click('#field-ribbon [data-rfield="0"]'); await page.waitForTimeout(900);
  await page.locator('#panel [data-traced="rx"]').first().click(); await page.waitForTimeout(1400);
  await page.locator('#panel .src-btn', { hasText: '接收回调' }).first().click(); await page.waitForTimeout(1400);
  await page.keyboard.press('Escape'); await page.waitForTimeout(600);
  await page.click('#btn-home'); await page.waitForTimeout(900);
  await page.click('#btn-bench'); await page.waitForTimeout(1200);
  await page.click('#frame-317'); await page.waitForTimeout(800);
  await page.click('#frame-319'); await page.waitForTimeout(700);
  await page.click('#btn-pairalign'); await page.waitForTimeout(800);
  await page.click('#btn-cond'); await page.waitForTimeout(1200);
  await page.click('#btn-home'); await page.waitForTimeout(800);
  await page.click('#frame-31D'); await page.waitForTimeout(700);
  await page.locator('#panel [data-traced="rx"]').first().click(); await page.waitForTimeout(1500);
  await page.click('#btn-formal'); await page.waitForTimeout(1400);
  await page.click('#btn-home'); await page.waitForTimeout(900);
  const video = page.video();
  await ctx.close();
  if (video) {
    const vp = await video.path();
    fs.copyFileSync(vp, path.join(outDir, '跨板追踪与模式切换-录屏.webm'));
    console.log('视频已保存到', path.join(outDir, '跨板追踪与模式切换-录屏.webm'));
  }
  fs.rmSync(vidDir, { recursive: true, force: true });
}

await browser.close();

const passCount = results.filter(r => r.ok).length;
const summary = { total: results.length, passed: passCount, failed: results.length - passCount, results };
fs.writeFileSync(path.join(outDir, 'verification-results.json'), JSON.stringify(summary, null, 2), 'utf8');
console.log(`\nSUMMARY: ${passCount}/${results.length} passed`);
process.exit(summary.failed > 0 ? 1 : 0);
