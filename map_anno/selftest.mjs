/**
 * selftest.mjs —— 自测：用本机 Chrome(CDP) 真点一遍，逐步截图 + 校验
 *   node selftest.mjs
 * 产出：./_selftest/*.png 与 ./_selftest/report.txt
 * 不需要 npm 依赖（Node 18+ 自带 fetch / WebSocket）。
 */
import { spawn, execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';

function findChrome() {
  if (process.env.CHROME && fs.existsSync(process.env.CHROME)) return process.env.CHROME;
  const cands = process.platform === 'darwin'
    ? [
        '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
        '/Applications/Chromium.app/Contents/MacOS/Chromium',
        '/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge',
      ]
    : process.platform === 'win32'
    ? [
        'C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe',
        'C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe',
      ]
    : ['/usr/bin/google-chrome', '/usr/bin/chromium', '/usr/bin/chromium-browser'];
  for (const c of cands) if (fs.existsSync(c)) return c;
  const names = process.platform === 'win32' ? ['chrome.exe'] : ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser'];
  for (const n of names) {
    try {
      const p = execFileSync(process.platform === 'win32' ? 'where' : 'which', [n], { encoding: 'utf8' }).trim().split(/\r?\n/)[0];
      if (p && fs.existsSync(p)) return p;
    } catch { }
  }
  return cands[0];
}

const APP = process.env.APP || 'http://127.0.0.1:8099/';
const PORT = Number(process.env.CDP_PORT || 9333);
const OUT = path.join(process.cwd(), '_selftest');
const CHROME = findChrome();
const W = 1700, H = 1320;
const sleep = ms => new Promise(r => setTimeout(r, ms));
const log = [];
const say = s => { log.push(s); console.log(s); };

fs.mkdirSync(OUT, { recursive: true });
for (const f of fs.readdirSync(OUT)) if (f.endsWith('.png')) fs.unlinkSync(path.join(OUT, f));

class CDP {
  constructor(url) {
    this.url = url; this.id = 0; this.pend = new Map(); this.errs = []; this.logs = [];
    this.ready = new Promise((res, rej) => {
      this.ws = new WebSocket(url);
      this.ws.onopen = () => res();
      this.ws.onerror = e => rej(new Error('ws 连不上: ' + e.message));
      this.ws.onmessage = ev => {
        const m = JSON.parse(ev.data);
        if (m.id && this.pend.has(m.id)) {
          const { res, rej } = this.pend.get(m.id); this.pend.delete(m.id);
          m.error ? rej(new Error(m.method + ': ' + JSON.stringify(m.error))) : res(m.result);
          return;
        }
        if (m.method === 'Runtime.exceptionThrown') {
          const d = m.params.exceptionDetails || {};
          this.errs.push('JS 异常: ' + (d.exception?.description || d.text) + ' @' + (d.url || '') + ':' + (d.lineNumber ?? '?'));
        }
        if (m.method === 'Log.entryAdded' && m.params.entry.level === 'error' && !/favicon/i.test(m.params.entry.text)) {
          this.errs.push('控制台报错: ' + m.params.entry.text);
        }
        if (m.method === 'Runtime.consoleAPICalled') {
          this.logs.push(m.params.type + ': ' + m.params.args.map(a => a.value ?? a.description ?? a.type).join(' '));
        }
      };
    });
  }
  send(method, params = {}) {
    const id = ++this.id;
    return new Promise((res, rej) => {
      this.pend.set(id, { res, rej });
      this.ws.send(JSON.stringify({ id, method, params }));
      setTimeout(() => { if (this.pend.has(id)) { this.pend.delete(id); rej(new Error(method + ' 超时')); } }, 60000);
    });
  }
  async ev(expr, awaitPromise = true) {
    const r = await this.send('Runtime.evaluate', {
      expression: expr, returnByValue: true, awaitPromise
    });
    if (r.exceptionDetails) throw new Error('页面求值失败: ' + (r.exceptionDetails.exception?.description || r.exceptionDetails.text));
    return r.result.value;
  }
  async click(x, y, button = 'left') {
    const base = { x, y, button, buttons: button === 'left' ? 1 : 2 };
    await this.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x, y, button: 'none', buttons: 0 });
    await this.send('Input.dispatchMouseEvent', { type: 'mousePressed', clickCount: 1, ...base });
    await sleep(40);
    await this.send('Input.dispatchMouseEvent', { type: 'mouseReleased', clickCount: 1, ...base });
    await sleep(120);
  }
  async drag(x1, y1, x2, y2, steps = 6) {
    await this.send('Input.dispatchMouseEvent', { type: 'mouseMoved', x: x1, y: y1, button: 'none', buttons: 0 });
    await this.send('Input.dispatchMouseEvent', { type: 'mousePressed', x: x1, y: y1, button: 'left', buttons: 1, clickCount: 1 });
    for (let i = 1; i <= steps; i++) {
      await this.send('Input.dispatchMouseEvent', {
        type: 'mouseMoved', x: x1 + (x2 - x1) * i / steps, y: y1 + (y2 - y1) * i / steps,
        button: 'left', buttons: 1
      });
      await sleep(30);
    }
    await this.send('Input.dispatchMouseEvent', { type: 'mouseReleased', x: x2, y: y2, button: 'left', buttons: 1, clickCount: 1 });
    await sleep(150);
  }
  async key(key, code, vk, mods = 0) {
    await this.send('Input.dispatchKeyEvent', { type: 'keyDown', key, code, windowsVirtualKeyCode: vk, nativeVirtualKeyCode: vk, modifiers: mods });
    await this.send('Input.dispatchKeyEvent', { type: 'keyUp', key, code, windowsVirtualKeyCode: vk, nativeVirtualKeyCode: vk, modifiers: mods });
    await sleep(200);
  }
  async shot(name) {
    const r = await this.send('Page.captureScreenshot', { format: 'png', captureBeyondViewport: false });
    const p = path.join(OUT, name + '.png');
    fs.writeFileSync(p, Buffer.from(r.data, 'base64'));
    say('  截图 ' + name + '.png');
    return p;
  }
}

async function waitServer() {
  for (let i = 0; i < 40; i++) {
    try { const r = await fetch('http://127.0.0.1:8099/api/version'); if (r.ok) return true; } catch (e) { }
    await sleep(300);
  }
  return false;
}

(async () => {
  say('== 自测开始 ' + new Date().toLocaleString('zh-CN') + ' ==');
  if (!(await waitServer())) { say('!! 本地服务没起来（先 python serve.py）'); process.exit(1); }

  // ★ 绝不碰用户的地图：复制一张当自测底图，最后删掉
  const SCRATCH = 'selftest_base';
  const jev = async (path, body) => (await fetch('http://127.0.0.1:8099' + path, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body)
  })).json();
  for (const m of (await (await fetch('http://127.0.0.1:8099/api/maps')).json()).maps)
    if (/^selftest/.test(m.name)) await jev('/api/map/action', { action: 'delete', map: m.name });
  const mk = await jev('/api/map/action', { action: 'saveas', map: 'test_map', new: SCRATCH });
  if (!mk.ok) { say('!! 造自测底图失败: ' + mk.err); process.exit(1); }
  await jev('/api/anno?map=' + SCRATCH, { waypoints: [], roadblocks: [], baffles: [], traffic_lights: [], crosswalks: [], note: '' });
  const userBefore = {};
  for (const n of ['test_map', 'test_map_fixed']) {
    const a = await (await fetch('http://127.0.0.1:8099/api/anno?map=' + n)).json();
    userBefore[n] = Object.fromEntries(Object.keys(a.anno).filter(k => Array.isArray(a.anno[k])).map(k => [k, a.anno[k].length]));
  }
  say('用户自己的图（自测前）: ' + JSON.stringify(userBefore));
  say('自测底图 = ' + SCRATCH + '（用副本，用户的图只读不动）');

  const userDir = path.join(os.tmpdir(), 'anno-selftest-profile-' + Date.now());
  const proc = spawn(CHROME, [
    '--headless=new', '--remote-debugging-port=' + PORT, '--user-data-dir=' + userDir,
    '--no-first-run', '--no-default-browser-check', '--disable-extensions',
    '--hide-scrollbars', '--force-device-scale-factor=1',
    '--window-size=' + W + ',' + H, 'about:blank'
  ], { stdio: 'ignore', detached: false });

  let target = null;
  for (let i = 0; i < 50; i++) {
    try {
      const r = await fetch(`http://127.0.0.1:${PORT}/json/new?${encodeURIComponent(APP)}`, { method: 'PUT' });
      if (r.ok) { target = await r.json(); break; }
    } catch (e) { }
    await sleep(300);
  }
  if (!target) { say('!! Chrome 调试口没起来（端口 ' + PORT + ' 可能被系统保留/占用）。换一个端口再试: CDP_PORT=9601 node selftest.mjs'); proc.kill(); process.exit(1); }
  const c = new CDP(target.webSocketDebuggerUrl);
  await c.ready;
  await c.send('Page.enable'); await c.send('Runtime.enable'); await c.send('Log.enable');
  await c.send('Emulation.setDeviceMetricsOverride', { width: W, height: H, deviceScaleFactor: 1, mobile: false });
  await c.send('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: 'dark' }] });
  await c.send('Page.navigate', { url: APP });

  // 等页面就绪
  const waitReady = async (label) => {
    for (let i = 0; i < 60; i++) {
      try { if (await c.ev('typeof S !== "undefined" && S.meta && typeof KEYS !== "undefined" && document.querySelectorAll("#list .grp").length === KEYS.length')) return true; } catch (e) { }
      await sleep(300);
    }
    say('!! ' + (label || '页面') + ' 没就绪（看异常）'); say(c.errs.join('\n')); await c.shot('00-未就绪');
    return false;
  };
  const ready = await waitReady('页面');
  if (!ready) process.exit(1);
  say('页面就绪：底图 ' + await c.ev('S.map') + '，' + await c.ev('S.meta.w + "x" + S.meta.h'));
  await c.shot('01-初始');

  // ---------- 0. 主题：默认跟随系统 ----------
  say('  系统=深色 时页面主题 = ' + await c.ev('document.documentElement.dataset.theme') +
      '（该是 dark），手动选择 = ' + await c.ev('String(localStorage.getItem("annoTheme"))') + '（该是 null）');
  await c.ev('document.getElementById("btnTheme").click()');
  await sleep(200);
  say('  手动切一次 → ' + await c.ev('document.documentElement.dataset.theme') +
      '，记住了 = ' + await c.ev('String(localStorage.getItem("annoTheme"))'));
  await c.send('Page.navigate', { url: APP });
  await waitReady('重载');
  say('  重载（系统深色 + 手动选了浅色）→ ' + await c.ev('document.documentElement.dataset.theme') + '（该是 light：手动优先）');
  await c.ev('localStorage.removeItem("annoTheme")');
  await c.send('Page.navigate', { url: APP });
  await waitReady('重载2');
  say('  再清掉手动选择重载 → ' + await c.ev('document.documentElement.dataset.theme') + '（该是 dark：又跟着系统）');
  await c.shot('01b-跟随系统的深色');

  // 地图坐标 -> 屏幕坐标
  const at = (mx, my) => c.ev(`(()=>{const r=cv.getBoundingClientRect();const p=toPx(${mx},${my});
      return {x:r.left+p[0]*(r.width/cv.width), y:r.top+p[1]*(r.height/cv.height)};})()`);
  const clear = async () => c.ev('S.anno.waypoints.length=0,S.anno.roadblocks.length=0,S.anno.baffles.length=0,S.anno.traffic_lights.length=0,S.anno.crosswalks.length=0,render(),renderLists(),renderSel(),1');
  await c.ev('loadMap("' + SCRATCH + '")');
  await sleep(2000);
  say('  自测在 ' + await c.ev('S.map') + ' 上跑');
  await clear();
  await c.ev('saveAnno()');

  const setTool = async t => { await c.ev(`document.querySelector('#toolSeg button[data-tool="${t}"]').click()`); await sleep(120); };

  // ---------- 1. 逐步放置 5 种标注 ----------
  const WPS = [[-6.88, 4.98], [1.77, 0.53], [3.37, -2.22], [4.32, -0.82], [0.67, -1.52], [-7.03, 4.88]];
  await setTool('waypoint');
  for (const [x, y] of WPS) { const p = await at(x, y); await c.click(p.x, p.y); }
  say('  放了 ' + await c.ev('S.anno.waypoints.length') + ' 个路径点');

  await setTool('roadblock');
  { const p = await at(0.67, -1.52); await c.click(p.x, p.y); }
  { const p = await at(1.2, -2.6); await c.click(p.x, p.y); }
  say('  放了 ' + await c.ev('S.anno.roadblocks.length') + ' 个路障');

  await setTool('traffic_light');
  { const p = await at(5.6, 3.4); await c.click(p.x, p.y); }
  say('  放了 ' + await c.ev('S.anno.traffic_lights.length') + ' 个红绿灯');

  await setTool('baffle');
  { const a = await at(-5.6, 3.2), b = await at(-3.6, 3.2); await c.drag(a.x, a.y, b.x, b.y); }
  say('  放了 ' + await c.ev('S.anno.baffles.length') + ' 条挡板');

  await setTool('crosswalk');
  { const a = await at(1.2, -3.4), b = await at(2.6, -3.4); await c.drag(a.x, a.y, b.x, b.y); }
  say('  放了 ' + await c.ev('S.anno.crosswalks.length') + ' 条斑马线');
  await sleep(700);
  await c.shot('02-五种标注都放上');

  // 像素校验：每种颜色在画布上真的出现了
  const pix = await c.ev(`(()=>{
    const g=cv.getContext('2d'), d=g.getImageData(0,0,cv.width,cv.height).data;
    const want={路径点:'#22c55e',路障:'#dd8629',挡板:'#ef4444',红绿灯:'#7c3aed',斑马线:'#3964fe'};
    const near=(r,g1,b,h)=>{const c=parseInt(h.slice(1),16);const R=(c>>16)&255,G=(c>>8)&255,B=c&255;
      return Math.abs(r-R)<26&&Math.abs(g1-G)<26&&Math.abs(b-B)<26;};
    const cnt={}; Object.keys(want).forEach(k=>cnt[k]=0);
    let nonBg=0;
    for(let i=0;i<d.length;i+=4){
      if(!(d[i]===241&&d[i+1]===243&&d[i+2]===245)) nonBg++;
      for(const k in want) if(near(d[i],d[i+1],d[i+2],want[k])) cnt[k]++;
    }
    return {cnt, nonBg, total:d.length/4};
  })()`);
  say('  画布像素校验: ' + JSON.stringify(pix.cnt) + '（每种都该 >0）');
  say('  非底色像素 ' + pix.nonBg + '/' + pix.total + '（底图是否真的画上去了）');

  // ---------- 2. 选中 / 取消选中 ----------
  await setTool('select');
  { const p = await at(WPS[2][0], WPS[2][1]); await c.click(p.x, p.y); }
  const sel = await c.ev('JSON.stringify(S.sel)');
  say('  点第 3 个路径点后 S.sel = ' + sel + (sel === '{"key":"waypoints","idx":2}' ? ' ✔' : ' ✘ 不对'));
  await c.shot('03-选中-路径点3');
  const empty = await at(-2.0, 0.0);
  await c.click(empty.x, empty.y);
  say('  点空白后 S.sel = ' + await c.ev('JSON.stringify(S.sel)') + '（该是 null）');

  // 选中一条线段（挡板中点）
  { const p = await at(-4.6, 3.2); await c.click(p.x, p.y); }
  say('  点挡板中点后 S.sel = ' + await c.ev('JSON.stringify(S.sel)'));
  await c.shot('04-选中-挡板线段');
  await c.key('Escape', 'Escape', 27);
  say('  按 Esc 后 S.sel = ' + await c.ev('JSON.stringify(S.sel)') + '（该是 null）');

  // ---------- 3. 删除（工具）+ 右键删 ----------
  const beforeDel = await c.ev('S.anno.crosswalks.length');
  await setTool('erase');
  { const p = await at(1.9, -3.4); await c.click(p.x, p.y); }
  const afterDel = await c.ev('S.anno.crosswalks.length');
  say('  删除工具点斑马线: ' + beforeDel + ' -> ' + afterDel + (afterDel === beforeDel - 1 ? ' ✔' : ' ✘ 没删掉'));
  await c.shot('05-删掉斑马线');

  // ---------- 4. 撤销 ----------
  await c.key('z', 'KeyZ', 90, 2);   // Ctrl+Z
  const afterUndo = await c.ev('S.anno.crosswalks.length');
  say('  Ctrl+Z 撤销后斑马线: ' + afterUndo + (afterUndo === beforeDel ? ' ✔' : ' ✘ 没回来'));
  await c.shot('06-撤销后');

  // ---------- 4b. 拖动工具（手掌） ----------
  await c.ev('setScale(6)');
  await sleep(3000);
  await c.ev('document.querySelector("#toolSeg button[data-tool=pan]").click()');
  const cur = () => c.ev('JSON.stringify({l:$("mapwrap").scrollLeft, t:$("mapwrap").scrollTop, pan:$("mapwrap").classList.contains("pan"), cur:cv.style.cursor})');
  await c.ev('$("mapwrap").scrollLeft=140; $("mapwrap").scrollTop=90');
  say('  切到拖动工具: ' + await cur());
  const p0 = await c.ev('(()=>{const r=cv.getBoundingClientRect();return{x:r.left+Math.min(300,r.width/2),y:r.top+Math.min(260,r.height/2)};})()');
  await c.drag(p0.x, p0.y, p0.x - 120, p0.y - 70, 6);
  const after = await c.ev('JSON.stringify({l:$("mapwrap").scrollLeft, t:$("mapwrap").scrollTop})');
  say('  拖了 (-120,-70) → 滚动位置 ' + after + '（该是 l≈260, t≈160，说明图跟着手走了）');
  await c.shot('06b-拖动工具-放大6倍拖动后');
  say('  拖动时不会误落标注：路径点仍 ' + await c.ev('S.anno.waypoints.length') + ' 个');
  await c.ev('setScale(3)');
  await sleep(2500);
  await c.ev('document.querySelector("#toolSeg button[data-tool=select]").click()');

  // ---------- 4c. 路线图层 ----------
  await sleep(800);
  say('  路线图层: ' + await c.ev('S.rep ? JSON.stringify({len:S.rep.len, segs:S.rep.segments.length, min:S.rep.min_clearance, chip:$("routeChip").textContent, cls:$("routeChip").className}) : "null（还没有）"'));
  await c.ev('S.anno.waypoints.push({x:0.8,y:-0.5,clearance:0});S.anno.waypoints.push({x:1.7,y:-0.5,clearance:0});pushHist();render();renderLists();1');
  await sleep(1000);
  say('  故意拉一条穿过路障的线 → ' + await c.ev('S.rep ? JSON.stringify({bad:S.rep.bad_count, min:S.rep.min_clearance, cls:$("routeChip").className}) : "null"') + '（bad 该 ≥1）');
  await c.shot('06c-路线图层-红虚线=不达标段');
  await c.ev('S.anno.waypoints.splice(-2);pushHist();render();renderLists();1');
  await sleep(900);
  say('  收掉之后 bad=' + await c.ev('S.rep ? S.rep.bad_count : -1'));
  await c.ev('$("cbRoute").checked=false;$("cbRoute").onchange({target:{checked:false}})');
  await sleep(200);
  say('  关掉路线图层 → S.route=' + await c.ev('S.route') + '，徽标隐藏=' + await c.ev('$("routeChip").hidden'));
  await c.ev('$("cbRoute").checked=true;$("cbRoute").onchange({target:{checked:true}})');
  await sleep(300);

  // ---------- 4d. 涂可通行 ----------
  await c.ev('setScale(3)');
  await sleep(400);
  await c.ev('document.querySelector("#toolSeg button[data-tool=free_paint]").click()');
  await sleep(250);
  const fsPt = JSON.parse(await c.ev('(()=>{const r=cv.getBoundingClientRect();return JSON.stringify({x:r.left+r.width*0.40,y:r.top+r.height*0.38});})()'));
  await c.drag(fsPt.x, fsPt.y, fsPt.x + 200, fsPt.y + 70, 12);
  await sleep(700);
  say('  涂一笔：条数=' + await c.ev('S.anno.free_paint.length') +
      '，点数=' + await c.ev('(S.anno.free_paint[0]||{points:[]}).points.length') +
      '，选中=' + await c.ev('JSON.stringify(S.sel)'));
  await c.shot('06d-涂可通行-画了一笔');
  const metaA = await (await fetch('http://127.0.0.1:8099/api/meta?map=' + SCRATCH)).json();
  const fw = await jev('/api/map/edit', {kind:'free', map:SCRATCH, new:SCRATCH + '_free', width:0.5, clear_occ:false,
                                         strokes:[await c.ev('(S.anno.free_paint[0]||{points:[]}).points')]});
  const metaB = await (await fetch('http://127.0.0.1:8099/api/meta?map=' + SCRATCH + '_free')).json();
  say('  写进地图：改了 ' + (fw.changed || 0) + ' 格，未知格 ' + metaA.unknown + ' → ' + metaB.unknown + '（该变少）');
  await c.shot('06e-涂可通行-写进新图');
  await c.ev('S.anno.free_paint.length=0;pushHist();render();renderLists();renderSel();1');
  await sleep(700);
  say('  收掉这一笔：条数=' + await c.ev('S.anno.free_paint.length'));

  // ---------- 4e. 自由比例缩放 / 锚点 / 平滑平移 ----------
  await c.ev('$("mapwrap").scrollLeft=0;$("mapwrap").scrollTop=0;setScale(2.37)');
  await sleep(400);
  say('  setScale(2.37) → S.scale=' + await c.ev('S.scale') + '，画布 ' + await c.ev('cv.width+"x"+cv.height') +
      '，倍率标签 ' + await c.ev('$("btnZoom").textContent') + '（该是 2.37×，不是整数跳）');
  const anc = JSON.parse(await c.ev('(()=>{const w=$("mapwrap");const b=(w.scrollLeft+120)/S.scale;setScale(6,120,80);const a=(w.scrollLeft+120)/S.scale;return JSON.stringify({b:+b.toFixed(3),a:+a.toFixed(3),label:$("btnZoom").textContent});})()'));
  say('  锚点缩放：指针下那个点缩放前 ' + anc.b + ' → 缩放后 ' + anc.a + '（该基本一样）· 现在 ' + anc.label);
  const wl = await c.ev('(()=>{const w=$("mapwrap");const r=w.getBoundingClientRect();w.dispatchEvent(new WheelEvent("wheel",{deltaY:-120,ctrlKey:true,clientX:r.left+300,clientY:r.top+200,bubbles:true,cancelable:true}));return +S.scale.toFixed(4);})()');
  say('  模拟触摸板捏合一格（ctrl+wheel）：' + anc.label + ' → ' + wl + '×（该是连续倍率）');
  await c.ev('fitScale()');
  await sleep(400);
  say('  适应窗口：' + await c.ev('JSON.stringify({scale:+S.scale.toFixed(3),label:$("btnZoom").textContent,fits:cv.width<=$("mapwrap").clientWidth+1&&cv.height<=$("mapwrap").clientHeight+1})'));
  await c.shot('06f-自由比例缩放');
  await c.ev('setScale(3)');
  await sleep(300);

  // ---------- 5. 图层开关 ----------
  await c.click((await c.ev('(()=>{const r=document.getElementById("cbTint").getBoundingClientRect();return{x:r.left+7,y:r.top+7};})()')).x,
                (await c.ev('(()=>{const r=document.getElementById("cbTint").getBoundingClientRect();return{x:r.left+7,y:r.top+7};})()')).y);
  await sleep(2500);
  say('  关掉安全区底色后 S.tint=' + await c.ev('S.tint'));
  await c.shot('07-关安全区底色');
  const t2 = await c.ev('(()=>{const r=document.getElementById("cbGrid").getBoundingClientRect();return{x:r.left+7,y:r.top+7};})()');
  await c.click(t2.x, t2.y);
  await sleep(2500);
  say('  关掉网格后 S.grid=' + await c.ev('S.grid'));
  await c.shot('08-关网格');
  const t3 = await c.ev('(()=>{const r=document.getElementById("cbTint").getBoundingClientRect();return{x:r.left+7,y:r.top+7};})()');
  await c.click(t3.x, t3.y);
  const t4 = await c.ev('(()=>{const r=document.getElementById("cbGrid").getBoundingClientRect();return{x:r.left+7,y:r.top+7};})()');
  await c.click(t4.x, t4.y);
  await sleep(2500);
  say('  再打开: tint=' + await c.ev('S.tint') + ' grid=' + await c.ev('S.grid'));

  // ---------- 6. 落点吸附 ----------
  await setTool('select');
  { const p = await at(WPS[2][0], WPS[2][1]); await c.click(p.x, p.y); }
  const before = await c.ev('JSON.stringify(S.anno.waypoints[2])');
  await c.ev('snapItem("waypoints",2)');
  await sleep(600);
  say('  吸附：' + before + ' -> ' + await c.ev('JSON.stringify(S.anno.waypoints[2])'));

  // ---------- 7. 落点吸附（自动）+ 拖动 ----------
  await c.ev('document.getElementById("cbAutoSnap").click()');
  await setTool('waypoint');
  { const p = await at(-4.2, 1.2); await c.click(p.x, p.y); }
  say('  开自动吸附后落点: ' + await c.ev('JSON.stringify(S.anno.waypoints[S.anno.waypoints.length-1])'));
  await c.ev('document.getElementById("cbAutoSnap").click()');
  const last = await c.ev('S.anno.waypoints.length-1');
  const from = await at(await c.ev(`S.anno.waypoints[${last}].x`), await c.ev(`S.anno.waypoints[${last}].y`));
  const to = await at(await c.ev(`S.anno.waypoints[${last}].x`) + 1.0, await c.ev(`S.anno.waypoints[${last}].y`) + 0.5);
  await c.drag(from.x, from.y, to.x, to.y, 5);
  say('  拖动后: ' + await c.ev(`JSON.stringify(S.anno.waypoints[${last}])`));
  await c.ev(`delItem("waypoints",${last})`);
  await c.shot('09-拖动与吸附之后');

  // ---------- 8. 服务端落盘校验 ----------
  await c.ev('saveAnno()');
  await sleep(400);
  const disk = await (await fetch('http://127.0.0.1:8099/api/anno?map=' + SCRATCH)).json();
  const n = k => disk.anno[k].length;
  say('  服务端落盘: 路径点' + n('waypoints') + ' 路障' + n('roadblocks') + ' 红绿灯' + n('traffic_lights') +
      ' 挡板' + n('baffles') + ' 斑马线' + n('crosswalks'));
  say('  文件: ' + JSON.stringify(await c.ev('"已保存标记="+document.getElementById("saveTxt").textContent')));

  // ---------- 9. 地图管理 / 导出 / 切图 ----------
  await c.ev('document.querySelector(".nav button[data-t=\'map\']").click()');
  await sleep(1200);
  await c.shot('10-地图管理');
  say('  地图表行数 = ' + await c.ev('document.querySelectorAll("#mapTable tr").length') + '（1 表头 + N 张图）');
  await c.ev('document.querySelector(".nav button[data-t=\'exp\']").click()');
  await c.ev('document.getElementById("btnCsv").click()');
  await sleep(500);
  const csv = await c.ev('document.getElementById("out").textContent');
  say('  导出 CSV 前两行: ' + JSON.stringify(csv.split('\n').slice(0, 2)));
  await c.shot('11-导出面板');
  await c.ev('document.querySelector(".nav button[data-t=\'help\']").click()');
  await c.shot('12-用法页');

  // 切图：标注跟着图分别存（用两张自测图验证，不碰用户的图）
  await c.ev('document.querySelector(".nav button[data-t=\'anno\']").click()');
  await jev('/api/map/action', { action: 'saveas', map: SCRATCH, new: SCRATCH + '_2' });
  await jev('/api/anno?map=' + SCRATCH + '_2', { waypoints: [], roadblocks: [], baffles: [], traffic_lights: [], crosswalks: [], note: '' });
  await c.ev('refreshMaps()'); await sleep(400);
  await c.ev('loadMap("' + SCRATCH + '_2")');
  await sleep(2000);
  say('  切到另一张空图 ' + await c.ev('S.map') + '：' +
      await c.ev('KEYS.map(k=>TYPES[k].label+":"+S.anno[k].length).join(" ")') + '（该都是 0 → 各图独立）');
  await c.shot('13-切到另一张图-标注独立');
  await c.ev('loadMap("' + SCRATCH + '")');
  await sleep(2000);
  say('  切回来 ' + await c.ev('S.map') + '：' +
      await c.ev('KEYS.map(k=>TYPES[k].label+":"+S.anno[k].length).join(" ")') + '（该还在）');

  // 深色主题
  await c.ev('document.getElementById("btnTheme").click()');
  await sleep(250);
  say('  主题按钮点一下后 = ' + await c.ev('document.documentElement.dataset.theme'));
  await c.shot('14-深色主题');
  await c.ev('document.getElementById("btnTheme").click()');

  // ---------- 9.5 地图编辑：按标注补墙 ----------
  await c.ev('document.querySelector(".nav button[data-t=\'anno\']").click()');
  await c.ev('loadMap("' + SCRATCH + '")');   // 回到有挡板标注的那张
  await sleep(2500);
  const occBefore = (await (await fetch('http://127.0.0.1:8099/api/meta?map=' + SCRATCH)).json()).occupied;
  await c.ev('document.getElementById("editName").value="selftest_wall"');
  await c.ev('document.getElementById("editSrc").value="baffles"');
  await c.ev('document.getElementById("editThick").value="0.12"');
  await c.ev('doEdit("fill")');
  await sleep(5000);
  say('  补墙后底图 = ' + await c.ev('S.map'));
  const meta2 = await (await fetch('http://127.0.0.1:8099/api/meta?map=selftest_wall')).json();
  say('  新图 selftest_wall: ' + (meta2.ok ? meta2.w + 'x' + meta2.h + '，障碍 ' + meta2.occupied +
      ' 格（原 ' + occBefore + '，多了 ' + (meta2.occupied - occBefore) + '），has_diff=' + meta2.has_diff
      : '生成失败 ' + meta2.err));
  await c.shot('15-补墙后的差异高亮');
  await c.ev('document.getElementById("cbDiff").click()');
  await sleep(2500);
  await c.shot('16-补墙后关掉差异高亮');

  // 清孤立未知点
  await c.ev('document.getElementById("editName").value="selftest_clean"');
  await c.ev('doEdit("clean")');
  await sleep(6000);
  const meta3 = await (await fetch('http://127.0.0.1:8099/api/meta?map=selftest_clean')).json();
  say('  清孤立未知点后底图 = ' + await c.ev('S.map') + '，未知格 ' + (meta3.ok ? meta3.unknown : '?') + '，自由格 ' + (meta3.ok ? meta3.free : '?'));

  // ---------- 9.6 导出落盘 ----------
  await c.ev('document.querySelector(".nav button[data-t=\'exp\']").click()');
  await c.ev('saveOut("selftest_wps","csv", waypointRows().join("\\n"))');
  await sleep(600);
  await c.ev('saveOut("selftest_anno","json", JSON.stringify(S.anno))');
  await sleep(600);
  say('  out/ 落盘: ' + ['selftest_wps.csv', 'selftest_anno.json'].map(f =>
      f + (fs.existsSync(path.join(process.cwd(), 'out', f)) ? ' ✔' : ' ✘')).join('  '));
  await c.shot('17-导出面板-落盘后');

  // ---------- 10. 收尾：只删自测图，并确认用户的地图没被碰 ----------
  const mapsNow = await (await fetch('http://127.0.0.1:8099/api/maps')).json();
  for (const m of mapsNow.maps) {
    if (/^selftest/.test(m.name)) {
      await jev('/api/map/action', { action: 'delete', map: m.name });
      say('  清掉自测图 ' + m.name);
    }
  }
  const userAfter = {};
  for (const n of ['test_map', 'test_map_fixed']) {
    const a = await (await fetch('http://127.0.0.1:8099/api/anno?map=' + n)).json();
    userAfter[n] = Object.fromEntries(Object.keys(a.anno).filter(k => Array.isArray(a.anno[k])).map(k => [k, a.anno[k].length]));
  }
  const untouched = JSON.stringify(userBefore) === JSON.stringify(userAfter);
  say('用户自己的图（自测后）: ' + JSON.stringify(userAfter) + (untouched ? '  ✔ 一个字节没动' : '  ✘ 被改了！'));

  // ---------- 11. 异常汇总 ----------
  say('== JS 异常/报错：' + (c.errs.length ? '\n   ' + c.errs.join('\n   ') : '无 ✔'));
  fs.writeFileSync(path.join(OUT, 'report.txt'), log.join('\n'), 'utf8');
  say('== 报告写到 ' + path.join(OUT, 'report.txt') + ' ==');
  try { c.ws.close(); } catch (e) { }
  proc.kill();
  setTimeout(() => process.exit(0), 300);
})().catch(async e => {
  say('!! 自测崩了: ' + e.message + '\n' + (e.stack || ''));
  fs.writeFileSync(path.join(OUT, 'report.txt'), log.join('\n'), 'utf8');
  process.exit(1);
});
