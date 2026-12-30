/* JLinkScope Workbench interactions: dockable plots, tuning desk and Keil jobs. */
(() => {
  'use strict';

  const $ = (s, root = document) => root.querySelector(s);
  const $$ = (s, root = document) => Array.from(root.querySelectorAll(s));
  const QS = new URLSearchParams(location.search);
  const POPUP = QS.get('popup') === '1';
  document.body.classList.add('workbench');
  if (POPUP) document.body.classList.add('popup-scope');

  function node(tag, cls, html) {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    if (html !== undefined) e.innerHTML = html;
    return e;
  }

  // ---------- Compact command deck ----------
  const topRow = $('.top-row');
  const viewTools = $('.view-tools');
  const quickMotor = node('div', 'quick-motor',
    '<input id="topSpdRef" type="number" value="3000" step="100" title="顶部快捷目标转速">' +
    '<span class="unit">rpm</span>' +
    '<button onclick="writeMotor(\'spd_ref\',Number(document.getElementById(\'topSpdRef\').value))">写入</button>' +
    '<button class="primary" onclick="writeMotor(\'run_req\',1)">启动</button>' +
    '<button class="danger" onclick="writeMotor(\'run_req\',0)">停机</button>');
  const quickBuild = node('div', 'build-quick',
    '<button id="btnQuickBuild" title="先增量编译，通过后自动停机、烧录、重载符号并重连">编译并烧录</button>' +
    '<span id="buildQuickState">就绪</span>');
  if (topRow && viewTools) {
    topRow.insertBefore(quickMotor, viewTools);
    topRow.insertBefore(quickBuild, viewTools);
  }
  $('#btnQuickBuild').addEventListener('click', () => startBuild('build_flash'));

  // ---------- Sidebar workspaces ----------
  const sidebar = $('.sidebar');
  const originalCards = $$(':scope > .card-sec', sidebar);
  const tabs = node('div', 'side-tabs',
    '<button class="side-tab active" data-tab="channels">通道</button>' +
    '<button class="side-tab" data-tab="tuning">调参</button>' +
    '<button class="side-tab" data-tab="capture">采集</button>' +
    '<button class="side-tab" data-tab="project">工程</button>');
  sidebar.insertBefore(tabs, sidebar.firstChild);
  const tabMap = new Map();
  if (originalCards[0]) tabMap.set(originalCards[0], 'channels');
  if (originalCards[1]) tabMap.set(originalCards[1], 'channels');
  if (originalCards[2]) tabMap.set(originalCards[2], 'tuning');
  if (originalCards[3]) tabMap.set(originalCards[3], 'capture');
  if (originalCards[4]) tabMap.set(originalCards[4], 'capture');
  if (originalCards[5]) tabMap.set(originalCards[5], 'capture');

  const tuneCard = node('section', 'card-sec', `
    <div class="sec-h"><span>在线调参台</span><span class="badge">RAM 实时生效</span></div>
    <div class="tune-toolbar">
      <input id="tuneSearch" placeholder="搜索参数名 / 中文说明">
      <select id="tuneGroup"><option value="all">全部分组</option><option value="fav">仅收藏</option><option>运行</option><option>电流环</option><option>霍尔角度</option><option>校准</option><option>自定义</option></select>
    </div>
    <div class="tune-actions">
      <button id="tuneRefresh">读取当前值</button><button id="tuneWriteDirty" class="primary">写入全部修改</button>
      <button id="tuneAddCustom">＋ 任意变量</button><button id="tuneExport">导出</button><button id="tuneImport">导入</button>
      <input id="tuneImportFile" type="file" accept="application/json" hidden>
    </div>
    <div class="tune-table-wrap"><table class="tune-table"><thead><tr><th></th><th>参数</th><th>当前</th><th>设定</th><th>操作</th></tr></thead><tbody id="tuneBody"></tbody></table></div>
    <div class="tune-status" id="tuneStatus">输入后回车写入；± 按步长调整。收藏、分组和自定义变量会保存在本机浏览器。</div>`);
  tuneCard.dataset.workbenchTab = 'tuning';
  if (originalCards[2]) originalCards[2].after(tuneCard); else sidebar.appendChild(tuneCard);

  const buildCard = node('section', 'card-sec', `
    <div class="sec-h"><span>Keil 工程中心</span><span class="badge">UV4 CLI</span></div>
    <div class="build-status-line"><b id="buildStageText">空闲</b><span id="buildStagePill" class="build-stage-pill">就绪</span></div>
    <div class="build-progress"><div id="buildProgressBar"></div></div>
    <div class="build-msg" id="buildMessage">尚未执行构建任务</div>
    <div class="build-buttons">
      <button class="primary" data-build="build_flash">编译并烧录</button>
      <button data-build="build">仅增量编译</button><button data-build="rebuild">全部重建</button>
      <button data-build="flash">仅烧录当前 AXF</button><button data-build="rebuild_flash">重建并烧录</button>
    </div>
    <label class="hint" style="display:block"><input id="buildRestoreRun" type="checkbox"> 烧录后恢复烧录前的转速和运行状态（默认不自动启动）</label>
    <div class="tune-actions"><button id="buildCancel" class="warn" disabled>取消任务</button><button id="buildReload">刷新状态</button></div>
    <details class="build-config"><summary>工程路径、Keil 与连接设置</summary>
      <div class="build-config-grid">
        <label>UV4.exe</label><input id="cfgUv4">
        <label>工程 .uvprojx</label><input id="cfgProject">
        <label>Target</label><input id="cfgTarget">
        <label>超时 (秒)</label><input id="cfgTimeout" type="number" min="20" max="600">
      </div>
      <div class="tune-actions"><button id="buildSaveConfig">保存工程配置</button></div>
    </details>
    <pre class="build-log" id="buildLog"></pre>`);
  buildCard.dataset.workbenchTab = 'project';
  sidebar.appendChild(buildCard);

  // Keep AXF/device/connect row visible in the topbar (never hide it in collapsed tabs).
  const axfRow = $('.form-row.axf-row');
  const topbarEl = $('.topbar');
  if (axfRow && topbarEl && axfRow.parentElement !== topbarEl) {
    topbarEl.appendChild(axfRow);
  }
  // Prominent connect button on the very first toolbar row, always visible.
  if (topRow && !$('#topBtnConn')) {
    const tbc = node('button', 'primary wb-top-conn', '');
    tbc.id = 'topBtnConn';
    tbc.type = 'button';
    tbc.textContent = (typeof state !== 'undefined' && state && state.connected) ? '断开 J-Link' : '连接 J-Link';
    tbc.title = '一键连接 / 断开 J-Link（使用下方 SWD 速率与器件设置）';
    tbc.onclick = () => { if (typeof window.toggleConn === 'function') window.toggleConn(); };
    const cp = $('#connPill');
    if (cp && cp.nextSibling) topRow.insertBefore(tbc, cp.nextSibling);
    else topRow.appendChild(tbc);
  }

  let activeTab = localStorage.getItem('wbSideTab' + STG) || 'channels';
  function switchTab(name, initial = false) {
    activeTab = name;
    try { localStorage.setItem('wbSideTab' + STG, name); } catch (e) {}
    $$('.side-tab', tabs).forEach(b => b.classList.toggle('active', b.dataset.tab === name));
    $$(':scope > .card-sec', sidebar).forEach(c => {
      const tab = c.dataset.workbenchTab || tabMap.get(c);
      c.style.display = tab === name ? '' : 'none';
    });
    if (!initial && name === 'tuning') refreshTuneValues();
    if (!initial && name === 'project') pollBuildStatus(true);
  }
  $$('.side-tab', tabs).forEach(b => b.addEventListener('click', () => switchTab(b.dataset.tab)));
  switchTab(activeTab, true);
  if (POPUP) { sideVisible = false; applySideVis(); }

  // ---------- Drag a plot into a real independent browser window ----------
  function popupFeatures(pos) {
    const base = 'popup=yes,width=1220,height=840';
    if (!pos) return base;
    const left = Math.max(0, Math.round(pos.x - 50));
    const top = Math.max(0, Math.round(pos.y - 35));
    return base + ',left=' + left + ',top=' + top;
  }

  function openClonedView(groups, detach, pos) {
    const id = 'scope' + Math.random().toString(36).slice(2, 7);
    const url = location.pathname + '?view=' + encodeURIComponent(id) + '&popup=1';
    const w = window.open(url, '_blank', popupFeatures(pos));
    if (!w) { toast('浏览器拦截了弹出窗口，请允许 127.0.0.1 的弹窗', true); return; }
    uiCmd('clone_view', {target_view: id, source_view: VIEW_ID, groups: groups || null, detach: !!detach}).then(r => {
      if (!r.ok) { try { w.close(); } catch (e) {} return; }
      refreshState();
      toast(detach ? '子图已移到独立窗口（原窗口已释放该子图）' : '子图已复制到独立窗口');
    });
  }

  window.openChildWindow = function() { openClonedView(null, false); };
  window.popOutView = function() {
    const url = location.pathname + '?view=' + encodeURIComponent(VIEW_ID) + '&popup=1';
    const w = window.open(url, '_blank', 'popup=yes,width=1280,height=860');
    if (!w) toast('浏览器拦截了弹出窗口，请允许本站点弹窗', true);
  };

  function beginPlotDrag(ev, group, card) {
    if (ev.button !== 0) return;
    ev.preventDefault();
    const sx = ev.clientX, sy = ev.clientY;
    let ghost = null, dragging = false;
    const title = $('.plot-title', card).textContent;
    const move = e => {
      const dist = Math.hypot(e.clientX - sx, e.clientY - sy);
      if (!dragging && dist > 7) {
        dragging = true;
        document.body.classList.add('wb-detaching');
        card.classList.add('wb-drag-source');
        ghost = node('div', 'wb-drag-ghost', '<b>独立示波器窗口</b><span></span>');
        $('span', ghost).textContent = title + ' · 松开拖出，Ctrl=复制';
        document.body.appendChild(ghost);
      }
      if (ghost) {
        ghost.style.left = (e.clientX + 16) + 'px';
        ghost.style.top = (e.clientY + 16) + 'px';
      }
    };
    const up = e => {
      window.removeEventListener('pointermove', move, true);
      window.removeEventListener('pointerup', up, true);
      window.removeEventListener('pointercancel', up, true);
      document.body.classList.remove('wb-detaching');
      card.classList.remove('wb-drag-source');
      if (ghost) ghost.remove();
      if (dragging) openClonedView([group], !e.ctrlKey, {x: e.screenX, y: e.screenY});
    };
    window.addEventListener('pointermove', move, true);
    window.addEventListener('pointerup', up, true);
    window.addEventListener('pointercancel', up, true);
  }

  function decoratePlots() {
    for (const [key, p] of plots.entries()) {
      const card = p.card;
      if (!card || card.dataset.wbDecorated === '1') continue;
      card.dataset.wbDecorated = '1';
      const group = Number(key.split(':')[1]);
      const head = $('.plot-head', card);
      const title = $('.plot-title', head);
      const handle = node('span', 'plot-drag-handle', '⠿ 拖出');
      handle.title = '按住拖动后松开：此子图移到独立窗口；按住 Ctrl 拖动则复制';
      handle.addEventListener('pointerdown', e => beginPlotDrag(e, group, card));
      head.insertBefore(handle, title);
      const right = head.lastElementChild;
      right.classList.add('plot-actions');
      const hint = $('span.muted', right);
      if (hint) hint.textContent = '滚轮缩时间 · 框选缩放 · 双击复原';
      const pop = node('button', 'plot-pop-btn', '独立窗口');
      pop.title = '复制此子图到独立浏览器窗口（拖动左侧手柄则可移动）';
      pop.addEventListener('click', () => openClonedView([group], false));
      right.insertBefore(pop, $('.autoYBtn', right));
    }
  }
  const coreRebuildPlots = rebuildPlots;
  rebuildPlots = function() { coreRebuildPlots(); decoratePlots(); };
  decoratePlots();

  // ---------- Live parameter tuning desk ----------
  const baseParams = [
    {name:'spd_ref', label:'目标转速', group:'运行', step:100, min:-20000, max:20000, unit:'rpm'},
    {name:'run_req', label:'运行请求', group:'运行', step:1, min:0, max:1, unit:'0/1'},
    {name:'spd_en', label:'速度闭环使能', group:'运行', step:1, min:0, max:1, unit:'0/1'},
    {name:'iq_ref', label:'手动 Iq 给定', group:'运行', step:10, min:-819, max:819, unit:'counts', waveScale:1/409.6, waveUnit:'A'},
    {name:'cur_kp_q4', label:'电流环 Kp (Q4)', group:'电流环', step:1, min:0, max:10000, unit:'counts'},
    {name:'cur_ki_q8', label:'电流环 Ki (Q8)', group:'电流环', step:1, min:0, max:10000, unit:'counts'},
    {name:'decouple_user_en', label:'d/q 解耦前馈', group:'电流环', step:1, min:0, max:1, unit:'0/1'},
    {name:'hall_compensation', label:'霍尔零偏补偿', group:'霍尔角度', step:1, min:-32768, max:32767, unit:'Q16'},
    {name:'hall_adv_deg10', label:'霍尔附加提前角', group:'霍尔角度', step:1, min:-1800, max:1800, unit:'0.1°'},
    {name:'hall_sector_comp_en', label:'六扇区补偿使能', group:'霍尔角度', step:1, min:0, max:1, unit:'0/1'},
    {name:'dir_inv', label:'方向反转', group:'运行', step:1, min:0, max:1, unit:'0/1'},
    {name:'angle_mode', label:'角度模式', group:'校准', step:1, min:0, max:1, unit:'0正常/1CAL'},
    {name:'cal_rpm', label:'CAL 强拖转速', group:'校准', step:10, min:0, max:3000, unit:'rpm'},
    {name:'cal_iq_ref', label:'CAL 强拖 Iq', group:'校准', step:10, min:0, max:819, unit:'counts'}
  ];
  let customParams = [];
  let favParams = new Set(['spd_ref', 'cur_kp_q4', 'cur_ki_q8', 'hall_compensation']);
  let tuneValues = {}, tuneTimer = null;
  try { customParams = JSON.parse(localStorage.getItem('wbTuneCustom') || '[]') || []; } catch (e) {}
  try { favParams = new Set(JSON.parse(localStorage.getItem('wbTuneFav') || 'null') || Array.from(favParams)); } catch (e) {}
  const allParams = () => baseParams.concat(customParams);
  const paramDef = name => allParams.find(p => p.name === name) || {name, label:name, group:'自定义', step:1};

  function saveTunePrefs() {
    try {
      localStorage.setItem('wbTuneCustom', JSON.stringify(customParams));
      localStorage.setItem('wbTuneFav', JSON.stringify(Array.from(favParams)));
    } catch (e) {}
  }

  function visibleParams() {
    const q = $('#tuneSearch').value.trim().toLowerCase();
    const group = $('#tuneGroup').value;
    return allParams().filter(p => {
      if (group === 'fav' && !favParams.has(p.name)) return false;
      if (!['all', 'fav'].includes(group) && p.group !== group) return false;
      return !q || p.name.toLowerCase().includes(q) || (p.label || '').toLowerCase().includes(q);
    });
  }

  function renderTuneTable() {
    const list = visibleParams();
    const body = $('#tuneBody');
    if (!list.length) { body.innerHTML = '<tr><td colspan="5" style="padding:16px;text-align:center;color:#7891ab">没有匹配的参数</td></tr>'; return; }
    let html = '', lastGroup = '';
    for (const p of list) {
      if (p.group !== lastGroup && !$('#tuneSearch').value) {
        html += `<tr class="tune-group-row"><td colspan="5">${esc(p.group)}</td></tr>`;
        lastGroup = p.group;
      }
      const val = tuneValues[p.name];
      const shown = val === undefined ? '' : val;
      html += `<tr data-param="${esc(p.name)}">
        <td><button class="tune-fav ${favParams.has(p.name) ? 'on' : ''}" data-act="fav" title="收藏">★</button></td>
        <td class="tune-name"><b>${esc(p.label)}</b><code title="${esc(p.name)}">${esc(p.name)} · ${esc(p.unit || '')}</code></td>
        <td><span class="tune-current">${val === undefined ? '--' : esc(val)}</span></td>
        <td><input class="tune-input" type="number" value="${esc(shown)}" step="${Number(p.step || 1)}" data-name="${esc(p.name)}"></td>
        <td style="white-space:nowrap"><button class="tune-mini" data-act="minus">−</button><button class="tune-mini" data-act="plus">＋</button><button class="tune-mini" data-act="write" title="写入">写</button><button class="tune-mini" data-act="wave" title="加入示波器">波</button></td></tr>`;
    }
    body.innerHTML = html;
    $$('.tune-input', body).forEach(inp => {
      inp.addEventListener('input', () => inp.classList.add('dirty'));
      inp.addEventListener('keydown', e => { if (e.key === 'Enter') writeParam(inp.dataset.name); });
    });
    $$('button[data-act]', body).forEach(btn => btn.addEventListener('click', () => {
      const name = btn.closest('tr').dataset.param;
      const act = btn.dataset.act;
      if (act === 'fav') {
        if (favParams.has(name)) favParams.delete(name); else favParams.add(name);
        saveTunePrefs(); renderTuneTable();
      } else if (act === 'write') writeParam(name);
      else if (act === 'minus' || act === 'plus') stepParam(name, act === 'plus' ? 1 : -1);
      else if (act === 'wave') addParamWave(name);
    }));
  }

  async function refreshTuneValues() {
    if (activeTab !== 'tuning' || (state && state.build_running)) return;
    const names = allParams().map(p => p.name);
    try {
      const r = await req('/api/ui', 'POST', {cmd:'read', args:{names}});
      if (!r.ok) { $('#tuneStatus').textContent = '读取失败：' + (r.error || '请连接 J-Link'); return; }
      tuneValues = r.result || {};
      for (const p of allParams()) {
        const row = $(`tr[data-param="${CSS.escape(p.name)}"]`, $('#tuneBody'));
        if (!row) continue;
        const v = tuneValues[p.name];
        $('.tune-current', row).textContent = v === undefined ? '--' : v;
        const inp = $('.tune-input', row);
        if (document.activeElement !== inp && !inp.classList.contains('dirty') && v !== undefined) inp.value = v;
      }
      $('#tuneStatus').textContent = '已读取 ' + Object.keys(tuneValues).length + ' 个参数 · RAM 修改掉电不保存，需要固化的霍尔参数请使用自学习页的存 Flash 功能。';
    } catch (e) { $('#tuneStatus').textContent = '读取异常：' + e; }
  }

  function checkedParamValue(name) {
    const inp = $(`.tune-input[data-name="${CSS.escape(name)}"]`, $('#tuneBody'));
    if (!inp) return null;
    const d = paramDef(name);
    let v = Number(inp.value);
    if (!Number.isFinite(v)) { toast('请输入有效数值', true); return null; }
    if (d.min !== undefined) v = Math.max(d.min, v);
    if (d.max !== undefined) v = Math.min(d.max, v);
    inp.value = v;
    return v;
  }

  async function writeParam(name) {
    const v = checkedParamValue(name);
    if (v === null) return;
    const r = await writeMotor(name, v);
    if (!r || !r.ok) return;
    const inp = $(`.tune-input[data-name="${CSS.escape(name)}"]`, $('#tuneBody'));
    if (inp) inp.classList.remove('dirty');
    setTimeout(refreshTuneValues, 180);
  }

  function stepParam(name, dir) {
    const d = paramDef(name);
    const inp = $(`.tune-input[data-name="${CSS.escape(name)}"]`, $('#tuneBody'));
    if (!inp) return;
    const cur = Number(inp.value || tuneValues[name] || 0);
    inp.value = cur + dir * Number(d.step || 1);
    inp.classList.add('dirty');
    writeParam(name);
  }

  async function writeDirtyParams() {
    const writes = {};
    for (const inp of $$('.tune-input.dirty', $('#tuneBody'))) {
      const v = checkedParamValue(inp.dataset.name);
      if (v === null) return;
      writes[inp.dataset.name] = v;
    }
    if (!Object.keys(writes).length) { toast('没有待写入的修改'); return; }
    if (!confirm('确认写入这些 RAM 参数？\n' + Object.entries(writes).map(([k,v]) => k + '=' + v).join('\n'))) return;
    const r = await uiCmd('write', {writes});
    if (r.ok) {
      $$('.tune-input.dirty', $('#tuneBody')).forEach(i => i.classList.remove('dirty'));
      toast('已批量写入 ' + Object.keys(writes).length + ' 个参数');
      setTimeout(refreshTuneValues, 180);
    }
  }

  function addParamWave(name) {
    const d = paramDef(name);
    const list = channels.map(c => ({name:c.name, group:c.group, scale:c.scale, offset:c.offset, unit:c.unit}));
    if (!list.some(c => c.name === name)) {
      let g = 1;
      while (g <= 6 && list.some(c => c.group === g)) g++;
      if (g > 6) g = 1;
      list.push({name, group:g, scale:d.waveScale || 1, offset:0, unit:d.waveUnit || d.unit || ''});
    }
    uiCmd('set_channels', {channels:list, replace:true, start:!!(state && state.sampling)}).then(r => {
      if (r.ok) { refreshState(); toast('已把 ' + name + ' 加入示波器'); }
    });
  }

  async function addCustomParam() {
    const name = prompt('输入 AXF 中的完整变量名，例如 cur_kp_q4：');
    if (!name) return;
    const n = name.trim();
    if (allParams().some(p => p.name === n)) { toast('该参数已在调参台中'); return; }
    const r = await req('/api/symbols?q=' + encodeURIComponent(n) + '&limit=100');
    const found = r.ok && (r.result || []).find(s => s.name === n);
    if (!found) { toast('当前 AXF 中找不到变量：' + n, true); return; }
    customParams.push({name:n, label:n, group:'自定义', step:1, unit:found.type || ''});
    saveTunePrefs();
    $('#tuneGroup').value = 'all'; $('#tuneSearch').value = '';
    renderTuneTable(); refreshTuneValues();
  }

  function exportTune() {
    const payload = {version:1, saved_at:new Date().toISOString(), values:tuneValues, custom:customParams, favorites:Array.from(favParams)};
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(payload, null, 2)], {type:'application/json'}));
    a.download = 'jlinkscope_params_' + new Date().toISOString().slice(0,10) + '.json';
    a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }

  $('#tuneSearch').addEventListener('input', renderTuneTable);
  $('#tuneGroup').addEventListener('change', renderTuneTable);
  $('#tuneRefresh').addEventListener('click', refreshTuneValues);
  $('#tuneWriteDirty').addEventListener('click', writeDirtyParams);
  $('#tuneAddCustom').addEventListener('click', addCustomParam);
  $('#tuneExport').addEventListener('click', exportTune);
  $('#tuneImport').addEventListener('click', () => $('#tuneImportFile').click());
  $('#tuneImportFile').addEventListener('change', async e => {
    const file = e.target.files[0]; if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      if (Array.isArray(data.custom)) { customParams = data.custom; saveTunePrefs(); renderTuneTable(); }
      let n = 0;
      for (const [name, value] of Object.entries(data.values || {})) {
        const inp = $(`.tune-input[data-name="${CSS.escape(name)}"]`, $('#tuneBody'));
        if (inp && Number.isFinite(Number(value))) { inp.value = value; inp.classList.add('dirty'); n++; }
      }
      toast('已导入 ' + n + ' 个值到编辑框，检查后点“写入全部修改”');
    } catch (err) { toast('导入失败：' + err, true); }
    e.target.value = '';
  });
  renderTuneTable();
  tuneTimer = setInterval(refreshTuneValues, 1400);

  // ---------- Keil build/flash task UI ----------
  let buildBusy = false, buildPollTimer = null, lastBuildFinished = 0;
  $$('[data-build]', buildCard).forEach(b => b.addEventListener('click', () => startBuild(b.dataset.build)));
  $('#buildCancel').addEventListener('click', async () => {
    if (!confirm('确认取消当前 Keil 任务？若已进入烧录阶段，请勿断电并等待连接恢复。')) return;
    await uiCmd('build_cancel'); pollBuildStatus(true);
  });
  $('#buildReload').addEventListener('click', () => pollBuildStatus(true));
  $('#buildSaveConfig').addEventListener('click', async () => {
    const r = await uiCmd('build_config', {
      uv4:$('#cfgUv4').value.trim(), project:$('#cfgProject').value.trim(),
      target:$('#cfgTarget').value.trim(), timeout_s:Number($('#cfgTimeout').value) || 180
    });
    if (r.ok) toast('Keil 工程配置已保存');
  });

  window.startBuild = async function(action) {
    if (buildBusy) { toast('已有 Keil 任务正在运行', true); switchTab('project'); return; }
    const flashing = action.includes('flash');
    const names = {build:'增量编译', rebuild:'全部重建', flash:'烧录当前 AXF', build_flash:'编译并烧录', rebuild_flash:'全部重建并烧录'};
    let msg = '确认执行「' + (names[action] || action) + '」？';
    if (flashing) msg += '\n\n烧录前会自动停止电机并等待停稳，然后释放 J-Link。烧录期间请勿断电。';
    if (flashing && $('#buildRestoreRun').checked) msg += '\n完成后会按你的勾选恢复烧录前的运行状态。';
    else if (flashing) msg += '\n完成后默认保持停机，需手动启动。';
    if (!confirm(msg)) return;
    switchTab('project');
    const r = await uiCmd('build_start', {action, restore_run:$('#buildRestoreRun').checked});
    if (r.ok) { buildBusy = true; renderBuild(r.result); pollBuildStatus(true); }
  };

  function renderBuild(d) {
    if (!d) return;
    buildBusy = !!d.running;
    const stage = d.stage || '空闲';
    $('#buildStageText').textContent = stage;
    $('#buildMessage').textContent = d.msg || '';
    $('#buildProgressBar').style.width = Math.round((d.progress || 0) * 100) + '%';
    $('#buildLog').textContent = d.log || '';
    if (d.log) $('#buildLog').scrollTop = $('#buildLog').scrollHeight;
    const pill = $('#buildStagePill');
    pill.className = 'build-stage-pill' + (d.running ? ' running' : (d.success === true ? ' ok' : (d.success === false ? ' bad' : '')));
    pill.textContent = d.running ? '运行中' : (d.success === true ? '成功' : (d.success === false ? '失败' : '就绪'));
    $('#buildQuickState').textContent = d.running ? stage + ' ' + Math.round((d.progress || 0)*100) + '%' : (d.success === true ? '上次成功' : (d.success === false ? '上次失败' : '就绪'));
    $('#btnQuickBuild').disabled = d.running;
    $$('[data-build]', buildCard).forEach(b => b.disabled = d.running);
    $('#buildCancel').disabled = !d.running;
    const c = d.config || {};
    if (document.activeElement !== $('#cfgUv4')) $('#cfgUv4').value = c.uv4 || '';
    if (document.activeElement !== $('#cfgProject')) $('#cfgProject').value = c.project || '';
    if (document.activeElement !== $('#cfgTarget')) $('#cfgTarget').value = c.target || '';
    if (document.activeElement !== $('#cfgTimeout')) $('#cfgTimeout').value = c.timeout_s || 180;
    if (!d.running && d.finished_ts && d.finished_ts !== lastBuildFinished) {
      lastBuildFinished = d.finished_ts;
      toast(d.success ? 'Keil 任务完成：' + (d.msg || '') : 'Keil 任务失败：' + (d.error || ''), !d.success);
      refreshState(); pollMotor();
    }
  }

  async function pollBuildStatus(force) {
    if (buildPollTimer) { clearTimeout(buildPollTimer); buildPollTimer = null; }
    try {
      const r = await req('/api/ui', 'POST', {cmd:'build_status', args:{}});
      if (r.ok) renderBuild(r.result);
    } catch (e) {}
    const delay = buildBusy ? 550 : (activeTab === 'project' || force ? 2500 : 8000);
    buildPollTimer = setTimeout(() => pollBuildStatus(false), delay);
  }
  pollBuildStatus(true);

  // ---------- Theme-aware uPlot colors and final sizing ----------
  const coreRefreshState = refreshState;
  refreshState = async function() {
    const result = await coreRefreshState();
    if (state && state.build_running) $('#buildQuickState').textContent = '任务运行中';
    syncLayoutHeight();
    return result;
  };
  requestAnimationFrame(() => { syncLayoutHeight(); refreshPlotSizes(); decoratePlots(); });
})();
