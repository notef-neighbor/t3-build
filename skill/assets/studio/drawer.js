// UI Builders -------------------------------------------------------------------------------
// The headline is yield / peak stress. The filtered value is a reference and never makes the verdict better.
function safetyStatus(st) {
  const sf = st.safetyFactor, target = st.targetSf || 2.0;
  if (sf >= target) return { cls: 'sf-pass', text: 'Estimated pass', color: '#4ade80' };
  if (st.straddlesTarget) return { cls: 'sf-warn', text: 'Review required', color: '#f59e0b' };
  // Below 1 the peak is beyond the assumed yield.
  return sf >= 1 ? { cls: 'sf-warn', text: 'Marginal', color: '#f59e0b' } : { cls: 'sf-bad', text: 'Likely weak', color: '#f87171' };
}
// Rounded down, so that 1.96 does not read as a passed 2.0.
const sfText = sf => (Math.floor(sf * 10 + 1e-6) / 10).toFixed(1);
function safetyHead(st) {
  const s = safetyStatus(st);
  return `<div class="sf-head"><span class="sf-num">Safety factor ${sfText(st.safetyFactor)}</span><span class="${s.cls}">${s.text}</span></div>`;
}
// Some stress is never 0%.
const percent = x => x >= 10 ? `${Math.round(x)}%` : x >= 0.1 ? `${x.toFixed(1)}%` : x > 0 ? '< 0.1%' : '0%';
const peakShare = st => st.peakPctStrength > 0 ? `${st.peakPctStrength}%` : percent(st.peak / Math.max(st.yieldMpa, 0.01) * 100);
function mpaScaleHtml(st) {
  const top = colorTop(st), share = percent(top / Math.max(st.yieldMpa, 0.01) * 100);
  const note = top < st.yieldMpa ? `Red = ${share} of yield, not failure` : 'Red is beyond the assumed yield';
  return `<div class="mpa-scale" id="mpa-scale"><span>0</span><span class="mpa-bar" style="background:${JET_CSS}"></span><span>≥ ${top.toFixed(2)} MPa</span><small>${esc(note)}</small></div>`;
}
function marginBar(sf) {
  const pct = Math.max(4, Math.min(96, (1.0 / Math.max(sf, 0.2)) * 100));
  return `<div class="margin-bar"><div class="margin-mark" style="left:${pct}%"></div></div>`;
}

const tabTip = document.getElementById('tab-tip');
let tabTipTimer = 0;
function hideTabTip() { clearTimeout(tabTipTimer); tabTip.classList.remove('open'); }
function showTabTip(btn, st) {
  tabTip.innerHTML = `
    ${safetyHead(st)}
    <div class="sf-sub"><span>${esc(st.label)}</span><span>Target ${(st.targetSf || 2.0).toFixed(1)}</span></div>
    <div class="margin-wrap">
      <div class="margin-labels"><span>Applied load (1×)</span><span>Yield capacity</span></div>
      ${marginBar(st.safetyFactor)}
    </div>
    <div class="kv"><span>Peak von Mises (${esc(peakShare(st))})</span><b>${st.peak} MPa</b></div>
    <div class="kv"><span>Filtered SF (reference)</span><b>${st.filteredSafetyFactor.toFixed(2)}×</b></div>
    <div class="kv"><span>Assumed yield (${esc(st.material)})</span><b>${st.yieldMpa} MPa</b></div>`;
  const box = tabTip.parentElement.getBoundingClientRect(), r = btn.getBoundingClientRect();
  tabTip.style.left = Math.max(8, Math.min(r.left - box.left, box.width - tabTip.offsetWidth - 8)) + 'px';
  tabTip.classList.add('open');
}
function bindTabTip(btn, st) {
  const soon = () => { clearTimeout(tabTipTimer); tabTipTimer = setTimeout(() => showTabTip(btn, st), 120); };
  btn.setAttribute('aria-describedby', 'tab-tip');
  btn.addEventListener('pointerenter', soon);
  btn.addEventListener('pointerleave', hideTabTip);
  btn.addEventListener('focus', () => { if (btn.matches(':focus-visible')) soon(); });
  btn.addEventListener('blur', hideTabTip);
  btn.addEventListener('click', hideTabTip);
}
document.addEventListener('keydown', e => {
  // The Escape that cancels a Japanese conversion must not close the note.
  if (e.isComposing || e.keyCode === 229) return;
  if (e.key === 'Escape') {
    hideTabTip();
    closeMenus()?.focus();
    // One step back at a time: first the open note, then the tool.
    if (document.getElementById('note-pop').classList.contains('open')) closeNotePop();
    else if (pins.open !== null) showPin(null);
    else if (editorTool === 'change' || editorTool === 'measure') { setAnnotateMode(false); renderDock(); }
    else if (selectedJointName) selectJoint(null);
  }
});
const MENUS = { 'plus-menu': 'btn-plus', 'view-menu': 'btn-reset-view', 'dl-menu': 'btn-dl-menu' };
function setMenu(id, open) {
  document.getElementById(id)?.classList.toggle('open', open);
  document.getElementById(MENUS[id])?.setAttribute('aria-expanded', String(open));
}
const menuOpen = id => Boolean(document.getElementById(id)?.classList.contains('open'));
// Returns the button of the menu that was open, for the keyboard focus.
function closeMenus() {
  const open = Object.keys(MENUS).filter(menuOpen);
  for (const id of open) setMenu(id, false);
  return document.getElementById(MENUS[open[0]]);
}
// The list floats inside the panel, which ends above the bar at the bottom. What does not fit scrolls within the list.
function fitDownloadMenu(menu, button) {
  const box = menu.closest('.drawer-scroll');
  box.scrollTop += button.getBoundingClientRect().top - box.getBoundingClientRect().top - 6;
  // The panel may still be shrinking to its place above the bar, so the bar counts too.
  const floor = Math.min(box.getBoundingClientRect().bottom, document.getElementById('dock-wrap').getBoundingClientRect().top - 8);
  menu.style.maxHeight = Math.max(120, floor - menu.getBoundingClientRect().top - 8) + 'px';
}
// Opens a menu under its button, inside the box that it is placed in.
function anchorMenu(menu, button) {
  const box = menu.offsetParent?.getBoundingClientRect();
  if (!box) return;
  const r = button.getBoundingClientRect();
  menu.style.right = 'auto';
  menu.style.left = Math.max(8, Math.min(r.left - box.left, box.width - menu.offsetWidth - 8)) + 'px';
  menu.style.top = r.bottom - box.top + 6 + 'px';
}

// + Smart Scenario Menu (P1.9)
function renderPlusMenu() {
  const menu = document.getElementById('plus-menu');
  if (!menu) return;
  const items = [
    ...(DATA.studies?.length ? [{ id: 'pm-study', title: `Inspect ${DATA.studies[0].label}`, desc: 'Review von Mises stress & weak points', fn: () => switchTab(DATA.studies[0].id) }] : []),
    { id: 'pm-try', title: hasMech ? 'Test mechanism in MuJoCo 4.2' : 'Drop & tilt test in MuJoCo 4.2', desc: 'Interactive 500 Hz physics on desk', fn: () => switchTab('try') },
    { id: 'pm-circuit', title: 'Simulate motor & power circuit', desc: 'Real ngspice 47 PWM & PCB power tree', fn: () => switchTab('circuit') },
    { id: 'pm-firmware', title: 'Flash & test live C / Rust firmware (HIL)', desc: `Interactive ${screenPart ? '3D touchscreen' : 'screen'}, buttons & ngspice check`, fn: () => switchTab('firmware') },
    { id: 'pm-pcb', title: 'Generate JLCPCB PCB & Enclosure', desc: 'Code → Gerbers, LCSC BOM, CPL & KiCad', fn: () => switchTab('pcb') },
    { id: 'pm-sculta', title: 'Model with a Sculta script', desc: 'Script editor, 4-view render, blueprint & converter', fn: () => switchTab('sculta') },
    { id: 'pm-build', ...(hasBed ? { title: 'Prepare 3D print & assembly plan', desc: 'Print bed plates, cutting-mat steps & downloads' } : { title: 'Prepare parts & assembly plan', desc: 'Assembly steps & downloads' }), fn: () => switchTab('build') },
    { id: 'pm-change', title: 'Pin or sketch a design change', desc: 'Click to pin a part or drag to draw', fn: () => { setAnnotateMode(true); renderDock(); } },
  ];
  menu.innerHTML = items.map(it => `<button class="plus-item" id="${it.id}"><b>${esc(it.title)}</b><span>${esc(it.desc)}</span></button>`).join('');
  for (const it of items) {
    document.getElementById(it.id)?.addEventListener('click', () => { setMenu('plus-menu', false); it.fn(); });
  }
}
document.getElementById('btn-plus')?.addEventListener('click', e => {
  e.stopPropagation();
  const show = !menuOpen('plus-menu');
  renderPlusMenu();
  closeMenus();
  setMenu('plus-menu', show);
  if (show) anchorMenu(document.getElementById('plus-menu'), e.currentTarget);
});

const TABS = {
  editor: ['Editor', '<path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/>'],
  try: ['Try it', '<path d="M18 11V6a2 2 0 0 0-4 0v4M14 10V4a2 2 0 0 0-4 0v6M10 10.5V6a2 2 0 0 0-4 0v8a6 6 0 0 0 12 0v-3a2 2 0 0 0-4 0"/>'],
  build: ['Build it', '<path d="M14.7 6.3a1 1 0 0 0 0 1.4l1.6 1.6a1 1 0 0 0 1.4 0l3.77-3.77a6 6 0 0 1-7.94 7.94l-6.91 6.91a2.12 2.12 0 0 1-3-3l6.91-6.91a6 6 0 0 1 7.94-7.94l-3.76 3.76Z"/>'],
  pcb: ['PCB', '<rect x="3.5" y="3.5" width="17" height="17" rx="2"/><rect x="9" y="9" width="6" height="6" rx="0.8"/><path d="M12 9V3.5M9 13H3.5M15 11h5.5M12 15v5.5"/>'],
  circuit: ['Circuit', '<path d="M13 2 3 14h9l-1 8 10-12h-9l1-8Z"/>'],
  firmware: ['Firmware', '<rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 9h6v6H9zM9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>'],
  sculta: ['Sculta', '<path d="M12 3 21 19H3Z"/><path d="M12 3v11M12 14 3 19M12 14l9 5"/>'],
};
// Tools that most models do not need. They get a tab when the project has something for them or somebody opened them.
const EXTRA_TABS = ['pcb', 'circuit', 'firmware', 'sculta'];
const openedTabs = new Set(recall('open3dbuilds-tabs', []));
const hasFirmware = () => { const f = DATA.firmware || {}; return Boolean(f.compiled || f.flashed || (f.source && f.source !== 'starter')); };
function hasTabData(id) {
  if (id === 'pcb') return Boolean(DATA.pcbSpec);
  if (id === 'circuit') return Boolean(DATA.circuit?.lastSim || DATA.circuit?.netlist);
  if (id === 'firmware') return hasFirmware();
  return Boolean(DATA.sculta?.code || DATA.sculta?.tooLong);
}
function makeTab(id) {
  const st = (DATA.studies || []).find(s => s.id === id), b = document.createElement('button');
  b.className = 'navtab'; b.dataset.tab = id;
  b.title = st ? st.label : TABS[id][0];
  b.innerHTML = `${st ? `<span class="dot" style="background:${safetyStatus(st).color}"></span>` : `<svg viewBox="0 0 24 24">${TABS[id][1]}</svg>`}<span class="nt-label">${esc(b.title)}</span>`;
  b.addEventListener('click', () => switchTab(id));
  if (st) bindTabTip(b, st);
  return b;
}
function buildTabs() {
  const strip = document.getElementById('tabstrip');
  if (EXTRA_TABS.includes(activeTab) && !openedTabs.has(activeTab)) {
    openedTabs.add(activeTab);
    remember('open3dbuilds-tabs', [...openedTabs]);
  }
  const ids = ['editor', 'try', 'build', ...(DATA.studies || []).map(s => s.id), ...EXTRA_TABS.filter(id => openedTabs.has(id) || hasTabData(id))];
  // Tabs are only added, never made anew, so that the keyboard focus stays where it is.
  const have = new Map([...strip.children].map(b => [b.dataset.tab, b]));
  let next = null;
  for (const id of ids.reverse()) {
    const b = have.get(id) || strip.insertBefore(makeTab(id), next);
    b.classList.toggle('active', id === activeTab);
    if (id === activeTab) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current');
    next = b;
  }
  const on = strip.querySelector('.active'), left = on.offsetLeft - strip.offsetLeft, room = 34;
  if (left - room < strip.scrollLeft) strip.scrollLeft = left - room;
  else if (left + on.offsetWidth + room > strip.scrollLeft + strip.clientWidth) strip.scrollLeft = left + on.offsetWidth + room - strip.clientWidth;
  fadeTabs();
}
function fadeTabs() {
  const strip = document.getElementById('tabstrip');
  strip.classList.toggle('more-left', strip.scrollLeft > 4);
  strip.classList.toggle('more-right', strip.scrollLeft + strip.clientWidth < strip.scrollWidth - 4);
}
document.getElementById('tabstrip').addEventListener('scroll', fadeTabs, { passive: true });
new ResizeObserver(fadeTabs).observe(document.getElementById('tabstrip'));

// The bars at the bottom of Build it stack up on a phone and wrap differently for every step.
(function watchMobileBars() {
  const stage = document.getElementById('stage'), bars = [['--dock-h', 'dock-wrap'], ['--strip-h', 'mob-step-strip']];
  const watch = new ResizeObserver(() => { for (const [name, id] of bars) stage.style.setProperty(name, document.getElementById(id).offsetHeight + 'px'); });
  for (const [, id] of bars) watch.observe(document.getElementById(id));
})();

function activeStudy() {
  return (DATA.studies || []).find(s => s.id === activeTab) || null;
}

let buildSubTab = 'steps'; // 'steps' | 'parts'
let sheetCollapsed = false;

// Structured print diagnostics from printers.preflight(). Global notices (part == null) never block a print.
const RISK_SAY = {
  no_flat_base: { support: true, one: 'has no flat side on the bed. Rotate the part flat or enable supports in your slicer.', many: 'have no flat side on the bed. Rotate the parts flat or enable supports in your slicer.', ja: 'はベッドに平らに付く面がありません。向きを変えるか、スライサーでサポートを付けてください。' },
  support: { support: true, one: 'has areas that hang in the air. Enable supports in your slicer.', many: 'have areas that hang in the air. Enable supports in your slicer.', ja: 'に宙に浮く面があります。スライサーでサポートを付けてください。' },
  brim: { support: false, one: 'touches the bed only in a small spot. Add a brim in your slicer.', many: 'touch the bed only in a small spot. Add a brim in your slicer.', ja: 'はベッドに付く面が小さめです。スライサーでブリムを付けてください。' },
};
const _printById = new Map(printParts.map(p => [p.id, p]));
const _seenRisk = new Set();
const printRisks = (DATA.printHints && DATA.printHints.length)
  ? DATA.printHints.flatMap(h => {
      const p = h.part ? _printById.get(h.part) : null;
      if (!p) return [];
      const kind = h.code === 'no_flat_base' ? 'no_flat_base' : (RISK_SAY[h.action] ? h.action : null);
      const dedup = kind ? `${p.id}|${kind}` : `${p.id}|${h.code || ''}|${h.text || ''}`;
      if (_seenRisk.has(dedup)) return [];
      _seenRisk.add(dedup);
      return [{ part: p, kind, hint: h.text || '' }];
    })
  : (DATA.printWarnings || []).flatMap(w => {
      const p = printParts.filter(q => w.startsWith(q.label + ' · ')).sort((a, b) => b.label.length - a.label.length)[0];
      return p ? [{ part: p, kind: null, hint: w.slice(p.label.length + 3) }] : [];
    });
const needSupports = [...new Set(printRisks.filter(r => RISK_SAY[r.kind]?.support).map(r => r.part))];
const NAMED = 3;
const joinNames = (parts, ja = JAPANESE) => parts.map(p => p.label).join(ja ? '、' : ', ');
const someNames = (parts, ja = JAPANESE) => joinNames(parts.slice(0, NAMED), ja) + (parts.length > NAMED ? (ja ? ` ほか ${parts.length - NAMED} 点` : ` +${parts.length - NAMED} more`) : '');
const openRisks = new Set(); // the kinds whose parts are all listed
function riskNames(parts, kind) {
  const more = parts.length - NAMED, open = openRisks.has(kind);
  if (more <= 0) return `<b>${esc(joinNames(parts))}</b>`;
  return `<b>${esc(joinNames(open ? parts : parts.slice(0, NAMED)))}</b> <button type="button" class="more-parts" data-more="${kind}" aria-expanded="${open}">${open ? T('閉じる', 'Show less') : T(`ほか ${more} 点`, `+${more} more`)}</button>`;
}
function printWarnHtml() {
  if (!printRisks.length) return '';
  const lines = Object.entries(RISK_SAY).map(([kind, say]) => {
    const parts = printRisks.filter(r => r.kind === kind).map(r => r.part);
    return parts.length ? `<li>${riskNames(parts, kind)}${T(say.ja, ` ${parts.length > 1 ? say.many : say.one}`)}</li>` : '';
  }).join('') + printRisks.filter(r => !r.kind).map(r => `<li><b>${esc(r.part.label)}</b>: ${esc(r.hint)}</li>`).join('');
  const n = new Set(printRisks.map(r => r.part)).size;
  return `<div class="print-warn" id="print-warn" role="note"><b>⚠ ${T(`印刷する前に ${n} 部品を確認してください`, `Check ${n} part${n > 1 ? 's' : ''} before you print`)}</b><ul>${lines}</ul></div>`;
}
document.getElementById('drawer').addEventListener('click', e => {
  const kind = e.target.closest('[data-more]')?.dataset.more;
  if (!kind) return;
  if (!openRisks.delete(kind)) openRisks.add(kind);
  document.getElementById('print-warn').outerHTML = printWarnHtml();
  document.querySelector(`[data-more="${kind}"]`).focus();
});
// The text of a step comes from the design and may promise what the check of the plates does not confirm.
const NO_SUPPORTS = new RegExp([
  '(without|no|zero|no need for|(not|don.?t|doesn.?t) (need|require|use)) (any )?supports?', 'support[- ]free', 'unsupported',
  'supports? ((is|are) not|isn.?t|aren.?t|not) (needed|required|necessary)',
  'サポート(材)?(は|が|を)?(なし|無し|不要|いら|要ら|必要ない|必要なし|必要ありません|付けず|使わず)',
].join('|'), 'i');
const wrongPromise = (step, text) => NO_SUPPORTS.test(text) ? needSupports.filter(p => inStep(step, p)) : [];
// A Japanese step stays Japanese, also in a model whose title and labels are English.
const isJa = text => JAPANESE || /[ぁ-ヿ]/.test(text);
const supportStep = (parts, text) => isJa(text) ? `${someNames(parts, true)}はサポートを付けて印刷してください` : `Enable supports for ${someNames(parts)}, then print the parts.`;
const printLabel = () => `${T('印刷', 'PRINT')} · ${Math.round(bedRun.t * 100)}%${needSupports.length ? T(' · ⚠ サポートが必要', ' · ⚠ SUPPORTS NEEDED') : ''}`;
const turns = p => Boolean(p.motion?.degrees || p.motion?.frames?.some(f => f[1]));
// A step that prints parts and does not put them anywhere yet.
const PRINTS = /\bprint(s|ing)?\b|印刷|プリント/i;
const PUTS = /\b(add|insert|attach|mount|slide|press|push|snap|screw|bolt|glue|fit|drop|place|put|join|assemble|install|thread|clip)\b|差し|差す|挿|はめ|嵌|取り付|組み|通す|通し|押し|貼|接着|ねじ|ネジ|載せ|乗せ|置|落とし|かぶせ|固定/i;
function stepAdvice(step) {
  const text = typeof step === 'string' ? step : (step?.text || step?.instruction || '');
  if (PRINTS.test(text) && !PUTS.test(text)) return T('反りや欠けがないか確かめてから次へ進みます。', 'Check the prints for warping or gaps before moving on.');
  return DATA.parts.some(p => step?.parts?.includes(p.id) && turns(p)) ? T('向きと、なめらかに回ることを確かめてから次へ進みます。', 'Check orientation & smooth rotation before moving on.')
    : T('はまり具合と位置を確かめてから次へ進みます。', 'Check part fit and alignment before moving on.');
}

function renderMobStepStrip() {
  const strip = document.getElementById('mob-step-strip');
  const stage = document.getElementById('stage');
  if (!strip || !stage) return;
  const show = activeTab === 'build';
  strip.classList.toggle('show', show);
  stage.classList.toggle('has-mob-step', show);
  if (!show) return;
  const stepList = buildSteps();
  const cur = stepList[activeBuildStep];
  const txt = typeof cur === 'string' ? cur : (cur?.text || cur?.instruction || '');
  const wrong = wrongPromise(cur, txt);
  const phaseLabel = buildMode === 'bed'
    ? printLabel()
    : `${T('手順', 'STEP')} ${activeBuildStep + 1} / ${stepList.length}`;
  strip.innerHTML = `
    <button id="ms-prev" aria-label="${T('前の手順', 'Previous step')}" ${activeBuildStep <= 0 ? 'disabled' : ''}>◀</button>
    <div class="ms-mid" id="ms-open" role="button" tabindex="0" title="${T('手順をすべて表示', 'Show the full step')}"><div class="ms-k">${phaseLabel}</div><div class="ms-v">${esc(wrong.length ? supportStep(wrong, txt) : txt)}</div></div>
    <button id="ms-next" aria-label="${T('次の手順', 'Next step')}" ${activeBuildStep >= stepList.length - 1 ? 'disabled' : ''}>▶</button>`;
  document.getElementById('ms-prev')?.addEventListener('click', () => setBuildStep(activeBuildStep - 1));
  document.getElementById('ms-next')?.addEventListener('click', () => setBuildStep(activeBuildStep + 1));
  const mid = document.getElementById('ms-open');
  mid.addEventListener('click', openStepSheet);
  mid.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); openStepSheet(); } });
}
// The strip cuts a long step off after two lines. The sheet shows all of it.
function openStepSheet() {
  drawerOpen = true; sheetCollapsed = false; buildSubTab = 'steps';
  document.getElementById('btn-drawer')?.classList.add('active');
  renderDrawer();
  const box = document.querySelector('#drawer .drawer-scroll'), card = box?.querySelector('.step-card.active');
  if (card) box.scrollTop += card.getBoundingClientRect().top - box.getBoundingClientRect().top - 6;
  setTimeout(followPanel, SHEET_MS, true);
}

function switchTab(id) {
  if ((activeTab === 'try' || activeTab === 'circuit') && id !== 'try' && id !== 'circuit') stopPhysics();
  activeTab = id;
  if (id !== 'try') setExtReplay(false);
  selectJoint(null);
  stopFirmwareTicks();
  resetHand();
  tools.say = null;
  bedRun.play = false; bedRun.t = 1;
  asmRun.scrub = null; asmRun.auto = false;
  moveInStart = performance.now();
  setAnnotateMode(false);
  // A model that is still pulled apart keeps the slider that puts it together again.
  if (explodeGoal !== null) { explodeAmt = explodeGoal; explodeGoal = null; }
  explodeOpen = explodeAmt > 0;
  sheetCollapsed = false;
  closeNotePop();
  closeMenus();
  buildTabs();

  // Top-right toolbar adapts per tab (Claude 3D Builds exact behavior)
  const tr = document.getElementById('stage-tr');
  if (id === 'try') {
    tr.innerHTML = (DATA.liveServer ? '<button class="icbtn" id="try-engine"></button>'
      : `<span class="engine-pill" id="try-offline" title="${T('ブラウザ内の簡易計算です。Studio（t3build studio）では MuJoCo で動きます', 'A simple approximation in this page. Studio (t3build studio) runs MuJoCo')}">${T('オフライン物理（近似）', 'Offline JS · approx')}</span>`)
      + '<span class="sep"></span>'
      + (extTraj ? `<button class="icbtn" id="btn-ext-replay" aria-pressed="false" title="${T('T3 Build の外で計算した動きを再生します', 'Plays a motion that was computed outside T3 Build')}">${T('外部計算<span class="wide-only">再生</span>', 'External<span class="wide-only"> replay</span>')}</button>` : '')
      + `<button class="icbtn" id="btn-try-scope" aria-controls="drawer" aria-expanded="false" title="${T('何を計算し、何を計算していないか', 'What is calculated and what is not')}">${T('計算範囲', 'Scope')}</button>`
      + `<button class="icbtn" id="btn-try-resetview" title="Reset camera view">Reset<span class="wide-only"> view</span></button>`
      + `<button class="icbtn ${handOn?'active':''}" id="btn-try-hand" title="Show 3D hand on desk" aria-label="Hand">✋<span class="wide-only"> Hand</span></button>`
      + `<button class="icbtn ${tryRotateMode?'active':''}" id="btn-try-rot" title="Orbit camera mode" aria-label="Rotate">↻<span class="wide-only"> Rotate</span></button>`;
    document.getElementById('try-engine')?.addEventListener('click', () => {
      mj.want = !(mj.on || mj.connecting);
      if (mj.want) startPhysics(true); else stopPhysics();
    });
    drawerOpen = false;
    renderEngineToggle();
    renderExtState();
    document.getElementById('btn-ext-replay')?.addEventListener('click', () => setExtReplay(!extReplay.on));
    document.getElementById('btn-try-scope').addEventListener('click', () => showScope(!drawerOpen));
    document.getElementById('btn-try-resetview').addEventListener('click', () => {
      if (!extReplay.on) return resetTryView();
      setView('iso'); frameAroundPanel(extBodies());
    });
    document.getElementById('btn-try-hand').addEventListener('click', e => {
      handOn = !handOn;
      e.currentTarget.classList.toggle('active', handOn);
    });
    document.getElementById('btn-try-rot').addEventListener('click', e => {
      tryRotateMode = !tryRotateMode;
      e.currentTarget.classList.toggle('active', tryRotateMode);
      showToast(tryRotateMode ? 'Orbit camera mode' : (tryIsMech() ? 'Drag parts directly to drive' : 'Drag parts to grab'));
    });
  } else {
    const panel = ['pcb', 'circuit', 'firmware', 'sculta'].includes(id);
    drawerOpen = panel || Boolean(activeStudy()) || window.innerWidth >= WIDE_STAGE;
    tr.innerHTML = `
      <button class="icbtn" id="btn-reset-view" aria-expanded="false">Reset ▾</button><span class="sep"></span>
      <button class="icbtn ${shadeMode==='matte'?'active':''}" id="btn-shade-matte" title="Matte + Edges"><svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/></svg></button>
      <button class="icbtn ${shadeMode==='xray'?'active':''}" id="btn-shade-xray" title="X-Ray"><svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="8"/><path d="M4.5 12h15M12 4.5v15"/></svg></button>
      <button class="icbtn ${shadeMode==='wire'?'active':''}" id="btn-shade-wire" title="Blueprint"><svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z" stroke-dasharray="2.5 2"/></svg></button>
      <span class="sep"></span>
      <button class="icbtn ${drawerOpen?'active':''}" id="btn-drawer">${id==='build'?'Steps':activeStudy()?'Results':panel?'Panel':'Parts'}</button>`;
    bindTopRight();
  }
  setView('iso');
  renderDrawer();
  renderDock();
  renderMobStepStrip();
  frameAroundPanel();
  if (id === 'try' && mj.want) startPhysics();
}

function bindTopRight() {
  document.getElementById('btn-reset-view')?.addEventListener('click', e => {
    const show = !menuOpen('view-menu');
    closeMenus();
    setMenu('view-menu', show);
    if (show) anchorMenu(document.getElementById('view-menu'), e.currentTarget);
  });
  for (const m of ['matte', 'xray', 'wire']) {
    document.getElementById('btn-shade-' + m)?.addEventListener('click', () => {
      shadeMode = m;
      for (const k of ['matte', 'xray', 'wire']) document.getElementById('btn-shade-' + k)?.classList.toggle('active', k === m);
    });
  }
  document.getElementById('btn-drawer')?.addEventListener('click', e => {
    drawerOpen = !drawerOpen;
    sheetCollapsed = false;
    e.currentTarget.classList.toggle('active', drawerOpen);
    hideDrawer(!drawerOpen);
    document.getElementById('drawer').classList.remove('sheet-collapsed');
    setTimeout(followPanel, SHEET_MS, true);
  });
}
document.querySelectorAll('#view-menu [data-view]').forEach(b => b.addEventListener('click', () => {
  setView(b.dataset.view);
  setMenu('view-menu', false);
}));

const SHEET_MS = 220; // a little longer than the transition of .drawer
function wireSheetHandle(el) {
  const h = document.createElement('button');
  h.type = 'button'; h.className = 'sheet-handle';
  h.setAttribute('aria-label', 'Toggle sheet height');
  h.addEventListener('click', () => {
    sheetCollapsed = !sheetCollapsed;
    el.classList.toggle('sheet-collapsed', sheetCollapsed);
    setTimeout(followPanel, SHEET_MS, true);
  });
  el.prepend(h);
  el.classList.toggle('sheet-collapsed', sheetCollapsed);
}

// A hidden drawer only fades out, so without `inert` the Tab key would still enter it.
function hideDrawer(hidden) {
  const el = document.getElementById('drawer');
  el.classList.toggle('hidden', hidden);
  el.inert = hidden;
}
// Calculation scope and joints ------------------------------------------------------------------
const scopeOpen = () => activeTab === 'try' && drawerOpen;
function showScope(open) {
  drawerOpen = open; sheetCollapsed = false;
  const b = document.getElementById('btn-try-scope');
  b.classList.toggle('active', open);
  b.setAttribute('aria-expanded', String(open));
  if (!open) selectJoint(null);
  renderDrawer();
  setTimeout(followPanel, SHEET_MS, true);
}
const NOT_EVALUATED = () => `<span class="calc-badge">${T('未評価', 'Not evaluated')}</span>`;
const METRIC_NAMES = {
  max_contact_force_N: ['接触力', 'Contact force'], contactN: ['接触力', 'Contact force'], contactForce: ['接触力', 'Contact force'], partToPartContact: ['部品どうしの接触', 'Part-to-part contact'],
  elasticDeformation: ['弾性変形', 'Elastic deformation'], tipped: ['転倒', 'Tipping'], inertia: ['慣性', 'Inertia'], friction: ['摩擦', 'Friction'],
  torque: ['トルク', 'Torque'], max_tilt_deg: ['最大の傾き', 'Maximum tilt'], tilt: ['最大の傾き', 'Maximum tilt'], final_tilt_deg: ['最後の傾き', 'Final tilt'], stable: ['安定性', 'Stability'], wear: ['摩耗', 'Wear'],
  capturedProbes: ['捕捉できた数', 'Captured probes'], captureRate: ['捕捉率', 'Capture rate'],
};
// A metric that this page does not know keeps its own name, in words.
const metricName = key => METRIC_NAMES[key] ? T(...METRIC_NAMES[key])
  : key.replace(/_/g, ' ').replace(/([a-z])([A-Z])/g, (_, a, b) => `${a} ${b.toLowerCase()}`).replace(/^./, c => c.toUpperCase());
const pairName = p => typeof p === 'string' ? p.replace(/<->/g, '×') : Array.isArray(p) ? p.join(' × ') : Array.isArray(p?.pair) ? p.pair.join(' × ') : typeof p?.pair === 'string' ? pairName(p.pair) : '';
// The physics engine words its scope in English. The page knows those sentences in Japanese, and leaves any other text as it is.
const SCOPE_NOUNS_JA = {
  'mechanism parts': '機構の部品', parts: '部品', part: '部品', base: 'ベース', floor: '床', 'moving parts': '動く部品', 'fixed parts': '固定部品',
  probes: 'プローブ', probe: 'プローブ', 'CAD parts': 'CAD 部品', 'dynamic parts': '動く部品', 'reference parts': '参照部品', everything: 'すべて',
};
const SCOPE_JA = {
  'Rigid bodies only: parts never bend, compress, wear or break.': '剛体だけを計算します。部品は曲がらず、縮まず、摩耗も破損もしません。',
  'Joints follow their designed ratios exactly: no backlash, bearing friction or motor limits.': '関節は設計どおりの比で正確に動きます。ガタ、軸受の摩擦、モーターの限界は含みません。',
  'The driver slides and has no speed of rotation.': '駆動は直動なので、回転数はありません。',
  'Joint ratios only. Teeth, surfaces and stops made of geometry do not touch.': '関節の比だけで動きます。歯、面、形状で作ったストッパーは接触しません。',
  'Parts of a mechanism move through each other. Only joint ratios couple them.': '機構の部品どうしはすり抜けます。関節の比だけで連動します。',
  'Floor contact covers the whole assembly on its free base, moving parts included.': '床との接触は、固定していないベースに載った全体（動く部品を含む）で計算します。',
  'The base is fixed in space and there is no floor.': 'ベースは空間に固定され、床はありません。',
  'Collisions are off with a fixed base. The reported 0 is not a measurement.': 'ベース固定では衝突を計算しません。表示される 0 は測定値ではありません。',
  'The base is fixed in space and cannot tip.': 'ベースは空間に固定され、倒れません。',
  'Joint ratios only, so that hubs and shafts that overlap do not eject each other.': '関節の比だけで動かします。重なったハブと軸が弾き合うのを防ぐためです。',
  'The assembly is held at its height in the design.': '全体は設計した高さに保たれます。',
  'Only probes collide. CAD parts pass through each other.': '衝突するのはプローブだけです。CAD 部品どうしはすり抜けます。',
  'The assembly is held upright and cannot tip.': '全体は直立に保たれ、倒れません。',
  'No target_zone_mm was given.': '目標範囲（target_zone_mm）が指定されていません。',
  'The drive for a set rpm gives at most 400 × inertiaEff. A heavy probe slows or stalls it, see finalRpm. Give a torque to model a motor.': '回転数を指定した駆動の力は最大で 400 × inertiaEff です。重いプローブでは遅くなるか止まります（finalRpm を参照）。モーターを再現するにはトルクを指定してください。',
  'Probes are rigid stand-ins with a small rolling resistance. No soft or foam compression, no adhesion and no elastic deformation of several bodies.': 'プローブは、わずかな転がり抵抗を持つ剛体の代用品です。柔らかい物や発泡材の圧縮、粘着、複数の物体の弾性変形は計算しません。',
  'The target zone stays in place while the assembly travels.': '全体が移動しても、目標範囲は動きません。',
  'The assembled parts form one rigid group.': '組み立てた部品を 1 つの剛体として扱います。',
  'There is only one physical part.': '実体のある部品は 1 つだけです。',
  'Joints are ignored here. Use mode mechanism to move them.': 'ここでは関節を無視します。動かすには mechanism モードを使ってください。',
  'Reference parts are only shown. They have no mass and no contact.': '参照部品は表示だけです。質量も接触もありません。',
  'The solver is rigid-body only. Use d.stress() for the load on a single part.': 'この計算は剛体だけです。部品 1 つの荷重は d.stress() で計算してください。',
  'MuJoCo collides the convex hull of each part. Holes, pockets and gaps are filled.': 'MuJoCo は各部品の凸包で衝突を計算します。穴、くぼみ、すき間は埋まった形になります。',
  'Contact forces are the largest at a single contact point. A flat face shares its load over several. max_contact_force_N and maxContactForceN include the floor and other probes, maxPartContactForceN only counts CAD parts.': '接触力は 1 つの接触点での最大値です。平らな面では荷重が複数の点に分かれます。max_contact_force_N と maxContactForceN は床や他のプローブとの接触も含み、maxPartContactForceN は CAD 部品との接触だけです。',
  'Convex parts collide as their convex hull, which is their real shape.': 'くぼみの無い部品は凸包で衝突を計算します。実際の形と同じです。',
  'Grab, flick, drive and tilt by hand': '手でつかむ・はじく・駆動する・傾ける', 'Grab, flick, drop and tilt by hand': '手でつかむ・はじく・落とす・傾ける',
};
const SCOPE_SHAPES_JA = { sphere: '球', box: '箱', capsule: 'カプセル' };
// Sentences with part names or numbers in them. The summary of the input joins several with a comma.
const NUM = '(-?[\\d.]+(?:e[-+]?\\d+)?)';
const SCOPE_JA_FORMS = [
  [/^The hull is clearly larger than the real shape of: (.+)\.$/, m => `凸包が実際の形より明らかに大きい部品: ${m[1]}。`],
  [/^Exact rigid-body SDF collision keeps the holes, pockets and gaps open in: (.+)\.$/, m => `穴、くぼみ、すき間を残した正確な形（SDF）で衝突を計算する部品: ${m[1]}。`],
  [/^Convex hull collision fills the holes, pockets and gaps of: (.+)\.$/, m => `穴、くぼみ、すき間が凸包で埋まる部品: ${m[1]}。`],
  [RegExp(`^Final speeds are the mean over the last ${NUM} ms\\.$`), m => `最後の速さは、終わりの ${m[1]} ms の平均です。`],
  [/^The target zone moves with (.+), and a probe settles relative to that part\.$/, m => `目標範囲は ${m[1]} と一緒に動きます。プローブが静止したかどうかも、その部品を基準に見ます。`],
  [/^target zone moves with ([^,]+)/, m => `目標範囲は ${m[1]} と一緒に動く`],
  [/^One flick of the driver/, () => '駆動を 1 回はじく'],
  [RegExp(`^Driver held at ${NUM} rpm`), m => `駆動を ${m[1]} rpm に保つ`],
  [RegExp(`^Constant ${NUM} (N·m|N) on the driver`), m => `駆動に一定の ${m[1]} ${m[2]}`],
  [RegExp(`^assembly travels at ${NUM} mm/s`), m => `全体が ${m[1]} mm/s で移動`],
  [/^(\d+) (sphere|box|capsule) probes?/, m => `${SCOPE_SHAPES_JA[m[2]]}のプローブ ${m[1]} 個`],
  [/^(\d+) start phases/, m => `開始角度 ${m[1]} 通り`],
  [RegExp(`^Dropped from ${NUM} mm`), m => `高さ ${m[1]} mm から落下`],
  [RegExp(`^Standing on a floor tilted by ${NUM}°`), m => `${m[1]}° 傾いた床に置く`],
  [RegExp(`^Pushed with ${NUM}, ${NUM}, ${NUM} N on (all parts|[^,]+)`), m => `${m[4] === 'all parts' ? 'すべての部品' : m[4]} を ${m[1]}, ${m[2]}, ${m[3]} N で押す`],
  [RegExp(`^gravity tilted by ${NUM}°`), m => `重力を ${m[1]}° 傾ける`],
  [RegExp(`^pushed with ${NUM}, ${NUM}, ${NUM} N`), m => `${m[1]}, ${m[2]}, ${m[3]} N で押す`],
];
function scopeText(text) {
  if (!JAPANESE || typeof text !== 'string') return text;
  if (SCOPE_JA[text]) return SCOPE_JA[text];
  const said = [];
  for (let rest = text; rest;) {
    const [form, m] = SCOPE_JA_FORMS.map(([re, say]) => [say, rest.match(re)]).find(([, m]) => m) || [];
    if (!m) return text;
    said.push(form(m));
    const after = rest.slice(m[0].length);
    if (after && !after.startsWith(', ')) return text;
    rest = after.slice(2);
  }
  return said.join('、') || text;
}
const scopePair = pair => JAPANESE ? pair.split(' × ').map(name => SCOPE_NOUNS_JA[name] || name).join(' × ') : pair;
function inertiaText({ value, unit }) {
  const size = Math.abs(value);
  return `${size && (size < 1e-3 || size >= 1e4) ? value.toExponential(2) : String(Number(value.toPrecision(3)))} ${unit}`.trim();
}
const partLabel = id => DATA.parts.find(p => p.id === id)?.label || id;
const partChip = (id, cls = '') => {
  const p = DATA.parts.find(q => q.id === id);
  return `<span class="part-chip ${cls}" title="${esc(partLabel(id))}"><i class="swatch" style="background:${esc(p?.color || '#98968f')}"></i>${esc(id)}</span>`;
};
function jointItem(j) {
  const on = j.name === selectedJointName, shares = (j.partContributions || []).filter(c => Number.isFinite(c.inertia));
  const kind = j.type === 'slide' ? T('直動', 'Slide') : T('回転', 'Hinge');
  return `<button type="button" class="joint-item ${on ? 'active' : ''}" data-joint="${esc(j.name)}" aria-pressed="${on}">
    <span class="joint-head"><b>${esc(j.name)}</b>${j.driver ? `<span class="joint-drv">${T('駆動', 'Driver')}</span>` : ''}<small>${kind}${Number.isFinite(j.ratio) ? ` · ${Number(j.ratio.toFixed(3))}×` : ''}</small></span>
    <span class="joint-parts" aria-label="${T('連動部品', 'Coupled parts')}">${j.parts.map(id => partChip(id)).join('')}${(j.referenceParts || []).map(id => partChip(id, 'ref')).join('')}</span>
    ${shares.length ? `<span class="joint-shares">${shares.map(c => `<span><i>${esc(c.id)}</i><i>${esc(inertiaText({ value: c.inertia, unit: c.inertiaUnit || j.inertiaUnit || '' }))}</i></span>`).join('')}</span>` : ''}
  </button>`;
}
function jointListHtml(info) {
  const fixed = info.fixed.length ? `<div class="joint-fixed"><span>${T('固定部品', 'Fixed parts')}</span><span class="joint-parts">${info.fixed.map(id => partChip(id)).join('')}</span></div>` : '';
  return `<div class="joint-list" role="group" aria-label="${T('関節と連動部品', 'Joints & coupled parts')}">${info.joints.map(jointItem).join('')}</div>${fixed}`;
}
function bindJoints(el) {
  el.querySelectorAll('[data-joint]').forEach(b => b.addEventListener('click', () => selectJoint(b.dataset.joint)));
}
const SCOPE_FROM = {
  live: () => T('いま動いている計算', 'Running now'),
  run: () => T(`前回の実行（${lastRun.mode || 'physics'}）。この画面の動きは Offline JS の近似です`, `Last run (${lastRun.mode || 'physics'}). The motion on this page is an Offline JS approximation`),
  page: () => T('このページ内の簡易計算', 'A simple approximation in this page'),
};
const staleNote = text => `<p class="calc-stale" role="note">${text}</p>`;
function renderExternalPanel(el) {
  const row = (name, value) => `<div class="kv"><span>${name}</span><b>${esc(value)}</b></div>`, moved = extTraj.animatedParts || [];
  el.innerHTML = `
    <div class="drawer-scroll calc-panel">
      <section class="calc-card" id="calc-external">
        <h3>${T('外部計算', 'External calculation')}</h3>
        <p class="calc-from">${T('物理は T3 Build の外で計算されました。この画面は取り込んだ結果を再生するだけで、内容は検証していません。', 'Physics was computed outside T3 Build. This page only replays the imported result and has not verified it.')}</p>
        ${DATA.externalTrajectoryStale ? staleNote(T('この結果は旧リビジョンのものです。今の形とは合わないことがあります。計算し直して取り込んでください。', 'This result is from an older revision and may not fit the parts shown. Run the solver again and import the new result.')) : ''}
        ${row(T('計算元', 'Solver'), extTraj.source || T('名称なし', 'Unnamed solver'))}
        ${row(T('長さ', 'Duration'), `${Number(extTraj.durationS ?? extSpan).toFixed(2)} s`)}
        ${row(T('フレーム', 'Frames'), `${extTraj.frames.length}${extTraj.sourceFrameCount > extTraj.frames.length ? T(`（元は ${extTraj.sourceFrameCount}）`, ` of ${extTraj.sourceFrameCount}`) : ''}`)}
        ${row(T('マーカー', 'Markers'), extTraj.markerCount ?? (extTraj.frames[0].markers || []).length)}
        ${extTraj.notes ? `<h4>${T('計算の前提（計算元の記載）', 'Notes from the solver')}</h4><p class="calc-from">${esc(extTraj.notes)}</p>` : ''}
        ${moved.length ? `<h4>${T('動く部品', 'Animated parts')}</h4><span class="joint-parts">${moved.map(id => partChip(id)).join('')}</span>` : ''}
      </section>
    </div>`;
  wireSheetHandle(el);
}
// What each collision shape stands for, and the contact forces of a contact trial of this very design.
function shapesHtml(shapes) {
  const names = { sdf: T('凹形状 SDF', 'SDF (concave)'), hull: T('凸包', 'Hull') };
  return Object.entries(names).filter(([key]) => shapes?.[key]?.length)
    .map(([key, name]) => `<li><b>${name}:</b> ${shapes[key].map(esc).join(', ')}</li>`).join('');
}
function trialForcesHtml() {
  const trial = lastRun?.contactTrial;
  if (!trial || mj.on) return '';
  const value = key => [trial.summary?.[key], trial[key], lastRun[key]].find(Number.isFinite);
  const rows = [['maxPartContactForceN', T('部品との接触力（最大）', 'Peak force from parts')], ['maxFloorContactForceN', T('床との接触力（最大）', 'Peak force from floor')]]
    .filter(([key]) => value(key) !== undefined).map(([key, name]) => `<div class="kv" data-force="${key}"><span>${name}</span><b>${Number(value(key).toPrecision(3))} N</b></div>`).join('');
  return rows ? `<h4>${T('プローブにかかった力', 'Forces on the probes')}</h4>${rows}` : '';
}
function renderScopePanel(el) {
  if (extReplay.on) return renderExternalPanel(el);
  const { from, scope } = shownScope(), contacts = scope.contacts || {}, info = jointInfo();
  const solver = String(scope.solver || 'MuJoCo').replace(/^(MuJoCo \d+\.\d+)\.\d+$/, '$1') + (from === 'page' ? T('（近似）', ' (approx)') : '');
  const body = !scope.bodyModel || scope.bodyModel === 'rigid' ? T('剛体', 'Rigid bodies') : scope.bodyModel;
  const pairs = (contacts.pairs || []).map(pairName).filter(Boolean), excluded = contacts.excluded || [], notRun = Object.entries(scope.notEvaluated || {});
  // The live engine names a result twice: as in a recorded run and as in its state.
  const skipped = notRun.filter(([key], i) => notRun.findIndex(([k]) => metricName(k) === metricName(key)) === i);
  const reasons = excluded.map(x => `<li><b>${esc(scopePair(pairName(x)))}</b>${x.reason ? ` ${esc(scopeText(x.reason))}` : ''}</li>`).join(''), shapes = shapesHtml(contacts.collisionShapes);
  el.innerHTML = `
    <div class="drawer-scroll calc-panel">
      <section class="calc-card" id="calc-scope">
        <h3>${T('計算範囲', 'Calculation scope')}</h3>
        <p class="calc-from">${esc(SCOPE_FROM[from]())}</p>
        ${physOutdated() ? staleNote(T('前回の物理結果は旧リビジョンです。最新の慣性を見るには物理を再実行してください。', 'Last physics run is from an older revision. Re-run physics to refresh inertia and metrics.')) : ''}
        <div class="kv"><span>${T('エンジン', 'Engine')}</span><b>${esc(solver)} · ${esc(body)}</b></div>
        <div class="kv"><span>${T('入力', 'Input')}</span><b>${esc(scopeText(scope.input?.summary) || '–')}</b></div>
        <div class="kv"><span>${T('接触の組', 'Contact pairs')}</span>${contacts.evaluated ? `<b>${pairs.length || T('あり', 'Evaluated')}</b>` : NOT_EVALUATED()}</div>
        ${contacts.evaluated && pairs.length ? `<ul class="calc-pairs">${pairs.map(p => `<li>${esc(scopePair(p))}</li>`).join('')}</ul>` : ''}
        ${reasons ? `<ul class="calc-why">${reasons}</ul>` : ''}
        ${shapes ? `<h4>${T('衝突形状', 'Collision shapes')}</h4><ul class="calc-why" id="calc-shapes">${shapes}</ul>` : ''}
        ${trialForcesHtml()}
        ${skipped.length ? `<h4>${T('計算していないもの', 'Not evaluated')}</h4>${skipped.map(([key, why]) => `
          <div class="calc-skip" data-metric="${esc(key)}"><div class="kv"><span>${esc(metricName(key))}</span>${NOT_EVALUATED()}</div>${typeof why === 'string' && why ? `<small>${esc(scopeText(why))}</small>` : ''}</div>`).join('')}` : ''}
        ${scope.limitations?.length ? `<details class="details-fold"><summary>${T('計算の前提', 'Limitations')}</summary><ul class="calc-why">${scope.limitations.map(x => `<li>${esc(scopeText(x))}</li>`).join('')}</ul></details>` : ''}
      </section>
      ${info.joints.length ? `<section class="calc-card" id="calc-joints">
        <h3>${T('関節と連動部品', 'Joints & coupled parts')}</h3>
        <div class="kv"><span>${T('有効慣性', 'Effective inertia')}</span>${info.inertia ? `<b id="calc-inertia">${esc(inertiaText(info.inertia))}</b>` : NOT_EVALUATED()}</div>
        ${jointListHtml(info)}
      </section>` : ''}
    </div>`;
  bindJoints(el);
  wireSheetHandle(el);
}
function renderDrawer() {
  const el = document.getElementById('drawer');
  hideDrawer(!drawerOpen);
  el.classList.toggle('over-hud', activeTab === 'try');
  el.classList.toggle('tall', ['pcb', 'circuit', 'firmware', 'sculta'].includes(activeTab));
  for (const k of ['pcb', 'circuit', 'firmware', 'sculta']) el.classList.toggle('wide-' + k, activeTab === k);
  if (activeTab === 'try') { if (drawerOpen) renderScopePanel(el); return; }

  if (activeTab === 'pcb') { renderPcbPanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'circuit') { renderCircuitPanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'firmware') { renderFirmwarePanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'sculta') { renderScultaPanel(el); wireSheetHandle(el); return; }
  const st = activeStudy();
  if (st) {
    const s = safetyStatus(st), target = (st.targetSf || 2.0).toFixed(1);
    el.innerHTML = `
      <div class="drawer-scroll">
        <div class="sf-banner ${s.cls}">
          ${safetyHead(st)}
          <div class="sf-sub"><span>${esc(st.partLabel || st.partId)} · ${Math.hypot(...st.force).toFixed(1)} N</span><span>Target ${target}×</span></div>
          ${st.straddlesTarget ? `<div class="sf-note">Only the filtered value (${st.filteredSafetyFactor.toFixed(2)}×) reaches ${target}×. The peak does not. Inspect the peak corner before printing.</div>` : ''}
        </div>
        <div class="sf-grid">
          <div class="sf-metric"><span>Peak von Mises</span><b>${st.peak} MPa</b><small>${esc(peakShare(st))} of yield · SF ${st.safetyFactor.toFixed(2)}×</small></div>
          <div class="sf-metric"><span>Filtered (reference)</span><b>${st.filteredStress} MPa</b><small>p95 or 72% of peak · SF ${st.filteredSafetyFactor.toFixed(2)}×</small></div>
        </div>
        <div class="margin-wrap">
          <div class="margin-labels"><span>Peak at this load</span><span>Estimated yield</span></div>
          <div class="margin-vals"><span>${esc(peakShare(st))}</span><span>${st.yieldMpa} MPa</span></div>
          ${marginBar(st.safetyFactor)}
        </div>
        <button class="action-btn" id="btn-find-weak">Find weak point</button>
        <div class="toggle-row">
          <span>Exaggerate bending <span style="color:var(--c-muted);font-family:monospace">×${Number(bendFactor(st).toFixed(1))}</span></span>
          <button class="switch ${exaggerateBending?'on':''}" id="sw-bend"></button>
        </div>
        <details class="details-fold">
          <summary>Analysis details &amp; assumptions</summary>
          <div class="details-box" style="margin-top:6px;padding-top:6px">
            <div class="kv"><span>Part</span><b>${esc(st.partLabel || st.partId)}</b></div>
            <div class="kv"><span>Fixed / Loaded</span><b>${esc(st.fixedFace || 'clamp')} / ${esc(st.loadedFace || 'load')}</b></div>
            <div class="kv"><span>Peak / Surface peak</span><b>${st.peak} / ${st.surfacePeak ?? st.peak} MPa</b></div>
            <div class="kv"><span>95th percentile</span><b>${st.p95} MPa</b></div>
            <div class="kv"><span>Max deflection</span><b>${st.displacement} mm</b></div>
            <div class="kv"><span>Material (${esc(st.material)})</span><b>E=${st.young} MPa · Yield≈${st.yieldMpa}</b></div>
            <div class="kv"><span>Mesh</span><b>${st.elements} quad tets</b></div>
          </div>
          <div class="caption">Linear static isotropic FEA estimate; 3D-printed layer anisotropy and stress concentrations require physical testing.</div>
        </details>
      </div>`;
    wireSheetHandle(el);
    document.getElementById('btn-find-weak').addEventListener('click', () => {
      flyTo(st.peakPt, radius * 1.15 * Math.max(1, Math.min(1.8, canvas.clientHeight / Math.max(1, canvas.clientWidth))));
      showToast(`Peak ${st.peak} MPa (${peakShare(st)} of ${st.yieldMpa} MPa yield · SF ${st.safetyFactor.toFixed(2)}×)`);
    });
    document.getElementById('sw-bend').addEventListener('click', e => {
      exaggerateBending = !exaggerateBending;
      e.currentTarget.classList.toggle('on', exaggerateBending);
    });
    return;
  }

  if (activeTab === 'build') {
    const stepList = buildSteps();
    const hasOfflineKit = !DATA.liveServer && Boolean(document.getElementById('archive'));
    // Offline only the kit can be saved, so it comes before what needs the Studio.
    const isKit = d => hasOfflineKit && d.path === 'kit.zip', all = DATA.downloads || [];
    const dls = [...all.filter(isKit), ...all.filter(d => !isKit(d))];
    const cutFilesHtml = id => `<span class="cut-files">${all.filter(d => d.part === id).map(d => DATA.liveServer
      ? `<a href="${esc(d.url)}" download title="${esc(d.desc)}" aria-label="${esc(d.label)}">${esc(d.format)}</a>` : `<i title="${esc(d.label)}">${esc(d.format)}</i>`).join('')}</span>`;
    const dlMenuItems = dls.length
      ? dls.map((d, i) => {
          if (d.group === 'cut') {
            if (dls.findIndex(q => q.part === d.part) !== i) return '';
            const name = esc(cutParts.find(p => p.id === d.part)?.label || d.part);
            return `<div class="dl-item cut"><b title="${name}">${name}</b>${cutFilesHtml(d.part)}</div>`;
          }
          const href = d.url || `/download/${d.path}`;
          const pack = d.group === 'pcb' ? orderPack() : null;
          const label = esc(pack ? pack.label : d.label), desc = pack ? pack.desc : d.desc || '';
          const style = pack ? pack.style : i === 0 || d.primary ? 'primary' : '';
          if (DATA.liveServer) {
            return `<a class="dl-item ${style}" href="${esc(href)}" download="${esc(pack ? pack.file : '')}"><b>${label}</b><span>${esc(desc)}</span></a>`;
          }
          if (isKit(d)) {
            return `<button type="button" class="dl-item primary" id="dl-offline-kit"><b>${esc(d.label)}</b><span>${esc(d.desc || '')}</span></button>`;
          }
          return `<div class="dl-item disabled ${pack?.style === 'blocked' ? 'blocked' : ''}"><b>${label}</b><span>${esc(desc || 'Open in Studio to download')}</span></div>`;
        }).join('') + (DATA.liveServer
          ? ''
          : hasOfflineKit
            ? `<div class="caption dl-hint">${T('Complete Kit (ZIP) はオフラインでもそのまま保存できます。個別ファイルは <code>t3build studio</code> で開いてください。', 'Complete Kit (ZIP) downloads directly offline. Run <code>t3build studio</code> for individual files.')}</div>`
            : '<div class="caption dl-hint">Run <code>t3build studio</code> to enable direct file downloads.</div>')
      : `<div class="caption" style="padding:6px 8px;margin:0">Build once (<code>t3build build</code>) to generate ${hasBed ? '3MF' : 'DXF'}, STEP &amp; kit files.</div>`;

    const buyItems = DATA.shopping || [];
    const shopHtml = `<div class="shop-box"><h4>Shopping list</h4>${
      buyItems.length
        ? buyItems.map(b => `<div class="kv"><span>${esc(b.label)}</span>${b.qty ? `<b>${esc(b.qty)}</b>` : ''}</div>`).join('')
        : `<div class="caption" style="margin:0">No purchased hardware declared${cutParts.length ? '' : ' — 100% 3D printed parts'}.</div>`
    }</div>`;

    const partsInvHtml = printParts.map(p => {
      const stepIdx = stepList.findIndex(s => inStep(s, p));
      return `<div class="part-row" data-jump-step="${stepIdx}" style="margin-bottom:3px">
        <span class="swatch" style="background:${p.color}"></span>
        <span class="pname">${esc(p.label)}</span>
        <span class="pmat">P${p.bed || 1} · ${p.mass_g}g</span>
      </div>`;
    }).join('') + cutParts.map(p => `<div class="part-row" data-jump-step="${stepList.findIndex(s => inStep(s, p))}" style="margin-bottom:3px">
        <span class="swatch" style="background:${p.color}"></span>
        <span class="pname">${esc(p.label)}</span>
        ${all.some(d => d.part === p.id) ? cutFilesHtml(p.id) : `<span class="pmat">${p.mass_g}g</span>`}
      </div>`).join('');
    const phase = (id, on, kind, value) => `
          <button class="phase-card ${on ? 'active' : ''}" data-phase="${id}">
            <div class="ph-k">${kind}</div>
            <div class="ph-v">${value}</div>
          </button>`;
    const plates = count(plateCount, 'plate', 'プレート'), alsoCut = cutParts.length ? ` + ${cutCount()}` : '';
    const makePhase = hasBed ? phase('bed', buildMode === 'bed', T('工程 1 · 印刷', 'Phase 1 · Print'), `${count(printParts.length, 'part', '部品')} (${plates})${alsoCut}`)
      : cutParts.length ? phase('cut', buildSubTab === 'parts', T('工程 1 · レーザー / CNC 切断', 'Phase 1 · Laser / CNC cut'), cutCount()) : '';
    const made = hasBed ? `${esc(DATA.machine.name)} · ${count(printParts.length, 'part', '部品')} · ${plates}${alsoCut}`
      : cutParts.length ? `${T('レーザー / CNC 切断', 'Laser / CNC cut')} · ${cutCount()}` : count(DATA.parts.filter(p => !p.layer).length, 'part', '部品');

    const stepsBody = stepList.map((s, i) => {
      const txt = typeof s === 'string' ? s : (s.text || s.instruction || '');
      const ids = s?.parts || [];
      const partNames = ids.length ? DATA.parts.filter(p => ids.includes(p.id)).map(p => p.label) : [];
      const checkTip = activeBuildStep === i && partNames.length
        ? `<div class="step-tip"><b>${T('使う部品', 'Pick up')} (${partNames.length}):</b> ${esc(partNames.join(T('、', ', ')))}${T('。', '. ')}${esc(stepAdvice(s))}</div>`
        : '';
      const wrong = wrongPromise(s, txt);
      const fixTip = wrong.length ? `<div class="step-tip warn">⚠ ${isJa(txt) ? `${esc(someNames(wrong, true))}はサポートが必要です（この手順の文とは違います）。` : `${esc(someNames(wrong))}: supports are needed, although this step says otherwise.`}</div>` : '';
      return `
        <div class="step-card ${activeBuildStep===i?'active':''}" data-step="${i}">
          <div class="step-num">${i+1}</div>
          <div class="step-body"><div class="step-txt">${esc(txt)}</div>${fixTip}${checkTip}</div>
        </div>`;
    }).join('');

    el.innerHTML = `
      <div class="drawer-scroll">
        ${printWarnHtml()}
        <div class="build-head">
          <div>
            <div class="build-title">${esc(DATA.title)}</div>
            <div class="build-meta">${made}</div>
          </div>
          <div class="dl-wrap">
            <button class="dl-trigger" id="btn-dl-menu" type="button" aria-expanded="false">${T('ダウンロード', 'Download')} ▾</button>
            <div class="dl-menu" id="dl-menu">${dlMenuItems}</div>
          </div>
        </div>
        <div class="phase-cards">${makePhase}${phase('assembly', buildMode === 'assembly' && (hasBed || !makePhase || buildSubTab === 'steps'),
          makePhase ? T('工程 2 · 組み立て', 'Phase 2 · Assemble') : T('組み立て', 'Assemble'), `${T('組み立てる', 'Put together')} (${count(stepList.length, 'step', '手順')})`)}
        </div>
        <div class="build-subtabs" role="tablist">
          <button data-bsub="steps" class="${buildSubTab==='steps'?'on':''}">${T('手順', 'Steps')} (${stepList.length})</button>
          <button data-bsub="parts" class="${buildSubTab==='parts'?'on':''}">${T('部品', 'Parts')} (${printParts.length + cutParts.length})</button>
        </div>
        ${buildSubTab === 'steps' ? stepsBody + quickStripHtml() : partsInvHtml + shopHtml}
      </div>${DATA.liveServer ? SAY_BOX : ''}`;
    wireSheetHandle(el);
    bindQuickStrip();
    document.getElementById('btn-dl-menu')?.addEventListener('click', e => {
      e.stopPropagation();
      // In the sheet of a phone the list opens below the button and pushes the rest down.
      const menu = document.getElementById('dl-menu'), show = !menuOpen('dl-menu');
      setMenu('dl-menu', show);
      if (!show) return;
      if (canvas.clientWidth <= 560) e.currentTarget.scrollIntoView({ block: 'start' }); else fitDownloadMenu(menu, e.currentTarget);
    });
    document.getElementById('dl-offline-kit')?.addEventListener('click', () => {
      const elArch = document.getElementById('archive');
      if (!elArch) return;
      try {
        const bin = atob(elArch.textContent.trim());
        const bytes = new Uint8Array(bin.length);
        for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
        const blob = new Blob([bytes], { type: 'application/zip' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        const safe = fileStem(DATA.title);
        a.href = url; a.download = `${safe}-${DATA.version || 'kit'}.zip`;
        document.body.appendChild(a); a.click(); a.remove();
        setTimeout(() => URL.revokeObjectURL(url), 4000);
        setMenu('dl-menu', false);
      } catch {
        showToast(T('ZIP の展開に失敗しました', 'Could not unpack embedded kit.zip'));
      }
    });
    el.querySelectorAll('[data-phase]').forEach(b => b.addEventListener('click', () => {
      const next = b.dataset.phase;
      // Without a print bed there is one view of the model, so the cards only choose between the lists.
      if (!hasBed) { buildSubTab = next === 'cut' ? 'parts' : 'steps'; renderDrawer(); return; }
      if (buildMode !== next) {
        buildMode = next; bedRun.play = false; asmRun.scrub = null; moveInStart = performance.now();
        setView('iso'); renderDrawer(); renderDock(); renderMobStepStrip();
      }
    }));
    el.querySelectorAll('[data-bsub]').forEach(b => b.addEventListener('click', () => {
      buildSubTab = b.dataset.bsub; renderDrawer();
    }));
    el.querySelectorAll('.step-card').forEach(c => c.addEventListener('click', () => {
      if (buildMode !== 'assembly') { buildMode = 'assembly'; setView('iso'); }
      setBuildStep(Number(c.dataset.step));
    }));
    el.querySelectorAll('[data-jump-step]').forEach(r => r.addEventListener('click', e => {
      if (e.target.closest('.cut-files')) return;
      const idx = Number(r.dataset.jumpStep);
      if (idx >= 0) { buildMode = 'assembly'; buildSubTab = 'steps'; setView('iso'); setBuildStep(idx); }
    }));
    return;
  }

  // Editor -> Parts tree + Weight / Size + Joints
  const totalMass = DATA.parts.reduce((s, p) => s + (p.process === 'reference' ? 0 : p.mass_g), 0);
  const partsHtml = DATA.parts.map(p => {
    const isOpen = openParts.has(p.id);
    const ops = (p.ops && p.ops.length)
      ? p.ops.map((o, idx) => `<div class="op-row"><span>${idx+1} ${esc(o.op)}</span><span>${esc(p.material)}</span></div>`).join('')
      : `<div class="op-row"><span>1 Solid body</span><span>${p.mass_g} g</span></div>`;
    return `
      <div class="part-item ${isOpen?'open':''} ${p.layer && !layerOn[p.layer] ? 'off' : ''}" data-pid="${p.id}">
        <div class="part-row ${selectedPartId===p.id?'selected':''}">
          <span style="color:var(--c-muted);font-size:10px">${isOpen?'▾':'▸'}</span>
          <span class="swatch" style="background:${p.color}"></span>
          <span class="pname">${esc(p.label)}</span>
          <span class="pmat">${esc(p.material)}</span>
        </div>
        <div class="ops-list">${ops}</div>
      </div>`;
  }).join('');

  const jointSet = jointInfo();
  const jointsHtml = hasMech ? `
    <div class="joint-box">
      <div class="kv"><span>${T('関節', 'Joints')} ${jointSet.joints.length || 1}</span><b>${esc(DATA.driver.label || 'Drive')}</b></div>
      <div class="joint-row">
        <input id="ed-joint-sl" type="range" min="0" max="1000" aria-label="${esc(DATA.driver.label || 'Drive')}" value="${Math.round(mech.t*1000)}">
        <span class="joint-num" id="ed-joint-val">${Math.round(mech.t*(DATA.driver.span||360))}${DATA.driver.unit||'°'}</span>
      </div>
      ${jointSet.joints.length ? jointListHtml(jointSet) : ''}
    </div>` : '';

  const present = LAYERS.map(([k, name]) => [k, name, DATA.parts.filter(p => p.layer === k).length]).filter(l => l[2]);
  const layersHtml = present.length ? `
    <div class="layers-box" id="layers-box">
      ${present.map(([k, name, n]) => `
        <div class="toggle-row">
          <span class="lname">${name}<span class="lcount">${n}</span></span>
          <button class="switch ${layerOn[k]?'on':''}" role="switch" aria-checked="${layerOn[k]}" aria-label="${name}" data-layer="${k}"></button>
        </div>`).join('')}
    </div>` : '';

  el.innerHTML = `
    <div class="drawer-scroll">${layersHtml}${partsHtml}</div>
    <div class="drawer-foot">
      <div class="kv"><span>Total weight</span><b>About ${Math.round(totalMass)} g</b></div>
      <div class="kv"><span>Overall size</span><b>${DATA.size.map(x=>Math.round(x)).join(' × ')} mm</b></div>
      <div class="kv"><span>Units</span><b>Metric (mm)</b></div>
      ${jointsHtml}
    </div>`;
  bindJoints(el);
  wireSheetHandle(el);

  el.querySelectorAll('[data-layer]').forEach(sw => sw.addEventListener('click', () => {
    const k = sw.dataset.layer;
    layerOn[k] = !layerOn[k];
    sw.classList.toggle('on', layerOn[k]);
    sw.setAttribute('aria-checked', String(layerOn[k]));
    for (const p of DATA.parts) if (p.layer === k) el.querySelector(`.part-item[data-pid="${p.id}"]`).classList.toggle('off', !layerOn[k]);
  }));
  el.querySelectorAll('.part-item').forEach(item => {
    item.querySelector('.part-row').addEventListener('click', () => {
      const pid = item.dataset.pid;
      selectedPartId = pid;
      if (openParts.has(pid)) openParts.delete(pid); else openParts.add(pid);
      renderDrawer();
    });
  });
  document.getElementById('ed-joint-sl')?.addEventListener('input', e => {
    mech.auto = false; mech.vel = 0;
    mech.t = Number(e.target.value) / 1000;
    document.getElementById('ed-joint-val').textContent = Math.round(mech.t * (DATA.driver.span||360)) + (DATA.driver.unit||'°');
  });
}

function bindChange(message, after = () => {}) {
  document.getElementById('dock-change').addEventListener('click', () => {
    const next = editorTool !== 'change';
    setAnnotateMode(next);
    if (next) showToast(message);
    after();
  });
}

const secondsText = () => `${extReplay.t.toFixed(2)} / ${extSpan.toFixed(2)} s`;
function renderReplayDock(wrap) {
  wrap.innerHTML = `
    <div class="try-hud ext-hud">
      <button class="dock-btn" id="ext-play" ${extSpan ? '' : 'disabled'}></button>
      <input id="ext-scrub" type="range" min="0" max="1000" step="1" value="0" aria-label="${T('再生位置', 'Playback position')}" ${extSpan ? '' : 'disabled'}>
      <output id="ext-time"></output>
      <button class="dock-btn" id="ext-speed" title="${T('再生の速さ', 'Playback speed')}"></button>
      <button class="dock-btn cta" id="dock-change">Change</button>
    </div>`;
  document.getElementById('ext-play').addEventListener('click', () => { extReplay.play = !extReplay.play; updateReplayRow(); });
  document.getElementById('ext-scrub').addEventListener('input', e => {
    extReplay.play = false; extReplay.t = extSpan * Number(e.target.value) / 1000;
    updateReplayRow();
  });
  document.getElementById('ext-speed').addEventListener('click', () => {
    extReplay.speed = EXT_SPEEDS[(EXT_SPEEDS.indexOf(extReplay.speed) + 1) % EXT_SPEEDS.length];
    updateReplayRow();
  });
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
  updateReplayRow();
}
function updateReplayRow() {
  const scrub = document.getElementById('ext-scrub');
  if (!scrub) return;
  scrub.value = extSpan ? Math.round(extReplay.t / extSpan * 1000) : 0;
  scrub.setAttribute('aria-valuetext', secondsText());
  setText('ext-play', extReplay.play ? T('一時停止', 'Pause') : T('再生', 'Play'));
  setText('ext-time', secondsText());
  setText('ext-speed', `${extReplay.speed}×`);
}
function renderTryDock(wrap) {
  if (extReplay.on) return renderReplayDock(wrap);
  const isMech = tryIsMech(), on = mj.on;
  const canDrop = !isMech || (on && mj.info.freeBase);
  const kind = shownDrive(), follows = DATA.parts.some(p => p.motion?.degrees);
  const stats = !isMech ? null
    : kind === 'tilt' ? [['Angle', 'try-c1'], ...(on ? [['Grab', 'try-f']] : [])]
    : kind === 'slide' ? [['Travel', 'try-c1'], ...(follows ? [['Driven', 'try-c2']] : []), ['Speed', 'try-rpm'], ...(on ? [['Force', 'try-torque'], ['Grab', 'try-f']] : [])]
    : [['Drive', 'try-c1'], ['Driven', 'try-c2'], ['Speed', 'try-rpm'], ...(on ? [['Torque', 'try-torque'], ['Grab', 'try-f']] : [])];
  const skipped = contactSkipped();
  const free = [['Grab', 'try-f'], ['Tilt', 'try-tilt'], ...(skipped ? [] : [[on ? 'Contact' : 'Impact', 'try-imp']])];
  const tilt = on ? Math.round(mj.state.gravityTilt || 0) : sim.tiltDeg;
  const btn = (id, label) => `<button class="dock-btn" id="${id}">${label}</button>`;
  wrap.innerHTML = `
    <div class="try-hud">
      <div class="try-stats" id="try-stats">${(stats || free).map(([label, id]) => `<span>${ui(label)}<b id="${id}">–</b></span>`).join('')}${skipped
        ? `<button type="button" class="calc-pill" id="try-contact-scope" title="${T('計算範囲を開く', 'Open the calculation scope')}">${T('接触: 未評価', 'Contact: Not evaluated')}</button>` : ''}</div>
      <div class="try-actions">
        ${isMech ? btn('try-auto', ui('Auto')) : ''}
        ${btn('try-flick', ui('Flick'))}
        ${canDrop ? btn('try-drop', ui('Drop')) : ''}
        ${on ? btn('try-pause', ui('Pause')) : ''}
        ${btn('try-restart', ui('Restart'))}
        ${on || !isMech ? `<label class="try-tilt">${ui('Gravity')}<input id="try-gravity" type="range" min="-40" max="40" step="1" value="${tilt}"><output id="try-gravity-val">${tilt}°</output></label>` : ''}
        ${isMech ? `<button class="dock-btn" id="try-snd" title="Toggle click sound">${soundOn?'🔊':'🔇'}</button>` : ''}
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>
    </div>`;
  const click = (id, fn) => document.getElementById(id)?.addEventListener('click', fn);
  const setTilt = deg => {
    const slider = document.getElementById('try-gravity');
    if (!slider) return;
    slider.value = deg; document.getElementById('try-gravity-val').textContent = `${deg}°`;
    if (mj.on) sendCmd({ cmd: 'tilt', degrees: deg }); else sim.tiltDeg = deg;
  };
  document.getElementById('try-gravity')?.addEventListener('input', e => setTilt(Number(e.target.value)));
  click('try-auto', () => {
    tryHintDismissed = true;
    if (mj.on) return sendCmd({ cmd: 'drive', value: !mj.state.driving });
    mech.auto = !mech.auto; if (mech.auto) mech.vel = 0;
  });
  click('try-flick', () => {
    tryHintDismissed = true;
    mech.flickAt = performance.now();
    if (mj.on) return sendCmd({ cmd: 'flick', dir: 1 });
    if (hasMech) {
      mech.auto = false;
      const wDeg = DATA.driver.spin?.omega ? DATA.driver.spin.omega * 180 / Math.PI : 420;
      // A drive with two ends goes to the far one: a drawer opens or closes.
      if (!DATA.driver.loop) mech.dir = mech.t > 0.5 ? -1 : 1;
      mech.vel = (driveKind === 'spin' ? wDeg / Math.max(driveSpan, 1) : 2.2) * mech.dir;
    } else for (const b of sim.bodies) { b.vel[0]+=360; b.vel[2]+=220; b.ang[1]+=4.5; }
  });
  click('try-drop', () => { tryHintDismissed = true; if (mj.on) sendCmd({ cmd: 'drop', height: 45 }); else initLiveBodies(45); });
  click('try-pause', () => sendCmd({ cmd: 'pause', value: !mj.state.paused }));
  click('try-restart', () => {
    if (mj.on) sendCmd({ cmd: 'reset' });
    else if (hasMech) { mech.t = 0; mech.vel = 0; mech.auto = false; }
    else initLiveBodies(4);
    setTilt(0);
  });
  click('try-contact-scope', () => showScope(true));
  click('try-snd', e => { soundOn = !soundOn; e.currentTarget.textContent = soundOn ? '🔊' : '🔇'; });
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
}

function setBuildStep(i) {
  activeBuildStep = Math.max(0, Math.min(buildSteps().length - 1, i));
  asmRun.scrub = null;
  moveInStart = performance.now();
  renderDrawer(); renderDock(); renderMobStepStrip();
}
function renderBuildDock(wrap) {
  const nSteps = buildSteps().length, bed = buildMode === 'bed';
  const note = '<span class="illus" title="Illustrative preview — not slicer toolpath or print time">Illustration</span>';
  const segsHtml = Array.from({ length: nSteps }, (_, idx) =>
    `<button class="asm-seg ${idx < activeBuildStep ? 'done' : ''}" data-seg="${idx}" aria-label="Jump to step ${idx+1}"><span class="asm-fill" style="width:${idx < activeBuildStep ? 100 : idx === activeBuildStep ? 100 : 0}%"></span></button>`
  ).join('');
  wrap.innerHTML = `
    <div class="dock-sub open">
      ${bed ? `
        <button class="dock-btn" id="b-play" style="min-width:58px"></button>
        <input id="b-slider" type="range" min="0" max="100" step="0.5" aria-label="Print progress">
        <span id="b-pct" style="font-family:monospace;min-width:36px;text-align:right"></span>
        <button class="dock-btn" id="b-top" title="Top-down bed view">Top</button>`
      : `<button class="dock-btn" id="b-replay">Replay step</button>
         <input id="b-asm-scrub" type="range" min="0" max="100" value="${Math.round(moveIn()*100)}" style="width:92px" aria-label="Scrub step insertion">
         <div class="asm-segs">${segsHtml}</div>`}
      ${note}
    </div>
    <div class="dock">
      ${hasBed ? `<span class="seg" role="group" aria-label="Build view">
        <button data-build="bed" class="${bed?'on':''}" aria-pressed="${bed}">Print bed</button>
        <button data-build="assembly" class="${bed?'':'on'}" aria-pressed="${!bed}">Assembly</button>
      </span>` : ''}
      <span class="dock-count" style="font-size:12px;color:var(--c-muted);padding:0 4px 0 8px;white-space:nowrap">${bed ? count(plateCount, 'plate', 'プレート') : T(`手順 ${activeBuildStep+1} / ${nSteps}`, `Step ${activeBuildStep+1} of ${nSteps}`)}</span>
      <button class="dock-btn" id="b-prev" aria-label="Previous step" ${activeBuildStep <= 0 ? 'disabled' : ''}>◀</button>
      <button class="dock-btn" id="b-next" aria-label="Next step" ${activeBuildStep >= nSteps - 1 ? 'disabled' : ''}>▶</button>
      <button class="dock-btn cta" id="dock-change">Change</button>
    </div>`;
  wrap.querySelectorAll('[data-build]').forEach(b => b.addEventListener('click', () => {
    if (buildMode === b.dataset.build) return;
    buildMode = b.dataset.build;
    bedRun.play = false; asmRun.scrub = null; moveInStart = performance.now();
    setView('iso'); renderDrawer(); renderDock(); renderMobStepStrip();
  }));
  document.getElementById('b-play')?.addEventListener('click', () => {
    if (!bedRun.play && bedRun.t >= 1) bedRun.t = 0;
    bedRun.play = !bedRun.play;
    updatePrintRow();
  });
  document.getElementById('b-slider')?.addEventListener('input', e => {
    bedRun.play = false; bedRun.t = Number(e.target.value) / 100;
    updatePrintRow();
  });
  document.getElementById('b-top')?.addEventListener('click', () => setView('top'));
  document.getElementById('b-replay')?.addEventListener('click', () => { asmRun.scrub = null; moveInStart = performance.now(); });
  document.getElementById('b-asm-scrub')?.addEventListener('input', e => { asmRun.scrub = Number(e.target.value) / 100; });
  wrap.querySelectorAll('[data-seg]').forEach(s => s.addEventListener('click', () => setBuildStep(Number(s.dataset.seg))));
  document.getElementById('b-prev').addEventListener('click', () => setBuildStep(activeBuildStep - 1));
  document.getElementById('b-next').addEventListener('click', () => setBuildStep(activeBuildStep + 1));
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
  updatePrintRow();
}
function updatePrintRow() {
  const play = document.getElementById('b-play');
  if (!play) return;
  play.textContent = bedRun.play ? 'Pause' : 'Play';
  document.getElementById('b-slider').value = bedRun.t * 100;
  document.getElementById('b-pct').textContent = `${Math.round(bedRun.t * 100)}%`;
  const msK = document.querySelector('#mob-step-strip .ms-k');
  if (msK && buildMode === 'bed') msK.textContent = printLabel();
}

function renderDock() {
  paintPinPill();
  const wrap = document.getElementById('dock-wrap');
  if (activeTab === 'try') return renderTryDock(wrap);
  if (activeTab === 'build') return renderBuildDock(wrap);
  const st = activeStudy();
  if (st) {
    // Study-specific dock (P1.11)
    wrap.innerHTML = `
      <div class="dock-sub open">${mpaScaleHtml(st)}</div>
      <div class="dock">
        <button class="dock-btn" id="st-explain">Explain result</button>
        <button class="dock-btn" id="st-force">Request load case</button>
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>`;
    document.getElementById('st-explain')?.addEventListener('click', () => {
      showToast(`${safetyStatus(st).text}: peak ${st.peak} MPa of ${st.yieldMpa} MPa yield (SF ${st.safetyFactor.toFixed(2)}×) under ${Math.hypot(...st.force).toFixed(1)} N.`);
    });
    document.getElementById('st-force')?.addEventListener('click', () => {
      setAnnotateMode(true);
      showToast(T('力をかける面、または固定する面をタップ', 'Click a face to request a new force or clamp load case'));
    });
    bindChange(T('荷重や形を変えたい面をタップ', 'Click a face to request a load/geometry change'), renderDock);
    return;
  }

  // Editor & Stress dock
  const gauge = measurePts.length === 2 ? `<b style="font-family:monospace">${V3.len(V3.sub(measurePts[1], measurePts[0])).toFixed(2)} mm</b>`
    : `<span style="color:var(--c-muted)">${measurePts.length ? 'Pick the second point' : 'Pick two points on the model'}</span>`;
  wrap.innerHTML = `
    <div class="dock-sub ${editorTool==='measure'?'open':''}" id="dock-gauge">
      ${gauge}
      <button class="dock-btn" id="meas-clear" style="height:24px" ${measurePts.length ? '' : 'disabled'}>Clear</button>
    </div>
    <div class="dock-sub ${explodeOpen?'open':''}" id="dock-exp">
      <span style="color:var(--c-muted)">Explode</span>
      <input id="sl-exp" type="range" min="0" max="100" value="${Math.round(explodeAmt*100)}">
      <span id="val-exp" style="font-family:monospace;min-width:34px">${Math.round(explodeAmt*100)}%</span>
    </div>
    <div class="dock">
      <button class="dock-btn ${editorTool==='select'?'primary':''}" id="dock-sel" title="Select / Orbit">
        <svg viewBox="0 0 24 24"><path d="M5 3l14 9-6 1.5L10.5 20Z"/></svg>
      </button>
      <button class="dock-btn ${editorTool==='measure'?'primary':''}" id="dock-meas" title="Measure distance">
        <svg viewBox="0 0 24 24"><path d="M21 6 6 21M16 7l2 2M12 11l2 2M8 15l2 2"/></svg>
      </button>
      <button class="dock-btn ${explodeOpen?'primary':''}" id="dock-explode-btn" title="Explode assembly">
        <svg viewBox="0 0 24 24"><rect x="3" y="3" width="7" height="7" rx="1"/><rect x="14" y="14" width="7" height="7" rx="1"/><path d="M14 4h6v6M4 14v6h6"/></svg>
      </button>
      <button class="dock-btn cta" id="dock-change">
        <svg viewBox="0 0 24 24"><path d="M21 11.5a8.38 8.38 0 0 1-.9 3.8 8.5 8.5 0 0 1-7.6 4.7 8.38 8.38 0 0 1-3.8-.9L3 21l1.9-5.7a8.38 8.38 0 0 1-.9-3.8 8.5 8.5 0 0 1 4.7-7.6 8.38 8.38 0 0 1 3.8-.9h.5a8.48 8.48 0 0 1 8 8v.5Z"/></svg>
        Change
      </button>
    </div>`;

  document.getElementById('dock-sel').addEventListener('click', () => {
    editorTool = 'select'; measurePts = []; canvas.classList.remove('crosshair'); renderDock();
  });
  document.getElementById('dock-meas').addEventListener('click', () => {
    editorTool = editorTool === 'measure' ? 'select' : 'measure';
    measurePts = [];
    canvas.classList.toggle('crosshair', editorTool === 'measure');
    if (editorTool === 'measure') showToast('Click two points on the model to measure distance');
    renderDock();
  });
  document.getElementById('meas-clear').addEventListener('click', () => { measurePts = []; renderDock(); });
  document.getElementById('dock-explode-btn').addEventListener('click', () => {
    explodeOpen = !explodeOpen;
    if (!explodeOpen) explodeGoal = 0;
    else if (explodeAmt < 0.01 || explodeGoal === 0) explodeGoal = EXPLODE_START;
    renderDock();
  });
  document.getElementById('sl-exp')?.addEventListener('input', e => {
    explodeGoal = null;
    explodeAmt = Number(e.target.value) / 100;
    setText('val-exp', `${e.target.value}%`);
  });
  bindChange(T('直したい部品をタップ', 'Click a part to add a pinned edit note'), renderDock);
}

