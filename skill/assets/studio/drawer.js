// UI Builders -------------------------------------------------------------------------------
// `stress.strength()` decides. The headline is yield / peak stress, null while nobody knows the yield of the material.
const VERDICT_LOOK = { pass: ['sf-pass', '#4ade80'], review: ['sf-warn', '#f59e0b'], marginal: ['sf-warn', '#f59e0b'], weak: ['sf-bad', '#f87171'], notEvaluated: ['sf-none', '#98968f'] };
const rated = st => st.safetyFactor != null;
function safetyStatus(st) {
  const [cls, color] = VERDICT_LOOK[st.verdict];
  return { cls, color, text: said(st.verdictText, st.ja) };
}
// Rounded down, so that 1.96 does not read as a passed 2.0.
const sfText = sf => (Math.floor(sf * 10 + 1e-6) / 10).toFixed(1);
const factor = sf => sf == null ? '–' : `${sf.toFixed(2)}×`;
const yieldText = st => rated(st) ? `${st.yieldMpa} MPa` : T('不明', 'unknown');
function safetyHead(st) {
  const s = safetyStatus(st);
  return `<div class="sf-head"><span class="sf-num">${T('安全率', 'Safety factor')} ${rated(st) ? sfText(st.safetyFactor) : '–'}</span><span class="${s.cls}">${esc(s.text)}</span></div>`;
}
// Some stress is never 0%.
const percent = x => x >= 10 ? `${Math.round(x)}%` : x >= 0.1 ? `${x.toFixed(1)}%` : x > 0 ? '< 0.1%' : '0%';
const peakShare = st => !rated(st) ? T('降伏強度が不明', 'yield unknown') : T(`降伏強度の ${peakPct(st)}`, `${peakPct(st)} of yield`);
// The scale stands still while the load changes. The mark shows where the peak of now is on it.
function mpaScaleHtml(st) {
  const top = colorTop(st), at = Math.min(100, 100 * st.peak / top);
  const note = st.yieldMpa ? T(`0 → 降伏強度 ${st.yieldMpa} MPa (赤 = 100%以上)`, `0 → Yield ${st.yieldMpa} MPa (Red ≥ 100%)`) : T('相対スケール（材料強度未評価）', 'Relative scale (yield not evaluated)');
  return `<div class="mpa-scale" id="mpa-scale"><span>0</span><span class="mpa-bar" style="background:${JET_CSS}"><i class="mpa-now" style="left:${at.toFixed(1)}%" title="${T('今の最大応力', 'Peak now')} ${st.peak} MPa"></i></span><span>${mpa(top)} MPa</span><small>${note}</small></div>`;
}
function marginBar(sf) {
  if (sf == null) return '';
  const pct = Math.max(4, Math.min(96, (1.0 / Math.max(sf, 0.2)) * 100));
  return `<div class="margin-bar"><div class="margin-mark" style="left:${pct}%"></div></div>`;
}

const tabTip = document.getElementById('tab-tip');
let tabTipTimer = 0;
function hideTabTip() { clearTimeout(tabTipTimer); tabTip.classList.remove('open'); }
function showTabTip(btn, st) {
  tabTip.innerHTML = `
    ${safetyHead(st)}
    <div class="sf-sub"><span>${esc(st.label)}</span><span>${T('目標', 'Target')} ${st.targetSf.toFixed(1)}</span></div>
    <div class="margin-wrap">
      <div class="margin-labels"><span>${T('かけた荷重 (1×)', 'Applied load (1×)')}</span><span>${T('降伏する荷重', 'Yield capacity')}</span></div>
      ${marginBar(st.safetyFactor)}
    </div>
    <div class="kv"><span>${T('最大応力', 'Peak von Mises')} (${esc(peakShare(st))})</span><b>${st.peak} MPa</b></div>
    <div class="kv"><span>${T('平滑化した安全率（参考）', 'Filtered SF (reference)')}</span><b>${factor(st.filteredSafetyFactor)}</b></div>
    <div class="kv"><span>${T('降伏強度の仮定', 'Assumed yield')} (${esc(st.material)})</span><b>${yieldText(st)}</b></div>`;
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
    else if (litPartId) lightPart(null);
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
    { id: 'pm-try', title: robotTree ? 'Pose & push the robot in MuJoCo 4.2' : hasMech ? 'Test mechanism in MuJoCo 4.2' : 'Drop & tilt test in MuJoCo 4.2', desc: 'Interactive 500 Hz physics on desk', fn: () => switchTab('try') },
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
  lightPart(null);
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
  const tr = document.getElementById('stage-tr'), before = { target: [...cam.target], dist: cam.dist };
  if (id === 'try') {
    tr.innerHTML = (DATA.liveServer ? '<button class="icbtn" id="try-engine"></button>'
      : robotTree ? `<span class="engine-pill" id="try-offline" title="${T('姿勢だけを表示します。Studio（t3build studio）では MuJoCo で動きます', 'Shows poses only. Studio (t3build studio) runs MuJoCo')}">${OFFLINE}</span>`
      : `<span class="engine-pill" id="try-offline" title="${T('ブラウザ内の簡易計算です。Studio（t3build studio）では MuJoCo で動きます', 'A simple approximation in this page. Studio (t3build studio) runs MuJoCo')}">${T('ローカル計算（近似）', 'Local physics · approx')}</span>`)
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
      <button class="icbtn ${drawerOpen?'active':''}" id="btn-drawer">${id==='build'?'Steps':activeStudy()?T('結果', 'Results'):panel?'Panel':'Parts'}</button>`;
    bindTopRight();
  }
  setView('iso');
  renderDrawer();
  renderDock();
  renderMobStepStrip();
  frameAroundPanel();
  if (activeStudy()) glideFrom(before);
  if (id === 'try' && mj.want) startPhysics();
}

// Sliders and joints stand above the parts, so `Parts` goes to the list. False when it is there already or the panel has none.
const LIST_GAP = 6; // px above the first part
function showPartList() {
  const el = document.getElementById('drawer'), first = el.querySelector('.part-item');
  if (!first) return false;
  // On a phone the sheet of a robot scrolls as a whole, under its handle.
  const whole = getComputedStyle(el).overflowY === 'auto', box = whole ? el : el.querySelector('.drawer-scroll');
  const head = LIST_GAP + (whole ? el.querySelector('.sheet-handle').offsetHeight : 0);
  const top = box.scrollTop + first.getBoundingClientRect().top - box.getBoundingClientRect().top - head;
  const wanted = Math.min(top, box.scrollHeight - box.clientHeight);
  if (wanted - box.scrollTop < 2) return false;
  box.scrollTo({ top: wanted, behavior: REDUCED.matches ? 'auto' : 'smooth' });
  return true;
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
    const folded = drawerOpen && sheetCollapsed && document.querySelector('#drawer .part-item');
    if (folded) foldSheet(false);
    if ((drawerOpen && showPartList()) || folded) return;
    drawerOpen = !drawerOpen;
    sheetCollapsed = false;
    e.currentTarget.classList.toggle('active', drawerOpen);
    hideDrawer(!drawerOpen);
    document.getElementById('drawer').classList.remove('sheet-collapsed');
    if (drawerOpen) showPartList();
    setTimeout(followPanel, SHEET_MS, true);
  });
}
document.querySelectorAll('#view-menu [data-view]').forEach(b => b.addEventListener('click', () => {
  setView(b.dataset.view);
  setMenu('view-menu', false);
}));

const SHEET_MS = 220; // a little longer than the transition of .drawer
function foldSheet(folded) {
  sheetCollapsed = folded;
  document.getElementById('drawer').classList.toggle('sheet-collapsed', folded);
  setTimeout(followPanel, SHEET_MS, true);
}
function wireSheetHandle(el) {
  const h = document.createElement('button');
  h.type = 'button'; h.className = 'sheet-handle';
  h.setAttribute('aria-label', 'Toggle sheet height');
  h.addEventListener('click', () => foldSheet(!sheetCollapsed));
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
const pairName = p => String(p?.pair ?? p).replace(/<->/g, '×');
// A solver says its sentences in English and brings the Japanese ones in `ja`.
const said = (text, ja) => JAPANESE && ja?.[text] || text;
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
  run: () => robotTree ? T(`前回の実行（${lastRun.mode || 'physics'}）。この画面は姿勢だけを表示します`, `Last run (${lastRun.mode || 'physics'}). This page only shows poses`) : T(`前回の実行（${lastRun.mode || 'physics'}）。この画面の動きは、ローカル計算による近似です`, `Last run (${lastRun.mode || 'physics'}). The motion on this page is a local physics approximation`),
  page: () => robotTree ? T('物理は計算していません。t3build studio で開くと MuJoCo が計算します', 'No physics is computed here. Open with t3build studio to run MuJoCo') : T('このページ内の簡易計算', 'A simple approximation in this page'),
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
  const { from, scope } = shownScope(), say = text => said(text, scope.ja), contacts = scope.contacts || {}, info = jointInfo();
  const solver = String(scope.solver || 'MuJoCo').replace(/^(MuJoCo \d+\.\d+)\.\d+$/, '$1') + (from === 'page' && !robotTree ? T('（近似）', ' (approx)') : '');
  const body = !scope.bodyModel || scope.bodyModel === 'rigid' ? T('剛体', 'Rigid bodies') : scope.bodyModel;
  const pairs = (contacts.pairs || []).map(p => pairName(say(p))), excluded = contacts.excluded || [], notRun = Object.entries(scope.notEvaluated || {});
  // The live engine names a result twice: as in a recorded run and as in its state.
  const skipped = notRun.filter(([key], i) => notRun.findIndex(([k]) => metricName(k) === metricName(key)) === i);
  const reasons = excluded.map(x => `<li><b>${esc(pairName(say(x.pair)))}</b>${x.reason ? ` ${esc(say(x.reason))}` : ''}</li>`).join(''), shapes = shapesHtml(contacts.collisionShapes);
  el.innerHTML = `
    <div class="drawer-scroll calc-panel">
      ${robotTree ? robotHtml() : ''}
      <section class="calc-card" id="calc-scope">
        <h3>${T('計算範囲', 'Calculation scope')}</h3>
        <p class="calc-from">${esc(SCOPE_FROM[from]())}</p>
        ${physOutdated() ? staleNote(T('前回の物理結果は旧リビジョンです。最新の慣性を見るには物理を再実行してください。', 'Last physics run is from an older revision. Re-run physics to refresh inertia and metrics.')) : ''}
        <div class="kv"><span>${T('エンジン', 'Engine')}</span><b>${esc(solver)} · ${esc(body)}</b></div>
        <div class="kv"><span>${T('入力', 'Input')}</span><b>${esc(say(scope.input?.summary) || '–')}</b></div>
        <div class="kv"><span>${T('接触の組', 'Contact pairs')}</span>${contacts.evaluated ? `<b>${pairs.length || T('あり', 'Evaluated')}</b>` : NOT_EVALUATED()}</div>
        ${contacts.evaluated && pairs.length ? `<ul class="calc-pairs">${pairs.map(p => `<li>${esc(p)}</li>`).join('')}</ul>` : ''}
        ${reasons ? `<ul class="calc-why">${reasons}</ul>` : ''}
        ${shapes ? `<h4>${T('衝突形状', 'Collision shapes')}</h4><ul class="calc-why" id="calc-shapes">${shapes}</ul>` : ''}
        ${trialForcesHtml()}
        ${skipped.length ? `<h4>${T('計算していないもの', 'Not evaluated')}</h4>${skipped.map(([key, why]) => `
          <div class="calc-skip" data-metric="${esc(key)}"><div class="kv"><span>${esc(metricName(key))}</span>${NOT_EVALUATED()}</div>${typeof why === 'string' && why ? `<small>${esc(say(why))}</small>` : ''}</div>`).join('')}` : ''}
        ${scope.limitations?.length ? `<details class="details-fold"><summary>${T('計算の前提', 'Limitations')}</summary><ul class="calc-why">${scope.limitations.map(x => `<li>${esc(say(x))}</li>`).join('')}</ul></details>` : ''}
      </section>
      ${info.joints.length ? `<section class="calc-card" id="calc-joints">
        <h3>${T('関節と連動部品', 'Joints & coupled parts')}</h3>
        <div class="kv"><span>${T('有効慣性', 'Effective inertia')}</span>${info.inertia ? `<b id="calc-inertia">${esc(inertiaText(info.inertia))}</b>` : NOT_EVALUATED()}</div>
        ${jointListHtml(info)}
      </section>` : ''}
    </div>`;
  bindJoints(el);
  syncRobot();
  wireSheetHandle(el);
}
// Parameters of d.param(). A moved slider is saved for the next run of design.py. This page keeps showing the model it has.
let paramsOpen = true;
const paramText = p => `${Number(p.value.toFixed(3))}${p.unit === '°' ? '' : ' '}${p.unit}`.trim();
const rebuilt = recall('open3dbuilds-rebuilt', null);
if (rebuilt) {
  remember('open3dbuilds-rebuilt', null);
  showToast(T(`再ビルドしました（${rebuilt}）`, `Rebuilt as ${rebuilt}`), 4000);
}
const paramsHtml = () => !DATA.params?.length ? '' : `
    <details class="param-box" ${paramsOpen ? 'open' : ''}><summary>${T('パラメータ', 'Parameters')} <span class="lcount">${DATA.params.length}</span></summary>
      ${DATA.params.map(p => `<label class="param-row"><span>${esc(p.label)}</span>${DATA.liveServer ? `<button type="button" class="param-reset" data-reset="${esc(p.key)}" title="${esc(resetSays(p))}" aria-label="${esc(resetSays(p))}" ${changedParam(p) ? '' : 'hidden'}>↺</button>` : ''}<output>${esc(paramText(p))}</output>
        <input type="range" data-param="${esc(p.key)}" min="${p.min}" max="${p.max}" step="${p.step}" value="${p.value}" ${DATA.liveServer ? '' : 'disabled'}></label>`).join('')}
      ${DATA.liveServer ? '' : `<div class="caption">${T('t3build studio で開くと変更できます', 'Open with t3build studio to change them')}</div>`}
    </details>`;
const changedParam = p => p.default != null && Math.abs(p.value - p.default) > 1e-9;
const resetSays = p => p.default == null ? '' : T(`${p.label} を初期値 ${paramText({ ...p, value: p.default })} に戻す`, `Reset ${p.label} to ${paramText({ ...p, value: p.default })}`);
const paramOf = e => DATA.params?.find(p => p.key === e.target.dataset?.param);
function paintParam(p, value = p.value) {
  const slider = document.querySelector(`#drawer [data-param="${CSS.escape(p.key)}"]`), row = slider?.closest('.param-row');
  if (!row) return;
  if (Number(slider.value) !== value) slider.value = value;
  row.querySelector('output').textContent = paramText({ ...p, value });
  row.querySelector('.param-reset').hidden = !changedParam({ ...p, value });
}
async function saveParam(p, value) {
  const before = p.value;
  p.value = value;
  paintParam(p);
  const answer = await callTool('/param', { key: p.key, value });
  if (!answer.ok) { p.value = before; paintParam(p); return showToast(answer.error); }
  showToast(DATA.version === 'live' ? T(`${p.label} を保存しました。次の実行から反映されます`, `${p.label} saved. The next run uses it`)
    : T(`${p.label} を保存しました。「再ビルド」で形に反映されます`, `${p.label} saved. Rebuild to apply it to the model`));
  pollStatus();
}
document.getElementById('drawer').addEventListener('input', e => { const p = paramOf(e); if (p) paintParam(p, Number(e.target.value)); });
document.getElementById('drawer').addEventListener('change', e => { const p = paramOf(e); if (p) saveParam(p, Number(e.target.value)); });
document.getElementById('drawer').addEventListener('click', e => {
  const key = e.target.closest('[data-reset]')?.dataset.reset, p = key && DATA.params.find(q => q.key === key);
  if (!p) return;
  e.preventDefault(); // the row is a label, which would pass the click on to the slider
  saveParam(p, p.default);
  document.querySelector(`#drawer [data-param="${CSS.escape(key)}"]`).focus();
});

// A finger that scrolls the panel must not move a slider that it happens to touch. Browsers put the thumb under the finger at
// once, before they know which way it goes. So for a finger the slider keeps its value until the finger has clearly moved
// sideways, and then follows it from where the thumb was. A tap changes nothing.
const SLIDE_PX = 8, SLIDE_SLOPE = 1.5; // how far, and how much more sideways than up or down. 6 to 12 px and 1.2 to 2 are sensible
const AFTER_TOUCH_MS = 700; // so long after a touch browsers may still send the mouse events of a click
const touched = { slider: null, id: -1, x: 0, y: 0, from: 0, shown: 0, slides: false, over: false, until: 0 };
const drawerSlider = e => e.target.matches?.('#drawer input[type=range]') ? e.target : null;
document.addEventListener('pointerdown', e => {
  const slider = drawerSlider(e);
  if (!slider || e.pointerType === 'mouse' || slider.disabled) { if (e.pointerType === 'mouse') touched.slider = null; return; }
  if (touched.slider && !touched.over) return;
  Object.assign(touched, { slider, id: e.pointerId, x: e.clientX, y: e.clientY, from: Number(slider.value), shown: slider.value, slides: false, over: false, until: Infinity });
}, true);
document.addEventListener('pointermove', e => {
  const t = touched;
  if (!t.slider || t.over || e.pointerId !== t.id) return;
  const dx = e.clientX - t.x, dy = e.clientY - t.y;
  if (!t.slides) {
    if (Math.hypot(dx, dy) < SLIDE_PX) return;
    if (Math.abs(dx) < SLIDE_SLOPE * Math.abs(dy)) return endTouch(e);
    t.slides = true; t.x = e.clientX;
    return;
  }
  const { min, max, step } = t.slider, lo = Number(min), hi = Number(max), by = Number(step);
  const wanted = Math.max(lo, Math.min(hi, t.from + (e.clientX - t.x) / t.slider.clientWidth * (hi - lo)));
  t.slider.value = by > 0 ? Math.min(hi, lo + Math.round((wanted - lo) / by) * by) : wanted;
  if (t.slider.value === t.shown) return;
  t.shown = t.slider.value;
  t.slider.dispatchEvent(new Event('input', { bubbles: true }));
}, true);
function endTouch(e) {
  const t = touched;
  if (!t.slider || t.over || e.pointerId !== t.id) return;
  Object.assign(t, { over: true, until: performance.now() + AFTER_TOUCH_MS });
  t.slider.value = t.shown;
  if (t.slides && Number(t.shown) !== t.from) t.slider.dispatchEvent(new Event('change', { bubbles: true }));
}
for (const type of ['pointerup', 'pointercancel']) document.addEventListener(type, endTouch, true);
for (const type of ['input', 'change']) document.addEventListener(type, e => {
  if (!e.isTrusted || e.target !== touched.slider || performance.now() > touched.until) return;
  e.stopImmediatePropagation();
  touched.slider.value = touched.shown;
}, true);

// Chooses a part, or none. Only classes change, so the list keeps its place. `show` brings its row into view.
function lightPart(id, show = false) {
  litPartId = id;
  if (id) openParts.add(id);
  for (const item of document.querySelectorAll('#drawer .part-item')) {
    const open = openParts.has(item.dataset.pid), row = item.querySelector('.part-row'), on = item.dataset.pid === id;
    item.classList.toggle('open', open);
    row.classList.toggle('selected', on);
    row.setAttribute('aria-pressed', String(on));
    row.firstElementChild.textContent = open ? '▾' : '▸';
    if (on && show) item.scrollIntoView({ block: 'nearest' });
  }
}
// What is in the panel now, to tell whether the same thing is drawn again.
let drawnPanel = '';
function renderDrawer() {
  const el = document.getElementById('drawer'), panel = `${activeTab} ${activeTab === 'build' ? buildSubTab : ''}`, same = panel === drawnPanel;
  const scrolls = () => [el, el.querySelector('.drawer-scroll')], at = same ? scrolls().map(box => box?.scrollTop || 0) : [0, 0];
  drawnPanel = panel;
  fillDrawer(el);
  scrolls().forEach((box, i) => { if (box) box.scrollTop = at[i]; });
}
function fillDrawer(el) {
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
    el.innerHTML = strengthCard(st);
    wireSheetHandle(el);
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
  const keepoutById = new Map((DATA.keepoutChecks || []).map(k => [k.id, k]));
  const partBadge = p => {
    if (p.locked) {
      const tip = [p.sourcePath, p.sourceSha256 ? p.sourceSha256.slice(0, 12) : ''].filter(Boolean).join(' · ');
      return `<span class="pmat" title="${esc(tip || 'Locked external reference')}">🔒 ref</span>`;
    }
    if (p.keepout) {
      const ko = keepoutById.get(p.id);
      if (!ko) return `<span class="pmat">keepout</span>`;
      const col = ko.ok ? '#4ade80' : '#f87171';
      const txt = ko.kind === 'cone' && ko.vignettingPct != null ? `${ko.vignettingPct}%` : (ko.ok ? 'PASS' : 'FAIL');
      const tip = `overlap ${ko.overlapMm3} mm³` + (ko.minClearanceMm != null ? ` · min ${ko.minClearanceMm} mm` : '');
      return `<span class="pmat" style="color:${col}" title="${esc(tip)}">${esc(txt)}</span>`;
    }
    return `<span class="pmat">${esc(p.material)}</span>`;
  };
  const partsHtml = DATA.parts.map(p => {
    const isOpen = openParts.has(p.id);
    const ops = (p.ops && p.ops.length)
      ? p.ops.map((o, idx) => `<div class="op-row"><span>${idx+1} ${esc(o.op)}</span><span>${esc(p.material)}</span></div>`).join('')
      : `<div class="op-row"><span>1 Solid body</span><span>${p.mass_g} g</span></div>`;
    return `
      <div class="part-item ${isOpen?'open':''} ${p.layer && !layerOn[p.layer] ? 'off' : ''}" data-pid="${p.id}">
        <div class="part-row ${litPartId===p.id?'selected':''}" role="button" tabindex="0" aria-pressed="${litPartId===p.id}">
          <span style="color:var(--c-muted);font-size:10px">${isOpen?'▾':'▸'}</span>
          <span class="swatch" style="background:${p.color}"></span>
          <span class="pname">${esc(p.label)}</span>
          ${partBadge(p)}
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
    <div class="drawer-scroll">${buildNoteHtml()}${layersHtml}${paramsHtml()}${robotTree ? robotHtml() : ''}${partsHtml}</div>
    <div class="drawer-foot">
      <div class="kv"><span>Total weight</span><b>About ${Math.round(totalMass)} g</b></div>
      <div class="kv"><span>Overall size</span><b>${DATA.size.map(x=>Math.round(x)).join(' × ')} mm</b></div>
      <div class="kv"><span>Units</span><b>Metric (mm)</b></div>
      ${jointsHtml}
    </div>`;
  bindJoints(el);
  syncRobot();
  wireSheetHandle(el);

  el.querySelector('.param-box')?.addEventListener('toggle', e => { paramsOpen = e.target.open; });
  el.querySelectorAll('[data-layer]').forEach(sw => sw.addEventListener('click', () => {
    const k = sw.dataset.layer;
    layerOn[k] = !layerOn[k];
    sw.classList.toggle('on', layerOn[k]);
    sw.setAttribute('aria-checked', String(layerOn[k]));
    for (const p of DATA.parts) if (p.layer === k) el.querySelector(`.part-item[data-pid="${p.id}"]`).classList.toggle('off', !layerOn[k]);
  }));
  el.querySelectorAll('.part-item').forEach(item => {
    const row = item.querySelector('.part-row'), pid = item.dataset.pid;
    row.addEventListener('click', () => {
      if (litPartId !== pid) return lightPart(pid);
      openParts.delete(pid);
      lightPart(null);
    });
    row.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); row.click(); } });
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
  if (robotTree) return renderRobotDock(wrap);
  const isMech = tryIsMech(), on = mj.on;
  const canDrop = on ? (!isMech || Boolean(mj.info.freeBase)) : (!isMech && !customGravity);
  const canLocalFree = on || isMech || !customGravity;
  const kind = shownDrive(), follows = DATA.parts.some(p => p.motion?.degrees);
  const stats = !isMech ? null
    : kind === 'tilt' ? [['Angle', 'try-c1'], ...(on ? [['Grab', 'try-f']] : [])]
    : kind === 'slide' ? [['Travel', 'try-c1'], ...(follows ? [['Driven', 'try-c2']] : []), ['Speed', 'try-rpm'], ...(on ? [['Force', 'try-torque'], ['Grab', 'try-f']] : [])]
    : [['Drive', 'try-c1'], ['Driven', 'try-c2'], ['Speed', 'try-rpm'], ...(on ? [['Torque', 'try-torque'], ['Grab', 'try-f']] : [])];
  const skipped = contactSkipped();
  const free = [['Grab', 'try-f'], ['Tilt', 'try-tilt'], ...(skipped ? [] : [[on ? 'Contact' : 'Impact', 'try-imp']])];
  const btn = (id, label) => `<button class="dock-btn" id="${id}">${label}</button>`;
  wrap.innerHTML = `
    <div class="try-hud">
      ${buildNoteHtml()}
      <div class="try-stats" id="try-stats">${(stats || free).map(([label, id]) => `<span>${ui(label)}<b id="${id}">–</b></span>`).join('')}${skipped
        ? `<button type="button" class="calc-pill" id="try-contact-scope" title="${T('計算範囲を開く', 'Open the calculation scope')}">${T('接触: 未評価', 'Contact: Not evaluated')}</button>` : ''}</div>
      <div class="try-actions">
        ${isMech ? btn('try-auto', ui('Auto')) : ''}
        ${canLocalFree ? btn('try-flick', ui('Flick')) : ''}
        ${canDrop ? btn('try-drop', ui('Drop')) : ''}
        ${on ? btn('try-pause', ui('Pause')) : ''}
        ${canLocalFree ? btn('try-restart', ui('Restart')) : ''}
        ${on || (!isMech && !customGravity) ? `${tiltHtml(tiltNow())}` : ''}
        ${isMech ? `<button class="dock-btn" id="try-snd" title="Toggle click sound">${soundOn?'🔊':'🔇'}</button>` : ''}
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>
    </div>`;
  const click = (id, fn) => document.getElementById(id)?.addEventListener('click', fn);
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
    } else flingBody();
  });
  click('try-drop', () => { tryHintDismissed = true; if (mj.on) sendCmd({ cmd: 'drop', height: 45 }); else dropBody(45); });
  click('try-pause', () => sendCmd({ cmd: 'pause', value: !mj.state.paused }));
  click('try-restart', () => {
    if (mj.on) sendCmd({ cmd: 'reset' });
    else if (hasMech) { mech.t = 0; mech.vel = 0; mech.auto = false; }
    else dropBody(4);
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
    wrap.innerHTML = strengthDock(st);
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

