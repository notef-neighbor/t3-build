// PCB and Sculta panels ------------------------------------------------------------------------
// t3_preview.py puts this file into the script of its page, so it shares DATA, esc, showToast and the tabs.

const MAX_BOARD_MB = 25; // as in studio_tools.py
const BRIDGE_POLL_MS = 5000;
const FORMATS = ['usdz', 'obj', 'stl', '3mf', 'step', 'dxf', 'ply', 'vox'];
const STATES = { connected: ['good', T('接続済み', 'Connected')], bridge_only: ['half', T('ブリッジ準備OK', 'Bridge Ready')], offline: ['', T('オフライン', 'Offline')] };
const HEIGHT_FROM = { user: T('手入力', 'set by you'), step: T('STEP の値', 'from STEP'), package: T('標準値', 'typical'), default: T('仮の値', 'assumed') };
const STUDIO_ONLY = T('閲覧専用です。操作するには Studio（t3build studio）で開いてください。', 'Read-only preview. Launch Studio (t3build studio) for interactive tools.');
const SAMPLE = `units("mm")
_base = box(60, 40, 4, z0=0)
  | cut(cyl(2.2, 12), at=[(24, 14, 2), (24, -14, 2)])
_stand = box(4, 30, 22, z0=3.5, at=(-10, 0, 0))
  | cut(cyl(6, 12, axis="x"), at=[(-10, 0, 15)])
bracket = union([_base, _stand])
  | mat("clay", color=(0.85, 0.47, 0.34), roughness=0.6)
`;
const LID_NAME = { auto: T('自動', 'Auto'), screw: T('ねじ', 'Screw'), snap: T('はめ込み', 'Snap') };
const verdictText = v => T({ pass: '合格', warn: '注意', fail: '異常' }[v], null) || v.toUpperCase();
const builtText = answer => T(`${answer.built} をビルドしました。`, `Built ${answer.built}.`);
const script = () => tools.draft ?? (DATA.sculta?.code || '');
// An exported page has no server: its panels show results first, and the controls that cannot work come last.
const IS_STUDIO = Boolean(DATA.liveServer);
// Until `/pcb/status` names the templates of the engine. `board` is the name that a template gives its board.
const PCB_TEMPLATES = [
  { id: 'smart_pocket_gadget', label: 'Gadget Button & Status Carrier', sizeMm: [48, 68], board: 't3_smart_pocket_gadget' },
  { id: 'pwm_motor_controller', label: '5V Pin-Header PWM Motor & LED Controller', sizeMm: [46, 32], board: 't3_pwm_motor_controller' },
  { id: 'sensor_breakout', label: 'I2C Pull-Up & Status Breakout', sizeMm: [34, 24], board: 't3_i2c_sensor_node' },
  { id: 'imu_servo_controller', label: 'PCA9685 TSSOP-28 + BMI270 LGA-14 IMU & Servo Controller', sizeMm: [64, 44], board: 't3_imu_servo_controller' },
];
const FIRST_TEMPLATE = 'pwm_motor_controller';
const SIM_ASK_MS = 3000; // 1000 to 10000 is fine: opening the list of downloads always asks
const CONFIRM_MS = 6000; // long enough to read what gets replaced, short enough that a forgotten click is harmless
const inOrder = (results, controls) => IS_STUDIO ? controls + results : results + offlineNote() + controls;
const isModelTab = () => ['editor', 'pcb', 'circuit', 'firmware', 'sculta'].includes(activeTab);

// Circuit: the last simulation fills in the inputs that produced it, so that both always belong together.
const lastCircuit = DATA.circuit?.lastSim || null;
// A netlist somebody wrote and the check of the firmware are both shown with their netlist.
const lastCirMode = lastCircuit && ({ motor_driver: 'motor', pcb_power: 'pcb' }[lastCircuit.kind] || 'net');
const simmed = (mode, key, fallback) => (lastCirMode === mode ? lastCircuit.params?.[key] : null) ?? fallback;

const tools = {
  job: null, say: null, bridge: null, poll: 0, file: null, lid: 'auto', enclosure: true,
  draft: null, formats: new Set(['3mf']), outputs: [], links: [], outline: [], shotAt: 0,
  pcbTpl: null, pcbGen: null, pcbCounts: DATA.boardCounts || null, pcbFold: false, pcbSure: 0, pcbSvgMode: 'layout', pcbSim: true,
  cirMode: lastCirMode || 'motor', cirPreset: (lastCirMode === 'motor' && lastCircuit.preset) || 'n20_6v',
  cirV: simmed('motor', 'supplyV', 6.0), cirDuty: simmed('motor', 'pwmDuty', 75), cirLoad: simmed('motor', 'loadTorqueMnm', 18),
  cirLimit: simmed('motor', 'currentLimitMa', 1500), cirDiode: simmed('motor', 'flybackDiode', true),
  cirBusV: simmed('pcb', 'supplyV', 5.0), cirBusDuty: simmed('pcb', 'loadDuty', 65),
  cirNet: lastCircuit?.netlist ?? null,
  // Per mode: the last result, and the inputs it was made with.
  cirRes: lastCirMode ? { [lastCirMode]: lastCircuit } : {}, cirRan: {},
  // The result that says whether the board may be ordered. A later motor or netlist run does not replace it.
  boardSim: lastCircuit, simAskedAt: -Infinity,
  fwLang: DATA.firmware?.language === 'rust' ? 'rust' : 'c',
  fwDrafts: {}, fwDraft: null, fwState: DATA.firmware?.lastState || null, fwElec: null, fwLedR: 330, fwBusy: false, fwSerial: [], fwCompiled: Boolean(DATA.firmware?.compiled),
  // What runs on the simulated chip. fwLang is only the language in the editor.
  fwRunLang: DATA.firmware?.compiled ? DATA.firmware.language : null, fwFailed: null,
  fwCrash: null, // why the program that was flashed last ended by itself
  fwLost: false, // the last step got no usable answer
};

// Talking to the server ---------------------------------------------------------------------------
async function callTool(path, body) {
  if (!DATA.liveServer) return { ok: false, error: STUDIO_ONLY };
  try {
    const res = await fetch(path, body
      ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }
      : { cache: 'no-store' });
    const answer = await res.json().catch(() => null);
    return answer || { ok: false, error: `HTTP ${res.status}` };
  } catch { return { ok: false, error: T('Studio サーバーに接続できません', 'Cannot connect to Studio server') }; }
}
// One action at a time, with a running clock: a build takes several seconds.
async function runTool(label, path, body) {
  if (tools.job) return null;
  tools.job = { label, began: performance.now() };
  tools.say = null;
  const clock = setInterval(paintSay, 500);
  paintTools();
  const answer = await callTool(path, body);
  clearInterval(clock);
  tools.job = null;
  if (!answer.ok) {
    const where = answer.stage === 'build' ? T('ビルド失敗: ', 'Build failed: ') : '';
    tools.say = { bad: true, text: where + (answer.error || T('操作を完了できませんでした', 'Could not complete action')), list: [answer.hint, ...Object.values(answer.failed || {})].filter(Boolean) };
  }
  paintTools();
  return answer;
}
function succeed(text, list = []) {
  tools.say = { text, list };
  paintTools();
}
function askReplace(text, yes, no = () => { tools.say = null; paintSay(); }) {
  tools.say = { text, list: [T('今の design.py は design.py.bak-<日時> に控えを残します', 'Your current design.py will be backed up to design.py.bak-<timestamp>')], yes, no };
  paintTools();
}

// The meshes are part of the page, so a new model needs a new page. It opens where this one was.
const KEEP = `open3dbuilds-studio:${DATA.projectId || DATA.title}`;
function reopen(say) {
  try { sessionStorage.setItem(KEEP, JSON.stringify({ say, tab: activeTab, yaw: cam.yaw, pitch: cam.pitch, scroll: panelScroll() })); } catch { /* It opens in the default view. */ }
  const url = new URL(location.href);
  url.searchParams.set('tab', activeTab);
  if (url.href === location.href) location.reload(); else location.replace(url);
}
const panelScroll = () => document.querySelector('#drawer .drawer-scroll')?.scrollTop || 0;
function restorePage() {
  if (!DATA.liveServer) return;
  let kept = null, draft = null, note = null;
  try {
    kept = JSON.parse(sessionStorage.getItem(KEEP) || 'null');
    draft = sessionStorage.getItem(KEEP + '-draft');
    note = JSON.parse(sessionStorage.getItem(KEEP + '-note') || 'null');
    sessionStorage.removeItem(KEEP);
    sessionStorage.removeItem(KEEP + '-draft');
    sessionStorage.removeItem(KEEP + '-note');
  } catch { return; }
  if (draft !== null) tools.draft = draft;
  if (kept) tools.say = kept.say || null;
  if (draft !== null || kept) renderDrawer();
  if (kept?.tab === activeTab) {
    cam.yaw = kept.yaw; cam.pitch = kept.pitch;
    setView(null);
    const box = document.querySelector('#drawer .drawer-scroll');
    if (box) box.scrollTop = kept.scroll || 0;
  }
  if (!note) return;
  followPanel(); // An open note holds the camera still, so it has to be right before.
  restoreNoteDraft(note);
}
if (DATA.liveServer) window.addEventListener('pagehide', () => {
  const note = noteDraft();
  try {
    if (tools.draft !== null) sessionStorage.setItem(KEEP + '-draft', tools.draft);
    if (note) sessionStorage.setItem(KEEP + '-note', JSON.stringify(note));
  } catch { /* Private windows may refuse. */ }
});

// What is possible at the moment ------------------------------------------------------------------
const hasBoard = () => Boolean(DATA.pcbSpec && !DATA.pcbSpec.error);
const isBuilt = () => DATA.version !== 'live';
const canDraw = () => Boolean(DATA.sculta?.available) && isBuilt();
const READY = {
  'ee-start': () => tools.bridge?.state === 'offline',
  'ee-pull': () => tools.bridge?.state === 'connected',
  'pcb-gen-btn': () => tools.pcbGen ? Boolean(tools.pcbGen.available) : true,
  'pcb-import': () => Boolean(tools.file),
  'pcb-save': () => changedInputs().length > 0,
  'pcb-enclose': hasBoard,
  'lid-screw': () => !hasBoard() || DATA.pcbSpec.holes >= 2,
  'pcb-outline': () => hasBoard() || DATA.parts.some(p => p.id === 'pcb'),
  'sc-eval': () => Boolean(DATA.sculta?.available) && Boolean(script().trim()),
  'sc-quad': canDraw, 'sc-draw': canDraw, 'q-quad': canDraw, 'q-draw': canDraw,
  'sc-convert': () => canDraw() && tools.formats.size > 0,
  'cir-run': () => Boolean(DATA.circuit?.available),
  'cir-drive': () => Boolean(DATA.circuit?.available) && hasMech,
  'cir-pcb': () => Boolean(DATA.circuit?.available) && hasBoard(),
  'cir-net-run': () => Boolean(DATA.circuit?.available),
  'fw-flash': () => Boolean(DATA.firmware?.available), 'fw-start': () => Boolean(DATA.firmware?.available),
  'fw-reset': () => Boolean(DATA.firmware?.available) && tools.fwCompiled,
};
function paintTools() {
  document.querySelectorAll('#drawer [data-live]').forEach(el => {
    const ready = READY[el.id] || (() => true);
    el.disabled = !DATA.liveServer || Boolean(tools.job) || !ready();
    if (!DATA.liveServer) el.title = STUDIO_ONLY;
  });
  paintSay();
}
function paintSay() {
  const box = document.getElementById('tool-say');
  if (!box) return;
  const { job, say } = tools;
  box.hidden = !job && !say;
  box.classList.toggle('bad', Boolean(!job && say?.bad));
  if (job) { box.textContent = `${job.label} ${Math.round((performance.now() - job.began) / 1000)} s`; return; }
  if (!say) return;
  const more = say.full && !say.open;
  box.innerHTML = `${esc(say.text)}${say.full && say.open ? `<pre class="say-full" id="say-full" tabindex="0">${esc(say.full)}</pre>` : say.list?.length ? `<ul>${say.list.slice(0, 8).map(w => `<li>${esc(w)}</li>`).join('')}</ul>` : ''}`
    + (say.yes ? `<div class="tool-row"><button class="action-btn strong" id="say-yes">${T('design.py を置き換える', 'Replace design.py')}</button><button class="action-btn" id="say-no">${T('やめる', 'Cancel')}</button></div>` : '')
    + (say.full ? `<div class="tool-row"><button class="action-btn" id="say-more" aria-expanded="${!more}">${more ? T('エラー全文を表示', 'Show full error') : T('閉じる', 'Show less')}</button><button class="action-btn" id="say-copy">${T('コピー', 'Copy')}</button></div>` : '');
  document.getElementById('say-more')?.addEventListener('click', () => { say.open = !say.open; paintSay(); });
  document.getElementById('say-copy')?.addEventListener('click', async () => showToast(await copyText(say.full) ? T('エラーをコピーしました', 'Error copied') : T('コピーできません。文字を選んでコピーしてください', 'Could not copy. Select the text instead')));
  document.getElementById('say-yes')?.addEventListener('click', say.yes);
  document.getElementById('say-no')?.addEventListener('click', say.no);
}
async function copyText(text) {
  try { await navigator.clipboard.writeText(text); return true; } catch { /* An embedded page may not use the clipboard this way. */ }
  const area = document.createElement('textarea');
  area.value = text; area.style.cssText = 'position:fixed;opacity:0';
  document.body.append(area); area.select();
  const done = document.execCommand('copy');
  area.remove();
  return done;
}
const SAY_BOX = '<div class="tool-say" id="tool-say" role="status" hidden></div>';
const offlineNote = () => DATA.liveServer ? '' : `<div class="tool-sec"><div class="caption" style="margin:0">${STUDIO_ONLY}</div></div>`;
const onClick = (id, fn) => document.getElementById(id)?.addEventListener('click', fn);

// Links to generated files ------------------------------------------------------------------------
const baseName = f => f.name.split('/').pop();
function pill(f) {
  return `<a class="dl-pill sec ${f.stale ? 'old' : ''}" href="${esc(f.url)}" download="${esc(baseName(f))}"${f.stale ? ` title="${T('前のバージョンから作られたファイルです', 'Generated from a previous version')}"` : ''}>${esc(baseName(f))}</a>`;
}
function paintLinks(id, files) {
  const box = document.getElementById(id);
  if (box) box.innerHTML = files.map(pill).join('');
}
function save(files) {
  for (const f of files) {
    const a = document.createElement('a');
    a.href = f.url; a.download = baseName(f);
    document.body.append(a); a.click(); a.remove();
  }
}
const mergeFiles = (old, fresh) => [...old.filter(f => !fresh.some(g => g.name === f.name)), ...fresh];

// PCB ---------------------------------------------------------------------------------------------
async function pollBridge() {
  clearTimeout(tools.poll);
  if (!DATA.liveServer || activeTab !== 'pcb') return;
  if (!tools.pcbGen) loadPcbStatus();
  if (!document.hidden && !tools.job) {
    const answer = await callTool('/easyeda/status');
    if (activeTab !== 'pcb') return;
    if (answer.ok) {
      tools.outline = (answer.outputs || []).filter(f => f.name.startsWith('easyeda/'));
      if (answer.pcbGen) takePcbStatus(answer.pcbGen);
    }
    tools.bridge = answer.ok ? answer : { state: 'offline', hint: answer.error, windows: [] };
    paintBridge(); paintPcbGen(); paintTools();
  }
  clearTimeout(tools.poll);
  tools.poll = setTimeout(pollBridge, BRIDGE_POLL_MS);
}
function paintBridge() {
  const state = document.getElementById('ee-state'), b = tools.bridge;
  if (!state) return;
  const [cls, label] = b ? STATES[b.state] || STATES.offline : ['', DATA.liveServer ? T('確認中…', 'Checking…') : T('オフライン', 'Offline')];
  state.className = `state-pill ${cls}`; state.textContent = label;
  document.getElementById('ee-hint').textContent = !b ? ''
    : b.state === 'connected' ? T('EasyEDA Pro で基板を開いてから「EasyEDA から取得」を押してください', 'Open a PCB in EasyEDA Pro and click Pull')
    : b.state === 'bridge_only' ? T('EasyEDA Pro を開き、Run API Gateway 拡張を有効にしてください', 'Open EasyEDA Pro and enable the Run API Gateway extension')
    : T('「ブリッジを開始」で接続するか、下から PCB ファイルを取り込んでください', 'Click Start Bridge to connect, or import a PCB file below');
  const pick = document.getElementById('ee-window'), ids = (b?.windows || []).map(w => w.windowId);
  pick.hidden = ids.length < 2;
  if (b && pick.dataset.ids !== ids.join()) {
    pick.dataset.ids = ids.join();
    pick.innerHTML = ids.map(id => `<option value="${esc(id)}">Window ${esc(id)}</option>`).join('');
    if (ids.includes(b.activeWindowId)) pick.value = b.activeWindowId;
  }
  paintLinks('pcb-links', tools.outline);
}
const changedInputs = () => [...document.querySelectorAll('#pcb-heights input')].filter(i => i.value !== i.defaultValue && i.validity.valid && i.value !== '');

function boardArrived(answer, text) {
  if (!answer) return;
  const warnings = answer.warnings || [];
  if (answer.needsForce) {
    askReplace(T('基板を取り込みました。今の design.py は独自の設計なので、ケースはまだ書き込んでいません。生成したケースに置き換えますか？', 'Board imported. Your existing design.py is a custom design, so the enclosure was not written yet. Replace it with the generated enclosure?'), () => buildCase(true), () => reopen(null));
    return;
  }
  if (answer.ok) return reopen({ text: answer.built ? `${text} ${builtText(answer)}` : text, list: warnings });
  // The board counts although the case could not be built from it.
  if (answer.stage === 'build') reopen({ ...tools.say, list: warnings });
}
async function buildCase(force = false) {
  const answer = await runTool(T('ケースを生成中', 'Generating enclosure'), '/easyeda/enclosure', { lid: tools.lid, force, build: true });
  if (answer?.needsForce) return askReplace(T('今の design.py は独自の設計です。生成したケースに置き換えますか？', 'Your existing design.py is a custom design. Replace it with the generated enclosure?'), () => buildCase(true));
  if (answer?.ok) reopen({ text: T(`ケースをビルドしました（ふた: ${LID_NAME[answer.lid] || answer.lid}）· ${answer.built}`, `Enclosure built (${answer.lid} lid) · ${answer.built}`), list: answer.warnings });
}
function readBase64(file) {
  return new Promise((done, failed) => {
    const reader = new FileReader();
    reader.onload = () => done(String(reader.result).split(',')[1] || '');
    reader.onerror = () => failed(reader.error);
    reader.readAsDataURL(file);
  });
}
const buildsToo = () => tools.enclosure || Boolean(DATA.pcbSpec?.used);
async function importBoard() {
  const file = tools.file;
  if (file.size > MAX_BOARD_MB * 1048576) {
    tools.say = { bad: true, text: T(`${file.name} は上限の ${MAX_BOARD_MB} MB を超えています`, `${file.name} exceeds the ${MAX_BOARD_MB} MB limit`) };
    return paintTools();
  }
  let content;
  try { content = await readBase64(file); }
  catch { tools.say = { bad: true, text: T(`${file.name} を読み込めませんでした`, `Could not read ${file.name}`) }; return paintTools(); }
  const thickness = parseFloat(document.getElementById('pcb-thickness').value);
  boardArrived(await runTool(T('PCB を取り込み中', 'Importing PCB'), '/easyeda/import', {
    filename: file.name, content_b64: content, enclosure: tools.enclosure, build: buildsToo(),
    board: document.getElementById('pcb-board').value.trim() || null, thickness: Number.isFinite(thickness) ? thickness : null,
  }), T(`${file.name} を取り込みました。`, `Imported ${file.name}.`));
}
async function exportOutline() {
  const answer = await runTool(T('基板の外形を書き出し中', 'Exporting board outline'), '/easyeda/export-outline', {});
  if (!answer?.ok) return null;
  tools.outline = mergeFiles(tools.outline, answer.links);
  paintLinks('pcb-links', tools.outline);
  const size = answer.size.map(x => x.toFixed(1)).join(' × ');
  succeed(T(`${size} mm の外形を書き出しました。EasyEDA の基板は変更していません。`, `Exported ${size} mm outline. EasyEDA board left untouched.`), answer.warnings);
  return answer.links;
}

function heightRow(c) {
  const guess = c.heightSource === 'default' ? 'guess' : '';
  return `<label class="h-row"><span class="h-name"><b>${esc(c.ref)}</b><span class="${guess}" title="${esc(c.label || c.package)}">${HEIGHT_FROM[c.heightSource]}${c.label || c.package ? ' · ' + esc(c.label || c.package) : ''}</span></span>
    <input class="field num" type="number" min="0.01" max="500" step="any" value="${c.height}" data-ref="${esc(c.ref)}" data-live aria-label="${esc(c.ref)} ${T('の高さ（mm）', 'height in mm')}"></label>`;
}
function boardHtml(s) {
  if (!s) return `<div class="caption" style="margin:0">${hasPcb() ? T('基板の寸法データはまだ読み込まれていません。', 'The size and parts of this board are not loaded.') : T('基板はまだありません。', 'No board loaded yet. Generate, pull or import one above.')}</div>`;
  if (s.error) return `<div class="caption" style="margin:0;color:var(--c-red)">${esc(s.error)}</div>`;
  const plugs = s.connectors.map(c => `${esc(c.ref)} ${esc(c.kind.replace('_', '-'))} ${esc(c.side)}`).join('<br>') || T('なし', 'none');
  return `
    <div class="kv"><span>${T('読み込み元', 'Source')}</span><b>${esc(s.source.file || s.source.kind)}</b></div>
    <div class="kv"><span>${T('板厚', 'Thickness')}</span><b>${s.thickness} mm${s.thicknessSource === 'default' ? T('（仮の値）', ' (assumed)') : ''}</b></div>
    <div class="kv"><span>${T('取り付け穴', 'Mounting holes')}</span><b>${s.holes}</b></div>
    <div class="kv" style="align-items:flex-start"><span>${T('コネクタ', 'Connectors')}</span><b>${plugs}</b></div>
    ${s.warnings.length ? `<details class="tool-more" style="margin-top:8px"><summary>${T(`警告 ${s.warnings.length} 件`, `${s.warnings.length} warnings`)}</summary><ul>${s.warnings.map(w => `<li>${esc(w)}</li>`).join('')}</ul></details>` : ''}`;
}

const pcbPack = () => tools.pcbGen || DATA.pcbSpec?.mfg || null;
const hasPcb = () => Boolean(DATA.pcbSpec || pcbPack()?.generated || pcbPack()?.files?.pcbSvg || DATA.boardImages?.layout);
const packBoard = () => { const f = pcbPack()?.files?.kicadPcb; return f ? baseName(f).replace(/\.kicad_pcb$/, '') : null; };
const pcbName = () => DATA.pcbSpec?.source?.board || DATA.pcbSpec?.source?.file || packBoard() || DATA.pcbSpec?.source?.kind || 'PCB';

function pcbTemplates() {
  const live = pcbPack()?.templates;
  if (!live?.length) return PCB_TEMPLATES;
  return live.map(t => ({ ...t, board: t.name || PCB_TEMPLATES.find(k => k.id === t.id)?.board || `t3_${t.id}` }));
}
const templateName = t => `${t.label.replace(/ \(JLCPCB-ready\)$/, '')}${t.sizeMm ? ` (${t.sizeMm.join('×')} mm)` : ''}`;
const currentTemplate = () => hasPcb() ? pcbTemplates().find(t => t.board === pcbName())?.id ?? '' : null;
// What somebody picked, else the template of the board on screen. A board of another origin leaves it open.
const chosenTemplate = () => tools.pcbTpl ?? currentTemplate() ?? FIRST_TEMPLATE;
function templateOptions() {
  const chosen = chosenTemplate();
  return `${currentTemplate() === '' ? `<option value="">${T('テンプレートを選ぶ…', 'Choose a template…')}</option>` : ''}`
    + pcbTemplates().map(t => `<option value="${esc(t.id)}"${chosen === t.id ? ' selected' : ''}>${esc(templateName(t))}</option>`).join('');
}
function takePcbStatus(mfg) {
  const had = hasPcb();
  tools.pcbGen = mfg;
  paintOrderLink();
  if (hasPcb() !== had && activeTab === 'pcb') renderDrawer();
}
function takeBoardSim(res) {
  if (!res || (res.kind !== 'pcb_power' && tools.boardSim?.kind === 'pcb_power')) return;
  tools.boardSim = res;
  if (activeTab === 'pcb') paintPcbGen();
  paintOrderLink();
}
// Why the order pack may not be ordered, or an empty text.
const CIRCUIT_WARNING = T('⚠️ 回路エラー — 通電・発注禁止（調査用 ZIP）', '⚠️ Circuit Fail — Do not order (Inspect ZIP)');
const PREFLIGHT_WARNING = T('⚠️ 基板チェック未通過 — 確認用 ZIP', '⚠️ DRC/Preflight Fail — Inspect ZIP only');
const orderWarning = () => circuitFailed() ? CIRCUIT_WARNING : pcbPack()?.packReady === false ? PREFLIGHT_WARNING : '';
const circuitShorted = () => circuitFailed() && (tools.boardSim?.checks || []).some(isShort);
const ORDER_PACK = 'JLCPCB Order Pack (ZIP)';
const ORDER_FILE = () => circuitFailed() ? 'INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip' : 'jlcpcb_order_pack.zip';
// `Build it` was drawn with what the page knew when it was loaded. Its link follows every later result.
function paintOrderLink() {
  const d = (DATA.downloads || []).find(q => q.group === 'pcb');
  if (!d) return;
  // Without the state of the pack, a link that was blocked at the start is not declared good.
  const warning = orderWarning() || (d.blocked && !pcbPack() ? PREFLIGHT_WARNING : '');
  const desc = circuitShorted() ? (d.shortDesc || SHORTED()) : (d.normalDesc || d.desc || '');
  Object.assign(d, { blocked: Boolean(warning), primary: !warning, label: warning || ORDER_PACK, desc });
  const link = [...document.querySelectorAll('#dl-menu a.dl-item')].find(a => a.getAttribute('href') === d.url);
  if (!link) return;
  link.classList.toggle('blocked', d.blocked); link.classList.toggle('primary', d.primary);
  link.setAttribute('download', ORDER_FILE());
  link.querySelector('b').textContent = d.label;
  const sub = link.querySelector('span');
  if (sub) sub.textContent = desc;
}
// The agent may have simulated the board since this page was opened.
async function loadBoardSim() {
  if (!IS_STUDIO) return;
  tools.simAskedAt = performance.now();
  const answer = await callTool('/circuit/status');
  if (answer.ok) takeBoardSim(answer.lastSim);
}
function circuitFailed() {
  const sim = tools.boardSim;
  if (sim?.verdict !== 'fail') return false;
  // A result names its board. After a new board without a simulation, it speaks about the old one.
  return !sim.board || !hasPcb() || [pcbName(), packBoard()].includes(sim.board);
}
// A supply that is shorted can burn the board and what feeds it, so it gets words of its own.
const isShort = c => c.id === 'power_short' && c.status === 'fail';
const SHORTED = () => T('電源が短絡しています。通電・発注しないでください', 'SHORT CIRCUIT — do not power or order this board');
// The engine writes its checks in English. The pins behind the warning read the same in both languages.
const checkLabel = c => JAPANESE && isShort(c) ? `短絡箇所: ${c.label.replace(/^SHORT CIRCUIT[^.]*\.\s*/, '').replace(/^Power rail short:\s*/, '')}` : c.label;
function circuitAlarmHtml() {
  if (!circuitFailed()) return '';
  const failed = (tools.boardSim.checks || []).filter(c => c.status === 'fail');
  return `${failed.some(isShort) ? `<b class="pcb-short">⚠ ${SHORTED()}</b>` : ''}<b>${failed.some(isShort) ? '' : '⚠ '}${T('回路シミュレーションで異常が見つかりました', 'Electrical simulation failed')}</b>
    ${failed.length ? `<ul>${failed.slice(0, ISSUES_SHOWN).map(c => `<li>${esc(checkLabel(c))}</li>`).join('')}</ul>` : ''}
    <div>${T('JLCPCB に発注する前に、回路タブを確認してください。', 'Review the Circuit tab before ordering JLCPCB fabrication.')}</div>
    <button class="action-btn" id="pcb-see-circuit">${T('回路タブを開く', 'Open Circuit tab')}</button>`;
}
async function loadPcbStatus() {
  const mfg = await callTool('/pcb/status');
  if (activeTab !== 'pcb' || tools.pcbGen || !mfg.templates) return;
  takePcbStatus(mfg);
  paintPcbGen(); paintTools();
}

const ISSUES_SHOWN = 3;
function issuesHtml(mfg) {
  if (!mfg?.generated || mfg.packReady !== false) return '';
  const all = mfg.preflightIssues || [], item = i => `<li>${esc(i)}</li>`;
  return `<b>⚠ ${T('発注する前に確認', 'Check before you order')}${all.length ? ` (${all.length})` : ''}</b>`
    + (all.length ? `<ul>${all.slice(0, ISSUES_SHOWN).map(item).join('')}</ul>` : `<div>${T('製造データの検査が完了していません。', 'The manufacturing files did not pass the check.')}</div>`)
    + (all.length > ISSUES_SHOWN ? `<details><summary>${T(`ほか ${all.length - ISSUES_SHOWN} 件`, `+${all.length - ISSUES_SHOWN} more`)}</summary><ul>${all.slice(ISSUES_SHOWN).map(item).join('')}</ul></details>` : '');
}
function pcbFacts() {
  const s = hasBoard() ? DATA.pcbSpec : null, n = tools.pcbCounts, own = !s || !packBoard() || packBoard() === pcbName();
  return [
    s && `${s.size.map(x => x.toFixed(1)).join(' × ')} mm`,
    s && count(s.componentCount, 'part', '部品'),
    n && own && count(n.traces, 'trace', '配線'),
    n && own && count(n.vias, 'via', 'ビア'),
  ].filter(Boolean).join(' · ');
}
// An exported page carries the drawings themselves. A link can only open them as a blob.
const drawingUrls = {};
function storedDrawing(mode) {
  const images = DATA.boardImages || {}, key = images[mode] ? mode : images.layout ? 'layout' : 'schematic';
  if (!images[key]) return null;
  drawingUrls[key] ||= URL.createObjectURL(new Blob([Uint8Array.from(atob(images[key]), c => c.charCodeAt(0))], { type: 'image/svg+xml' }));
  return { src: `data:image/svg+xml;base64,${images[key]}`, href: drawingUrls[key] };
}

function paintPcbGen() {
  const mfg = pcbPack(), st = document.getElementById('pcb-gen-state');
  if (st) {
    const ready = mfg?.packReady !== undefined ? Boolean(mfg.packReady) : Boolean(mfg?.generated);
    const [cls, label] = mfg?.generated && circuitFailed() ? ['bad', T('回路エラー — 通電・発注禁止', 'Circuit Fail — Do not order')]
      : mfg?.generated ? (ready ? ['good', T('発注準備OK', 'Pack Ready')] : ['half', T('DRC/BOM を確認', 'Review DRC/BOM')])
      : !IS_STUDIO ? ['', T('Studio 専用', 'Studio Only')]
      : hasPcb() ? ['', T('製造データなし', 'No order pack')]
      : mfg && !mfg.available ? ['', T('未インストール', 'Not Installed')] : ['good', T('準備OK', 'Ready')];
    st.className = `state-pill ${cls}`; st.textContent = label;
  }
  const select = document.getElementById('pcb-tpl');
  if (select) setHtml(select, templateOptions());
  const missing = document.getElementById('pcb-gen-missing');
  if (missing) missing.hidden = !mfg || Boolean(mfg.available);
  setText('pcb-facts', pcbFacts());
  const issues = document.getElementById('pcb-issues');
  if (issues) { setHtml(issues, issuesHtml(mfg)); issues.hidden = !issues.innerHTML; }
  const alarm = document.getElementById('pcb-circuit-alarm');
  if (alarm) { setHtml(alarm, circuitAlarmHtml()); alarm.hidden = !alarm.innerHTML; }

  const box = document.getElementById('pcb-mfg-out');
  if (!box) return;
  const f = mfg?.files || {};
  const svg = tools.pcbSvgMode === 'schematic' ? (f.schematicSvg || f.pcbSvg) : (f.pcbSvg || f.schematicSvg);
  const live = svg && `${svg.url}?t=${tools.shotAt || 1}`;
  const drawing = IS_STUDIO ? live && { src: live, href: live } : storedDrawing(tools.pcbSvgMode);
  box.hidden = !drawing && !mfg?.generated;
  const preview = document.getElementById('pcb-svg-shot');
  document.getElementById('pcb-shot').hidden = !drawing;
  // The status arrives every few seconds. A new picture each time would flicker and swallow a tap.
  if (drawing && preview.dataset.src !== drawing.src) {
    const img = document.createElement('img');
    img.alt = svg?.label || T('基板のプレビュー', 'PCB preview'); img.src = drawing.src;
    preview.dataset.src = drawing.src; preview.href = drawing.href;
    preview.replaceChildren(img);
  }
  const other = document.getElementById('pcb-other');
  other.hidden = !hasBoard() || !packBoard() || packBoard() === pcbName();
  if (!other.hidden) other.textContent = T(`下の図と製造データは別の基板 ${packBoard()} のものです。`, `The drawing and files below belong to another board, ${packBoard()}.`);
  const pills = [];
  const warn = orderWarning();
  if (f.jlcpcbOrderPack) pills.push(`<a class="dl-pill ${warn ? 'blocked' : ''}" href="${esc(f.jlcpcbOrderPack.url)}" download="${ORDER_FILE()}">${warn || ORDER_PACK}</a>`);
  if (f.kicadPcb) pills.push(`<a class="dl-pill sec" href="${esc(f.kicadPcb.url)}" download="${esc(baseName(f.kicadPcb))}">KiCad PCB</a>`);
  if (f.gerbersZip) pills.push(`<a class="dl-pill sec" href="${esc(f.gerbersZip.url)}" download="gerbers.zip">Gerbers</a>`);
  if (f.bomCsv) pills.push(`<a class="dl-pill sec" href="${esc(f.bomCsv.url)}" download="bom_jlcpcb.csv">BOM CSV</a>`);
  if (f.cplCsv) pills.push(`<a class="dl-pill sec" href="${esc(f.cplCsv.url)}" download="cpl_jlcpcb.csv">CPL CSV</a>`);
  // Without a server there is nothing behind the links.
  setHtml(document.getElementById('pcb-mfg-links'), IS_STUDIO ? pills.join('') : '');
}

// A second click within CONFIRM_MS, before a template replaces a board that it did not make.
function askOverwrite(on) {
  clearTimeout(tools.pcbSure);
  tools.pcbSure = on ? setTimeout(askOverwrite, CONFIRM_MS, false) : 0;
  const b = document.getElementById('pcb-gen-btn'), note = document.getElementById('pcb-gen-note');
  if (!b) return;
  b.classList.toggle('confirming', on);
  b.textContent = on ? T('今の基板を上書きしますか？', 'Overwrite current PCB?') : GENERATE();
  const next = pcbTemplates().find(t => t.id === chosenTemplate());
  note.textContent = on ? T(`もう一度押すと ${pcbName()} が「${templateName(next)}」に置き換わります。`, `Click again to replace ${pcbName()} with ${templateName(next)}.`) : '';
}
const GENERATE = () => T('PCB と JLCPCB データを生成', 'Generate PCB & JLCPCB Pack');
function clickGenerate(e) {
  const template = chosenTemplate();
  if (!template) {
    document.getElementById('pcb-gen-note').textContent = T('先にテンプレートを選んでください。', 'Choose a template first.');
    document.getElementById('pcb-tpl').focus();
    return;
  }
  const replaces = hasPcb() && template !== currentTemplate();
  if (replaces && !tools.pcbSure) return askOverwrite(true);
  if (replaces && e.detail > 1) return; // The second half of a double click is no answer.
  askOverwrite(false);
  generatePcbPack(template);
}

async function generatePcbPack(template, force = false) {
  const answer = await runTool(T('自動配線と JLCPCB データを作成中', 'Autorouting PCB & JLCPCB pack'), '/pcb/generate', {
    template,
    enclosure: tools.enclosure,
    simulate: tools.pcbSim,
    force,
    build: tools.enclosure,
  });
  if (!answer) return;
  if (answer.mfg) { tools.pcbGen = answer.mfg; paintOrderLink(); }
  if (answer.circuitSim?.verdict) takeBoardSim({ kind: 'pcb_power', ...answer.circuitSim });
  tools.shotAt = Date.now();
  if (answer.summary) {
    // The board is replaced even if the case is not built, so the card may not show the old one.
    DATA.pcbSpec = answer.summary;
    tools.pcbCounts = Number.isFinite(answer.routedTraces) ? { traces: answer.routedTraces, vias: Number(answer.vias) || 0 } : null;
    tools.pcbTpl = null;
    if (activeTab === 'pcb') renderDrawer();
  }
  if (answer.needsForce) {
    askReplace(
      T(`${answer.board} を生成しました（部品 ${answer.components}、配線 ${answer.routedTraces}）。JLCPCB データも作成済みです。今の design.py は独自の設計です。基板に合わせたケースに置き換えますか？`,
        `Generated ${answer.board} (${answer.components} parts, ${answer.routedTraces} traces) + JLCPCB Pack. Your existing design.py is custom — replace it with the auto-fitted enclosure?`),
      () => generatePcbPack(template, true),
    );
    return;
  }
  if (answer.ok) {
    const check = circuitFailed() ? T('回路エラーがあります。通電・発注しないでください。', 'the circuit simulation failed. Review the Circuit tab before you order.')
      : answer.packReady === false ? T('発注前に、表示された問題を確認してください。', 'review the listed issues before you order.') : T('JLCPCB 用の Gerber・BOM・CPL・KiCad が揃いました。', 'JLCPCB Gerbers + BOM + CPL + KiCad ready.');
    const msg = T(`${answer.board} を生成しました（部品 ${answer.components}、配線 ${answer.routedTraces}）· ${check}`, `Generated ${answer.board} (${answer.components} parts, ${answer.routedTraces} routed traces) · ${check}`);
    if (answer.built) return reopen({ text: `${msg} ${builtText(answer)}` });
    succeed(msg);
  }
}

function pcbCardHtml() {
  const svgBtn = (id, label) => `<button data-psvg="${id}" class="${tools.pcbSvgMode === id ? 'on' : ''}" aria-pressed="${tools.pcbSvgMode === id}">${label}</button>`;
  const s = hasBoard() ? DATA.pcbSpec : null;
  return `
      <section class="tool-sec pcb-card" id="pcb-card">
        <h3><span class="pcb-name" title="${esc(pcbName())}">${esc(pcbName())}</span><span class="state-pill" id="pcb-gen-state"></span></h3>
        <div class="pcb-facts" id="pcb-facts"></div>
        <div class="pcb-issues alarm" id="pcb-circuit-alarm" role="alert" hidden></div>
        <div class="pcb-issues" id="pcb-issues" role="note" hidden></div>
        <div id="pcb-mfg-out" hidden>
          <div class="caption" id="pcb-other" hidden></div>
          <div id="pcb-shot" hidden>
            <div class="seg fill" role="group" aria-label="${T('図の種類', 'Drawing')}">${svgBtn('layout', T('基板（銅箔）', 'Copper PCB'))}${svgBtn('schematic', T('回路図', 'Schematic'))}</div>
            <a class="shot" id="pcb-svg-shot" target="_blank" rel="noopener"></a>
            <div class="caption pcb-tap">${T('図をタップして拡大表示', 'Tap diagram to open full-size SVG')}</div>
          </div>
          <div class="tool-links" id="pcb-mfg-links"></div>
          ${s && !s.used ? `<div class="caption">${T('この基板は別の部品です。画面のモデルは読み込んでいないため、収まりは確認していません。', 'This carrier is a separate board. The model on screen does not read it, so its fit is not checked.')}</div>` : ''}
        </div>
      </section>`;
}
function pcbGeneratorHtml(exists) {
  const form = `
        <div class="tool-stack">
          <select class="field" id="pcb-tpl" data-live aria-label="${T('基板テンプレート', 'PCB template')}"></select>
          <div class="tool-row" style="gap:10px">
            <label class="tool-check"><input type="checkbox" id="pcb-gen-enc" data-live ${tools.enclosure ? 'checked' : ''}>${T(' ケースも自動生成', ' Auto-Enclosure')}</label>
            <label class="tool-check"><input type="checkbox" id="pcb-gen-sim" data-live ${tools.pcbSim ? 'checked' : ''}>${T(' SPICE も実行', ' Run SPICE')}</label>
          </div>
          <button class="action-btn ${exists ? '' : 'strong'}" id="pcb-gen-btn" data-live>${esc(GENERATE())}</button>
        </div>
        <div class="caption pcb-gen-note" id="pcb-gen-note" role="status"></div>
        <div class="caption" id="pcb-gen-missing" hidden>${T('基板エンジン t3-pcb が入っていません。', 'The t3-pcb engine is not installed.')}</div>`;
  return exists ? `
      <section class="tool-sec">
        <details class="details-fold pcb-fold" id="pcb-regen" ${tools.pcbFold ? 'open' : ''}>
          <summary>${T('テンプレートから再生成', 'Regenerate from template')}</summary>${form}
        </details>
      </section>` : `
      <section class="tool-sec">
        <h3>${T('コード → PCB（JLCPCB）', 'Code → PCB (JLCPCB)')} <span class="state-pill" id="pcb-gen-state"></span></h3>${form}
      </section>`;
}

function renderPcbPanel(el) {
  const s = hasBoard() ? DATA.pcbSpec : null, exists = hasPcb();
  const lid = (id, label) => `<button data-lid="${id}" data-live id="lid-${id}" class="${tools.lid === id ? 'on' : ''}" aria-pressed="${tools.lid === id}">${label}</button>`;
  const summary = `
      <section class="tool-sec">
        <h3>${T('基板の概要', 'Board Summary')}</h3>
        ${boardHtml(DATA.pcbSpec)}
      </section>`;
  el.innerHTML = `
    <div class="drawer-scroll">
      ${exists ? pcbCardHtml() + summary + (IS_STUDIO ? '' : offlineNote())
        : (IS_STUDIO ? '' : summary + offlineNote()) + pcbGeneratorHtml(false)}
      <section class="tool-sec">
        <h3>EasyEDA Pro <span class="state-pill" id="ee-state"></span></h3>
        <div class="tool-stack">
          <select class="field" id="ee-window" aria-label="${T('EasyEDA のウィンドウ', 'EasyEDA window')}" hidden></select>
          <div class="tool-row">
            <button class="action-btn" id="ee-start" data-live>${T('ブリッジを開始', 'Start Bridge')}</button>
            <button class="action-btn" id="ee-pull" data-live>${T('EasyEDA から取得', 'Pull from EasyEDA')}</button>
          </div>
        </div>
        <div class="caption" id="ee-hint"></div>
      </section>
      <section class="tool-sec">
        <h3>${T('PCB ファイルを取り込む', 'Import PCB File')}</h3>
        <div class="tool-stack">
          <input class="tool-file" type="file" id="pcb-file" data-live aria-label="${T('PCB ファイル', 'PCB file')}" accept=".epro,.epro2,.json,.kicad_pcb,.step,.stp">
          <label class="tool-check"><input type="checkbox" id="pcb-enclosure" data-live ${tools.enclosure ? 'checked' : ''}>${T(' ケースも自動生成', ' Auto-generate Enclosure')}</label>
          <details class="tool-more"><summary>${T('オプション', 'Options')}</summary><div class="tool-stack">
            <label class="tool-label">${T('基板名', 'Board name')}<input class="field" id="pcb-board" data-live placeholder="${T('基板が複数ある時だけ', 'several boards')}"></label>
            <label class="tool-label">${T('板厚 mm', 'Thickness, mm')}<input class="field num" id="pcb-thickness" type="number" min="0.1" max="10" step="any" data-live placeholder="${T('ファイルの値', 'file')}"></label>
          </div></details>
          <button class="action-btn strong" id="pcb-import" data-live>${T('取り込んでビルド', 'Import &amp; Build')}</button>
        </div>
      </section>
      ${IS_STUDIO && !exists ? summary : ''}
      ${s?.components.length ? `<section class="tool-sec">
        <h3>${T('部品の高さ', 'Component Height')} <span class="pmat">mm</span></h3>
        <div id="pcb-heights">${s.components.map(heightRow).join('')}</div>
        ${s.componentCount > s.components.length ? `<div class="caption">${T(`背の高い部品・コネクタ・高さが仮の部品を表示（全 ${s.componentCount} 個）`, `Showing tall parts, connectors &amp; assumed heights (${s.componentCount} total)`)}</div>` : ''}
        <button class="action-btn" id="pcb-save" data-live style="margin-top:8px">${T('保存して再ビルド', 'Save &amp; Rebuild')}</button>
      </section>` : ''}
      <section class="tool-sec">
        <h3>${T('ケース', 'Enclosure')}</h3>
        <div class="tool-stack">
          <div class="tool-label">${T('ふた', 'Lid')}<span class="seg" role="group" aria-label="${T('ふた', 'Lid')}">${['auto', 'screw', 'snap'].map(id => lid(id, LID_NAME[id])).join('')}</span></div>
          <button class="action-btn strong" id="pcb-enclose" data-live>${T('ケースを生成してビルド', 'Generate &amp; Build Enclosure')}</button>
        </div>
      </section>
      <section class="tool-sec">
        <h3>MCAD → EasyEDA</h3>
        <button class="action-btn" id="pcb-outline" data-live style="margin:0">${T('外形を書き出す（DXF / JSON / JS）', 'Export Outline (DXF / JSON / JS)')}</button>
        <div class="tool-links" id="pcb-links"></div>
      </section>
      ${exists ? pcbGeneratorHtml(true) : ''}
    </div>${SAY_BOX}`;

  // A file input cannot be filled again after the panel was drawn anew.
  tools.file = null;
  askOverwrite(false);
  document.getElementById('pcb-tpl').addEventListener('change', e => { tools.pcbTpl = e.target.value || null; askOverwrite(false); });
  document.getElementById('pcb-regen')?.addEventListener('toggle', e => { tools.pcbFold = e.target.open; });
  document.getElementById('pcb-gen-enc').addEventListener('change', e => { tools.enclosure = e.target.checked; document.getElementById('pcb-enclosure').checked = tools.enclosure; });
  document.getElementById('pcb-gen-sim').addEventListener('change', e => { tools.pcbSim = e.target.checked; });
  onClick('pcb-gen-btn', clickGenerate);
  el.querySelectorAll('[data-psvg]').forEach(b => b.addEventListener('click', () => {
    tools.pcbSvgMode = b.dataset.psvg;
    el.querySelectorAll('[data-psvg]').forEach(q => { q.classList.toggle('on', q === b); q.setAttribute('aria-pressed', String(q === b)); });
    paintPcbGen();
  }));
  document.getElementById('pcb-file').addEventListener('change', e => { tools.file = e.target.files[0] || null; paintTools(); });
  document.getElementById('pcb-enclosure').addEventListener('change', e => { tools.enclosure = e.target.checked; document.getElementById('pcb-gen-enc').checked = tools.enclosure; });
  onClick('ee-start', async () => {
    const answer = await runTool(T('ブリッジを開始中', 'Starting bridge'), '/easyeda/start-bridge', {});
    if (answer?.ok) { tools.bridge = answer; paintBridge(); succeed(answer.state === 'connected' ? T('EasyEDA Pro に接続しました', 'Connected to EasyEDA Pro') : T('ブリッジを開始しました。EasyEDA Pro を待っています…', 'Bridge started. Waiting for EasyEDA Pro…')); }
  });
  onClick('ee-pull', async () => {
    const pick = document.getElementById('ee-window');
    boardArrived(await runTool(T('EasyEDA から取得中', 'Pulling from EasyEDA'), '/easyeda/pull', {
      window: pick.hidden ? null : pick.value, enclosure: tools.enclosure, build: buildsToo(),
    }), T('EasyEDA から基板を取得しました。', 'Pulled board from EasyEDA.'));
  });
  onClick('pcb-import', importBoard);
  el.querySelectorAll('#pcb-heights input').forEach(i => i.addEventListener('input', () => {
    i.classList.toggle('changed', i.value !== i.defaultValue);
    paintTools();
  }));
  onClick('pcb-save', async () => {
    const heights = Object.fromEntries(changedInputs().map(i => [i.dataset.ref, Number(i.value)]));
    const answer = await runTool(T('高さを保存して再ビルド中', 'Saving heights & rebuilding'), '/easyeda/update-heights', { heights, rebuild: Boolean(DATA.pcbSpec.used) });
    boardArrived(answer, T(`${Object.keys(heights).join('、')} の高さを保存しました。`, `Saved heights for ${Object.keys(heights).join(', ')}.`));
  });
  el.querySelectorAll('[data-lid]').forEach(b => b.addEventListener('click', () => {
    tools.lid = b.dataset.lid;
    el.querySelectorAll('[data-lid]').forEach(q => { q.classList.toggle('on', q === b); q.setAttribute('aria-pressed', String(q === b)); });
  }));
  onClick('pcb-enclose', () => buildCase());
  onClick('pcb-outline', exportOutline);
  document.getElementById('pcb-circuit-alarm')?.addEventListener('click', e => {
    if (!e.target.closest('#pcb-see-circuit')) return;
    const sim = tools.boardSim;
    if (sim.kind === 'pcb_power') {
      tools.cirMode = 'pcb';
      if (sim !== tools.cirRes.pcb) {
        // It was made outside this tab, so its inputs come along.
        tools.cirRes.pcb = sim;
        tools.cirBusV = sim.params?.supplyV ?? tools.cirBusV; tools.cirBusDuty = sim.params?.loadDuty ?? tools.cirBusDuty;
        tools.cirRan.pcb = cirInputs('pcb');
      }
    }
    switchTab('circuit');
  });
  paintBridge(); paintPcbGen(); paintTools(); pollBridge(); loadBoardSim();
}

// Sculta ------------------------------------------------------------------------------------------
async function loadOutputs() {
  if (!DATA.liveServer) return;
  const answer = await callTool('/sculta/status');
  if (!answer.ok) return;
  tools.outputs = answer.outputs;
  const state = document.getElementById('sc-state');
  if (state) { state.className = `state-pill ${answer.available ? 'good' : ''}`; state.textContent = answer.available ? answer.version || T('準備OK', 'Ready') : T('未インストール', 'Not installed'); }
  paintOutputs();
}
function paintOutputs() {
  const files = tools.outputs, quad = files.find(f => f.name === 'sculta_quad.png' && !f.stale);
  paintLinks('sc-drawn', files.filter(f => f.name === 'sculta_quad.png' || f.name === 'blueprint.svg'));
  paintLinks('sc-files', files.filter(f => f.name.startsWith('exports/')));
  const shot = document.getElementById('sc-shot');
  if (!shot) return;
  shot.hidden = !quad;
  if (!quad) return;
  const url = `${quad.url}?t=${tools.shotAt}`;
  if (shot.dataset.url === url) return;
  shot.dataset.url = url; shot.href = url;
  const img = document.createElement('img');
  img.alt = T('最新バージョンの 4 面図', '4-view render of the latest version'); img.src = url;
  shot.replaceChildren(img);
}
async function draw(kind, body = {}) {
  const quad = kind === 'quad';
  const answer = quad
    ? await runTool(T('4 面図 PNG を描画中', 'Rendering 4-view studio PNG'), '/sculta/render', { size: 1024, view: 'quad' })
    : await runTool(T('2D 図面 SVG を生成中', 'Generating 2D blueprint SVG'), '/sculta/draw', body);
  if (!answer?.ok) return null;
  if (quad) tools.shotAt = Date.now();
  tools.outputs = mergeFiles(tools.outputs, [answer]);
  paintOutputs();
  succeed(T(`${answer.version} から ${answer.name} を生成しました`, `Generated ${answer.name} from ${answer.version}`));
  return [answer];
}
async function evalScript(force = false) {
  const scale = parseFloat(document.getElementById('sc-scale').value);
  const answer = await runTool(T('Sculta を実行してビルド中', 'Evaluating Sculta & building'), '/sculta/eval', {
    code: script(), scale: Number.isFinite(scale) ? scale : 1, force, build: true,
  });
  if (answer?.needsForce) return askReplace(T('スクリプトを実行しました。今の design.py は独自の設計です。Sculta のモデルに置き換えますか？', 'Script evaluated. Your existing design.py is a custom design. Replace it with the Sculta model?'), () => evalScript(true));
  if (!answer?.ok) return;
  tools.draft = null;
  reopen({ text: `${answer.sizeMm.map(x => Number(x.toFixed(2))).join(' × ')} mm · ${count(answer.parts.length, 'part', '部品')} · ${answer.built}`, list: answer.warnings });
}

function renderScultaPanel(el) {
  const can = DATA.sculta || {}, made = DATA.parts.filter(p => p.process !== 'reference');
  el.innerHTML = `
    <div class="drawer-scroll">
      <section class="tool-sec">
        <h3>Sculta-Pipe <span class="state-pill ${can.available ? 'good' : ''}" id="sc-state">${can.available ? T('準備OK', 'Ready') : T('未インストール', 'Not installed')}</span></h3>
        <div class="tool-stack">
          <textarea class="code-box" id="sc-code" aria-label="Sculta script" spellcheck="false" autocapitalize="off" autocomplete="off" wrap="off" placeholder="${IS_STUDIO ? T('ここに Sculta スクリプトを書く', 'Write a Sculta script here') : T('このモデルに Sculta スクリプトはありません', 'No Sculta script in this model')}" ${DATA.liveServer ? '' : 'readonly'}></textarea>
          ${IS_STUDIO ? `<button class="action-btn" id="sc-sample" data-live style="margin:0" hidden>${T('見本のブラケットを読み込む', 'Load sample bracket')}</button>` : ''}
          <div class="tool-row">
            <label class="tool-label" style="flex-shrink:0">${T('倍率', 'Scale')}<input class="field num" id="sc-scale" type="number" min="0.0001" step="any" value="${Number(can.scale) || 1}" data-live></label>
            <button class="action-btn strong" id="sc-eval" data-live title="⌘ / Ctrl + Enter">${T('実行してビルド', 'Eval &amp; Build')}</button>
          </div>
        </div>
        <div class="caption">${can.tooLong ? T('保存済みのスクリプトは大きすぎて表示できません。「実行してビルド」を押すと、ここに書いた内容に置き換わります。', 'Saved script is too large to display here. Eval &amp; Build will replace it with what you write here.') : T('ミリ単位で作る時は units("mm") から始めてください。', 'Start with units("mm") when modeling in millimeters.')}</div>
      </section>
      ${offlineNote()}
      <section class="tool-sec">
        <h3>${T('レンダリングと図面', 'Studio Render &amp; Drawing')}</h3>
        <div class="tool-stack">
          ${made.length > 1 ? `<label class="tool-label">${T('部品', 'Part')}<select class="field" id="sc-part" data-live><option value="">${T('モデル全体', 'Whole model')}</option>${made.map(p => `<option value="${esc(p.id)}">${esc(p.label)}</option>`).join('')}</select></label>` : ''}
          <div class="tool-row">
            <button class="action-btn" id="sc-quad" data-live>${T('4 面図 PNG', '4-View Quad PNG')}</button>
            <button class="action-btn" id="sc-draw" data-live>${T('2D 図面 SVG', '2D Blueprint SVG')}</button>
          </div>
        </div>
        <a class="shot" id="sc-shot" target="_blank" hidden></a>
        <div class="tool-links" id="sc-drawn"></div>
      </section>
      <section class="tool-sec">
        <h3>${T('形式を変換', 'Convert')}</h3>
        <div class="tool-stack">
          <div class="chips" role="group" aria-label="${T('形式', 'Formats')}">${FORMATS.map(f => `<button class="chip" data-live data-format="${f}" aria-pressed="${tools.formats.has(f)}">${f}</button>`).join('')}</div>
          <button class="action-btn strong" id="sc-convert" data-live style="margin:0">${T('変換してダウンロード', 'Convert &amp; Download')}</button>
        </div>
        <div class="tool-links" id="sc-files"></div>
        ${isBuilt() ? '' : `<div class="caption">${T('変換する前に、モデルを一度ビルドしてください。', 'Build the model once before converting.')}</div>`}
      </section>
    </div>${SAY_BOX}`;
  const code = document.getElementById('sc-code');
  code.value = script();
  const sample = document.getElementById('sc-sample');
  const showSample = () => { if (sample) sample.hidden = Boolean(code.value.trim()); };
  const edited = () => { tools.draft = code.value; showSample(); paintTools(); };
  code.addEventListener('input', edited);
  onClick('sc-sample', () => { code.value = SAMPLE; edited(); code.focus(); });
  showSample();
  code.addEventListener('keydown', e => {
    if (e.key === 'Enter' && (e.metaKey || e.ctrlKey) && !document.getElementById('sc-eval').disabled) { e.preventDefault(); evalScript(); }
  });
  const part = () => document.getElementById('sc-part')?.value || null;
  onClick('sc-eval', () => evalScript());
  onClick('sc-quad', () => draw('quad'));
  onClick('sc-draw', () => draw('svg', { part: part() }));
  el.querySelectorAll('[data-format]').forEach(b => b.addEventListener('click', () => {
    const f = b.dataset.format;
    if (!tools.formats.delete(f)) tools.formats.add(f);
    b.setAttribute('aria-pressed', String(tools.formats.has(f)));
    paintTools();
  }));
  onClick('sc-convert', async () => {
    const answer = await runTool(T('形式を変換中', 'Converting formats'), '/sculta/convert', { formats: FORMATS.filter(f => tools.formats.has(f)), part: part() });
    if (!answer?.links?.length) return;
    tools.outputs = mergeFiles(tools.outputs, answer.links);
    paintOutputs();
    save(answer.links);
    if (answer.ok) succeed(T(`${answer.version} から ${answer.links.length} 個のファイルを書き出しました`, `Exported ${answer.links.length} files from ${answer.version}`));
  });
  paintOutputs(); paintTools(); loadOutputs();
}

// The most common outputs, without leaving Build it --------------------------------------------------
function quickStripHtml() {
  if (!DATA.liveServer) return '';
  const button = (id, label) => `<button class="dl-pill sec" id="${id}" data-live>${label}</button>`;
  return `<div class="quick-strip"><div class="dl-row">
      ${button('q-quad', T('4 面図 PNG（Sculta）', '4-View PNG (Sculta)'))}${button('q-draw', T('図面 SVG', 'Blueprint SVG'))}${DATA.pcbSpec ? button('q-outline', T('PCB の外形を書き出す', 'Export PCB Outline')) : ''}
    </div><div class="tool-links" id="q-links"></div></div>`;
}
function bindQuickStrip() {
  if (!DATA.liveServer) return;
  const offer = files => {
    if (!files) return;
    tools.links = mergeFiles(tools.links, files);
    paintLinks('q-links', tools.links);
    save(files);
  };
  onClick('q-quad', async () => offer(await draw('quad')));
  onClick('q-draw', async () => offer(await draw('svg')));
  onClick('q-outline', async () => offer(await exportOutline()));
  paintLinks('q-links', tools.links);
  paintTools();
  if (!DATA.pcbSpec) return;
  if (performance.now() - tools.simAskedAt > SIM_ASK_MS) loadBoardSim(); // Every step that is opened draws this tab anew.
  document.getElementById('btn-dl-menu')?.addEventListener('click', loadBoardSim);
}

// Circuit (ngspice SPICE + MuJoCo 4.2 Co-Simulation) ----------------------------------------------
function scopeSvg(res) {
  if (!res?.waveforms?.tMs?.length || !res.channels?.length) return '';
  const ts = res.waveforms.tMs, tMax = Math.max(ts[ts.length - 1] || 1, 1e-3);
  const W = 264, H = 112, padL = 6, padR = 6, padT = 8, padB = 14;
  const plotW = W - padL - padR, plotH = H - padT - padB;
  const lines = res.channels.map(ch => {
    const vals = res.waveforms[ch.key] || [];
    if (!vals.length) return '';
    let lo = Math.min(...vals), hi = Math.max(...vals);
    if (Math.abs(hi - lo) < 1e-4) { lo -= 0.5; hi += 0.5; }
    const pts = vals.map((v, i) => {
      const x = padL + (ts[i] / tMax) * plotW;
      const y = padT + (1 - (v - lo) / (hi - lo)) * plotH;
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    }).join(' ');
    return `<polyline fill="none" stroke="${ch.color}" stroke-width="1.6" stroke-linejoin="round" points="${pts}"/>`;
  }).join('');
  const legend = res.channels.map(ch => {
    const vals = res.waveforms[ch.key] || [];
    const last = vals.length ? vals[vals.length - 1] : 0;
    return `<span><i style="background:${ch.color}"></i>${esc(ch.label)} ${T('終値', 'end')} <b>${last.toFixed(1)}${esc(ch.unit)}</b></span>`;
  }).join('');
  return `
    <div class="scope-box">
      <svg viewBox="0 0 ${W} ${H}" class="scope-svg" aria-label="SPICE oscilloscope">
        <line x1="${padL}" y1="${padT}" x2="${W-padR}" y2="${padT}" stroke="rgba(255,255,255,0.07)"/>
        <line x1="${padL}" y1="${padT+plotH/2}" x2="${W-padR}" y2="${padT+plotH/2}" stroke="rgba(255,255,255,0.07)" stroke-dasharray="3 3"/>
        <line x1="${padL}" y1="${padT+plotH}" x2="${W-padR}" y2="${padT+plotH}" stroke="rgba(255,255,255,0.12)"/>
        ${lines}
        <text x="${W-padR}" y="${H-2}" text-anchor="end" fill="#8c8980" font-size="9" font-family="ui-monospace,monospace">0 – ${tMax.toFixed(1)} ms</text>
      </svg>
      <div class="scope-leg" title="${T('波形の最後の値', 'Value at the end of the trace')}">${legend}</div>
    </div>`;
}

const cirNetText = () => tools.cirNet ?? DATA.circuit?.netlist ?? `* RC Low-Pass Filter\nVin in 0 PULSE(0 5 0 1u 1u 2m 4m)\nR1 in out 1k\nC1 out 0 1u\n.tran 50u 10m\n.end\n`;
const cirInputs = mode => JSON.stringify(mode === 'motor' ? [tools.cirPreset, tools.cirV, tools.cirDuty, tools.cirLoad, tools.cirLimit, tools.cirDiode]
  : mode === 'pcb' ? [tools.cirBusV, tools.cirBusDuty] : cirNetText());
if (lastCirMode) tools.cirRan[lastCirMode] = cirInputs(lastCirMode);
const cirStale = mode => mode in tools.cirRan && tools.cirRan[mode] !== cirInputs(mode);
function paintCircuitStale() {
  const note = document.getElementById('cir-stale');
  if (!note) return;
  note.hidden = !cirStale(tools.cirMode);
  note.parentElement.classList.toggle('stale', !note.hidden);
}
function circuitDone(mode, ran, answer) {
  tools.cirRes[mode] = answer; tools.cirRan[mode] = ran;
  takeBoardSim(answer);
  if (mode !== 'net') tools.cirNet = answer.netlist;
  // The result may arrive after somebody went to another tab.
  const out = document.getElementById('cir-out');
  if (out && tools.cirMode === mode) { out.innerHTML = circuitMetricsHtml(answer); paintCircuitStale(); }
}
// What the shown numbers were calculated for.
function circuitConditions(res) {
  const p = res.params || {};
  if (res.kind === 'motor_driver') return `${p.supplyV} V · ${p.pwmDuty}% PWM · ${p.loadTorqueMnm} mN·m`;
  if (res.kind === 'pcb_power') return `${p.supplyV} V · ${T('負荷', 'load duty')} ${p.loadDuty}%`;
  return res.kind === 'gadget_electrical' ? T('ファームウェアの電気チェック', 'Firmware electrical check') : '';
}

function circuitMetricsHtml(res) {
  if (!res) return `<div class="caption" style="margin:0">${T('SPICE を実行すると、波形・発熱の余裕・モーターの回転数が表示されます。', 'Run SPICE to inspect waveforms, thermal margins, and coupled motor RPM.')}</div>`;
  const m = res.metrics || {}, on = res.detected || {};
  // "—" stands for a rail or a regulator that this board does not have.
  const has = v => v !== undefined && v !== null && v !== '—';
  const badge = res.verdict === 'pass' ? ['good', verdictText('pass')] : res.verdict === 'warn' ? ['half', verdictText('warn')] : ['bad', verdictText('fail')];
  const kvs = res.kind === 'motor_driver' ? [
    [T('モーター平均電圧', 'Avg motor V'), `${m.avgMotorV} V`],
    [T('平均 / 最大電流', 'Avg / Peak I'), `${m.avgCurrentMa} / ${m.peakCurrentMa} mA`],
    [T('ドレイン最大電圧', 'Peak drain V'), `${m.peakDrainV} V`],
    [T('MOSFET の損失', 'MOSFET loss'), `${m.driverPowerMw} mW`],
    [T('連動時の回転数', 'Coupled RPM'), `${m.steadyRpm} RPM`],
    [T('モータートルク', 'Motor torque'), `${m.outputTorqueMnm} mN·m`],
  ] : res.kind === 'pcb_power' ? [
    has(m.vBusAvgV) && [on.usb === false ? 'V_bus' : 'USB V_bus', `${m.vBusAvgV} V`],
    has(m.v3v3AvgV) && [T('3.3V 電源', '3.3V rail'), `${m.v3v3AvgV} V${has(m.v3v3MinV) ? ` (min ${m.v3v3MinV} V)` : ''}`],
    has(m.avgCurrentMa) && [T('平均 / 最大電流', 'Avg / Peak I'), `${m.avgCurrentMa} / ${m.peakCurrentMa} mA`],
    on.ldo !== false && has(m.ldoLossMw) && [T('LDO の損失', 'LDO loss'), `${m.ldoLossMw} mW`],
  ].filter(Boolean) : Object.entries(m).slice(0, 6).map(([k, v]) => [k, String(v)]);
  const checks = (res.checks || []).map(c => `<div class="cir-chk ${esc(c.status)}">${esc(checkLabel(c))}</div>`).join('');
  return `
    ${JAPANESE && (res.checks || []).some(isShort) ? `<div class="pcb-issues alarm" role="alert"><b>⚠ ${SHORTED()}</b></div>` : ''}
    <div class="cir-head"><span class="state-pill ${badge[0]}">${badge[1]}</span><span class="cir-stale" id="cir-stale" role="status" hidden>${T('入力が変わりました。もう一度シミュレートすると更新されます', 'Inputs changed — click Simulate to update')}</span><span class="pmat">${esc(res.engine || 'ngspice')}</span></div>
    ${circuitConditions(res) ? `<div class="kv cir-for"><span>${T('計算した条件', 'Simulated at')}</span><b>${esc(circuitConditions(res))}</b></div>` : ''}
    ${scopeSvg(res)}
    ${kvs.map(([k, v]) => `<div class="kv"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join('')}
    ${checks ? `<div class="cir-checks">${checks}</div>` : ''}
    ${res.assumptions?.length ? `<div class="cir-assume" id="cir-assume"><b>${T('この計算の前提', 'Assumed in this simulation')}</b><ul>${res.assumptions.map(a => `<li>${esc(a)}</li>`).join('')}</ul></div>` : ''}`;
}

// Try it: why a joint rests away from its start. The dock is drawn anew at times, so the note is looked up each time.
function paintRest() {
  const hud = document.querySelector('.try-hud');
  if (!hud) return;
  const at = mj.on && mj.state?.settled?.at;
  let note = document.getElementById('try-rest');
  if (!note) {
    if (!at) return;
    note = document.createElement('div');
    note.id = 'try-rest'; note.setAttribute('role', 'status');
    hud.append(note);
  }
  note.hidden = !at;
  if (at) setText('try-rest', T(`重力で ${at} に静止`, `Settled at ${at} under gravity`));
}
if (IS_STUDIO) setInterval(paintRest, 200);

async function driveMechanismFromCircuit(res) {
  if (!hasMech || !res?.metrics) return;
  const rpm = Number(res.metrics.steadyRpm || 0);
  if (DATA.liveServer) {
    if (!mj.on && !mj.connecting) await startPhysics(true);
    // Wait briefly for SSE handshake if just started
    const deadline = performance.now() + 2500;
    while (!mj.on && performance.now() < deadline) await new Promise(r => setTimeout(r, 60));
    if (mj.on) {
      sendCmd(rpm > 0.5 ? { cmd: 'drive', value: true, rpm } : { cmd: 'drive', value: false });
      showToast(rpm > 0.5 ? T(`回路 → MuJoCo 4.2 Live: ${rpm.toFixed(1)} RPM`, `Circuit → MuJoCo 4.2 Live: ${rpm.toFixed(1)} RPM`) : T('回路の異常または PWM 0% — 機構を停止しました', 'Circuit fault / 0% PWM — mechanism stopped'));
      return;
    }
  }
  mech.auto = rpm > 0.5;
  showToast(rpm > 0.5 ? T(`回路の結果でモデルを ${rpm.toFixed(1)} RPM で駆動中`, `Circuit driving model at ${rpm.toFixed(1)} RPM`) : T('機構を停止しました', 'Mechanism stopped'));
}

function renderCircuitPanel(el) {
  const info = DATA.circuit || {}, presets = info.presets || [];
  const res = tools.cirRes[tools.cirMode] || null;
  const modeBtn = (id, label) => `<button data-cmode="${id}" class="${tools.cirMode === id ? 'on' : ''}">${label}</button>`;

  const bodyHtml = tools.cirMode === 'motor' ? `
    <section class="tool-sec">
      <h3>${T('モータードライバー連成シミュレーション', 'Motor Driver Co-Sim')}</h3>
      <div class="tool-stack">
        <label class="tool-label">${T('モーター', 'Motor')}<select class="field" id="cir-preset" data-live>${presets.map(p => `<option value="${esc(p.id)}" ${tools.cirPreset===p.id?'selected':''}>${esc(p.label)}</option>`).join('')}</select></label>
        <label class="tool-label">${T('電源 V', 'Supply, V')}<input class="field num" id="cir-v" type="number" min="1.8" max="36" step="0.1" value="${tools.cirV}" data-live></label>
        <label class="tool-label">${T('PWM デューティ', 'PWM Duty')}<span style="display:inline-flex;align-items:center;gap:6px"><input id="cir-duty" type="range" min="0" max="100" step="1" value="${tools.cirDuty}" style="width:92px;accent-color:var(--c-terra)" data-live><b id="cir-duty-v" style="min-width:34px;text-align:right;font-family:monospace">${tools.cirDuty}%</b></span></label>
        <label class="tool-label">${T('負荷 mN·m', 'Load, mN·m')}<input class="field num" id="cir-load" type="number" min="0" max="500" step="1" value="${tools.cirLoad}" data-live></label>
        <label class="tool-label">${T('電流制限 mA', 'I limit, mA')}<input class="field num" id="cir-limit" type="number" min="50" max="10000" step="50" value="${tools.cirLimit}" data-live></label>
        <label class="tool-check"><input type="checkbox" id="cir-diode" data-live ${tools.cirDiode ? 'checked' : ''}>${T(' 還流ショットキーダイオード（1N5819）', ' Flyback Schottky diode (1N5819)')}</label>
        <div class="tool-row">
          <button class="action-btn" id="cir-run" data-live>${T('SPICE を実行', 'Run SPICE')}</button>
          <button class="action-btn strong" id="cir-drive" data-live>${T('実行して 3D を駆動', 'Run &amp; Drive 3D')}</button>
        </div>
      </div>
    </section>` : tools.cirMode === 'pcb' ? `
    <section class="tool-sec">
      <h3>${T('基板の電源系統', 'PCB Power Tree')}</h3>
      <div class="tool-stack">
        <label class="tool-label">${hasBoard() && !DATA.pcbSpec.connectors.some(c => /usb/i.test(c.kind)) ? T('電源', 'Supply') : 'USB V_bus'}${T(' ', ', ')}V<input class="field num" id="cir-v" type="number" min="3.3" max="20" step="0.1" value="${tools.cirBusV}" data-live></label>
        <label class="tool-label">${T('負荷 %', 'Load duty, %')}<input class="field num" id="cir-duty" type="number" min="5" max="100" step="5" value="${tools.cirBusDuty}" data-live></label>
        <button class="action-btn strong" id="cir-pcb" data-live>${T('基板の電源系統をシミュレート', 'Simulate Board Power Tree')}</button>
      </div>
      ${hasBoard() ? '' : `<div class="caption">${T('先に PCB タブで KiCad / EasyEDA の基板を取り込んでください。', 'Import a KiCad / EasyEDA PCB in the PCB tab first.')}</div>`}
    </section>` : `
    <section class="tool-sec">
      <h3>${T('SPICE ネットリスト（.cir）', 'SPICE Netlist (.cir)')}</h3>
      <div class="tool-stack">
        <textarea class="code-box" id="cir-net" spellcheck="false" ${DATA.liveServer ? '' : 'readonly'}></textarea>
        <button class="action-btn strong" id="cir-net-run" data-live>${T('このネットリストを実行', 'Run Custom SPICE')}</button>
      </div>
    </section>`;

  el.innerHTML = `
    <div class="drawer-scroll">
      ${inOrder(`
      <section class="tool-sec">
        <h3>${T('波形と検査', 'Oscilloscope &amp; Checks')}</h3>
        <div id="cir-out">${circuitMetricsHtml(res)}</div>
      </section>`, `
      <section class="tool-sec">
        <h3>${T('SPICE エンジン', 'SPICE Engine')} <span class="state-pill ${info.available ? 'good' : ''}">${esc(info.engine || T('未インストール', 'Not installed'))}</span></h3>
        <div class="seg fill" role="group" aria-label="${T('回路の種類', 'Circuit mode')}">${modeBtn('motor', T('モーター+PWM', 'Motor+PWM'))}${modeBtn('pcb', T('基板の電源', 'PCB Power'))}${modeBtn('net', T('ネットリスト', 'Netlist'))}</div>
      </section>
      ${bodyHtml}`)}
    </div>${SAY_BOX}`;

  el.querySelectorAll('[data-cmode]').forEach(b => b.addEventListener('click', () => {
    tools.cirMode = b.dataset.cmode;
    renderCircuitPanel(el);
  }));
  const netBox = document.getElementById('cir-net');
  if (netBox) {
    netBox.value = cirNetText();
    netBox.addEventListener('input', () => { tools.cirNet = netBox.value; });
  }
  document.getElementById('cir-preset')?.addEventListener('change', e => {
    tools.cirPreset = e.target.value;
    const p = presets.find(x => x.id === tools.cirPreset);
    if (p) { tools.cirV = p.ratedV; const vEl = document.getElementById('cir-v'); if (vEl) vEl.value = String(p.ratedV); }
  });
  const onBoard = tools.cirMode === 'pcb', vBox = document.getElementById('cir-v'), dutyBox = document.getElementById('cir-duty');
  vBox?.addEventListener('input', () => { tools[onBoard ? 'cirBusV' : 'cirV'] = Number(vBox.value) || 5; });
  dutyBox?.addEventListener('input', () => {
    tools[onBoard ? 'cirBusDuty' : 'cirDuty'] = Number(dutyBox.value);
    setText('cir-duty-v', `${dutyBox.value}%`);
  });
  // The board simulation limits both numbers. The field shows the number that is really used.
  if (onBoard) for (const [box, key] of [[vBox, 'cirBusV'], [dutyBox, 'cirBusDuty']]) box.addEventListener('change', () => {
    box.value = tools[key] = Math.max(Number(box.min), Math.min(Number(box.max), tools[key]));
  });
  document.getElementById('cir-load')?.addEventListener('input', e => { tools.cirLoad = Number(e.target.value) || 0; });
  document.getElementById('cir-limit')?.addEventListener('input', e => { tools.cirLimit = Number(e.target.value) || 1500; });
  document.getElementById('cir-diode')?.addEventListener('change', e => { tools.cirDiode = e.target.checked; });

  for (const kind of ['input', 'change']) el.querySelector('.drawer-scroll').addEventListener(kind, paintCircuitStale);
  paintCircuitStale();

  const runMotor = async drive3d => {
    const ran = cirInputs('motor');
    const answer = await runTool(T('ngspice を実行中', 'Running ngspice transient'), '/circuit/simulate', {
      preset: tools.cirPreset, supplyV: tools.cirV, pwmDuty: tools.cirDuty,
      loadTorqueMnm: tools.cirLoad, currentLimitMa: tools.cirLimit, flybackDiode: tools.cirDiode,
    });
    if (!answer?.ok) return;
    circuitDone('motor', ran, answer);
    succeed(`${verdictText(answer.verdict)}: ${T('平均 ', '')}${answer.metrics.avgCurrentMa} mA${T('', ' avg')} · ${answer.metrics.steadyRpm} RPM`);
    if (drive3d) await driveMechanismFromCircuit(answer);
  };
  onClick('cir-run', () => runMotor(false));
  onClick('cir-drive', () => runMotor(true));
  onClick('cir-pcb', async () => {
    const ran = cirInputs('pcb');
    const answer = await runTool(T('基板の電源系統をシミュレート中', 'Simulating PCB power tree'), '/circuit/from-pcb', { supplyV: tools.cirBusV, loadDuty: tools.cirBusDuty });
    if (!answer?.ok) return;
    circuitDone('pcb', ran, answer);
    const m = answer.metrics, facts = [[m.v3v3AvgV, v => `V_3V3 ${v} V`], [m.avgCurrentMa, v => T(`平均 ${v} mA`, `${v} mA avg`)]].filter(([v]) => Number.isFinite(v)).map(([v, say]) => say(v));
    succeed([verdictText(answer.verdict), facts.join(' · ')].filter(Boolean).join(': '));
  });
  onClick('cir-net-run', async () => {
    tools.cirNet = netBox.value;
    const ran = cirInputs('net');
    const answer = await runTool(T('ネットリストを実行中', 'Running custom SPICE netlist'), '/circuit/netlist', { netlist: netBox.value });
    if (!answer?.ok) return;
    circuitDone('net', ran, answer);
    succeed(T(`SPICE の計算が収束しました（${answer.channels.length} チャンネル）`, `SPICE converged (${answer.channels.length} channels)`));
  });
  paintTools();
}

// Firmware HIL (Real clang-compiled C/Arduino + Live 3D Touchscreen + Buttons + ngspice Check) ----
const fwLive = {
  pressedBtns: { btn_a: 0, btn_b: 0, btn_action: 0 },
  ledRgb: [0, 0, 0],
  backlightPct: 75,
  motorPwmPct: 0,
  brownout: false,
  touchDown: false,
  touchX: 120,
  touchY: 80,
};

function playToneHz(freq, volPct) {
  if (!soundOn || !freq || freq < 60 || !volPct) return;
  try {
    if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    if (audioCtx.state === 'suspended') audioCtx.resume();
    const osc = audioCtx.createOscillator(), g = audioCtx.createGain();
    osc.type = 'square'; osc.frequency.value = Math.min(4000, freq);
    const v = Math.min(0.08, (volPct / 100) * 0.06);
    g.gain.setValueAtTime(v, audioCtx.currentTime);
    g.gain.exponentialRampToValueAtTime(0.0005, audioCtx.currentTime + 0.09);
    osc.connect(g); g.connect(audioCtx.destination);
    osc.start(); osc.stop(audioCtx.currentTime + 0.095);
  } catch {}
}

const FW_SERIAL_LINES = 200;
let fwTone = 0;
function applyFirmwareResult(res, idle = false) {
  if (!res) return;
  const st = res.state || res;
  if (st.ok !== false && st.gpio) {
    tools.fwState = st;
    tools.fwCompiled = true;
    const g = st.gpio;
    if (Array.isArray(g.led) && g.led.length >= 3) fwLive.ledRgb = [g.led[0] / 255, g.led[1] / 255, g.led[2] / 255];
    fwLive.backlightPct = Number(g.backlightPct ?? 75);
    fwLive.motorPwmPct = Number(g.motorPwmPct ?? 0);
    fwLive.brownout = Boolean(st.brownoutReset || res.electrical?.brownout);
    if (st.screenPng && st.screenPng !== fwLive.shownPng) { fwLive.shownPng = st.screenPng; upload3dScreenPng(st.screenPng); }
    // Every answer brings only the lines that are new since the one before.
    if (st.serial?.length) tools.fwSerial = [...tools.fwSerial, ...st.serial].slice(-FW_SERIAL_LINES);
    // A tone that simply goes on would beep four times a second while nobody touches anything.
    const tone = g.speakerPct ? g.speakerHz || 0 : 0;
    if (tone && !(idle && tone === fwTone)) playToneHz(tone, g.speakerPct);
    fwTone = tone;
    // Optional coupling: firmware PWM smoothly drives mechanism dial/motor if present
    if (hasMech && fwLive.motorPwmPct > 1 && !mech.grab) {
      mech.vel = (fwLive.motorPwmPct / 100) * 0.45;
    }
  }
  if (res.electrical) tools.fwElec = res.electrical;
  paintFirmwareLiveUi();
}

// Boards, screens and keys. Without any of them a chip would run that this model does not have.
const hasElectronics = () => Boolean(DATA.pcbSpec) || DATA.parts.some(p => /^(pcb|btn|led|tft|oled|lcd|mcu|esp32|battery)(_|$)/i.test(p.id));
// A header named J_MCU only holds a chip that is not on the board, so plugs do not count.
const CHIP_OR_SCREEN = /mcu|esp32|esp8266|wroom|wrover|rp2040|rp2350|stm32|gd32|ch32|nrf5|atmega|attiny|atsam|samd|xiao|teensy|arduino|tft|oled|lcd|st77|ili9|ssd13/i;
const PLUG = /header|socket|jst|conn/i;
const boardHasChip = () => (DATA.pcbSpec?.components || []).some(c => !PLUG.test(`${c.label} ${c.package}`) && CHIP_OR_SCREEN.test(`${c.ref} ${c.label} ${c.package}`));
const virtualChipNote = () => !hasBoard() || boardHasChip() ? '' : `<div class="caption fw-virtual" id="fw-virtual">${T('仮想の 240×160 MCU デモです。この基板のピン割り当てとはつながっていません', 'Virtual 240×160 MCU demo — not pin-mapped to this carrier board')}</div>`;
const fwExpected = () => tools.fwCompiled || hasFirmware() || hasElectronics();
const LANG_NAME = { c: 'C', rust: 'Rust' };
const runtimeErrorTitle = () => `${T('実行時エラー', 'Runtime error')} · ${LANG_NAME[tools.fwRunLang] || 'C'}`;
const compileFailed = () => T(`${LANG_NAME[tools.fwFailed]} コンパイル失敗`, `${LANG_NAME[tools.fwFailed]} compile failed`);
function fwStateText() {
  if (!DATA.firmware?.available) return IS_STUDIO ? T('コンパイラなし', 'No Compiler') : T('Studio 専用', 'Studio Only');
  if (tools.fwCrash) return runtimeErrorTitle();
  if (fwLive.brownout) return T('電圧低下', 'BROWNOUT');
  if (!tools.fwCompiled) return tools.fwFailed ? compileFailed() : T('未書き込み', 'Not Flashed');
  const runs = LANG_NAME[tools.fwRunLang];
  return `${IS_STUDIO ? T('実行中', 'Running') : T('書き込み済み', 'Flashed')}${runs ? ` · ${runs}` : ''}${tools.fwFailed ? ` (${compileFailed()})` : ''}`;
}

function fwElectricalHtml(elec) {
  if (!elec || !elec.metrics) return `<div class="caption" style="margin:0">${T('書き込んで操作すると、ngspice 47 で電気の検査をします（3.3V の電圧低下・LED の電流・GPIO プルアップ）。', 'Flash &amp; interact to run live ngspice 47 electrical checks (3.3V brownout, LED mA, GPIO pull-up).')}</div>`;
  const m = elec.metrics;
  const badge = elec.brownout || elec.verdict === 'fail' ? ['bad', elec.brownout ? T('電圧低下', 'BROWNOUT') : verdictText('fail')]
    : elec.verdict === 'warn' ? ['half', verdictText('warn')] : ['good', verdictText('pass')];
  const checks = (elec.checks || []).map(c => `<div class="cir-chk ${esc(c.status)}">${esc(c.label)}</div>`).join('');
  return `
    <div class="cir-head"><span class="state-pill ${badge[0]}">${badge[1]}</span><span class="pmat">${esc(elec.engine || 'ngspice 47')}</span></div>
    <div class="kv"><span>${T('3.3V 電源（最小 / 平均）', '3.3V Rail (min / avg)')}</span><b style="color:${m.v3v3MinV < 3.0 ? 'var(--c-red)' : 'var(--c-green)'}">${m.v3v3MinV} / ${m.v3v3AvgV} V</b></div>
    <div class="kv"><span>${T('合計電流 / LDO の損失', 'Total Draw / LDO Loss')}</span><b>${m.totalCurrentMa} mA · ${m.ldoPowerMw} mW</b></div>
    <div class="kv"><span>${T('LED の電流', 'LED Current')} (${tools.fwLedR}Ω)</span><b>${m.ledCurrentMa} mA</b></div>
    <div class="kv"><span>${T('GPIO ボタンピン', 'GPIO Button Pin')}</span><b>${m.gpioBtnV} V</b></div>
    <div class="kv"><span>${T('1000mAh 電池の目安', 'Est. 1000mAh Battery')}</span><b>${m.estBatteryHours} ${T('時間', 'hrs')}</b></div>
    ${checks ? `<div class="cir-checks">${checks}</div>` : ''}`;
}

// Only when something changed: an idle chip answers four times a second, and a new element would lose the selected text.
function setHtml(el, html) {
  if (el._html === html) return;
  el._html = html; el.innerHTML = html;
}
function paintFirmwareLiveUi() {
  const st = tools.fwState;
  const img = document.getElementById('fw-screen-img');
  const screenBox = document.getElementById('fw-screen-box');
  if (screenBox) screenBox.hidden = !st?.screenPng;
  if (img && st?.screenPng) {
    if (img.src !== st.screenPng) img.src = st.screenPng;
    img.style.filter = tools.fwCrash ? 'grayscale(1) brightness(0.35)' : `brightness(${Math.max(0.18, fwLive.backlightPct / 100)})`;
  }
  const gpioEl = document.getElementById('fw-gpio');
  if (gpioEl && st?.gpio) {
    const g = st.gpio;
    const ledHex = Array.isArray(g.led) ? `rgb(${g.led[0]},${g.led[1]},${g.led[2]})` : '#444';
    setHtml(gpioEl, `
      <span class="fw-pin ${g.btn_a === 0 ? 'on' : ''}">BTN_A:${g.btn_a === 0 ? 'LOW' : 'HI'}</span>
      <span class="fw-pin ${g.btn_b === 0 ? 'on' : ''}">BTN_B:${g.btn_b === 0 ? 'LOW' : 'HI'}</span>
      <span class="fw-pin ${g.btn_action === 0 ? 'on' : ''}">ACT:${g.btn_action === 0 ? 'LOW' : 'HI'}</span>
      <span class="fw-pin">BL:${Math.round(g.backlightPct ?? 0)}%</span>
      <span class="fw-pin">PWM:${Math.round(g.motorPwmPct ?? 0)}%</span>
      <span class="fw-pin ${g.wifiTx ? 'on' : ''}">WiFi:${g.wifiTx ? 'TX' : 'IDLE'}</span>
      <span class="fw-pin"><i style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${ledHex};margin-right:4px"></i>LED</span>`);
  }
  const elecEl = document.getElementById('fw-elec');
  if (elecEl) setHtml(elecEl, fwElectricalHtml(tools.fwElec));
  const serEl = document.getElementById('fw-serial');
  const said = (tools.fwSerial.length ? tools.fwSerial : st?.serial || []).join('\n');
  if (serEl && said && serEl.textContent !== said) {
    const atEnd = serEl.scrollHeight - serEl.scrollTop - serEl.clientHeight < 24;
    serEl.textContent = said;
    if (atEnd) serEl.scrollTop = serEl.scrollHeight;
  }
  const pill = document.getElementById('fw-state');
  if (pill) {
    const ok = Boolean(DATA.firmware?.available);
    pill.className = `state-pill ${!ok ? '' : tools.fwCrash || fwLive.brownout ? 'bad' : tools.fwCompiled && !tools.fwFailed ? 'good' : 'half'}`;
    pill.textContent = fwStateText();
  }
}

// Everything for the chip waits here and runs one after another, in the order it arrived. Nothing is left out,
// because a press whose release got lost would hold the button down for good.
const fwQueue = [];
function queueFirmware(run, more = {}) {
  const job = { run, ...more };
  job.done = new Promise(resolve => { job.resolve = resolve; });
  fwQueue.push(job);
  drainFirmware();
  return job.done;
}
async function drainFirmware() {
  if (tools.fwBusy) return;
  tools.fwBusy = true;
  while (fwQueue.length) {
    const job = fwQueue.shift();
    let res = null;
    try { res = await job.run(); } catch (err) { console.error(err); }
    job.resolve(res);
  }
  tools.fwBusy = false;
  startFirmwareTicks();
}

const FW_BUTTONS = ['btn_a', 'btn_b', 'btn_action']; // the ones that the simulated chip is wired to
const FW_CRASH = /^The firmware (crashed|did not answer|sent an unreadable)/;
function stepFirmwareLive(opts = {}) {
  if (!DATA.liveServer) return Promise.resolve(null);
  // The inputs of this very moment. By the time it is their turn, the finger may be somewhere else.
  const input = {
    buttons: Object.fromEntries(FW_BUTTONS.map(id => [id, ({ ...fwLive.pressedBtns, ...opts.buttons })[id] ? 1 : 0])),
    touch: opts.touch || { x: fwLive.touchX, y: fwLive.touchY, down: fwLive.touchDown ? 1 : 0 },
  };
  const move = Boolean(opts.touch?.down) && opts.checkElectrical === false, last = fwQueue.at(-1);
  // A finger moves faster than the chip answers. Of the places it only passed, the newest one that still waits is enough.
  if (move && last?.move) { last.input.touch = input.touch; return last.done; }
  return queueFirmware(() => stepNow(input, opts), { input, move });
}
async function stepNow(input, opts) {
  if (!tools.fwCompiled) {
    if (!fwExpected()) return null;
    const fl = await flashNow();
    if (!fl?.ok) return null;
  }
  const m = tools.fwElec?.metrics || {};
  fwSteppedAt = performance.now();
  const res = await callTool('/firmware/step', {
    ...input,
    encoderDelta: opts.encoderDelta || 0,
    dtMs: opts.dtMs || 60,
    reset: Boolean(opts.reset),
    checkElectrical: opts.checkElectrical !== false,
    ledROhm: tools.fwLedR,
    v3v3: Number(m.v3v3MinV || 3.28),
    totalMa: Number(m.totalCurrentMa || 95.0),
    brownout: Boolean(opts.brownout),
  });
  if (res.ok) {
    if (tools.say?.firmware) tools.say = null;
    tools.fwCrash = null; tools.fwLost = false;
    applyFirmwareResult(res, Boolean(opts.idle));
    paintSay();
  } else firmwareStepFailed(res);
  return res;
}
function firmwareStepFailed(res) {
  const why = String(res.error || 'The firmware did not answer');
  if (res.diagnostics && res.compiled !== true) return firmwareNotCompiled(res, tools.fwRunLang || tools.fwLang);
  if (FW_CRASH.test(why)) return firmwareCrashed(why);
  tools.fwLost = true; // no more ticks until an input gets through again
  tools.say = { bad: true, firmware: true, text: T('ファームウェアの実行に失敗しました', 'Firmware step failed'), list: [why] };
  paintFirmwareLiveUi();
  paintSay();
}
// The program was compiled and runs instead of the one before, so it is wrong to speak of a compile error here.
function firmwareCrashed(why) {
  tools.fwCrash = why;
  // The chip is off. What still waits was meant for the program that just ended, and a new start has no key held down.
  const inputs = fwQueue.filter(job => job.input);
  fwQueue.splice(0, fwQueue.length, ...fwQueue.filter(job => !job.input));
  for (const job of inputs) job.resolve(null);
  stopFirmwareTicks();
  const lines = why.split('\n').filter(l => l.trim());
  tools.say = {
    bad: true, firmware: true, text: runtimeErrorTitle(),
    list: [...lines.slice(0, 6), T('コンパイルはできましたが、実行中に止まりました。ソースを直して書き込み直してください。何か操作すると再起動します。', 'It compiled, but stopped while running. Fix the source and flash it again. Any input restarts it.')],
    full: lines.length > 1 ? why : null,
  };
  paintFirmwareLiveUi();
  paintSay();
}
function firmwareNotCompiled(res, lang) {
  const ccName = lang === 'rust' ? 'rustc' : 'clang', all = String(res.diagnostics).trim();
  tools.fwFailed = lang;
  const lines = all.split('\n').filter(l => l.trim());
  const runs = LANG_NAME[tools.fwRunLang], still = tools.fwCompiled && runs && !tools.fwCrash ? T(` 前の ${runs} プログラムは動き続けています。`, ` The previous ${runs} build keeps running.`) : '';
  const what = /^No .*compiler/.test(res.error || '') ? `${res.error}.` : T(`${ccName} のコンパイルエラー。`, `${ccName} compile error.`);
  tools.say = { bad: true, text: `${what}${still}`, list: lines.slice(0, 6), full: lines.length > 1 ? all : null };
  paintFirmwareLiveUi();
  paintSay();
}

// Without inputs the chip would stand still. While somebody looks at it, time goes on: progress bars, timers, blinking.
const FW_TICK_MS = 250; // smooth enough for a blinking LED (100 to 500 is fine), light for the server
const FW_TICK_MAX_MS = 500; // the most that one tick catches up after a pause of the page
let fwTicker = 0, fwSteppedAt = 0;
const fwTicking = () => Boolean(DATA.liveServer) && activeTab === 'firmware' && !document.hidden
  && tools.fwCompiled && Boolean(tools.fwState) && !tools.fwCrash && !tools.fwLost;
function stopFirmwareTicks() { clearTimeout(fwTicker); fwTicker = 0; }
function startFirmwareTicks() {
  if (fwTicker || !fwTicking()) return;
  const mine = fwTicker = setTimeout(async () => {
    // An input that is on its way moves the chip by itself.
    if (fwTicking() && !tools.job && !tools.fwBusy && !fwQueue.length) {
      const dtMs = Math.max(1, Math.min(FW_TICK_MAX_MS, Math.round(performance.now() - fwSteppedAt)));
      await stepFirmwareLive({ idle: true, dtMs, checkElectrical: false });
    }
    if (fwTicker !== mine) return;
    fwTicker = 0;
    startFirmwareTicks();
  }, FW_TICK_MS);
}
if (DATA.liveServer) {
  document.addEventListener('visibilitychange', () => document.hidden ? stopFirmwareTicks() : startFirmwareTicks());
  window.addEventListener('pagehide', stopFirmwareTicks);
  window.addEventListener('pageshow', startFirmwareTicks);
}

function fwCodeFor(lang) {
  const info = DATA.firmware || {};
  if (typeof tools.fwDrafts[lang] === 'string') return tools.fwDrafts[lang];
  if (lang === info.language && typeof tools.fwDraft === 'string') return tools.fwDraft;
  return info.codes?.[lang] ?? info.starters?.[lang] ?? (lang === 'c' ? (info.code || '') : '');
}

// Where the inputs of the running program are. A header for a display is not one, see `screenPart`.
function whereToTouch() {
  const at3d = [screenPart && T('タッチ画面', 'touchscreen'), DATA.parts.some(p => FW_BUTTONS.includes(p.id)) && T('ボタン', 'buttons')].filter(Boolean);
  return at3d.length ? T(`3D の${at3d.join('や')}か、このパネルで操作できます。`, `Click the 3D ${at3d.join(' or ')}, or use this panel.`) : T('このパネルの画面とボタンで操作できます。', 'Use the screen and buttons in this panel.');
}
const flashFirmwareLive = () => queueFirmware(flashNow, { flash: true });
async function flashNow() {
  const lang = tools.fwLang === 'rust' ? 'rust' : 'c';
  const ccName = lang === 'rust' ? 'rustc' : 'clang';
  const code = fwCodeFor(lang);
  const res = await runTool(T(`コンパイルして書き込み中（${ccName}）`, `Compiling & flashing (${ccName})`), '/firmware/flash', { code, language: lang, ledROhm: tools.fwLedR });
  // Also a program that crashes right away replaced the one before.
  if (res?.ok || res?.compiled === true) {
    if (res.language === 'rust' || res.language === 'c') tools.fwLang = res.language;
    tools.fwCompiled = true; tools.fwRunLang = tools.fwLang; tools.fwFailed = null;
    tools.fwCrash = null; tools.fwLost = false; tools.fwSerial = [];
    if (res.ok) applyFirmwareResult(res); else firmwareCrashed(String(res.error || res.diagnostics || 'The firmware crashed'));
    // The controls of a chip that just started for the first time are not on the page yet.
    if (activeTab === 'firmware' && !document.getElementById('fw-screen-box')) renderDrawer();
    if (!res.ok) return res;
    const ms = typeof res.compileMs === 'number' ? T(`（${res.compileMs} ms）`, ` in ${res.compileMs} ms`) : '';
    succeed(T(`${ccName} でコンパイル${ms}し、書き込みました。${whereToTouch()}`, `Compiled with ${ccName}${ms} & flashed. ${whereToTouch()}`));
  } else if (res?.diagnostics) firmwareNotCompiled(res, lang);
  return res;
}

// The release is caught at the window: the button may be disabled or replaced by the time the finger lifts.
function pressFirmwareButton(e, btn, panel) {
  const id = btn.dataset.fwbtn;
  if (e.button || fwLive.pressedBtns[id]) return;
  try { panel.setPointerCapture(e.pointerId); } catch { /* The pointer is gone already. */ }
  const release = ev => {
    if (ev.type !== 'blur' && ev.pointerId !== e.pointerId) return;
    for (const type of ['pointerup', 'pointercancel', 'blur']) window.removeEventListener(type, release, true);
    fwLive.pressedBtns[id] = 0; btn.classList.remove('strong');
    stepFirmwareLive({ checkElectrical: true });
  };
  for (const type of ['pointerup', 'pointercancel', 'blur']) window.addEventListener(type, release, true);
  fwLive.pressedBtns[id] = 1; btn.classList.add('strong');
  playClick();
  stepFirmwareLive({ checkElectrical: true });
}

function renderFirmwarePanel(el) {
  const info = DATA.firmware || {};
  const lang = tools.fwLang === 'rust' ? 'rust' : 'c';
  const ccName = lang === 'rust' ? 'rustc' : 'clang';
  const hasC = Boolean(info.languages?.c ?? info.available);
  const hasRs = Boolean(info.languages?.rust);
  const codeVal = fwCodeFor(lang);
  const intro = `
      <section class="tool-sec">
        <h3>${T('ファームウェア HIL', 'Firmware HIL')} <span class="state-pill" id="fw-state"></span></h3>
        <div class="caption" style="margin:0 0 8px">${T('このモデルに電子部品は見つかりません。デモは、仮想の画面とボタンを持つ小さなプログラムを動かします。このプロジェクトにファームウェアのファイルが追加されます。', 'No electronics detected in this model. The demo runs a small program with its own simulated screen and buttons. It adds firmware files to this project.')}</div>
        <button class="action-btn strong" id="fw-start" data-live style="margin:0">${T('HIL デモを試す', 'Try starter HIL demo')}</button>
      </section>`;
  const controls = `
      <section class="tool-sec">
        <h3>${T('ファームウェア HIL', 'Firmware HIL')} <span class="state-pill" id="fw-state"></span></h3>
        ${virtualChipNote()}
        <div class="fw-screen-wrap" id="fw-screen-box" hidden style="touch-action:none" title="${T('画面をクリックまたはドラッグ', 'Click or drag touchscreen')}${screenPart ? T('（3D の画面にも映ります）', ' (mirrored live onto 3D gadget)') : ''}">
          <img id="fw-screen-img" alt="240x160 gadget TFT framebuffer" draggable="false" />
          <div class="fw-screen-hint">${T('タッチ画面', 'Touchscreen')} 240×160${screenPart ? T(' · 3D の画面も直接押せます', ' · Click directly on 3D screen too') : ''}</div>
        </div>
        <div class="tool-row" style="margin-top:8px">
          <button class="action-btn" data-fwbtn="btn_a" data-live>BTN A</button>
          <button class="action-btn" data-fwbtn="btn_b" data-live>BTN B</button>
          <button class="action-btn" data-fwbtn="btn_action" data-live>ACT</button>
        </div>
        <div class="tool-row" style="margin-top:6px">
          <button class="action-btn" id="fw-enc-l" data-live>${T('ダイヤル ↺', 'Dial ↺')}</button>
          <button class="action-btn" id="fw-enc-r" data-live>${T('ダイヤル ↻', 'Dial ↻')}</button>
          <button class="action-btn" id="fw-reset" data-live>${T('MCU をリセット', 'Reset MCU')}</button>
        </div>
        <div class="fw-gpio-row" id="fw-gpio"></div>
      </section>
      <section class="tool-sec">
        <h3>${T('電気のリアルタイム検査（ngspice）', 'Live Electrical Check (ngspice)')}</h3>
        <label class="tool-label" style="margin-bottom:6px">${T('LED の抵抗 Ω', 'LED Resistor, Ω')}<input class="field num" id="fw-ledr" type="number" min="10" max="10000" step="10" value="${tools.fwLedR}" data-live></label>
        <div id="fw-elec">${fwElectricalHtml(tools.fwElec)}</div>
      </section>`;
  const source = `
      <section class="tool-sec">
        <h3>${T('ファームウェアのソース', 'Firmware Source')}</h3>
        <div class="tool-stack">
          <div class="seg fill" role="tablist" aria-label="${T('ファームウェアの言語', 'Firmware language')}">
            <button data-fwlang="c" class="${lang === 'c' ? 'on' : ''}" ${hasC ? '' : 'disabled'}>C / Arduino</button>
            <button data-fwlang="rust" class="${lang === 'rust' ? 'on' : ''}" ${hasRs ? '' : 'disabled'}>Rust (.rs)</button>
          </div>
          <textarea class="code-box" id="fw-code" spellcheck="false" style="height:150px" ${DATA.liveServer ? '' : 'readonly'}></textarea>
          <button class="action-btn strong" id="fw-flash" data-live>${T('コンパイルして書き込み', 'Compile &amp; Flash')} (${ccName})</button>
        </div>
      </section>
`;
  const serial = `
      <section class="tool-sec">
        <h3>${T('シリアルモニター', 'Serial Monitor')}</h3>
        <pre class="fw-serial" id="fw-serial">${tools.fwCompiled ? T('プログラムを待っています…', 'Waiting for the program…') : T('まだ書き込んでいません。', 'Not flashed yet.')}</pre>
      </section>`;
  const seen = Boolean(tools.fwState?.screenPng || tools.fwState?.serial?.length);
  el.innerHTML = `
    <div class="drawer-scroll">
      ${IS_STUDIO ? (fwExpected() ? controls + source + serial : intro + source)
        : seen ? controls + serial + offlineNote() + source
        : source + offlineNote() + controls}
    </div>${SAY_BOX}`;

  const codeBox = document.getElementById('fw-code');
  if (codeBox) {
    codeBox.value = codeVal;
    codeBox.addEventListener('input', () => {
      tools.fwDrafts[tools.fwLang] = codeBox.value;
      tools.fwDraft = codeBox.value;
    });
  }
  el.querySelectorAll('[data-fwlang]').forEach(btn => btn.addEventListener('click', () => {
    const next = btn.dataset.fwlang === 'rust' ? 'rust' : 'c';
    if (next === tools.fwLang) return;
    if (codeBox) tools.fwDrafts[tools.fwLang] = codeBox.value;
    tools.fwLang = next;
    renderFirmwarePanel(el);
  }));
  document.getElementById('fw-ledr')?.addEventListener('change', e => {
    tools.fwLedR = Math.max(10, Number(e.target.value) || 330);
    stepFirmwareLive({ checkElectrical: true });
  });
  onClick('fw-flash', flashFirmwareLive);
  onClick('fw-start', flashFirmwareLive);
  onClick('fw-reset', () => stepFirmwareLive({ reset: true, checkElectrical: true }));
  onClick('fw-enc-l', () => stepFirmwareLive({ encoderDelta: -1, checkElectrical: false }));
  onClick('fw-enc-r', () => stepFirmwareLive({ encoderDelta: 1, checkElectrical: false }));

  el.querySelectorAll('[data-fwbtn]').forEach(btn => btn.addEventListener('pointerdown', e => pressFirmwareButton(e, btn, el)));

  const screenBox = document.getElementById('fw-screen-box');
  if (screenBox) {
    let dragging = false;
    const sendPt = (e, down, checkElec) => {
      const r = screenBox.getBoundingClientRect();
      const x = Math.max(0, Math.min(239, Math.round(((e.clientX - r.left) / Math.max(r.width, 1)) * 239)));
      const y = Math.max(0, Math.min(159, Math.round(((e.clientY - r.top) / Math.max(r.height, 1)) * 159)));
      fwLive.touchX = x; fwLive.touchY = y; fwLive.touchDown = down;
      stepFirmwareLive({ touch: { x, y, down: down ? 1 : 0 }, checkElectrical: checkElec });
    };
    screenBox.addEventListener('pointerdown', e => { if (e.button) return; dragging = true; screenBox.setPointerCapture(e.pointerId); sendPt(e, true, true); });
    screenBox.addEventListener('pointermove', e => { if (dragging) sendPt(e, true, false); });
    const up = e => { if (!dragging) return; dragging = false; sendPt(e, false, true); };
    screenBox.addEventListener('pointerup', up);
    screenBox.addEventListener('pointercancel', up);
  }

  paintFirmwareLiveUi();
  paintTools();
  // Flashing writes inputs/firmware.c, so looking at this tab must not do it to a model without electronics.
  if (DATA.liveServer && !tools.fwState && !tools.fwFailed && !tools.fwCrash && !tools.job && !fwQueue.some(j => j.flash) && info.available && fwExpected()) {
    flashFirmwareLive();
  }
  tools.fwLost = false; // whoever opens the tab again wants another try
  startFirmwareTicks();
}
