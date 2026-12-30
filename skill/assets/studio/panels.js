// PCB and Sculta panels ------------------------------------------------------------------------
// t3_preview.py puts this file into the script of its page, so it shares DATA, esc, showToast and the tabs.

const MAX_BOARD_MB = 25; // as in studio_tools.py
const BRIDGE_POLL_MS = 5000;
const FORMATS = ['usdz', 'obj', 'stl', '3mf', 'step', 'dxf', 'ply', 'vox'];
const STATES = { connected: ['good', 'Connected'], bridge_only: ['half', 'Bridge Ready'], offline: ['', 'Offline'] };
const HEIGHT_FROM = { user: 'set by you', step: 'from STEP', package: 'typical', default: 'assumed' };
const STUDIO_ONLY = 'Read-only preview. Launch Studio (t3build studio) for interactive tools.';
const SAMPLE = `units("mm")
_base = box(60, 40, 4, z0=0)
  | cut(cyl(2.2, 12), at=[(24, 14, 2), (24, -14, 2)])
_stand = box(4, 30, 22, z0=3.5, at=(-10, 0, 0))
  | cut(cyl(6, 12, axis="x"), at=[(-10, 0, 15)])
bracket = union([_base, _stand])
  | mat("clay", color=(0.85, 0.47, 0.34), roughness=0.6)
`;
const script = () => tools.draft ?? (DATA.sculta?.code || '');
// An exported page has no server: its panels show results first, and the controls that cannot work come last.
const IS_STUDIO = Boolean(DATA.liveServer);
// Template id, its name here, and the name that its generator gives the board.
const PCB_TEMPLATES = [
  ['smart_pocket_gadget', 'Gadget Button & Status Carrier (48×68 mm)', 't3_smart_pocket_gadget'],
  ['pwm_motor_controller', '5V Pin-Header PWM Motor & LED Controller (46×32 mm)', 't3_pwm_motor_controller'],
  ['sensor_breakout', 'I2C Pull-Up & Status Breakout (34×24 mm)', 't3_i2c_sensor_node'],
];
const boardTemplate = PCB_TEMPLATES.find(t => t[2] === DATA.pcbSpec?.source?.board);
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
  pcbTpl: boardTemplate?.[0] || 'pwm_motor_controller', pcbGen: null, pcbSvgMode: 'layout', pcbSim: true,
  cirMode: lastCirMode || 'motor', cirPreset: (lastCirMode === 'motor' && lastCircuit.preset) || 'n20_6v',
  cirV: simmed('motor', 'supplyV', 6.0), cirDuty: simmed('motor', 'pwmDuty', 75), cirLoad: simmed('motor', 'loadTorqueMnm', 18),
  cirLimit: simmed('motor', 'currentLimitMa', 1500), cirDiode: simmed('motor', 'flybackDiode', true),
  cirBusV: simmed('pcb', 'supplyV', 5.0), cirBusDuty: simmed('pcb', 'loadDuty', 65),
  cirNet: lastCircuit?.netlist ?? null,
  // Per mode: the last result, and the inputs it was made with.
  cirRes: lastCirMode ? { [lastCirMode]: lastCircuit } : {}, cirRan: {},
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
  } catch { return { ok: false, error: 'Cannot connect to Studio server' }; }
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
    const where = answer.stage === 'build' ? 'Build failed: ' : '';
    tools.say = { bad: true, text: where + (answer.error || 'Could not complete action'), list: [answer.hint, ...Object.values(answer.failed || {})].filter(Boolean) };
  }
  paintTools();
  return answer;
}
function succeed(text, list = []) {
  tools.say = { text, list };
  paintTools();
}
function askReplace(text, yes, no = () => { tools.say = null; paintSay(); }) {
  tools.say = { text, list: ['Your current design.py will be backed up to design.py.bak-<timestamp>'], yes, no };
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
    + (say.yes ? '<div class="tool-row"><button class="action-btn strong" id="say-yes">Replace design.py</button><button class="action-btn" id="say-no">Cancel</button></div>' : '')
    + (say.full ? `<div class="tool-row"><button class="action-btn" id="say-more" aria-expanded="${!more}">${more ? 'Show full error' : 'Show less'}</button><button class="action-btn" id="say-copy">Copy</button></div>` : '');
  document.getElementById('say-more')?.addEventListener('click', () => { say.open = !say.open; paintSay(); });
  document.getElementById('say-copy')?.addEventListener('click', async () => showToast(await copyText(say.full) ? 'Error copied' : 'Could not copy. Select the text instead'));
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
  return `<a class="dl-pill sec ${f.stale ? 'old' : ''}" href="${esc(f.url)}" download="${esc(baseName(f))}"${f.stale ? ' title="Generated from a previous version"' : ''}>${esc(baseName(f))}</a>`;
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
  if (!document.hidden && !tools.job) {
    const answer = await callTool('/easyeda/status');
    if (activeTab !== 'pcb') return;
    if (answer.ok) {
      tools.outline = (answer.outputs || []).filter(f => f.name.startsWith('easyeda/'));
      if (answer.pcbGen) tools.pcbGen = answer.pcbGen;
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
  const [cls, label] = b ? STATES[b.state] || STATES.offline : ['', DATA.liveServer ? 'Checking…' : 'Offline'];
  state.className = `state-pill ${cls}`; state.textContent = label;
  document.getElementById('ee-hint').textContent = !b ? ''
    : b.state === 'connected' ? 'Open a PCB in EasyEDA Pro and click Pull'
    : b.state === 'bridge_only' ? 'Open EasyEDA Pro and enable the Run API Gateway extension'
    : 'Click Start Bridge to connect, or import a PCB file below';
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
    askReplace('Board imported. Your existing design.py is a custom design, so the enclosure was not written yet. Replace it with the generated enclosure?', () => buildCase(true), () => reopen(null));
    return;
  }
  if (answer.ok) return reopen({ text: answer.built ? `${text} Built ${answer.built}.` : text, list: warnings });
  // The board counts although the case could not be built from it.
  if (answer.stage === 'build') reopen({ ...tools.say, list: warnings });
}
async function buildCase(force = false) {
  const answer = await runTool('Generating enclosure', '/easyeda/enclosure', { lid: tools.lid, force, build: true });
  if (answer?.needsForce) return askReplace('Your existing design.py is a custom design. Replace it with the generated enclosure?', () => buildCase(true));
  if (answer?.ok) reopen({ text: `Enclosure built (${answer.lid} lid) · ${answer.built}`, list: answer.warnings });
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
    tools.say = { bad: true, text: `${file.name} exceeds the ${MAX_BOARD_MB} MB limit` };
    return paintTools();
  }
  let content;
  try { content = await readBase64(file); }
  catch { tools.say = { bad: true, text: `Could not read ${file.name}` }; return paintTools(); }
  const thickness = parseFloat(document.getElementById('pcb-thickness').value);
  boardArrived(await runTool('Importing PCB', '/easyeda/import', {
    filename: file.name, content_b64: content, enclosure: tools.enclosure, build: buildsToo(),
    board: document.getElementById('pcb-board').value.trim() || null, thickness: Number.isFinite(thickness) ? thickness : null,
  }), `Imported ${file.name}.`);
}
async function exportOutline() {
  const answer = await runTool('Exporting board outline', '/easyeda/export-outline', {});
  if (!answer?.ok) return null;
  tools.outline = mergeFiles(tools.outline, answer.links);
  paintLinks('pcb-links', tools.outline);
  succeed(`Exported ${answer.size.map(x => x.toFixed(1)).join(' × ')} mm outline. EasyEDA board left untouched.`, answer.warnings);
  return answer.links;
}

function heightRow(c) {
  const guess = c.heightSource === 'default' ? 'guess' : '';
  return `<label class="h-row"><span class="h-name"><b>${esc(c.ref)}</b><span class="${guess}" title="${esc(c.label || c.package)}">${HEIGHT_FROM[c.heightSource]}${c.label || c.package ? ' · ' + esc(c.label || c.package) : ''}</span></span>
    <input class="field num" type="number" min="0.01" max="500" step="any" value="${c.height}" data-ref="${esc(c.ref)}" data-live aria-label="${esc(c.ref)} height in mm"></label>`;
}
function boardHtml(s) {
  if (!s) return '<div class="caption" style="margin:0">No board loaded yet. Pull from EasyEDA or import a file above.</div>';
  if (s.error) return `<div class="caption" style="margin:0;color:var(--c-red)">${esc(s.error)}</div>`;
  const plugs = s.connectors.map(c => `${esc(c.ref)} ${esc(c.kind.replace('_', '-'))} ${esc(c.side)}`).join('<br>') || 'none';
  return `
    <div class="kv"><span>Board</span><b>${esc(s.source.board || s.source.file || s.source.kind)}</b></div>
    <div class="kv"><span>Size</span><b>${s.size.map(x => x.toFixed(1)).join(' × ')} mm</b></div>
    <div class="kv"><span>Thickness</span><b>${s.thickness} mm${s.thicknessSource === 'default' ? ' (assumed)' : ''}</b></div>
    <div class="kv"><span>Mounting holes</span><b>${s.holes}</b></div>
    <div class="kv"><span>Components</span><b>${s.componentCount}</b></div>
    <div class="kv" style="align-items:flex-start"><span>Connectors</span><b>${plugs}</b></div>
    ${s.warnings.length ? `<details class="tool-more" style="margin-top:8px"><summary>${s.warnings.length} warnings</summary><ul>${s.warnings.map(w => `<li>${esc(w)}</li>`).join('')}</ul></details>` : ''}`;
}

function paintPcbGen() {
  const mfg = tools.pcbGen || DATA.pcbSpec?.mfg || null;
  const st = document.getElementById('pcb-gen-state');
  if (st) {
    const ok = mfg ? Boolean(mfg.available) : DATA.liveServer;
    const ready = mfg?.packReady !== undefined ? Boolean(mfg.packReady) : Boolean(mfg?.generated);
    const pillCls = !DATA.liveServer ? '' : (mfg?.generated ? (ready ? 'good' : 'half') : (ok ? 'good' : ''));
    st.className = `state-pill ${pillCls}`;
    st.textContent = !DATA.liveServer ? 'Studio Only' : (mfg?.generated ? (ready ? 'Pack Ready' : 'Review DRC/BOM') : (ok ? 'Ready' : 'Not Installed'));
  }
  const box = document.getElementById('pcb-mfg-out');
  if (!box) return;
  if (!mfg?.generated || !mfg.files) { box.hidden = true; return; }
  box.hidden = false;
  const f = mfg.files;
  const svg = tools.pcbSvgMode === 'schematic' ? (f.schematicSvg || f.pcbSvg) : (f.pcbSvg || f.schematicSvg);
  const preview = document.getElementById('pcb-svg-shot');
  const images = DATA.boardImages || {}, stored = images[tools.pcbSvgMode] || images.layout || images.schematic;
  const url = IS_STUDIO ? svg && `${svg.url}?t=${tools.shotAt || 1}` : stored && `data:image/svg+xml;base64,${stored}`;
  if (preview && url) {
    const img = document.createElement('img');
    img.alt = svg?.label || 'PCB preview'; img.src = url; img.style.cssText = 'background:#0f1210;padding:4px';
    if (IS_STUDIO) preview.href = url;
    preview.replaceChildren(img);
    preview.hidden = false;
  } else if (preview) {
    preview.hidden = true;
  }
  const pills = [];
  if (f.jlcpcbOrderPack) pills.push(`<a class="dl-pill" href="${esc(f.jlcpcbOrderPack.url)}" download="jlcpcb_order_pack.zip">JLCPCB Order Pack (ZIP)</a>`);
  if (f.gerbersZip) pills.push(`<a class="dl-pill sec" href="${esc(f.gerbersZip.url)}" download="gerbers.zip">Gerbers</a>`);
  if (f.bomCsv) pills.push(`<a class="dl-pill sec" href="${esc(f.bomCsv.url)}" download="bom_jlcpcb.csv">BOM CSV</a>`);
  if (f.cplCsv) pills.push(`<a class="dl-pill sec" href="${esc(f.cplCsv.url)}" download="cpl_jlcpcb.csv">CPL CSV</a>`);
  if (f.kicadPcb) pills.push(`<a class="dl-pill sec" href="${esc(f.kicadPcb.url)}" download="${esc(baseName(f.kicadPcb))}">KiCad PCB</a>`);
  const linksEl = document.getElementById('pcb-mfg-links');
  // Without a server there is nothing behind the links.
  if (linksEl) linksEl.innerHTML = IS_STUDIO ? pills.join('') : '';
}

async function generatePcbPack(force = false) {
  const answer = await runTool('Autorouting PCB & JLCPCB pack', '/pcb/generate', {
    template: tools.pcbTpl,
    enclosure: tools.enclosure,
    simulate: tools.pcbSim,
    force,
    build: tools.enclosure,
  });
  if (!answer) return;
  if (answer.mfg) tools.pcbGen = answer.mfg;
  tools.shotAt = Date.now();
  if (answer.needsForce) {
    paintPcbGen();
    askReplace(
      `Generated ${answer.board} (${answer.components} parts, ${answer.routedTraces} traces) + JLCPCB Pack. Your existing design.py is custom — replace it with the auto-fitted enclosure?`,
      () => generatePcbPack(true),
      () => { tools.say = null; paintSay(); }
    );
    return;
  }
  if (answer.ok) {
    const msg = `Generated ${answer.board} (${answer.components} parts, ${answer.routedTraces} routed traces) · JLCPCB Gerbers + BOM + CPL + KiCad ready.`;
    if (answer.built) return reopen({ text: `${msg} Built ${answer.built}.` });
    paintPcbGen();
    succeed(msg);
  }
}

function renderPcbPanel(el) {
  const s = hasBoard() ? DATA.pcbSpec : null;
  const lid = (id, label) => `<button data-lid="${id}" data-live id="lid-${id}" class="${tools.lid === id ? 'on' : ''}" aria-pressed="${tools.lid === id}">${label}</button>`;
  const svgBtn = (id, label) => `<button data-psvg="${id}" class="${tools.pcbSvgMode === id ? 'on' : ''}">${label}</button>`;
  const mfgOut = `
        <div id="pcb-mfg-out" hidden style="margin-top:8px">
          <div class="tool-label" style="margin-bottom:4px"><span>Preview</span><span class="seg">${svgBtn('layout', 'Copper PCB')}${svgBtn('schematic', 'Schematic')}</span></div>
          <a class="shot" id="pcb-svg-shot" target="_blank" hidden></a>
          <div class="tool-links" id="pcb-mfg-links"></div>
          ${s && !s.used ? '<div class="caption">This carrier is a separate board. The model on screen does not read it, so its fit is not checked.</div>' : ''}
        </div>`;
  const summary = `
      <section class="tool-sec">
        <h3>Board Summary</h3>
        ${boardHtml(DATA.pcbSpec)}
        ${IS_STUDIO ? '' : mfgOut}
      </section>`;
  el.innerHTML = `
    <div class="drawer-scroll">
      ${IS_STUDIO ? '' : summary + offlineNote()}
      <section class="tool-sec">
        <h3>Code → PCB (JLCPCB) <span class="state-pill" id="pcb-gen-state"></span></h3>
        <div class="tool-stack">
          <select class="field" id="pcb-tpl" data-live aria-label="PCB template">
            ${PCB_TEMPLATES.map(([id, name]) => `<option value="${id}"${tools.pcbTpl === id ? ' selected' : ''}>${esc(name)}</option>`).join('')}
          </select>
          <div class="tool-row" style="gap:10px">
            <label class="tool-check"><input type="checkbox" id="pcb-gen-enc" data-live ${tools.enclosure ? 'checked' : ''}> Auto-Enclosure</label>
            <label class="tool-check"><input type="checkbox" id="pcb-gen-sim" data-live ${tools.pcbSim ? 'checked' : ''}> Run SPICE</label>
          </div>
          <button class="action-btn strong" id="pcb-gen-btn" data-live>Generate PCB &amp; JLCPCB Pack</button>
        </div>
        ${IS_STUDIO ? mfgOut : ''}
      </section>
      <section class="tool-sec">
        <h3>EasyEDA Pro <span class="state-pill" id="ee-state"></span></h3>
        <div class="tool-stack">
          <select class="field" id="ee-window" aria-label="EasyEDA window" hidden></select>
          <div class="tool-row">
            <button class="action-btn" id="ee-start" data-live>Start Bridge</button>
            <button class="action-btn" id="ee-pull" data-live>Pull from EasyEDA</button>
          </div>
        </div>
        <div class="caption" id="ee-hint"></div>
      </section>
      <section class="tool-sec">
        <h3>Import PCB File</h3>
        <div class="tool-stack">
          <input class="tool-file" type="file" id="pcb-file" data-live aria-label="PCB file" accept=".epro,.epro2,.json,.kicad_pcb,.step,.stp">
          <label class="tool-check"><input type="checkbox" id="pcb-enclosure" data-live ${tools.enclosure ? 'checked' : ''}> Auto-generate Enclosure</label>
          <details class="tool-more"><summary>Options</summary><div class="tool-stack">
            <label class="tool-label">Board name<input class="field" id="pcb-board" data-live placeholder="several boards"></label>
            <label class="tool-label">Thickness, mm<input class="field num" id="pcb-thickness" type="number" min="0.1" max="10" step="any" data-live placeholder="file"></label>
          </div></details>
          <button class="action-btn strong" id="pcb-import" data-live>Import &amp; Build</button>
        </div>
      </section>
      ${IS_STUDIO ? summary : ''}
      ${s?.components.length ? `<section class="tool-sec">
        <h3>Component Height <span class="pmat">mm</span></h3>
        <div id="pcb-heights">${s.components.map(heightRow).join('')}</div>
        ${s.componentCount > s.components.length ? `<div class="caption">Showing tall parts, connectors &amp; assumed heights (${s.componentCount} total)</div>` : ''}
        <button class="action-btn" id="pcb-save" data-live style="margin-top:8px">Save &amp; Rebuild</button>
      </section>` : ''}
      <section class="tool-sec">
        <h3>Enclosure</h3>
        <div class="tool-stack">
          <div class="tool-label">Lid<span class="seg" role="group" aria-label="Lid">${lid('auto', 'Auto')}${lid('screw', 'Screw')}${lid('snap', 'Snap')}</span></div>
          <button class="action-btn strong" id="pcb-enclose" data-live>Generate &amp; Build Enclosure</button>
        </div>
      </section>
      <section class="tool-sec">
        <h3>MCAD → EasyEDA</h3>
        <button class="action-btn" id="pcb-outline" data-live style="margin:0">Export Outline (DXF / JSON / JS)</button>
        <div class="tool-links" id="pcb-links"></div>
      </section>
    </div>${SAY_BOX}`;

  // A file input cannot be filled again after the panel was drawn anew.
  tools.file = null;
  document.getElementById('pcb-tpl')?.addEventListener('change', e => { tools.pcbTpl = e.target.value; });
  document.getElementById('pcb-gen-enc')?.addEventListener('change', e => { tools.enclosure = e.target.checked; const cb = document.getElementById('pcb-enclosure'); if (cb) cb.checked = tools.enclosure; });
  document.getElementById('pcb-gen-sim')?.addEventListener('change', e => { tools.pcbSim = e.target.checked; });
  onClick('pcb-gen-btn', () => generatePcbPack(false));
  el.querySelectorAll('[data-psvg]').forEach(b => b.addEventListener('click', () => {
    tools.pcbSvgMode = b.dataset.psvg;
    el.querySelectorAll('[data-psvg]').forEach(q => q.classList.toggle('on', q === b));
    paintPcbGen();
  }));
  document.getElementById('pcb-file').addEventListener('change', e => { tools.file = e.target.files[0] || null; paintTools(); });
  document.getElementById('pcb-enclosure').addEventListener('change', e => { tools.enclosure = e.target.checked; const cb = document.getElementById('pcb-gen-enc'); if (cb) cb.checked = tools.enclosure; });
  onClick('ee-start', async () => {
    const answer = await runTool('Starting bridge', '/easyeda/start-bridge', {});
    if (answer?.ok) { tools.bridge = answer; paintBridge(); succeed(answer.state === 'connected' ? 'Connected to EasyEDA Pro' : 'Bridge started. Waiting for EasyEDA Pro…'); }
  });
  onClick('ee-pull', async () => {
    const pick = document.getElementById('ee-window');
    boardArrived(await runTool('Pulling from EasyEDA', '/easyeda/pull', {
      window: pick.hidden ? null : pick.value, enclosure: tools.enclosure, build: buildsToo(),
    }), 'Pulled board from EasyEDA.');
  });
  onClick('pcb-import', importBoard);
  el.querySelectorAll('#pcb-heights input').forEach(i => i.addEventListener('input', () => {
    i.classList.toggle('changed', i.value !== i.defaultValue);
    paintTools();
  }));
  onClick('pcb-save', async () => {
    const heights = Object.fromEntries(changedInputs().map(i => [i.dataset.ref, Number(i.value)]));
    const answer = await runTool('Saving heights & rebuilding', '/easyeda/update-heights', { heights, rebuild: Boolean(DATA.pcbSpec.used) });
    boardArrived(answer, `Saved heights for ${Object.keys(heights).join(', ')}.`);
  });
  el.querySelectorAll('[data-lid]').forEach(b => b.addEventListener('click', () => {
    tools.lid = b.dataset.lid;
    el.querySelectorAll('[data-lid]').forEach(q => { q.classList.toggle('on', q === b); q.setAttribute('aria-pressed', String(q === b)); });
  }));
  onClick('pcb-enclose', () => buildCase());
  onClick('pcb-outline', exportOutline);
  paintBridge(); paintPcbGen(); paintTools(); pollBridge();
}

// Sculta ------------------------------------------------------------------------------------------
async function loadOutputs() {
  if (!DATA.liveServer) return;
  const answer = await callTool('/sculta/status');
  if (!answer.ok) return;
  tools.outputs = answer.outputs;
  const state = document.getElementById('sc-state');
  if (state) { state.className = `state-pill ${answer.available ? 'good' : ''}`; state.textContent = answer.available ? answer.version || 'Ready' : 'Not installed'; }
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
  img.alt = '4-view render of the latest version'; img.src = url;
  shot.replaceChildren(img);
}
async function draw(kind, body = {}) {
  const quad = kind === 'quad';
  const answer = quad
    ? await runTool('Rendering 4-view studio PNG', '/sculta/render', { size: 1024, view: 'quad' })
    : await runTool('Generating 2D blueprint SVG', '/sculta/draw', body);
  if (!answer?.ok) return null;
  if (quad) tools.shotAt = Date.now();
  tools.outputs = mergeFiles(tools.outputs, [answer]);
  paintOutputs();
  succeed(`Generated ${answer.name} from ${answer.version}`);
  return [answer];
}
async function evalScript(force = false) {
  const scale = parseFloat(document.getElementById('sc-scale').value);
  const answer = await runTool('Evaluating Sculta & building', '/sculta/eval', {
    code: script(), scale: Number.isFinite(scale) ? scale : 1, force, build: true,
  });
  if (answer?.needsForce) return askReplace('Script evaluated. Your existing design.py is a custom design. Replace it with the Sculta model?', () => evalScript(true));
  if (!answer?.ok) return;
  tools.draft = null;
  reopen({ text: `${answer.sizeMm.map(x => Number(x.toFixed(2))).join(' × ')} mm · ${answer.parts.length} part${answer.parts.length > 1 ? 's' : ''} · ${answer.built}`, list: answer.warnings });
}

function renderScultaPanel(el) {
  const can = DATA.sculta || {}, made = DATA.parts.filter(p => p.process !== 'reference');
  el.innerHTML = `
    <div class="drawer-scroll">
      <section class="tool-sec">
        <h3>Sculta-Pipe <span class="state-pill ${can.available ? 'good' : ''}" id="sc-state">${can.available ? 'Ready' : 'Not installed'}</span></h3>
        <div class="tool-stack">
          <textarea class="code-box" id="sc-code" aria-label="Sculta script" spellcheck="false" autocapitalize="off" autocomplete="off" wrap="off" placeholder="${IS_STUDIO ? 'Write a Sculta script here' : 'No Sculta script in this model'}" ${DATA.liveServer ? '' : 'readonly'}></textarea>
          ${IS_STUDIO ? '<button class="action-btn" id="sc-sample" data-live style="margin:0" hidden>Load sample bracket</button>' : ''}
          <div class="tool-row">
            <label class="tool-label" style="flex-shrink:0">Scale<input class="field num" id="sc-scale" type="number" min="0.0001" step="any" value="${Number(can.scale) || 1}" data-live></label>
            <button class="action-btn strong" id="sc-eval" data-live title="⌘ / Ctrl + Enter">Eval &amp; Build</button>
          </div>
        </div>
        <div class="caption">${can.tooLong ? 'Saved script is too large to display here. Eval &amp; Build will replace it with what you write here.' : 'Start with units("mm") when modeling in millimeters.'}</div>
      </section>
      ${offlineNote()}
      <section class="tool-sec">
        <h3>Studio Render &amp; Drawing</h3>
        <div class="tool-stack">
          ${made.length > 1 ? `<label class="tool-label">Part<select class="field" id="sc-part" data-live><option value="">Whole model</option>${made.map(p => `<option value="${esc(p.id)}">${esc(p.label)}</option>`).join('')}</select></label>` : ''}
          <div class="tool-row">
            <button class="action-btn" id="sc-quad" data-live>4-View Quad PNG</button>
            <button class="action-btn" id="sc-draw" data-live>2D Blueprint SVG</button>
          </div>
        </div>
        <a class="shot" id="sc-shot" target="_blank" hidden></a>
        <div class="tool-links" id="sc-drawn"></div>
      </section>
      <section class="tool-sec">
        <h3>Convert</h3>
        <div class="tool-stack">
          <div class="chips" role="group" aria-label="Formats">${FORMATS.map(f => `<button class="chip" data-live data-format="${f}" aria-pressed="${tools.formats.has(f)}">${f}</button>`).join('')}</div>
          <button class="action-btn strong" id="sc-convert" data-live style="margin:0">Convert &amp; Download</button>
        </div>
        <div class="tool-links" id="sc-files"></div>
        ${isBuilt() ? '' : '<div class="caption">Build the model once before converting.</div>'}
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
    const answer = await runTool('Converting formats', '/sculta/convert', { formats: FORMATS.filter(f => tools.formats.has(f)), part: part() });
    if (!answer?.links?.length) return;
    tools.outputs = mergeFiles(tools.outputs, answer.links);
    paintOutputs();
    save(answer.links);
    if (answer.ok) succeed(`Exported ${answer.links.length} files from ${answer.version}`);
  });
  paintOutputs(); paintTools(); loadOutputs();
}

// The most common outputs, without leaving Build it --------------------------------------------------
function quickStripHtml() {
  if (!DATA.liveServer) return '';
  const button = (id, label) => `<button class="dl-pill sec" id="${id}" data-live>${label}</button>`;
  return `<div class="quick-strip"><div class="dl-row">
      ${button('q-quad', '4-View PNG (Sculta)')}${button('q-draw', 'Blueprint SVG')}${DATA.pcbSpec ? button('q-outline', 'Export PCB Outline') : ''}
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
    return `<span><i style="background:${ch.color}"></i>${esc(ch.label)} <b>${last.toFixed(1)}${esc(ch.unit)}</b></span>`;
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
      <div class="scope-leg">${legend}</div>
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
  if (!res) return '<div class="caption" style="margin:0">Run SPICE to inspect waveforms, thermal margins, and coupled motor RPM.</div>';
  const m = res.metrics || {};
  const badge = res.verdict === 'pass' ? ['good', 'PASS'] : res.verdict === 'warn' ? ['half', 'WARN'] : ['bad', 'FAIL'];
  const kvs = res.kind === 'motor_driver' ? [
    ['Avg motor V', `${m.avgMotorV} V`],
    ['Avg / Peak I', `${m.avgCurrentMa} / ${m.peakCurrentMa} mA`],
    ['Peak drain V', `${m.peakDrainV} V`],
    ['MOSFET loss', `${m.driverPowerMw} mW`],
    ['Coupled RPM', `${m.steadyRpm} RPM`],
    ['Motor torque', `${m.outputTorqueMnm} mN·m`],
  ] : res.kind === 'pcb_power' ? [
    ['USB V_bus', `${m.vBusAvgV} V`],
    ['3.3V rail', `${m.v3v3AvgV} V (min ${m.v3v3MinV} V)`],
    ['Avg / Peak I', `${m.avgCurrentMa} / ${m.peakCurrentMa} mA`],
    ['LDO loss', `${m.ldoLossMw} mW`],
  ] : Object.entries(m).slice(0, 6).map(([k, v]) => [k, String(v)]);
  const checks = (res.checks || []).map(c => `<div class="cir-chk ${esc(c.status)}">${esc(c.label)}</div>`).join('');
  return `
    <div class="cir-head"><span class="state-pill ${badge[0]}">${badge[1]}</span><span class="cir-stale" id="cir-stale" role="status" hidden>${T('入力が変わりました。Simulate を押すと更新されます', 'Inputs changed — click Simulate to update')}</span><span class="pmat">${esc(res.engine || 'ngspice')}</span></div>
    ${circuitConditions(res) ? `<div class="kv cir-for"><span>${T('計算した条件', 'Simulated at')}</span><b>${esc(circuitConditions(res))}</b></div>` : ''}
    ${scopeSvg(res)}
    ${kvs.map(([k, v]) => `<div class="kv"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join('')}
    ${checks ? `<div class="cir-checks">${checks}</div>` : ''}`;
}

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
      showToast(rpm > 0.5 ? `Circuit → MuJoCo 4.2 Live: ${rpm.toFixed(1)} RPM` : 'Circuit fault / 0% PWM — mechanism stopped');
      return;
    }
  }
  mech.auto = rpm > 0.5;
  showToast(rpm > 0.5 ? `Circuit driving model at ${rpm.toFixed(1)} RPM` : 'Mechanism stopped');
}

function renderCircuitPanel(el) {
  const info = DATA.circuit || {}, presets = info.presets || [];
  const res = tools.cirRes[tools.cirMode] || null;
  const modeBtn = (id, label) => `<button data-cmode="${id}" class="${tools.cirMode === id ? 'on' : ''}">${label}</button>`;

  const bodyHtml = tools.cirMode === 'motor' ? `
    <section class="tool-sec">
      <h3>Motor Driver Co-Sim</h3>
      <div class="tool-stack">
        <label class="tool-label">Motor<select class="field" id="cir-preset" data-live>${presets.map(p => `<option value="${esc(p.id)}" ${tools.cirPreset===p.id?'selected':''}>${esc(p.label)}</option>`).join('')}</select></label>
        <label class="tool-label">Supply, V<input class="field num" id="cir-v" type="number" min="1.8" max="36" step="0.1" value="${tools.cirV}" data-live></label>
        <label class="tool-label">PWM Duty<span style="display:inline-flex;align-items:center;gap:6px"><input id="cir-duty" type="range" min="0" max="100" step="1" value="${tools.cirDuty}" style="width:92px;accent-color:var(--c-terra)" data-live><b id="cir-duty-v" style="min-width:34px;text-align:right;font-family:monospace">${tools.cirDuty}%</b></span></label>
        <label class="tool-label">Load, mN·m<input class="field num" id="cir-load" type="number" min="0" max="500" step="1" value="${tools.cirLoad}" data-live></label>
        <label class="tool-label">I limit, mA<input class="field num" id="cir-limit" type="number" min="50" max="10000" step="50" value="${tools.cirLimit}" data-live></label>
        <label class="tool-check"><input type="checkbox" id="cir-diode" data-live ${tools.cirDiode ? 'checked' : ''}> Flyback Schottky diode (1N5819)</label>
        <div class="tool-row">
          <button class="action-btn" id="cir-run" data-live>Run SPICE</button>
          <button class="action-btn strong" id="cir-drive" data-live>Run &amp; Drive 3D</button>
        </div>
      </div>
    </section>` : tools.cirMode === 'pcb' ? `
    <section class="tool-sec">
      <h3>PCB Power Tree</h3>
      <div class="tool-stack">
        <label class="tool-label">USB V_bus, V<input class="field num" id="cir-v" type="number" min="3.3" max="20" step="0.1" value="${tools.cirBusV}" data-live></label>
        <label class="tool-label">Load duty, %<input class="field num" id="cir-duty" type="number" min="5" max="100" step="5" value="${tools.cirBusDuty}" data-live></label>
        <button class="action-btn strong" id="cir-pcb" data-live>Simulate Board Power Tree</button>
      </div>
      ${hasBoard() ? '' : '<div class="caption">Import a KiCad / EasyEDA PCB in the PCB tab first.</div>'}
    </section>` : `
    <section class="tool-sec">
      <h3>SPICE Netlist (.cir)</h3>
      <div class="tool-stack">
        <textarea class="code-box" id="cir-net" spellcheck="false" ${DATA.liveServer ? '' : 'readonly'}></textarea>
        <button class="action-btn strong" id="cir-net-run" data-live>Run Custom SPICE</button>
      </div>
    </section>`;

  el.innerHTML = `
    <div class="drawer-scroll">
      ${inOrder(`
      <section class="tool-sec">
        <h3>Oscilloscope &amp; Checks</h3>
        <div id="cir-out">${circuitMetricsHtml(res)}</div>
      </section>`, `
      <section class="tool-sec">
        <h3>SPICE Engine <span class="state-pill ${info.available ? 'good' : ''}">${esc(info.engine || 'Not installed')}</span></h3>
        <div class="seg fill" role="group" aria-label="Circuit mode">${modeBtn('motor', 'Motor+PWM')}${modeBtn('pcb', 'PCB Power')}${modeBtn('net', 'Netlist')}</div>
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
    const answer = await runTool('Running ngspice transient', '/circuit/simulate', {
      preset: tools.cirPreset, supplyV: tools.cirV, pwmDuty: tools.cirDuty,
      loadTorqueMnm: tools.cirLoad, currentLimitMa: tools.cirLimit, flybackDiode: tools.cirDiode,
    });
    if (!answer?.ok) return;
    circuitDone('motor', ran, answer);
    succeed(`${answer.verdict.toUpperCase()}: ${answer.metrics.avgCurrentMa} mA avg · ${answer.metrics.steadyRpm} RPM`);
    if (drive3d) await driveMechanismFromCircuit(answer);
  };
  onClick('cir-run', () => runMotor(false));
  onClick('cir-drive', () => runMotor(true));
  onClick('cir-pcb', async () => {
    const ran = cirInputs('pcb');
    const answer = await runTool('Simulating PCB power tree', '/circuit/from-pcb', { supplyV: tools.cirBusV, loadDuty: tools.cirBusDuty });
    if (!answer?.ok) return;
    circuitDone('pcb', ran, answer);
    succeed(`${answer.verdict.toUpperCase()}: V_3V3 ${answer.metrics.v3v3AvgV} V · ${answer.metrics.avgCurrentMa} mA avg`);
  });
  onClick('cir-net-run', async () => {
    tools.cirNet = netBox.value;
    const ran = cirInputs('net');
    const answer = await runTool('Running custom SPICE netlist', '/circuit/netlist', { netlist: netBox.value });
    if (!answer?.ok) return;
    circuitDone('net', ran, answer);
    succeed(`SPICE converged (${answer.channels.length} channels)`);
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
const runtimeErrorTitle = () => `Runtime error · ${LANG_NAME[tools.fwRunLang] || 'C'}`;
function fwStateText() {
  if (!DATA.firmware?.available) return IS_STUDIO ? 'No Compiler' : 'Studio Only';
  if (tools.fwCrash) return runtimeErrorTitle();
  if (fwLive.brownout) return 'BROWNOUT';
  if (!tools.fwCompiled) return tools.fwFailed ? `${LANG_NAME[tools.fwFailed]} compile failed` : 'Not Flashed';
  const runs = LANG_NAME[tools.fwRunLang];
  return `${IS_STUDIO ? 'Running' : 'Flashed'}${runs ? ` · ${runs}` : ''}${tools.fwFailed ? ` (${LANG_NAME[tools.fwFailed]} compile failed)` : ''}`;
}

function fwElectricalHtml(elec) {
  if (!elec || !elec.metrics) return '<div class="caption" style="margin:0">Flash &amp; interact to run live ngspice 47 electrical checks (3.3V brownout, LED mA, GPIO pull-up).</div>';
  const m = elec.metrics;
  const badge = elec.brownout || elec.verdict === 'fail' ? ['bad', elec.brownout ? 'BROWNOUT' : 'FAIL']
    : elec.verdict === 'warn' ? ['half', 'WARN'] : ['good', 'PASS'];
  const checks = (elec.checks || []).map(c => `<div class="cir-chk ${esc(c.status)}">${esc(c.label)}</div>`).join('');
  return `
    <div class="cir-head"><span class="state-pill ${badge[0]}">${badge[1]}</span><span class="pmat">${esc(elec.engine || 'ngspice 47')}</span></div>
    <div class="kv"><span>3.3V Rail (min / avg)</span><b style="color:${m.v3v3MinV < 3.0 ? 'var(--c-red)' : 'var(--c-green)'}">${m.v3v3MinV} / ${m.v3v3AvgV} V</b></div>
    <div class="kv"><span>Total Draw / LDO Loss</span><b>${m.totalCurrentMa} mA · ${m.ldoPowerMw} mW</b></div>
    <div class="kv"><span>LED Current (${tools.fwLedR}Ω)</span><b>${m.ledCurrentMa} mA</b></div>
    <div class="kv"><span>GPIO Button Pin</span><b>${m.gpioBtnV} V</b></div>
    <div class="kv"><span>Est. 1000mAh Battery</span><b>${m.estBatteryHours} hrs</b></div>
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
  tools.say = { bad: true, firmware: true, text: 'Firmware step failed', list: [why] };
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
    list: [...lines.slice(0, 6), 'It compiled, but stopped while running. Fix the source and flash it again. Any input restarts it.'],
    full: lines.length > 1 ? why : null,
  };
  paintFirmwareLiveUi();
  paintSay();
}
function firmwareNotCompiled(res, lang) {
  const ccName = lang === 'rust' ? 'rustc' : 'clang', all = String(res.diagnostics).trim();
  tools.fwFailed = lang;
  const lines = all.split('\n').filter(l => l.trim());
  const runs = LANG_NAME[tools.fwRunLang], still = tools.fwCompiled && runs && !tools.fwCrash ? ` The previous ${runs} build keeps running.` : '';
  const what = /^No .*compiler/.test(res.error || '') ? `${res.error}.` : `${ccName} compile error.`;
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
  const at3d = [screenPart && 'touchscreen', DATA.parts.some(p => FW_BUTTONS.includes(p.id)) && 'buttons'].filter(Boolean);
  return at3d.length ? `Click the 3D ${at3d.join(' or ')}, or use this panel.` : 'Use the screen and buttons in this panel.';
}
const flashFirmwareLive = () => queueFirmware(flashNow, { flash: true });
async function flashNow() {
  const lang = tools.fwLang === 'rust' ? 'rust' : 'c';
  const ccName = lang === 'rust' ? 'rustc' : 'clang';
  const code = fwCodeFor(lang);
  const res = await runTool(`Compiling & flashing (${ccName})`, '/firmware/flash', { code, language: lang, ledROhm: tools.fwLedR });
  // Also a program that crashes right away replaced the one before.
  if (res?.ok || res?.compiled === true) {
    if (res.language === 'rust' || res.language === 'c') tools.fwLang = res.language;
    tools.fwCompiled = true; tools.fwRunLang = tools.fwLang; tools.fwFailed = null;
    tools.fwCrash = null; tools.fwLost = false; tools.fwSerial = [];
    if (res.ok) applyFirmwareResult(res); else firmwareCrashed(String(res.error || res.diagnostics || 'The firmware crashed'));
    // The controls of a chip that just started for the first time are not on the page yet.
    if (activeTab === 'firmware' && !document.getElementById('fw-screen-box')) renderDrawer();
    if (!res.ok) return res;
    const ms = typeof res.compileMs === 'number' ? ` in ${res.compileMs} ms` : '';
    succeed(`Compiled with ${ccName}${ms} & flashed. ${whereToTouch()}`);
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
        <h3>Firmware HIL <span class="state-pill" id="fw-state"></span></h3>
        <div class="caption" style="margin:0 0 8px">No electronics detected in this model. The demo runs a small program with its own simulated screen and buttons. It adds firmware files to this project.</div>
        <button class="action-btn strong" id="fw-start" data-live style="margin:0">Try starter HIL demo</button>
      </section>`;
  const controls = `
      <section class="tool-sec">
        <h3>Firmware HIL <span class="state-pill" id="fw-state"></span></h3>
        ${virtualChipNote()}
        <div class="fw-screen-wrap" id="fw-screen-box" hidden style="touch-action:none" title="Click or drag touchscreen${screenPart ? ' (mirrored live onto 3D gadget)' : ''}">
          <img id="fw-screen-img" alt="240x160 gadget TFT framebuffer" draggable="false" />
          <div class="fw-screen-hint">Touchscreen 240×160${screenPart ? ' · Click directly on 3D screen too' : ''}</div>
        </div>
        <div class="tool-row" style="margin-top:8px">
          <button class="action-btn" data-fwbtn="btn_a" data-live>BTN A</button>
          <button class="action-btn" data-fwbtn="btn_b" data-live>BTN B</button>
          <button class="action-btn" data-fwbtn="btn_action" data-live>ACT</button>
        </div>
        <div class="tool-row" style="margin-top:6px">
          <button class="action-btn" id="fw-enc-l" data-live>Dial ↺</button>
          <button class="action-btn" id="fw-enc-r" data-live>Dial ↻</button>
          <button class="action-btn" id="fw-reset" data-live>Reset MCU</button>
        </div>
        <div class="fw-gpio-row" id="fw-gpio"></div>
      </section>
      <section class="tool-sec">
        <h3>Live Electrical Check (ngspice)</h3>
        <label class="tool-label" style="margin-bottom:6px">LED Resistor, Ω<input class="field num" id="fw-ledr" type="number" min="10" max="10000" step="10" value="${tools.fwLedR}" data-live></label>
        <div id="fw-elec">${fwElectricalHtml(tools.fwElec)}</div>
      </section>`;
  const source = `
      <section class="tool-sec">
        <h3>Firmware Source</h3>
        <div class="tool-stack">
          <div class="seg fill" role="tablist" aria-label="Firmware language">
            <button data-fwlang="c" class="${lang === 'c' ? 'on' : ''}" ${hasC ? '' : 'disabled'}>C / Arduino</button>
            <button data-fwlang="rust" class="${lang === 'rust' ? 'on' : ''}" ${hasRs ? '' : 'disabled'}>Rust (.rs)</button>
          </div>
          <textarea class="code-box" id="fw-code" spellcheck="false" style="height:150px" ${DATA.liveServer ? '' : 'readonly'}></textarea>
          <button class="action-btn strong" id="fw-flash" data-live>Compile &amp; Flash (${ccName})</button>
        </div>
      </section>
`;
  const serial = `
      <section class="tool-sec">
        <h3>Serial Monitor</h3>
        <pre class="fw-serial" id="fw-serial">${tools.fwCompiled ? 'Waiting for the program…' : 'Not flashed yet.'}</pre>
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
