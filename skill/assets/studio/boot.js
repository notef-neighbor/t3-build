const askedTab = new URLSearchParams(location.search).get('tab');
switchTab(['try', 'build', 'pcb', 'circuit', 'firmware', 'sculta', ...(DATA.studies || []).map(s => s.id)].includes(askedTab) ? askedTab : 'editor');
restorePage();
paintPins();
requestAnimationFrame(drawFrame);

// Following Agent -----------------------------------------------------------------------------
const POLL_MS = 1500;
const follow = { timer: 0, busy: false };
function showStatus(status) {
  const stage = document.getElementById('stage');
  const banner = document.getElementById('follow-banner'), text = document.getElementById('follow-text');
  const active = Boolean(status?.agent?.active);
  stage.classList.toggle('following', active);
  banner.hidden = !active;
  if (active) {
    const line = `Following Agent · ${status.agent.label || status.agent.kind || 'working'}`;
    if (text.textContent !== line) { text.textContent = line; banner.title = line; }
  }
  if (!status) return;
  if (Boolean(status.unbuiltEdits) !== DATA.unbuiltEdits) { DATA.unbuiltEdits = Boolean(status.unbuiltEdits); paintBuildNotes(); }
  const updPill = document.getElementById('upd-pill');
  if (updPill) {
    const upd = status.update;
    const avail = Boolean(upd?.available && upd?.latest);
    updPill.hidden = !avail;
    if (avail) {
      const cmd = upd.command || 't3build update skill';
      updPill.textContent = `↑ v${upd.latest}`;
      updPill.title = T(`新バージョン v${upd.latest} があります（クリックで更新コマンドをコピー: ${cmd}）`, `T3 Build v${upd.latest} available — click to copy: ${cmd}`);
      updPill.dataset.cmd = cmd;
    }
  }
  // Never reload by itself: someone may be measuring or writing a note.
  offerReload(status.revision || status.version);
}
// Shows the button when the project is at another revision than this page. Before the first build a revision has no name.
function offerReload(revision) {
  const reload = document.getElementById('btn-reload'), newer = isOtherRevision(revision);
  reload.hidden = !newer;
  document.getElementById('stage').classList.toggle('has-reload', newer);
  if (newer) {
    reload.textContent = /^v\d+$/.test(revision) ? `${revision} ready · Reload` : T('デザインが変わりました · 再読み込み', 'Design changed · Reload');
  } else if (revision && isOtherRevision(mj.info?.revision)) {
    mj.info = null;
    renderEngineToggle();
    if (activeTab === 'try' && mj.want && !mj.on && !mj.connecting) startPhysics();
  }
}
async function pollStatus() {
  clearTimeout(follow.timer);
  if (document.hidden || follow.busy) return;
  follow.busy = true;
  const asked = performance.now();
  let status = null;
  try {
    const res = await fetch('/live-status', { cache: 'no-store' });
    if (res.ok) status = await res.json();
  } catch { /* The server is gone, so nothing is known about the agent. */ }
  showStatus(status);
  // An answer from before the last note was saved does not know that note yet.
  if (status && asked > pins.savedAt) { pins.status = status; paintPins(); }
  if (Array.isArray(status?.replies)) takeReplies(status.replies);
  follow.busy = false;
  follow.timer = setTimeout(pollStatus, POLL_MS);
}
if (DATA.liveServer) {
  document.getElementById('btn-reload').addEventListener('click', () => reopen(null));
  document.getElementById('upd-pill')?.addEventListener('click', e => {
    const cmd = e.currentTarget.dataset.cmd || 't3build update skill';
    if (navigator.clipboard?.writeText) navigator.clipboard.writeText(cmd).catch(() => {});
    showToast(T(`コピーしました: ${cmd}（ターミナルで実行）`, `Copied: ${cmd} — run in terminal to update`));
  });
  document.addEventListener('visibilitychange', pollStatus);
  pollStatus();
}