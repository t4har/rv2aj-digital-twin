// Program: an ordered list of steps (waypoints, gripper open / close, waits). The server checks the
// whole program (joint ranges, reach, straight lines, collisions, timing) and runs it in order,
// in simulation or on the real robot (hold-to-run). The page shows what the server reports.
import { icon } from '../icons.js';
import { t, tServer } from '../i18n.js';
import { send } from '../net.js';
import { ARM, LIMITS, canMove, deg, emit, on, store } from '../store.js';
import { jogTarget, setJogTarget } from './jog.js';
import { $, $$, bindHoldButton, download, esc, fmt, stopHolding, toast } from '../ui.js';

const KEY = 'rv2aj.program';
const FORMAT = 'rv2aj-program';
const TYPE_ICON = { move: 'map-pin', open: 'hand', close: 'grab', wait: 'timer' };
const STATUS_ICON = { running: 'loader-circle', done: 'circle-check', failed: 'circle-x', stopped: 'circle-pause' };

let viewer = null;
let prog = { name: '', steps: [], repeat: 1 };   // loaded from localStorage in initProgram()
let selected = null;       // id of the selected step
let version = 0;           // bumps on every edit; a check only counts for the version it checked
let check = null;          // last check reply (+ version)
let sentVersion = -1;      // version a pending check was sent for
let status = {};           // step id -> running | done | failed | stopped
let running = false;       // a run was started and its result has not come back yet
let checking = false;
let lastRun = null;        // text shown after a run ended
let showingPreview = false;
let active = false;        // Program tab visible
const ikPending = new Set();

const uid = () => Math.random().toString(36).slice(2, 9);
const r2 = (v) => Math.round(v * 100) / 100;
const indexOf = (id) => prog.steps.findIndex((s) => s.id === id);
const valid = () => check && check.version === version;

// ---------------------------------------------------------------- model
function cleanStep(s) {
  if (!s || typeof s !== 'object') return null;
  if (s.type === 'move') {
    const q = (Array.isArray(s.joints) ? s.joints : []).map(Number);
    if (q.length !== 5 || q.some((v) => !Number.isFinite(v))) return null;
    const tool = Array.isArray(s.tool) && s.tool.length >= 3 && s.tool.every(Number.isFinite) ? s.tool.map(Number) : null;
    return { id: uid(), type: 'move', name: String(s.name || '').replace(/[^A-Za-z0-9_]/g, '').slice(0, 16) || 'P',
             path: s.path === 'line' ? 'line' : 'joint', joints: q, tool };
  }
  if (s.type === 'open' || s.type === 'close') return { id: uid(), type: s.type };
  if (s.type === 'grip') return { id: uid(), type: s.close ? 'close' : 'open' };
  if (s.type === 'wait') {
    const v = Number(s.seconds);
    return { id: uid(), type: 'wait', seconds: Number.isFinite(v) ? Math.min(Math.max(v, 0), 60) : 0.5 };
  }
  return null;
}
const plain = (s) => (s.type === 'move' ? { type: 'move', name: s.name, path: s.path, joints: s.joints, tool: s.tool }
  : s.type === 'wait' ? { type: 'wait', seconds: s.seconds } : { type: s.type });
const forServer = (s) => (s.type === 'move' ? { type: 'move', name: s.name, path: s.path, joints: s.joints }
  : s.type === 'wait' ? { type: 'wait', seconds: s.seconds } : { type: 'grip', close: s.type === 'close' });

function load() {
  try {
    const p = JSON.parse(localStorage.getItem(KEY));
    if (p && Array.isArray(p.steps)) return fromData(p);
  } catch { /* nothing saved yet */ }
  return { name: '', steps: [], repeat: 1 };
}
const cleanRepeat = (v) => { const n = Math.round(Number(v)); return Number.isFinite(n) && n >= 0 && n <= 999 ? n : 1; };
function fromData(p, fallbackName = '') {
  return { name: String(p.name || fallbackName).slice(0, 40), steps: p.steps.map(cleanStep).filter(Boolean), repeat: cleanRepeat(p.repeat ?? 1) };
}
function persist() { localStorage.setItem(KEY, JSON.stringify({ name: prog.name, repeat: prog.repeat, steps: prog.steps.map(plain) })); }

function nextName() {
  let n = 0;
  for (const s of prog.steps) { const m = /^P(\d+)$/.exec(s.name || ''); if (m) n = Math.max(n, +m[1]); }
  return `P${n + 1}`;
}

// every edit invalidates the last check (the server would refuse it anyway)
function edited({ structural = true, id = null } = {}) {
  version += 1;
  status = {};
  lastRun = null;
  if (showingPreview) { viewer.hidePreview(); showingPreview = false; }
  persist();
  if (structural) render();
  else { if (id) refreshRow(id); renderRun(); updateMarkers(); }
}

function requestFk(s) {
  s.tool = null;
  send({ cmd: 'pose', joints: s.joints, ref: s.id });
}

// ---------------------------------------------------------------- rendering
function title(s) {
  if (s.type === 'move') return `<span>${esc(s.name)}</span><span class="step-tag path-${s.path}">${t(s.path === 'line' ? 'step.line' : 'step.joint')}</span>`;
  if (s.type === 'wait') return `<span>${t('step.wait', { s: fmt(s.seconds, s.seconds % 1 ? 1 : 0) })}</span>`;
  return `<span>${t(s.type === 'open' ? 'step.open' : 'step.close')}</span>`;
}
function sub(s) {
  if (s.type === 'move') {
    return s.tool ? `X ${fmt(s.tool[0])}&#8195;Y ${fmt(s.tool[1])}&#8195;Z ${fmt(s.tool[2])}`
      : s.joints.map((v) => fmt(v)).join('&#8194;');
  }
  if (s.type === 'wait') return `DLY ${fmt(s.seconds, 1)}`;
  return s.type === 'open' ? 'HOPEN 1' : 'HCLOSE 1';
}
function info(i) {
  return valid() && i < check.steps.length ? check.steps[i] : null;
}
function statusHtml(s, i) {
  const st = status[s.id];
  if (st) return `${icon(STATUS_ICON[st])}<span>${t(`status.${st}`)}</span>`;
  const inf = info(i);
  if (inf && inf.issues.some((x) => x.severity === 'error')) return icon('triangle-alert');
  if (inf && inf.duration > 0.005) return `<span class="num">${fmt(inf.duration, 1)} s</span>`;
  return '';
}

function stepHtml(s, i) {
  const sel = s.id === selected;
  const inf = info(i);
  const issues = inf ? inf.issues : [];
  const err = issues.some((x) => x.severity === 'error');
  const skipped = valid() && check.repeat === 1 && i < check.start;
  return `
  <li class="step${sel ? ' selected' : ''}${err ? ' has-error' : ''}" data-id="${s.id}" data-type="${s.type}" data-status="${status[s.id] || ''}"${skipped ? ' style="opacity:.55"' : ''}>
    <div class="step-row" tabindex="0" aria-expanded="${sel}">
      <span class="step-handle" draggable="true" title="${t('step.drag')}">${icon('grip-vertical')}</span>
      <span class="step-num num">${i + 1}</span>
      <span class="step-icon">${icon(TYPE_ICON[s.type])}</span>
      <div class="step-main"><div class="step-title">${title(s)}</div><div class="step-sub num">${sub(s)}</div></div>
      <span class="step-status">${statusHtml(s, i)}</span>
      <div class="step-actions">
        <button class="btn btn-icon btn-ghost" data-act="up" title="${t('step.up')}" aria-label="${t('step.up')}"${i === 0 ? ' disabled' : ''}>${icon('chevron-up')}</button>
        <button class="btn btn-icon btn-ghost" data-act="down" title="${t('step.down')}" aria-label="${t('step.down')}"${i === prog.steps.length - 1 ? ' disabled' : ''}>${icon('chevron-down')}</button>
        <button class="btn btn-icon btn-ghost del" data-act="delete" title="${t('step.delete')}" aria-label="${t('step.delete')}">${icon('trash-2')}</button>
      </div>
    </div>
    ${issues.length ? `<div class="step-issues">${issues.map((x) => `<div class="step-issue ${x.severity}">${icon(x.severity === 'error' ? 'circle-x' : 'triangle-alert')}<span>${esc(tServer(x.message))}</span></div>`).join('')}</div>` : ''}
    ${sel ? editorHtml(s) : ''}
  </li>`;
}

function editorHtml(s) {
  if (s.type === 'move') {
    const tool = s.tool || [];
    return `<div class="step-edit">
      <div class="fields fields-2">
        <label class="field"><span class="field-label">${t('step.name')}</span><input data-f="name" value="${esc(s.name)}" maxlength="16" spellcheck="false" dir="ltr"></label>
        <div class="field"><span class="field-label">${t('step.path')}</span>
          <div class="seg seg-full" style="margin:0"><button data-path="joint" class="${s.path === 'joint' ? 'active' : ''}">${t('step.joint')}</button><button data-path="line" class="${s.path === 'line' ? 'active' : ''}">${t('step.line')}</button></div></div>
      </div>
      <div class="field"><span class="field-label">${t('step.joints')}</span>
        <div class="joints-5">${ARM.map((n, k) => `<label class="field"><span class="field-label">${n.toUpperCase()}</span><input type="number" step="0.1" min="${LIMITS[n][0]}" max="${LIMITS[n][1]}" data-j="${k}" value="${r2(s.joints[k])}" dir="ltr"></label>`).join('')}</div></div>
      <div class="field"><span class="field-label">${t('step.xyz')}</span>
        <div class="xyz-row xyz-3">${['X', 'Y', 'Z'].map((a, k) => `<label class="field"><span class="field-label">${a}</span><input type="number" step="1" data-x="${k}" value="${tool[k] !== undefined ? fmt(tool[k]) : ''}" dir="ltr"></label>`).join('')}
          <button class="btn btn-sm" data-act="apply-xyz">${t('step.applyXyz')}</button></div></div>
      <div class="edit-actions">
        <button class="btn btn-sm btn-ghost" data-act="here">${icon('locate-fixed')}<span>${t('step.setCurrent')}</span></button>
        <button class="btn btn-sm btn-ghost" data-act="tojog">${icon('sliders-horizontal')}<span>${t('step.toJog')}</span></button>
      </div></div>`;
  }
  if (s.type === 'wait') {
    return `<div class="step-edit"><label class="field"><span class="field-label">${t('step.seconds')}</span>
      <input type="number" min="0" max="60" step="0.1" data-f="seconds" value="${s.seconds}" dir="ltr"></label></div>`;
  }
  return `<div class="step-edit"><div class="field"><span class="field-label">${t('step.action')}</span>
    <div class="seg seg-full" style="margin:0"><button data-grip="open" class="${s.type === 'open' ? 'active' : ''}">${t('step.open')}</button><button data-grip="close" class="${s.type === 'close' ? 'active' : ''}">${t('step.close')}</button></div></div></div>`;
}

function render() {
  const ol = $('#steps');
  ol.innerHTML = prog.steps.map(stepHtml).join('');
  $('#steps-empty').hidden = prog.steps.length > 0;
  $('#prog-name').value = prog.name || t('prog.defaultName');
  renderStart();
  const rep = $('#seq-repeat');
  if (![...rep.options].some((o) => +o.value === prog.repeat)) rep.add(new Option(`${prog.repeat}×`, prog.repeat));
  rep.value = String(prog.repeat);
  renderRun();
  updateMarkers();
}

function refreshRow(id) {
  const i = indexOf(id);
  const li = $(`.step[data-id="${id}"]`);
  if (i < 0 || !li) return;
  const s = prog.steps[i];
  li.querySelector('.step-title').innerHTML = title(s);
  li.querySelector('.step-sub').innerHTML = sub(s);
  li.querySelector('.step-status').innerHTML = statusHtml(s, i);
  li.dataset.status = status[s.id] || '';
  const xs = li.querySelectorAll('[data-x]');
  if (s.tool) xs.forEach((x, k) => { if (document.activeElement !== x) x.value = fmt(s.tool[k]); });
}

function renderStart() {
  const sel = $('#seq-start');
  const keep = +sel.value || 0;
  sel.innerHTML = prog.steps.map((s, i) => `<option value="${i}">${t('step.n', { n: i + 1 })}${s.type === 'move' ? `, ${esc(s.name)}` : ''}</option>`).join('');
  if (!prog.steps.length) sel.innerHTML = '<option value="0">—</option>';
  sel.value = String(Math.min(keep, Math.max(0, prog.steps.length - 1)));
  sel.disabled = prog.steps.length < 2;
}

function renderRun() {
  const s = store.state;
  const hold = !!s.hold_required;
  const ok = valid() && check.errors === 0;
  const btn = $('#seq-run');
  if (!running && !btn.classList.contains('holding')) btn.disabled = !(ok && canMove(s) && !s.job);
  const label = running ? (hold ? 'run.running' : 'run.runningSim') : ok ? (hold ? 'run.holdT' : 'run.runT') : (hold ? 'run.hold' : 'run.run');
  btn.querySelector('.hold-label').textContent = t(label, { s: ok ? fmt(check.repeat === 1 ? check.total : check.cycle_time, 1) : '' });
  $('#seq-check').disabled = checking || running || !prog.steps.length || !store.connected || !!s.job;
  $('#seq-export').disabled = !prog.steps.length;
  $('#seq-save').disabled = !prog.steps.length;

  const sum = $('#seq-summary');
  if (running) sum.innerHTML = '';
  else if (lastRun) sum.innerHTML = lastRun;
  else if (valid()) {
    const n = check.steps.length - (check.repeat === 1 ? check.start : 0);
    let html = check.repeat === 1
      ? `<b>${t('run.summary', { n, t: fmt(check.total, 1), speed: check.speed })}</b>`
      : `<b>${t('run.summaryLoop', { n, t: fmt(check.total, 1), c: fmt(check.cycle_time, 1), speed: check.speed })}</b>, ${t(check.repeat === 0 ? 'run.loopForever' : 'run.loopTimes', { r: check.repeat })}`;
    html += `, ${t(check.collisions_checked ? 'run.collisions' : 'run.noCollisions')}`;
    if (check.errors) html += `<br><span class="bad">${t('run.errors', { n: check.errors })}</span>`;
    sum.innerHTML = html;
  } else sum.innerHTML = check ? `<span class="warn">${t('run.changed')}</span>` : esc(t('run.idle'));
  $('#seq-progress').classList.toggle('hidden', !running && !Object.keys(status).length);
}

let cycle = 1;
function updateProgress(stepIndex) {
  if (!check) return;
  const from = cycle === 1 ? check.start : 0;
  let done = 0, all = 0;
  check.steps.forEach((inf, k) => {
    if (k < from) return;
    all += inf.duration;
    const s = prog.steps[k];
    if (s && status[s.id] === 'done') done += inf.duration;
  });
  const pct = all > 0 ? Math.min(100, (done / all) * 100) : 0;
  $('#seq-progress .progress-bar').style.width = `${pct}%`;
  if (stepIndex !== undefined) {
    const vars = { i: stepIndex - from + 1, n: check.steps.length - from, c: cycle };
    $('#seq-progress .progress-text').textContent = t(check.repeat === 1 ? 'run.progress' : 'run.progressCycle', vars);
  }
}

function updateMarkers() {
  if (!viewer) return;
  viewer.setMarkers(prog.steps.map((s, i) => (s.type === 'move' && s.tool ? { step: i, label: s.name, pos: s.tool } : null)).filter(Boolean));
  const i = indexOf(selected);
  viewer.setMarkerState({ selected: i >= 0 ? i : null });
}

function showPreview() {
  if (!valid() || !check.frames.length) return;
  viewer.showPreview(check.frames, { times: check.frame_times, steps: check.frame_steps });
  showingPreview = true;
  emit('preview-shown', 'program');
}

// ---------------------------------------------------------------- actions
function select(id) {
  selected = selected === id ? null : id;
  render();
  const i = indexOf(selected);
  viewer.setMarkerState({ selected: i >= 0 ? i : null });
  if (i < 0) { if (valid()) showPreview(); return; }
  const li = $(`.step[data-id="${selected}"]`);
  if (li) li.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  if (!(valid() && showingPreview && viewer.showPreviewStep(i))) {
    const s = prog.steps[i];
    if (s.type === 'move') send({ cmd: 'preview_joints', joints: Object.fromEntries(ARM.map((n, k) => [n, s.joints[k]])) });
  }
}

function insert(step) {
  const at = selected ? indexOf(selected) + 1 : prog.steps.length;
  prog.steps.splice(at, 0, step);
  selected = step.id;
  edited();
  const li = $(`.step[data-id="${step.id}"]`);
  if (li) li.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
}

function addStep(kind) {
  if (kind === 'here' || kind === 'jog') {
    let q, tool = null;
    if (kind === 'here') {
      const j = store.state.joints;
      if (!j || j.j1 === undefined) { toast(tServer('no joint states from the robot'), 'bad'); return; }
      q = ARM.map((n) => r2(deg(j[n])));
      tool = store.state.tool ? store.state.tool.slice(0, 5) : null;
    } else {
      const jt = jogTarget();
      q = ARM.map((n) => r2(jt[n]));
    }
    const s = { id: uid(), type: 'move', name: nextName(), path: 'joint', joints: q, tool };
    insert(s);
    if (!tool) requestFk(s);
    return;
  }
  if (kind === 'open' || kind === 'close') insert({ id: uid(), type: kind });
  if (kind === 'wait') insert({ id: uid(), type: 'wait', seconds: 0.5 });
}

function move(id, delta) {
  const i = indexOf(id), j = i + delta;
  if (i < 0 || j < 0 || j >= prog.steps.length) return;
  const [s] = prog.steps.splice(i, 1);
  prog.steps.splice(j, 0, s);
  edited();
  const btn = $(`.step[data-id="${id}"] [data-act="${delta < 0 ? 'up' : 'down'}"]`);
  (btn && !btn.disabled ? btn : $(`.step[data-id="${id}"] .step-row`))?.focus();
}

function act(id, what, li) {
  const i = indexOf(id);
  const s = prog.steps[i];
  if (!s) return;
  if (what === 'up') return move(id, -1);
  if (what === 'down') return move(id, 1);
  if (what === 'delete') {
    prog.steps.splice(i, 1);
    if (selected === id) selected = null;
    return edited();
  }
  if (what === 'here') {
    const j = store.state.joints;
    if (!j || j.j1 === undefined) return;
    s.joints = ARM.map((n) => r2(deg(j[n])));
    s.tool = store.state.tool ? store.state.tool.slice(0, 5) : null;
    edited();
    if (!s.tool) requestFk(s);
    return;
  }
  if (what === 'tojog') { setJogTarget(s.joints); emit('goto-tab', 'jog'); return; }
  if (what === 'apply-xyz') {
    const v = [...li.querySelectorAll('[data-x]')].map((x) => +x.value);
    if (v.some((x) => !Number.isFinite(x))) return;
    ikPending.add(s.id);
    send({ cmd: 'pose', x: v[0], y: v[1], z: v[2], j6: s.joints[4], ref: s.id });
  }
}

// ---------------------------------------------------------------- drag and drop
let dragId = null;
function dropMarker() {
  let m = $('#steps .step-drop');
  if (!m) { m = document.createElement('li'); m.className = 'step-drop'; m.setAttribute('aria-hidden', 'true'); }
  return m;
}
function bindDrag() {
  const ol = $('#steps');
  ol.addEventListener('dragstart', (e) => {
    const h = e.target.closest?.('.step-handle');
    if (!h) return;
    const li = h.closest('.step');
    dragId = li.dataset.id;
    e.dataTransfer.effectAllowed = 'move';
    e.dataTransfer.setData('text/plain', dragId);
    e.dataTransfer.setDragImage(li, 24, 24);
    requestAnimationFrame(() => li.classList.add('dragging'));
  });
  ol.addEventListener('dragover', (e) => {
    if (!dragId) return;
    e.preventDefault();
    const li = e.target.closest('.step');
    if (!li || li.dataset.id === dragId) return;
    const r = li.getBoundingClientRect();
    const before = e.clientY < r.top + r.height / 2;
    const m = dropMarker();
    if (before) li.before(m); else li.after(m);
  });
  ol.addEventListener('drop', (e) => {
    if (!dragId) return;
    e.preventDefault();
    const m = $('#steps .step-drop');
    if (!m) return;
    const nextLi = m.nextElementSibling && m.nextElementSibling.classList.contains('step') ? m.nextElementSibling : null;
    const from = indexOf(dragId);
    const [s] = prog.steps.splice(from, 1);
    const to = nextLi ? indexOf(nextLi.dataset.id) : prog.steps.length;
    prog.steps.splice(to, 0, s);
    m.remove();
    dragId = null;
    edited();
  });
  ol.addEventListener('dragend', () => {
    dragId = null;
    $('#steps .step-drop')?.remove();
    $$('#steps .dragging').forEach((x) => x.classList.remove('dragging'));
  });
}

// ---------------------------------------------------------------- add-step menu
function initMenu() {
  const btn = $('#add-step-btn');
  const menu = $('#add-step-menu');
  const native = typeof menu.showPopover === 'function';
  const place = () => {
    const r = btn.getBoundingClientRect();
    const h = menu.offsetHeight || 260;
    const top = r.bottom + 6 + h > innerHeight ? Math.max(8, r.top - 6 - h) : r.bottom + 6;
    menu.style.top = `${top}px`;
    menu.style.left = `${Math.max(8, Math.min(r.left, innerWidth - menu.offsetWidth - 8))}px`;
    menu.style.width = `${Math.max(260, r.width)}px`;
  };
  const note = () => {
    const i = indexOf(selected);
    $('#add-where').textContent = i >= 0 ? t('add.after', { n: i + 1 }) : t('add.end');
    menu.querySelector('[data-add="here"]').disabled = !(store.state.joints && store.state.joints.j1 !== undefined);
  };
  if (native) {
    menu.addEventListener('toggle', (e) => {
      const open = e.newState === 'open';
      btn.setAttribute('aria-expanded', open);
      if (open) { note(); place(); menu.querySelector('button:not(:disabled)')?.focus(); }
    });
  } else {
    menu.hidden = true;
    btn.removeAttribute('popovertarget');
    btn.addEventListener('click', () => { menu.hidden = !menu.hidden; if (!menu.hidden) { note(); place(); } });
  }
  const close = () => (native ? menu.hidePopover() : (menu.hidden = true));
  menu.addEventListener('click', (e) => {
    const b = e.target.closest('[data-add]');
    if (!b) return;
    close();
    addStep(b.dataset.add);
  });
  menu.addEventListener('keydown', (e) => {
    if (e.key !== 'ArrowDown' && e.key !== 'ArrowUp') return;
    e.preventDefault();
    const items = [...menu.querySelectorAll('button:not(:disabled)')];
    const k = items.indexOf(document.activeElement);
    items[(k + (e.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length]?.focus();
  });
}

// ---------------------------------------------------------------- example programs (static/examples.json)
const EX_ICON = { rotation: 'rotate-3d', dance: 'music', pickplace: 'grab', translation: 'move-horizontal' };
let examples = [];

function renderExamples() {
  $('#examples-menu').innerHTML = examples.map((ex) => `
    <button role="menuitem" data-ex="${esc(ex.id)}">${icon(EX_ICON[ex.id] || 'book-open')}
      <span class="ex-text"><span class="ex-name">${esc(t(`ex.${ex.id}.name`))}${ex.repeat !== 1 ? `<span class="ex-badge">${icon('repeat')}${esc(t('ex.loop'))}</span>` : ''}</span>
      <span class="ex-desc">${esc(t(`ex.${ex.id}.desc`))}</span></span></button>`).join('')
    + `<p class="menu-note">${esc(t('ex.note'))}</p>`;
}

function loadExample(id) {
  const ex = examples.find((e) => e.id === id);
  if (!ex) return;
  if (prog.steps.length && !confirm(t('prog.confirmNew'))) return;
  prog = fromData({ ...ex, name: t(`ex.${id}.name`) });
  selected = null;
  check = null;
  edited();
  toast(t('toast.exampleLoaded', { name: prog.name }), 'info');
}

function initExamples() {
  const menu = $('#examples-menu');
  const native = typeof menu.showPopover === 'function';
  if (!native) menu.hidden = true;
  const open = (anchor) => {
    if (native) { if (!menu.matches(':popover-open')) menu.showPopover(); } else menu.hidden = false;
    const r = anchor.getBoundingClientRect();
    const w = Math.min(360, innerWidth - 16);
    const h = menu.offsetHeight || 320;
    menu.style.width = `${w}px`;
    menu.style.top = `${r.bottom + 6 + h > innerHeight ? Math.max(8, r.top - 6 - h) : r.bottom + 6}px`;
    menu.style.left = `${Math.max(8, Math.min(document.documentElement.dir === 'rtl' ? r.left : r.right - w, innerWidth - w - 8))}px`;
    menu.querySelector('button')?.focus();
  };
  const close = () => (native ? menu.hidePopover() : (menu.hidden = true));
  for (const id of ['#seq-examples', '#empty-examples']) $(id).addEventListener('click', (e) => open(e.currentTarget));
  menu.addEventListener('click', (e) => {
    const b = e.target.closest('[data-ex]');
    if (!b) return;
    close();
    loadExample(b.dataset.ex);
  });
  menu.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && !native) close();
    if (e.key !== 'ArrowDown' && e.key !== 'ArrowUp') return;
    e.preventDefault();
    const items = [...menu.querySelectorAll('button')];
    const k = items.indexOf(document.activeElement);
    items[(k + (e.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length]?.focus();
  });
  fetch('examples.json', { cache: 'no-cache' }).then((r) => r.json())
    .then((d) => { examples = Array.isArray(d.examples) ? d.examples : []; renderExamples(); })
    .catch(() => { examples = []; renderExamples(); });
  window.addEventListener('langchange', renderExamples);
}

// ---------------------------------------------------------------- files
const slug = () => (prog.name || 'program').trim().replace(/[^\w.-]+/g, '_').slice(0, 40) || 'program';

function initFiles() {
  $('#prog-name').addEventListener('change', (e) => { prog.name = e.target.value.trim().slice(0, 40); persist(); });
  $('#seq-new').addEventListener('click', () => {
    if (prog.steps.length && !confirm(t('prog.confirmNew'))) return;
    prog = { name: '', steps: [], repeat: 1 };
    selected = null;
    check = null;
    edited();
  });
  $('#seq-save').addEventListener('click', () => {
    const file = `${slug()}.rv2aj.json`;
    download(file, JSON.stringify({ format: FORMAT, version: 1, name: prog.name, repeat: prog.repeat, steps: prog.steps.map(plain) }, null, 2), 'application/json');
    toast(t('toast.saved', { file }), 'ok');
  });
  $('#seq-open').addEventListener('change', async (e) => {
    const f = e.target.files[0];
    e.target.value = '';
    if (!f) return;
    let data = null;
    try { data = JSON.parse(await f.text()); } catch { /* reported below */ }
    if (!data || data.format !== FORMAT || !Array.isArray(data.steps)) { toast(t('toast.badFile'), 'bad'); return; }
    if (prog.steps.length && !confirm(t('prog.confirmNew'))) return;
    prog = fromData(data, f.name.replace(/\.rv2aj\.json$|\.json$/i, ''));
    selected = null;
    check = null;
    edited();
    prog.steps.filter((s) => s.type === 'move' && !s.tool).forEach(requestFk);
    toast(t('toast.loaded', { name: prog.name || f.name }), 'ok');
  });
  $('#seq-export').addEventListener('click', () => send({ cmd: 'sequence_export', steps: prog.steps.map(forServer), name: prog.name || 'program' }));
  on('result:sequence_export', (m) => {
    if (!m.ok) { toast(tServer(m.message), 'bad'); return; }
    const file = `${slug()}.mb4`;
    download(file, m.text);
    toast(t('toast.exported', { file }), 'ok');
  });
}

// ---------------------------------------------------------------- init
export function initProgram(v) {
  viewer = v;
  prog = load();
  const ol = $('#steps');
  ol.addEventListener('click', (e) => {
    const li = e.target.closest('.step');
    if (!li) return;
    const id = li.dataset.id;
    const a = e.target.closest('[data-act]');
    if (a) { act(id, a.dataset.act, li); return; }
    const p = e.target.closest('[data-path]');
    if (p) { const s = prog.steps[indexOf(id)]; if (s.path !== p.dataset.path) { s.path = p.dataset.path; edited(); } return; }
    const g = e.target.closest('[data-grip]');
    if (g) { const s = prog.steps[indexOf(id)]; if (s.type !== g.dataset.grip) { s.type = g.dataset.grip; edited(); } return; }
    if (e.target.closest('.step-edit, .step-handle')) return;
    if (e.target.closest('.step-row')) select(id);
  });
  ol.addEventListener('keydown', (e) => {
    const row = e.target.closest('.step-row');
    if (!row || e.target !== row) return;
    const id = row.closest('.step').dataset.id;
    if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); select(id); }
    if (e.altKey && (e.key === 'ArrowUp' || e.key === 'ArrowDown')) { e.preventDefault(); move(id, e.key === 'ArrowUp' ? -1 : 1); }
    if (e.key === 'Delete') { e.preventDefault(); act(id, 'delete'); }
  });
  ol.addEventListener('change', (e) => {
    const li = e.target.closest('.step');
    if (!li) return;
    const s = prog.steps[indexOf(li.dataset.id)];
    const el = e.target;
    if (el.dataset.f === 'name') {
      s.name = el.value.replace(/[^A-Za-z0-9_]/g, '').slice(0, 16) || s.name;
      el.value = s.name;
      edited({ structural: false, id: s.id });
      renderStart();
    } else if (el.dataset.f === 'seconds') {
      const v = Number(el.value);
      s.seconds = Number.isFinite(v) ? Math.min(Math.max(v, 0), 60) : s.seconds;
      el.value = s.seconds;
      edited({ structural: false, id: s.id });
    } else if (el.dataset.j !== undefined) {
      const v = Number(el.value);
      if (!Number.isFinite(v)) { el.value = s.joints[+el.dataset.j]; return; }
      s.joints[+el.dataset.j] = r2(v);
      requestFk(s);
      edited({ structural: false, id: s.id });
    }
  });
  bindDrag();
  initMenu();
  initFiles();
  initExamples();

  $('#seq-check').addEventListener('click', () => {
    if (!prog.steps.length) return;
    checking = true;
    sentVersion = version;
    renderRun();
    const floor = $('#seq-floor').value;
    send({ cmd: 'sequence_check', steps: prog.steps.map(forServer), start: +$('#seq-start').value || 0, repeat: prog.repeat,
           floor: floor === '' ? null : +floor });
  });
  $('#seq-start').addEventListener('change', () => { if (check) { check = null; if (showingPreview) { viewer.hidePreview(); showingPreview = false; } } render(); });
  $('#seq-floor').addEventListener('change', () => { if (check) { check = null; render(); } });
  $('#seq-repeat').addEventListener('change', (e) => { prog.repeat = cleanRepeat(e.target.value); edited(); });

  on('result:sequence_check', (m) => {
    checking = false;
    if (!m.ok) { toast(tServer(m.message), 'bad'); renderRun(); return; }
    if (sentVersion !== version) { renderRun(); return; }      // edited while the server was checking
    check = { ...m, version };
    status = {};
    lastRun = null;
    render();
    showPreview();
    toast(tServer(m.message), m.errors ? 'warn' : 'info');
  });

  const runBtn = $('#seq-run');
  bindHoldButton(runBtn, () => {
    if (!valid()) return;
    running = true;
    status = {};
    lastRun = null;
    cycle = 1;
    viewer.hideGhost();
    $('#seq-progress .progress-bar').style.width = '0%';
    $('#seq-progress .progress-text').textContent = '';
    render();
    send({ cmd: 'sequence_run', seq_id: check.seq_id });
  }, () => (check ? (check.repeat === 1 ? check.total : check.cycle_time) : 2));

  on('t:sequence_progress', (m) => {
    const s = prog.steps[m.step];
    if (!s) return;
    if (m.cycle && m.cycle !== cycle) {             // a new cycle: every step is pending again
      cycle = m.cycle;
      const old = Object.keys(status);
      status = {};
      old.forEach(refreshRow);
    }
    status[s.id] = m.state;
    refreshRow(s.id);
    if (m.state === 'running') {
      viewer.setMarkerState({ running: m.step });
      $(`.step[data-id="${s.id}"]`)?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    }
    updateProgress(m.step);
    renderRun();
  });
  on('result:sequence_run', (m) => {
    running = false;
    stopHolding();
    runBtn.classList.remove('holding');
    viewer.setMarkerState({ running: null });
    const n = m.step !== undefined && m.step !== null ? m.step + 1 : null;
    if (m.ok) {
      const text = (m.cycle || 1) > 1 ? t('run.finishedCycles', { c: m.cycle }) : t('run.finished');
      lastRun = `<b>${esc(text)}</b>`;
      updateProgress();
      $('#seq-progress .progress-bar').style.width = '100%';
      toast(text, 'ok');
    } else {
      const stopped = m.message === 'stopped';
      const inCycle = (m.cycle || 1) > 1 ? ` (${t('run.cycleN', { c: m.cycle })})` : '';
      const head = n ? t(stopped ? 'run.stoppedAt' : 'run.failedAt', { n }) + inCycle : '';
      lastRun = `<span class="${stopped ? 'warn' : 'bad'}">${esc([head, stopped && n ? '' : tServer(m.message)].filter(Boolean).join(': '))}</span>`;
      toast(n ? `${head}${stopped ? '' : `: ${tServer(m.message)}`}` : tServer(m.message), stopped ? 'warn' : 'bad');
    }
    check = null;                               // one run per check: the robot is somewhere else now
    if (showingPreview) { viewer.hidePreview(); showingPreview = false; }
    render();
  });
  on('result:pose', (m) => {
    if (!m.ok) { toast(tServer(m.message), 'bad'); return; }
    const s = prog.steps[indexOf(m.ref)];
    if (!s) return;
    if (ikPending.has(m.ref)) {
      ikPending.delete(m.ref);
      s.joints = m.joints.map(r2);
      s.tool = m.tool;
      edited();
      return;
    }
    s.tool = m.tool;
    persist();
    refreshRow(s.id);
    updateMarkers();
  });
  on('preview-shown', (who) => { if (who !== 'program') showingPreview = false; });
  on('t:state', renderRun);
  on('conn', () => { checking = false; renderRun(); });
  on('mode-changed', () => { check = null; render(); });
  on('speed-changed', () => { if (check) { check = null; if (showingPreview) { viewer.hidePreview(); showingPreview = false; } render(); } });
  viewer.onMarkerClick = (i) => { const s = prog.steps[i]; if (s && s.id !== selected) select(s.id); };
  viewer.onPreviewStep = (i) => {
    $$('#steps .step.previewing').forEach((x) => x.classList.remove('previewing'));
    const s = prog.steps[i];
    if (s && showingPreview && !running) $(`.step[data-id="${s.id}"]`)?.classList.add('previewing');
  };
  window.addEventListener('langchange', render);

  // waypoints from older sessions may lack their flange position
  prog.steps.filter((s) => s.type === 'move' && !s.tool).forEach((s) => on('t:login', () => requestFk(s)));
  render();
}

export function programShown(on_) {
  active = on_;
  viewer.setMarkersVisible(on_);
  if (on_ && valid() && !showingPreview) showPreview();
  if (!on_) $$('#steps .step.previewing').forEach((x) => x.classList.remove('previewing'));
}

export const programActive = () => active;
