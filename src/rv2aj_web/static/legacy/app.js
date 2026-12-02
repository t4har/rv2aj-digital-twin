// RV-2AJ web twin: connection, state, control and the six tabs.
// All safety rules are enforced by the server; this page only presents them.
import { Viewer } from './viewer.js';

const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => [...document.querySelectorAll(sel)];
const ARM = ['j1', 'j2', 'j3', 'j5', 'j6'];
const LIMITS = { j1: [-150, 150], j2: [-60, 120], j3: [-110, 120], j5: [-90, 90], j6: [-200, 200] };
const deg = (r) => (r * 180) / Math.PI;

const viewer = new Viewer($('#canvas-wrap'));
let sock = null, state = {}, planId = null, jogStep = 5, logUnread = 0, wsPick = null;
let lastModel = 0, holdTimer = null, programChecked = null;
let speedWarnAt = null;   // REAL robot: warn above this speed (%)

// ---------------------------------------------------------------- connection
let everOpened = false;
function connect(password) {
  sock = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  sock.onopen = () => { everOpened = true; send({ cmd: 'login', password }); };
  sock.onmessage = (e) => handle(JSON.parse(e.data));
  sock.onclose = () => {
    setConn(false);
    stopHolding();
    if (!$('#login').classList.contains('hidden')) {
      $('#login-error').textContent = `Cannot reach the web server at ${location.host}. Is "ros2 launch rv2aj_web web.launch.py" still running in its terminal?`;
    }
    if (sessionStorage.getItem('pw')) setTimeout(() => connect(sessionStorage.getItem('pw')), 1500);
  };
}
function send(obj) { if (sock && sock.readyState === 1) sock.send(JSON.stringify(obj)); }

$('#login-form').addEventListener('submit', (e) => {
  e.preventDefault();
  const pw = $('#password').value.trim();
  sessionStorage.setItem('pw', pw);
  $('#login-error').textContent = 'Connecting…';
  if (sock) sock.close(); else connect(pw);
});
if (sessionStorage.getItem('pw')) connect(sessionStorage.getItem('pw'));

function handle(m) {
  switch (m.t) {
    case 'login':
      if (m.ok) { $('#login').classList.add('hidden'); setConn(true); }
      else { sessionStorage.removeItem('pw'); $('#login').classList.remove('hidden');
             $('#login-error').textContent = m.message || 'Wrong password'; }
      break;
    case 'model':
      if (m.version !== lastModel) { lastModel = m.version; viewer.buildRobot(m.visuals); }
      break;
    case 'state': onState(m); break;
    case 'result': onResult(m); break;
    case 'ghost': viewer.showGhost(m.frames, { path: false }); break;
    case 'log': addLog(m.items); break;
    case 'program_line': $('#ro-job').textContent = `program line ${m.where}: ${m.text}`; break;
  }
}

function setConn(ok) {
  $('#conn').className = `pill ${ok ? 'ok' : 'bad'}`;
  $('#conn b').textContent = ok ? 'Connected' : 'Offline';
}

// ---------------------------------------------------------------- state
function onState(s) {
  const prevMode = state.mode;
  state = s;
  viewer.setLive(s.links);
  const real = s.mode === 'REAL';
  document.body.classList.toggle('real', real);
  $('#real-banner').classList.toggle('hidden', !real);
  const mode = $('#mode');
  mode.textContent = s.mode === 'SIM' ? `SIM · ${s.sim_kind}` : s.mode;
  mode.className = `pill mode ${{ SIM: 'sim', MIRROR: 'mirror', REAL: 'real' }[s.mode] || ''}`;
  $('#moveit-pill').className = `pill ${s.moveit ? 'ok' : 'bad'}`;
  $('#moveit-pill').innerHTML = `<i></i>MoveIt ${s.moveit ? 'ready' : 'off'}`;

  const ctl = $('#control-btn');
  ctl.textContent = s.control === 'you' ? 'Release control' : s.control === 'other' ? 'Controlled elsewhere' : 'Take control';
  ctl.classList.toggle('active-control', s.control === 'you');
  ctl.disabled = s.control === 'other';
  const mine = s.control === 'you';
  const canMove = mine && s.moveit && ['SIM', 'REAL'].includes(s.mode);
  $$('#jog-preview, #pt-preview, #named-home, #named-ready').forEach((b) => (b.disabled = !canMove || !!s.job));
  $$('#grip-open, #grip-close').forEach((b) => (b.disabled = !mine || !['SIM', 'REAL'].includes(s.mode)));
  $$('.move-btn').forEach((b) => { if (!planId || !canMove) b.disabled = true; });
  $('#prog-play').disabled = !(mine && s.mode === 'SIM' && programChecked && !s.job);
  $('#prog-play').title = s.mode === 'REAL' ? 'Programs run on the controller, not from the twin' : '';

  const sp = $('#speed');
  sp.max = s.speed_max;
  if (document.activeElement !== sp) { sp.value = s.speed; $('#speed-out').textContent = `${s.speed} %`; }
  sp.disabled = !mine;
  speedWarnAt = s.speed_warn;
  updateSpeedWarning();

  const servo = $('#servo-pill');
  servo.textContent = `Servo ${s.servo === true ? 'ON' : s.servo === false ? 'OFF' : '?'}`;
  servo.className = `pill ${s.servo === true ? 'on' : s.servo === false ? 'off' : ''}`;
  $$('#servo-on, #alarm-reset').forEach((b) => (b.disabled = !mine));

  const j = s.joints || {};
  if (s.tool) {
    const [x, y, z, a, b] = s.tool;
    $('#ro-tool').textContent = `X ${x.toFixed(1)}  Y ${y.toFixed(1)}  Z ${z.toFixed(1)}  A ${a.toFixed(1)}  B ${b.toFixed(1)}`;
    $('#ro-joints').textContent = ARM.map((n) => deg(j[n]).toFixed(1)).join('  ');
  }
  const g = j.gripper_finger_joint;
  $('#ro-grip').textContent = g === undefined ? '—' : g < 0.0005 ? 'closed' : `${(g * 2000).toFixed(1)} mm open`;
  $('#gripper-text').textContent = g === undefined ? 'no gripper' : g > 0.006 ? `open (${(g * 2000).toFixed(1)} mm)` : 'closed';
  if (g !== undefined) { $('#jaw-l').style.left = `${50 - g * 2500}px`; $('#jaw-r').style.left = `${74 + g * 2500}px`; }
  if (!s.job && !$('#ro-job').textContent.startsWith('program')) $('#ro-job').textContent = 'idle';
  if (s.job && !$('#ro-job').textContent.startsWith('program')) $('#ro-job').textContent = s.job;
  if (!s.job && $('#ro-job').textContent.startsWith('program')) $('#ro-job').textContent = 'idle';
  updateJogNow();
  if (prevMode && prevMode !== s.mode) { clearPlan(); toast(`Mode changed to ${s.mode}`); }
}

// ---------------------------------------------------------------- results
function onResult(m) {
  if (m.cmd === 'plan') {
    if (m.ok) {
      planId = m.plan_id;
      viewer.showGhost(m.frames, { animate: true, seconds: Math.max(1.5, Math.min(m.duration, 6)) });
      $$('.move-btn').forEach((b) => { b.disabled = false; b.textContent = state.hold_required ? `Hold to move (${m.duration.toFixed(1)} s)` : `Move (${m.duration.toFixed(1)} s)`; });
    } else clearPlan();
    toast(m.message, !m.ok);
    return;
  }
  if (m.cmd === 'execute') { stopHolding(); clearPlan(); toast(m.ok ? 'Move done' : `Move: ${m.message}`, !m.ok); return; }
  if (m.cmd === 'take_control' && !m.ok && m.message.startsWith('type REAL')) { $('#confirm-real').classList.remove('hidden'); return; }
  if (m.cmd === 'program_check') return showProgram(m);
  if (m.cmd === 'program_play') { toast(m.message, !m.ok); viewer.hideGhost(); return; }
  if (m.cmd === 'workspace') return showWorkspace(m);
  if (m.cmd === 'cycle') { $('#ws-info').textContent = m.ok ? `Cycle ${fmtPt(wsPick.a)} → ${fmtPt(wsPick.b)}: ${m.message}` : m.message; return; }
  if (m.message) toast(`${m.cmd.replace('_', ' ')}: ${m.message}`, !m.ok);
}

function clearPlan() {
  planId = null;
  viewer.hideGhost();
  $$('.move-btn').forEach((b) => { b.disabled = true; b.textContent = 'Move'; });
}

let toastTimer = null;
function toast(text, bad = false) {
  if (!text) return;
  const t = $('#toast');
  t.textContent = text;
  t.className = `toast ${bad ? 'bad' : ''}`;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add('hidden'), bad ? 6000 : 3000);
}

// ---------------------------------------------------------------- header controls
$('#control-btn').addEventListener('click', () => {
  if (state.control === 'you') send({ cmd: 'release_control' });
  else if (state.mode === 'REAL') { $('#confirm-text').value = ''; $('#confirm-real').classList.remove('hidden'); }
  else send({ cmd: 'take_control' });
});
$('#confirm-form').addEventListener('submit', (e) => {
  e.preventDefault();
  send({ cmd: 'take_control', confirm: $('#confirm-text').value.trim() });
  $('#confirm-real').classList.add('hidden');
});
$('#confirm-cancel').addEventListener('click', () => $('#confirm-real').classList.add('hidden'));
$('#stop-btn').addEventListener('click', () => { stopHolding(); send({ cmd: 'stop' }); });
function updateSpeedWarning() {
  const fast = speedWarnAt != null && +$('#speed').value > speedWarnAt;
  $('#speed-warn').classList.toggle('hidden', !fast);
  $('#speed-out').classList.toggle('warn-text', fast);
}
$('#speed').addEventListener('input', (e) => { $('#speed-out').textContent = `${e.target.value} %`; updateSpeedWarning(); });
$('#speed').addEventListener('change', (e) => { send({ cmd: 'set_speed', value: +e.target.value }); clearPlan(); });
$('#servo-on').addEventListener('click', () => send({ cmd: 'servo', on: true }));
$('#alarm-reset').addEventListener('click', () => send({ cmd: 'reset_alarm' }));
$$('[data-view]').forEach((b) => b.addEventListener('click', () => viewer.setView(b.dataset.view)));
$('#show-ghost').addEventListener('change', (e) => viewer.setGhostEnabled(e.target.checked));
$('#show-path').addEventListener('change', (e) => viewer.setPathEnabled(e.target.checked));
$('#show-ws').addEventListener('change', (e) => viewer.setWorkspaceEnabled(e.target.checked));

$$('.tabs button').forEach((b) => b.addEventListener('click', () => {
  $$('.tabs button').forEach((x) => x.classList.toggle('active', x === b));
  $$('.tab').forEach((t) => t.classList.toggle('hidden', t.id !== `tab-${b.dataset.tab}`));
  if (b.dataset.tab === 'log') { logUnread = 0; $('#log-badge').classList.add('hidden'); }
}));

// ---------------------------------------------------------------- move button (hold-to-move on the real robot)
$$('.move-btn').forEach((btn) => {
  btn.addEventListener('pointerdown', (e) => {
    if (btn.disabled || !planId) return;
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch { /* synthetic events have no capturable pointer */ }
    if (state.hold_required) startHolding(btn);
    send({ cmd: 'execute', plan_id: planId });
  });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) btn.addEventListener(ev, stopHolding);
});
function startHolding(btn) {
  stopHolding();
  btn.classList.add('holding');
  send({ cmd: 'hold' });
  holdTimer = setInterval(() => send({ cmd: 'hold' }), 100);
}
function stopHolding() {
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
  $$('.move-btn').forEach((b) => b.classList.remove('holding'));
}
window.addEventListener('blur', stopHolding);
document.addEventListener('visibilitychange', stopHolding);

// ---------------------------------------------------------------- jog
const jogRows = $('#jog-rows');
for (const n of ARM) {
  const [lo, hi] = LIMITS[n];
  jogRows.insertAdjacentHTML('beforeend', `
    <div class="jog-row" data-joint="${n}">
      <b>${n.toUpperCase()}</b>
      <input type="range" min="${lo}" max="${hi}" step="0.5" value="0">
      <input type="number" min="${lo}" max="${hi}" step="0.5" value="0">
      <button class="btn small" data-d="-1">−</button><button class="btn small" data-d="1">+</button>
      <button class="btn small zero" title="Set ${n.toUpperCase()} to 0°" aria-label="Set ${n.toUpperCase()} to 0°">&#x21BB;</button>
      <span class="now mono">now —</span>
    </div>`);
}
let jogTouched = false;
function jogTarget() {
  const t = {};
  $$('.jog-row').forEach((r) => (t[r.dataset.joint] = +r.querySelector('input[type=number]').value));
  return t;
}
function setJog(n, v) {
  const r = $(`.jog-row[data-joint="${n}"]`);
  const [lo, hi] = LIMITS[n];
  v = Math.max(lo, Math.min(hi, Math.round(v * 2) / 2));
  r.querySelector('input[type=range]').value = v;
  r.querySelector('input[type=number]').value = v;
}
function jogChanged() {
  jogTouched = true;
  clearPlan();
  send({ cmd: 'preview_joints', joints: jogTarget() });
}
$$('.jog-row').forEach((r) => {
  const n = r.dataset.joint;
  r.querySelector('input[type=range]').addEventListener('input', (e) => { setJog(n, +e.target.value); jogChanged(); });
  r.querySelector('input[type=number]').addEventListener('change', (e) => { setJog(n, +e.target.value); jogChanged(); });
  r.querySelectorAll('[data-d]').forEach((b) => b.addEventListener('click', () => {
    setJog(n, +r.querySelector('input[type=number]').value + jogStep * +b.dataset.d);
    jogChanged();
  }));
  r.querySelector('.zero').addEventListener('click', () => { setJog(n, 0); jogChanged(); });
});
$$('#jog-step button').forEach((b) => b.addEventListener('click', () => {
  jogStep = +b.dataset.step;
  $$('#jog-step button').forEach((x) => x.classList.toggle('active', x === b));
}));
function copyCurrentToJog() {
  if (!state.joints) return;
  ARM.forEach((n) => setJog(n, deg(state.joints[n] || 0)));
}
$('#jog-copy').addEventListener('click', () => { copyCurrentToJog(); clearPlan(); });
function updateJogNow() {
  if (!state.joints || state.joints.j1 === undefined) return;
  if (!jogTouched) copyCurrentToJog();
  $$('.jog-row').forEach((r) => (r.querySelector('.now').textContent = `now ${deg(state.joints[r.dataset.joint]).toFixed(1)}°`));
}
$('#jog-preview').addEventListener('click', () => send({ cmd: 'plan', kind: 'joints', joints: jogTarget() }));

// ---------------------------------------------------------------- move to point
$('#pt-copy').addEventListener('click', () => {
  if (!state.tool) return;
  ['x', 'y', 'z'].forEach((k, i) => ($(`#pt-${k}`).value = state.tool[i].toFixed(1)));
});
$('#pt-preview').addEventListener('click', () => send({ cmd: 'plan', kind: 'point', x: +$('#pt-x').value,
  y: +$('#pt-y').value, z: +$('#pt-z').value, down: $('#pt-down').checked }));
$('#named-home').addEventListener('click', () => send({ cmd: 'plan', kind: 'named', name: 'home' }));
$('#named-ready').addEventListener('click', () => send({ cmd: 'plan', kind: 'named', name: 'ready' }));

// ---------------------------------------------------------------- gripper
$('#grip-open').addEventListener('click', () => send({ cmd: 'gripper', close: false }));
$('#grip-close').addEventListener('click', () => send({ cmd: 'gripper', close: true }));

// ---------------------------------------------------------------- program
const EXAMPLE = `' Pick and place for the RV-2AJ twin (generic gripper)
10 DEF POS PPICK=(250.00,0.00,110.00,0.00,180.00,0.00)(6,0)
20 DEF POS PPLACE=(100.00,250.00,113.00,0.00,180.00,0.00)(6,0)
30 OVRD 30
40 SPD 50
50 HOPEN 1
60 MOV PPICK,-60
70 MVS PPICK
80 HCLOSE 1
90 DLY 0.3
100 MVS PPICK,-60
110 MOV PPLACE,-60
120 MVS PPLACE
130 HOPEN 1
140 DLY 0.3
150 MVS PPLACE,-60
160 END
`;
$('#prog-example').addEventListener('click', () => { $('#prog-text').value = EXAMPLE; programChanged(); });
$('#prog-file').addEventListener('change', async (e) => {
  const f = e.target.files[0];
  if (f) { $('#prog-text').value = await f.text(); programChanged(); }
  e.target.value = '';
});
$('#prog-text').addEventListener('input', programChanged);
function programChanged() {
  programChecked = null;
  $('#prog-preview').disabled = true;
  $('#prog-play').disabled = true;
  $('#prog-summary').textContent = '';
  $('#prog-issues').innerHTML = '';
}
$('#prog-check').addEventListener('click', () => send({ cmd: 'program_check', text: $('#prog-text').value,
  floor: $('#prog-floor').value }));
function showProgram(m) {
  if (!m.ok) { toast(m.message, true); return; }
  const errors = m.issues.filter((i) => i.severity === 'error').length;
  programChecked = errors === 0 ? m : null;
  $('#prog-summary').textContent = `${m.moves} moves · estimated cycle ${m.cycle_time.toFixed(1)} s · collisions ${m.collisions_checked ? 'checked' : 'NOT checked (MoveIt off)'}`;
  $('#prog-issues').innerHTML = m.issues.length
    ? m.issues.map((i) => `<tr><td class="sev-${i.severity}">${i.severity}</td><td class="mono">${esc(i.where)}</td><td><span class="mono">${esc(i.text)}</span><br>${esc(i.message)}</td></tr>`).join('')
    : '<tr class="ok"><td>✓ No problems found</td></tr>';
  $('#prog-preview').disabled = !m.frames.length;
  $('#prog-preview').onclick = () => viewer.showGhost(m.frames, { animate: true, seconds: Math.max(3, Math.min(m.cycle_time, 15)) });
  if (m.frames.length) $('#prog-preview').onclick();
  onState(state);
}
$('#prog-play').addEventListener('click', () => send({ cmd: 'program_play' }));
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// ---------------------------------------------------------------- workspace
$('#ws-show').addEventListener('click', () => {
  $('#ws-info').textContent = 'Computing…';
  send({ cmd: 'workspace', z: +$('#ws-z').value, pick_x: +$('#ws-px').value, pick_y: +$('#ws-py').value,
         ovrd: +$('#ws-ovrd').value, spd: +$('#ws-spd').value, step: +$('#ws-step').value });
});
function showWorkspace(m) {
  if (!m.ok) { toast(m.message, true); return; }
  const { lo, hi } = viewer.showWorkspace(m.cells, m.z, m.step);
  $('#show-ws').checked = true;
  viewer.setWorkspaceEnabled(true);
  $('#ws-legend').classList.remove('hidden');
  $('#ws-min').textContent = `${lo.toFixed(2)} s`;
  $('#ws-max').textContent = `${hi.toFixed(2)} s`;
  $('#ws-info').textContent = `${m.message}. Click two points on the map to estimate the cycle time between them.`;
  wsPick = null;
  viewer.setView('top');
}
viewer.onWorkspaceClick = (cell) => {
  if (!wsPick || wsPick.b) wsPick = { a: cell };
  else wsPick.b = cell;
  if (!wsPick.b) { $('#ws-info').textContent = `From ${fmtPt(cell)} — now click the second point.`; return; }
  send({ cmd: 'cycle', ax: wsPick.a[0], ay: wsPick.a[1], bx: wsPick.b[0], by: wsPick.b[1], z: +$('#ws-z').value,
         ovrd: +$('#ws-ovrd').value, spd: +$('#ws-spd').value });
};
const fmtPt = (c) => `(${c[0].toFixed(0)}, ${c[1].toFixed(0)})`;

// ---------------------------------------------------------------- log
function addLog(items) {
  const ul = $('#log');
  for (const it of items) {
    const li = document.createElement('li');
    li.className = it.level;
    li.textContent = `${it.time}  ${it.text}`;
    ul.prepend(li);
    if (it.level !== 'info') logUnread++;
  }
  while (ul.children.length > 400) ul.lastChild.remove();
  if (logUnread && !$('[data-tab=log]').classList.contains('active')) {
    $('#log-badge').textContent = logUnread;
    $('#log-badge').classList.remove('hidden');
  }
}
$('#log-clear').addEventListener('click', () => ($('#log').innerHTML = ''));
