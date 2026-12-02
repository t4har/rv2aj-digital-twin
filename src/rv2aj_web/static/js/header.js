// Top bar: connection / mode / MoveIt / readiness, speed, servo + alarm, control ownership, STOP;
// plus the login sheet and the typed REAL confirmation. Safety rules live on the server.
import { icon } from './icons.js';
import { t, tServer } from './i18n.js';
import { connect, forget, send } from './net.js';
import { emit, on, store } from './store.js';
import { $, $$, stopHolding, toast } from './ui.js';

const MODE_ICON = { sim: 'box', real: 'zap', mirror: 'eye', none: 'circle-dashed' };
let connState = 'closed';

function readiness(s) {
  if (!store.connected) return ['bad', 'ready.offline'];
  if (s.mode === 'NO ROBOT') return ['idle', 'ready.noRobot'];
  if (s.joints_age === null || s.joints_age === undefined || s.joints_age > 1.5) return ['bad', 'ready.noData'];
  if (s.job) return ['busy', `ready.${s.job}`];
  if (s.mode === 'REAL' && s.servo === false) return ['warn', 'ready.servoOff'];
  if (s.control === 'other') return ['idle', 'ready.other'];
  if (s.control !== 'you' || s.mode === 'MIRROR') return ['idle', 'ready.watching'];
  if (!s.moveit) return ['warn', 'moveit.off'];
  return ['ok', 'ready.ready'];
}

function renderConn() {
  const chip = $('#chip-conn');
  const map = { open: ['ok', 'status.online'], connecting: ['warn', 'status.connecting'], closed: ['bad', 'status.offline'] };
  const [state, key] = map[connState];
  chip.dataset.state = state;
  chip.querySelector('.chip-text').textContent = t(key);
}

function render() {
  const s = store.state;
  renderConn();
  const modeKey = { SIM: 'sim', MIRROR: 'mirror', REAL: 'real' }[s.mode] || 'none';
  const mode = $('#chip-mode');
  if (mode.dataset.mode !== modeKey || !mode.querySelector('.chip-icon').innerHTML) {
    mode.dataset.mode = modeKey;
    mode.querySelector('.chip-icon').innerHTML = icon(MODE_ICON[modeKey]);
  }
  mode.querySelector('.chip-text').textContent = s.mode ? t(`mode.${s.mode}`) : '—';
  mode.querySelector('.chip-sub').textContent = s.mode === 'SIM' && s.sim_kind ? t(`simkind.${s.sim_kind}`) : '';

  const mi = $('#chip-moveit');
  mi.dataset.state = s.moveit ? 'ok' : 'warn';
  mi.querySelector('.chip-text').textContent = t(s.moveit ? 'moveit.ready' : 'moveit.off');

  const [rs, rk] = readiness(s);
  const rd = $('#chip-ready');
  rd.dataset.state = rs;
  rd.querySelector('.chip-text').textContent = t(rk);

  const real = s.mode === 'REAL';
  document.body.classList.toggle('real', real);
  $('#real-banner').classList.toggle('hidden', !real);

  const mine = s.control === 'you';
  const ctl = $('#control-btn');
  ctl.disabled = s.control === 'other';
  ctl.classList.toggle('btn-secondary', mine);
  const ctlKey = mine ? 'control.release' : s.control === 'other' ? 'control.other' : 'control.take';
  const ctlIcon = mine ? 'lock-open' : 'lock';
  if (ctl.dataset.key !== ctlKey) {
    ctl.dataset.key = ctlKey;
    ctl.querySelector('.ctl-icon').innerHTML = icon(ctlIcon);
  }
  const ctlText = ctl.querySelector('.ctl-text');
  ctlText.dataset.i18n = ctlKey;
  ctlText.textContent = t(ctlKey);

  const sp = $('#speed');
  if (s.speed_max) sp.max = s.speed_max;
  if (document.activeElement !== sp && s.speed !== undefined) sp.value = s.speed;
  sp.disabled = !mine;
  updateSpeed();

  const servo = $('#chip-servo');
  servo.dataset.state = s.servo === true ? 'ok' : s.servo === false ? 'bad' : 'idle';
  servo.querySelector('.chip-text').textContent = t('servo.state', { s: t(s.servo === true ? 'servo.ON' : s.servo === false ? 'servo.OFF' : 'servo.unknown') });
  $$('#servo-on, #alarm-reset').forEach((b) => { b.disabled = !mine; });
}

function updateSpeed() {
  const sp = $('#speed');
  const v = +sp.value;
  sp.style.setProperty('--pct', `${((v - sp.min) / (sp.max - sp.min)) * 100}%`);
  $('#speed-out').textContent = `${v} %`;
  const warnAt = store.state.speed_warn;
  const fast = warnAt !== null && warnAt !== undefined && v > warnAt;
  $('#speed-wrap').classList.toggle('fast', fast);
  $('#speed-warn').classList.toggle('hidden', !fast);
}

export function initHeader() {
  // ---- login
  $('#login-form').addEventListener('submit', (e) => {
    e.preventDefault();
    const pw = $('#password').value.trim();
    sessionStorage.setItem('pw', pw);
    $('#login-error').textContent = t('login.connecting');
    connect(pw);
  });
  if (sessionStorage.getItem('pw')) connect(sessionStorage.getItem('pw'));

  on('t:login', (m) => {
    if (m.ok) {
      store.connected = true;
      connState = 'open';
      $('#login').classList.add('hidden');
      $('#login-error').textContent = '';
      renderConn();
    } else {
      forget();
      sessionStorage.removeItem('pw');
      $('#login').classList.remove('hidden');
      $('#login-error').textContent = tServer(m.message) || t('login.wrong');
      $('#password').select();
    }
  });
  on('conn', (c) => {
    connState = c === 'closed' ? 'closed' : connState === 'open' && c === 'connecting' ? 'connecting' : c;
    if (c === 'closed') {
      stopHolding();
      if (!$('#login').classList.contains('hidden')) $('#login-error').textContent = t('login.unreachable', { host: location.host });
    }
    render();
  });

  // ---- state
  let prevMode = null;
  on('t:state', (s) => {
    store.state = s;
    render();
    if (prevMode && prevMode !== s.mode) { emit('mode-changed', s.mode); toast(t('toast.modeChanged', { mode: t(`mode.${s.mode}`) }), 'warn'); }
    prevMode = s.mode;
  });

  // ---- control (typed REAL confirmation for the real robot)
  $('#control-btn').addEventListener('click', () => {
    if (store.state.control === 'you') send({ cmd: 'release_control' });
    else if (store.state.mode === 'REAL') openConfirm();
    else send({ cmd: 'take_control' });
  });
  const openConfirm = () => {
    $('#confirm-text').value = '';
    $('#confirm-real').classList.remove('hidden');
    $('#confirm-text').focus();
  };
  const closeConfirm = () => $('#confirm-real').classList.add('hidden');
  $('#confirm-form').addEventListener('submit', (e) => {
    e.preventDefault();
    send({ cmd: 'take_control', confirm: $('#confirm-text').value.trim() });
    closeConfirm();
  });
  $('#confirm-cancel').addEventListener('click', closeConfirm);
  $('#confirm-real').addEventListener('keydown', (e) => { if (e.key === 'Escape') closeConfirm(); });
  on('result:take_control', (m) => {
    if (!m.ok && m.message.startsWith('type REAL')) openConfirm();
    else if (!m.ok) toast(tServer(m.message), 'bad');
  });

  // ---- STOP: always available, no confirmation
  $('#stop-btn').addEventListener('click', () => { stopHolding(); send({ cmd: 'stop' }); });

  // ---- speed
  const sp = $('#speed');
  sp.addEventListener('input', updateSpeed);
  sp.addEventListener('change', () => { send({ cmd: 'set_speed', value: +sp.value }); emit('speed-changed', +sp.value); });
  on('result:set_speed', (m) => toast(tServer(m.message), !m.ok ? 'bad' : store.state.speed_warn != null && +sp.value > store.state.speed_warn ? 'warn' : 'info'));

  // ---- servo / alarm (real robot)
  $('#servo-on').addEventListener('click', () => send({ cmd: 'servo', on: true }));
  $('#alarm-reset').addEventListener('click', () => send({ cmd: 'reset_alarm' }));
  for (const cmd of ['servo', 'reset_alarm', 'stop']) {
    on(`result:${cmd}`, (m) => toast(tServer(m.message), m.ok ? (cmd === 'stop' ? 'warn' : 'ok') : 'bad'));
  }

  window.addEventListener('langchange', render);
  render();
}
