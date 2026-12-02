// Log: robot / driver / controller messages from the server, plus this page's own commands and
// their results ("You"), newest first, with severity and time.
import { icon } from '../icons.js';
import { t, tServer } from '../i18n.js';
import { on } from '../store.js';
import { $, $$, clock, esc } from '../ui.js';

const LEVEL_ICON = { info: 'info', ok: 'circle-check', warn: 'triangle-alert', error: 'circle-x' };
const FEEDBACK = new Set(['execute', 'gripper', 'servo', 'reset_alarm', 'sequence_run', 'program_play', 'take_control', 'stop']);
let unread = 0;
let isActive = () => false;

function add(level, text, time, you = false) {
  const ol = $('#log');
  const li = document.createElement('li');
  li.className = `lv-${level}`;
  li.innerHTML = `<time>${esc(time)}</time>${icon(LEVEL_ICON[level] || 'info')}<span class="txt">${you ? `<span class="src">${esc(t('log.you'))}</span>` : ''}${esc(text)}</span>`;
  ol.prepend(li);
  while (ol.children.length > 500) ol.lastChild.remove();
  $('#log-empty').hidden = true;
  if ((level === 'warn' || level === 'error') && !isActive()) {
    unread += 1;
    $('#log-badge').textContent = unread > 99 ? '99+' : unread;
    $('#log-badge').classList.remove('hidden');
  }
}

function describe(m) {
  if (m.cmd === 'set_speed') return t('cmd.set_speed', { v: m.value });
  if (m.cmd === 'gripper') return t(m.close ? 'step.close' : 'step.open');
  return t(`cmd.${m.cmd}`);
}

export function initLog(activeFn) {
  isActive = activeFn;
  on('t:log', (m) => m.items.forEach((it) => add(it.level, tServer(it.text), it.time)));
  on('sent', (m) => add('info', describe(m), clock(), true));
  for (const cmd of FEEDBACK) {
    on(`result:${cmd}`, (m) => {
      if (!m.message && m.ok) return;
      const what = t(`cmd.${cmd}`);
      add(m.ok ? 'ok' : 'error', t(m.ok ? 'log.ok' : 'log.fail', { what, msg: tServer(m.message) }), clock(), true);
    });
  }
  $$('#log-filter button').forEach((b) => b.addEventListener('click', () => {
    $$('#log-filter button').forEach((x) => x.classList.toggle('active', x === b));
    $('#log').dataset.filter = b.dataset.filter;
  }));
  $('#log-clear').addEventListener('click', () => { $('#log').innerHTML = ''; $('#log-empty').hidden = false; });
}

export function logSeen() {
  unread = 0;
  $('#log-badge').classList.add('hidden');
}
