// RV-2AJ web twin: wires the modules together. Every safety rule is enforced by the server;
// this page presents state and sends requests.
import { hydrateIcons } from './icons.js';
import { getLang, setLang, t } from './i18n.js';
import { initTheme } from './theme.js';
import { Viewer } from './viewer.js';
import { initHeader } from './header.js';
import { initMotion } from './motion.js';
import { ARM, deg, on } from './store.js';
import { $, $$, fmt } from './ui.js';
import { initJog } from './panels/jog.js';
import { initMove } from './panels/move.js';
import { initGripper } from './panels/gripper.js';
import { initProgram, programShown } from './panels/program.js';
import { initMelfa } from './panels/melfa.js';
import { initWorkspace } from './panels/workspace.js';
import { initLog, logSeen } from './panels/log.js';

hydrateIcons();
setLang(getLang());
initTheme();
$$('.js-lang').forEach((sel) => sel.addEventListener('change', () => setLang(sel.value)));

const viewer = new Viewer($('#canvas-wrap'), $('#marker-labels'));
window.addEventListener('themechange', (e) => viewer.setTheme(e.detail));

// ---------------------------------------------------------------- robot model, live pose, telemetry
let modelVersion = 0;
let programLine = null;
on('t:model', (m) => { if (m.version !== modelVersion) { modelVersion = m.version; viewer.buildRobot(m.visuals); } });
on('t:ghost', (m) => viewer.showGhostPose(m.frames && m.frames[0]));
on('t:program_line', (m) => { programLine = m; });
on('t:state', (s) => {
  viewer.setLive(s.links);
  const j = s.joints || {};
  if (s.tool) {
    const [x, y, z, a, b] = s.tool;
    $('#ro-tool').textContent = `X ${fmt(x)}  Y ${fmt(y)}  Z ${fmt(z)}  A ${fmt(a)}  B ${fmt(b)}`;
    $('#ro-joints').textContent = ARM.map((n) => fmt(deg(j[n]))).join('  ');
  }
  const g = j.gripper_finger_joint;
  $('#ro-grip').textContent = g === undefined ? t('grip.tmNone') : g < 0.0005 ? t('grip.tmClosed') : t('grip.tmOpen', { mm: fmt(g * 2000) });
  if (!s.job) programLine = null;
  $('#ro-job').textContent = !s.job ? t('job.idle')
    : s.job === 'program' && programLine ? t('job.line', { where: programLine.where, text: programLine.text }) : t(`job.${s.job}`);
});

// ---------------------------------------------------------------- view toolbar
const setActiveView = (name) => $$('#view-seg button').forEach((b) => b.classList.toggle('active', b.dataset.view === name));
$$('#view-seg button').forEach((b) => b.addEventListener('click', () => { viewer.setView(b.dataset.view); setActiveView(b.dataset.view); }));
viewer.onViewChange = setActiveView;
function toggle(id, fn) {
  const b = $(id);
  const set = (v) => { b.setAttribute('aria-pressed', String(v)); fn(v); };
  b.addEventListener('click', () => set(b.getAttribute('aria-pressed') !== 'true'));
  return set;
}
toggle('#show-ghost', (v) => viewer.setGhostEnabled(v));
toggle('#show-path', (v) => viewer.setPathEnabled(v));
const setWs = toggle('#show-ws', (v) => viewer.setWorkspaceEnabled(v));

// ---------------------------------------------------------------- tabs
let current = 'jog';
function showTab(name) {
  current = name;
  $$('.tabbar [role=tab]').forEach((b) => {
    const on_ = b.dataset.tab === name;
    b.setAttribute('aria-selected', String(on_));
    b.tabIndex = on_ ? 0 : -1;
  });
  $$('.tab').forEach((p) => p.classList.toggle('hidden', p.id !== `tab-${name}`));
  programShown(name === 'program');
  if (name === 'log') logSeen();
}
$$('.tabbar [role=tab]').forEach((b) => b.addEventListener('click', () => showTab(b.dataset.tab)));
$('.tabbar').addEventListener('keydown', (e) => {
  if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
  const tabs = $$('.tabbar [role=tab]');
  const rtl = document.documentElement.dir === 'rtl';
  const step = (e.key === 'ArrowRight') !== rtl ? 1 : -1;
  const i = (tabs.findIndex((b) => b.dataset.tab === current) + step + tabs.length) % tabs.length;
  showTab(tabs[i].dataset.tab);
  tabs[i].focus();
});
on('goto-tab', showTab);

// Program tab: step builder or MELFA text
$$('#prog-mode button').forEach((b) => b.addEventListener('click', () => {
  const steps = b.dataset.pm === 'steps';
  $$('#prog-mode button').forEach((x) => x.classList.toggle('active', x === b));
  $('#pm-steps').hidden = !steps;
  $('#pm-melfa').hidden = steps;
  $('#foot-steps').hidden = !steps;
  $('#foot-melfa').hidden = steps;
}));

// ---------------------------------------------------------------- modules
initHeader();
initMotion(viewer);
initJog();
initMove();
initGripper();
initProgram(viewer);
initMelfa(viewer);
initWorkspace(viewer, setWs);
initLog(() => current === 'log');
showTab('jog');
