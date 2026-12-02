// Gripper: Open / Close through the server. The picture follows the finger joint the robot
// reports; the result line repeats what the server answered, nothing is assumed.
import { icon } from '../icons.js';
import { t, tServer } from '../i18n.js';
import { send } from '../net.js';
import { canGrip, on, store } from '../store.js';
import { $, $$, clock, toast } from '../ui.js';

const OPEN_M = 0.012;          // finger travel (m) when fully open
let pending = null;            // 'open' | 'close' while waiting for the answer
let last = null;               // { ok, message, time }

function paint() {
  const g = store.state.joints ? store.state.joints.gripper_finger_joint : undefined;
  const has = g !== undefined;
  const open = has ? Math.max(0, Math.min(1, g / OPEN_M)) : 0.5;
  const off = 10 + open * 34;   // px from the centre line to each finger centre
  $('#finger-l').setAttribute('transform', `translate(${110 - off} 0)`);
  $('#finger-r').setAttribute('transform', `translate(${110 + off} 0)`);
  const gap = $('#g-gap');
  gap.setAttribute('x1', 110 - off + 9);
  gap.setAttribute('x2', 110 + off - 9);
  gap.style.opacity = open > 0.05 ? 1 : 0;
  $('#gripper-text').textContent = !has ? t('grip.none') : g > OPEN_M / 2 ? t('grip.stateOpen') : t('grip.stateClosed');
  $('#gripper-width').textContent = has ? t('grip.width', { mm: (g * 2000).toFixed(1) }) : '';
  $('#grip-last').textContent = last ? t('grip.result', { what: tServer(last.message), time: last.time }) : '';
  const allowed = canGrip();
  $$('#grip-open, #grip-close').forEach((b) => {
    const mine = pending === (b.id === 'grip-open' ? 'open' : 'close');
    b.classList.toggle('pending', mine);
    b.disabled = !allowed || (!!pending && !mine);
    const ic = mine ? 'loader-circle' : b.id === 'grip-open' ? 'hand' : 'grab';
    if (b.dataset.ic !== ic) { b.querySelector('.icon').outerHTML = icon(ic); b.dataset.ic = ic; }
  });
}

export function initGripper() {
  const go = (close) => {
    pending = close ? 'close' : 'open';
    paint();
    if (!send({ cmd: 'gripper', close })) { pending = null; paint(); }
  };
  $('#grip-open').addEventListener('click', () => go(false));
  $('#grip-close').addEventListener('click', () => go(true));
  on('result:gripper', (m) => {
    pending = null;
    last = { ok: m.ok, message: m.message, time: clock() };
    if (!m.ok) toast(tServer(m.message), 'bad');
    paint();
  });
  on('conn', (c) => { if (c === 'closed') { pending = null; paint(); } });
  on('t:state', paint);
  window.addEventListener('langchange', paint);
}
