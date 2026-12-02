// Jog: one delta track per joint. The tick is where the joint is now, the thumb is the target,
// and the accent fill between them is the travel the next Move will make.
import { icon } from '../icons.js';
import { t } from '../i18n.js';
import { send } from '../net.js';
import { ARM, LIMITS, canMove, deg, on, store } from '../store.js';
import { clearPlan, requestPlan } from '../motion.js';
import { $, $$, clamp, fmt } from '../ui.js';

let step = 5;
let touched = false;        // until the user changes a target, targets follow the robot

const frac = (n, v) => { const [lo, hi] = LIMITS[n]; return (clamp(v, lo, hi) - lo) / (hi - lo); };

export function jogTarget() {
  const out = {};
  $$('#jog-rows .joint').forEach((r) => { out[r.dataset.joint] = +r.querySelector('.num-input').value; });
  return out;
}

function row(n) { return $(`#jog-rows .joint[data-joint="${n}"]`); }

function setJog(n, v) {
  const [lo, hi] = LIMITS[n];
  v = clamp(Math.round(v * 2) / 2, lo, hi);
  const r = row(n);
  r.querySelector('input[type=range]').value = v;
  r.querySelector('.num-input').value = v;
  paint(n);
}

function paint(n) {
  const r = row(n);
  const target = +r.querySelector('.num-input').value;
  const now = store.state.joints && store.state.joints[n] !== undefined ? deg(store.state.joints[n]) : null;
  const track = r.querySelector('.delta-track');
  const ft = frac(n, target);
  const fn = now === null ? ft : frac(n, now);
  track.style.setProperty('--now', fn);
  track.style.setProperty('--lo', Math.min(ft, fn));
  track.style.setProperty('--hi', Math.max(ft, fn));
  r.querySelector('.joint-now').textContent = now === null ? '' : t('jog.now', { v: fmt(now) });
  const delta = now === null ? 0 : target - now;
  const moved = Math.abs(delta) >= 0.25;
  r.classList.toggle('modified', moved);
  const badge = r.querySelector('.joint-delta');
  badge.hidden = !moved;
  badge.textContent = `${delta > 0 ? '+' : '−'}${Math.abs(delta).toFixed(1)}°`;
}

function changed() {
  touched = true;
  clearPlan();
  ARM.forEach(paint);
  send({ cmd: 'preview_joints', joints: jogTarget() });
}

export function copyCurrentToJog() {
  if (!store.state.joints || store.state.joints.j1 === undefined) return;
  ARM.forEach((n) => setJog(n, deg(store.state.joints[n] || 0)));
}

export function setJogTarget(q) {
  ARM.forEach((n, i) => setJog(n, q[i]));
  changed();
}

function build() {
  const box = $('#jog-rows');
  box.innerHTML = '';
  for (const n of ARM) {
    const [lo, hi] = LIMITS[n];
    const J = n.toUpperCase();
    box.insertAdjacentHTML('beforeend', `
      <div class="joint" data-joint="${n}">
        <div class="joint-head">
          <span class="joint-id">${J}</span>
          <span class="joint-name" data-i18n="joint.${n}">${t(`joint.${n}`)}</span>
          <span class="joint-delta num" hidden></span>
          <span class="joint-now num"></span>
        </div>
        <div class="joint-ctl">
          <button class="btn btn-icon btn-sm btn-ghost" data-d="-1">${icon('minus')}</button>
          <div class="delta-track" dir="ltr" style="--zero:${frac(n, 0)}">
            <span class="dt-rail"></span><span class="dt-zero"></span><span class="dt-fill"></span><span class="dt-now"></span>
            <input type="range" min="${lo}" max="${hi}" step="0.5" value="0" aria-label="${J}">
          </div>
          <button class="btn btn-icon btn-sm btn-ghost" data-d="1">${icon('plus')}</button>
          <input type="number" class="num-input" min="${lo}" max="${hi}" step="0.5" value="0" dir="ltr" aria-label="${J} (°)">
          <button class="btn btn-icon btn-sm btn-ghost zero">${icon('rotate-ccw')}</button>
        </div>
      </div>`);
  }
  labels();
  $$('#jog-rows .joint').forEach((r) => {
    const n = r.dataset.joint;
    r.querySelector('input[type=range]').addEventListener('input', (e) => { setJog(n, +e.target.value); changed(); });
    r.querySelector('.num-input').addEventListener('change', (e) => { setJog(n, +e.target.value); changed(); });
    r.querySelectorAll('[data-d]').forEach((b) => b.addEventListener('click', () => {
      setJog(n, +r.querySelector('.num-input').value + step * +b.dataset.d);
      changed();
    }));
    r.querySelector('.zero').addEventListener('click', () => { setJog(n, 0); changed(); });
  });
}

function labels() {
  $$('#jog-rows .joint').forEach((r) => {
    const J = r.dataset.joint.toUpperCase();
    const set = (sel, key) => { const b = r.querySelector(sel); const l = t(key, { j: J }); b.title = l; b.setAttribute('aria-label', l); };
    set('[data-d="-1"]', 'jog.minus');
    set('[data-d="1"]', 'jog.plus');
    set('.zero', 'jog.zero');
  });
}

export function initJog() {
  build();
  $$('#jog-step button').forEach((b) => b.addEventListener('click', () => {
    step = +b.dataset.step;
    $$('#jog-step button').forEach((x) => x.classList.toggle('active', x === b));
  }));
  $('#jog-copy').addEventListener('click', () => { copyCurrentToJog(); clearPlan(); ARM.forEach(paint); });
  $('#jog-preview').addEventListener('click', () => requestPlan({ kind: 'joints', joints: jogTarget() }));
  on('t:state', (s) => {
    if (!s.joints || s.joints.j1 === undefined) return;
    if (!touched) copyCurrentToJog();
    ARM.forEach(paint);
    $('#jog-preview').disabled = !canMove(s) || !!s.job;
  });
  window.addEventListener('langchange', () => { labels(); ARM.forEach(paint); });
}
