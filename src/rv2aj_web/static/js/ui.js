// Small DOM helpers, toasts, and the hold-to-move button behaviour shared by Move and Run.
import { icon } from './icons.js';
import { send } from './net.js';
import { store } from './store.js';

export const $ = (sel, root = document) => root.querySelector(sel);
export const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];
export const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
export const fmt = (v, d = 1) => {
  if (v === null || v === undefined || Number.isNaN(+v)) return '—';
  const s = Number(v).toFixed(d);
  return /^-0\.?0*$/.test(s) ? s.slice(1) : s;           // no "-0.0"
};
export const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
export const clock = () => new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false });

// ---------------------------------------------------------------- toasts
const KIND_ICON = { ok: 'circle-check', info: 'info', warn: 'triangle-alert', bad: 'circle-x' };
export function toast(text, kind = 'info') {
  if (!text) return;
  const box = $('#toasts');
  const el = document.createElement('div');
  el.className = `toast ${kind}`;
  el.setAttribute('role', kind === 'bad' ? 'alert' : 'status');
  el.innerHTML = `${icon(KIND_ICON[kind] || 'info')}<span>${esc(text)}</span>`;
  box.prepend(el);
  while (box.children.length > 4) box.lastChild.remove();
  setTimeout(() => {
    el.classList.add('out');
    el.addEventListener('animationend', () => el.remove(), { once: true });
    setTimeout(() => el.remove(), 400);
  }, kind === 'bad' ? 7000 : kind === 'warn' ? 5000 : 3200);
}

// ---------------------------------------------------------------- hold-to-move
// On the real robot the server only moves while this page keeps sending 'hold' (every 100 ms).
// Letting go, losing focus, hiding the tab or losing the connection stops the messages, and the
// server then switches the servos off and cancels the motion.
let holdTimer = null;

export function startHolding(btn, expectedSeconds) {
  stopHolding();
  btn.style.setProperty('--hold-ms', `${Math.max(300, (expectedSeconds || 2) * 1000)}ms`);
  btn.classList.add('holding');
  send({ cmd: 'hold' });
  holdTimer = setInterval(() => send({ cmd: 'hold' }), 100);
}

export function stopHolding() {
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
  $$('.hold-btn.holding').forEach((b) => b.classList.remove('holding'));
}

export const isHolding = () => holdTimer !== null;

window.addEventListener('blur', stopHolding);
document.addEventListener('visibilitychange', stopHolding);

// start(): sends the command (execute / sequence_run). getSeconds(): expected duration for the fill.
export function bindHoldButton(btn, start, getSeconds) {
  const begin = () => {
    if (store.state.hold_required) startHolding(btn, getSeconds());
    else btn.classList.add('holding');
    start();
  };
  btn.addEventListener('pointerdown', (e) => {
    if (btn.disabled || e.button > 0) return;
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch { /* synthetic events have no capturable pointer */ }
    btn.focus({ preventScroll: true });
    begin();
  });
  // real robot: stop sending 'hold' (the server stops the arm); simulation: the move just runs on
  const end = () => { if (holdTimer) stopHolding(); else btn.classList.remove('holding'); };
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) btn.addEventListener(ev, end);
  btn.addEventListener('keydown', (e) => {
    if ((e.key === ' ' || e.key === 'Enter') && !e.repeat && !btn.disabled) { e.preventDefault(); begin(); }
  });
  btn.addEventListener('keyup', (e) => { if (e.key === ' ' || e.key === 'Enter') end(); });
  btn.addEventListener('blur', end);
  btn.addEventListener('contextmenu', (e) => e.preventDefault());
}

export function download(filename, text, type = 'text/plain') {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = Object.assign(document.createElement('a'), { href: url, download: filename });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
