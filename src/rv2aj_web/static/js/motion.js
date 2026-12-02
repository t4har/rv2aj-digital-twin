// Preview -> Move for single moves (Jog and Move tabs): the server plans, the page shows the
// preview, and only a held (real robot) or pressed (simulation) Move button executes that plan.
import { t, tServer } from './i18n.js';
import { send } from './net.js';
import { canMove, emit, on, store } from './store.js';
import { $$, bindHoldButton, stopHolding, toast } from './ui.js';

let viewer = null;
let plan = null;          // { id, duration }

export function requestPlan(payload) {
  send({ cmd: 'plan', ...payload });
}

export function clearPlan() {
  if (plan) viewer.hidePreview();
  plan = null;
  render();
}

function render() {
  const s = store.state;
  const hold = !!s.hold_required;
  $$('.move-btn').forEach((b) => {
    if (b.classList.contains('holding')) return;          // never touch a button that is being held
    b.disabled = !plan || !canMove(s);
    const label = b.querySelector('.hold-label');
    const key = plan ? (hold ? 'action.holdT' : 'action.moveT') : (hold ? 'action.hold' : 'action.move');
    label.textContent = t(key, { s: plan ? plan.duration.toFixed(1) : '' });
  });
}

export function initMotion(v) {
  viewer = v;
  $$('.move-btn').forEach((btn) => {
    bindHoldButton(btn, () => {
      if (!plan) return;
      btn.querySelector('.hold-label').textContent = t(store.state.hold_required ? 'action.moving' : 'action.movingSim');
      send({ cmd: 'execute', plan_id: plan.id });
    }, () => (plan ? plan.duration : 2));
  });

  on('result:plan', (m) => {
    if (m.ok) {
      plan = { id: m.plan_id, duration: m.duration };
      viewer.showPreview(m.frames, { seconds: Math.max(1.5, Math.min(m.duration, 6)) });
      emit('preview-shown', 'move');
      toast(tServer(m.message), 'info');
    } else {
      plan = null;
      toast(tServer(m.message), 'bad');
    }
    render();
  });
  on('result:execute', (m) => {
    stopHolding();
    $$('.move-btn').forEach((b) => b.classList.remove('holding'));
    plan = null;
    viewer.hidePreview();
    toast(m.ok ? t('toast.moveDone') : `${t('action.move')}: ${tServer(m.message)}`, m.ok ? 'ok' : 'bad');
    render();
  });
  // a program preview took over the 3D view: this plan is no longer what the page shows
  on('preview-shown', (who) => { if (who !== 'move' && plan) { plan = null; render(); } });
  on('t:state', render);
  on('mode-changed', clearPlan);
  on('speed-changed', clearPlan);
  window.addEventListener('langchange', render);
  render();
}
