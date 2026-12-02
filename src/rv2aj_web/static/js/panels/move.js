// Move: flange to an X/Y/Z point (optionally tool straight down), and the named poses.
import { canMove, on, store } from '../store.js';
import { requestPlan } from '../motion.js';
import { $, $$ } from '../ui.js';

export function initMove() {
  $('#pt-copy').addEventListener('click', () => {
    if (!store.state.tool) return;
    ['x', 'y', 'z'].forEach((k, i) => { $(`#pt-${k}`).value = store.state.tool[i].toFixed(1); });
  });
  $('#pt-preview').addEventListener('click', () => requestPlan({
    kind: 'point', x: +$('#pt-x').value, y: +$('#pt-y').value, z: +$('#pt-z').value, down: $('#pt-down').checked }));
  $('#named-home').addEventListener('click', () => requestPlan({ kind: 'named', name: 'home' }));
  $('#named-ready').addEventListener('click', () => requestPlan({ kind: 'named', name: 'ready' }));
  on('t:state', (s) => {
    $$('#pt-preview, #named-home, #named-ready').forEach((b) => { b.disabled = !canMove(s) || !!s.job; });
    $('#pt-copy').disabled = !store.state.tool;
  });
}
