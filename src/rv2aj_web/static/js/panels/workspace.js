// Workspace: tool-down reachable area at a height, coloured by pick-and-place cycle time.
import { t, tServer } from '../i18n.js';
import { send } from '../net.js';
import { on } from '../store.js';
import { $, fmt, toast } from '../ui.js';

let pick = null;
let viewer = null;
const pt = (c) => `(${fmt(c[0], 0)}, ${fmt(c[1], 0)})`;

export function initWorkspace(v, setWsToggle) {
  viewer = v;
  $('#ws-show').addEventListener('click', () => {
    $('#ws-info').textContent = t('ws.computing');
    $('#ws-show').classList.add('pending');
    send({ cmd: 'workspace', z: +$('#ws-z').value, pick_x: +$('#ws-px').value, pick_y: +$('#ws-py').value,
           ovrd: +$('#ws-ovrd').value, spd: +$('#ws-spd').value, step: +$('#ws-step').value });
  });
  on('result:workspace', (m) => {
    $('#ws-show').classList.remove('pending');
    if (!m.ok) { toast(tServer(m.message), 'bad'); $('#ws-info').textContent = ''; return; }
    const { lo, hi } = viewer.showWorkspace(m.cells, m.z, m.step);
    setWsToggle(true);
    $('#ws-legend').classList.remove('hidden');
    $('#ws-min').textContent = `${fmt(lo, 2)} s`;
    $('#ws-max').textContent = `${fmt(hi, 2)} s`;
    $('#ws-info').textContent = `${tServer(m.message)}. ${t('ws.click')}`;
    pick = null;
    viewer.setView('top');
  });
  viewer.onWorkspaceClick = (cell) => {
    if (!pick || pick.b) pick = { a: cell };
    else pick.b = cell;
    if (!pick.b) { $('#ws-info').textContent = t('ws.from', { p: pt(cell) }); return; }
    send({ cmd: 'cycle', ax: pick.a[0], ay: pick.a[1], bx: pick.b[0], by: pick.b[1], z: +$('#ws-z').value,
           ovrd: +$('#ws-ovrd').value, spd: +$('#ws-spd').value });
  };
  on('result:cycle', (m) => {
    $('#ws-info').textContent = m.ok && pick && pick.b
      ? t('ws.cycle', { a: pt(pick.a), b: pt(pick.b), msg: tServer(m.message) }) : tServer(m.message);
  });
}
