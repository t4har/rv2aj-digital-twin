// MELFA text programs (Program tab, second view): check every line, preview, play in simulation.
import { icon } from '../icons.js';
import { t, tServer } from '../i18n.js';
import { send } from '../net.js';
import { emit, on, store } from '../store.js';
import { $, esc, fmt, toast } from '../ui.js';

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

let viewer = null;
let checked = null;

function changed() {
  checked = null;
  $('#prog-preview').disabled = true;
  $('#prog-summary').textContent = '';
  $('#prog-issues').innerHTML = '';
  render();
}

function render() {
  const s = store.state;
  $('#prog-play').disabled = !(s.control === 'you' && s.mode === 'SIM' && checked && !s.job);
}

function show(m) {
  if (!m.ok) { toast(tServer(m.message), 'bad'); return; }
  const errors = m.issues.filter((i) => i.severity === 'error').length;
  checked = errors === 0 ? m : null;
  $('#prog-summary').textContent = t('melfa.summary', { moves: m.moves, t: fmt(m.cycle_time, 1),
    c: t(m.collisions_checked ? 'run.collisions' : 'run.noCollisions') });
  $('#prog-issues').innerHTML = m.issues.length
    ? m.issues.map((i) => `<li class="issue ${i.severity}"><span class="sev">${t(`sev.${i.severity}`)}</span><span><code>${esc(i.where)}</code> <code>${esc(i.text)}</code><br>${esc(tServer(i.message))}</span></li>`).join('')
    : `<li class="issue ok">${icon('circle-check')}${t('melfa.ok')}</li>`;
  $('#prog-preview').disabled = !m.frames.length;
  $('#prog-preview').onclick = () => {
    viewer.showPreview(m.frames, { seconds: Math.max(3, Math.min(m.cycle_time, 15)) });
    emit('preview-shown', 'melfa');
  };
  if (m.frames.length) $('#prog-preview').onclick();
  render();
}

export function initMelfa(v) {
  viewer = v;
  $('#prog-example').addEventListener('click', () => { $('#prog-text').value = EXAMPLE; changed(); });
  $('#prog-file').addEventListener('change', async (e) => {
    const f = e.target.files[0];
    if (f) { $('#prog-text').value = await f.text(); changed(); }
    e.target.value = '';
  });
  $('#prog-text').addEventListener('input', changed);
  $('#prog-check').addEventListener('click', () => send({ cmd: 'program_check', text: $('#prog-text').value, floor: $('#prog-floor').value }));
  $('#prog-play').addEventListener('click', () => send({ cmd: 'program_play' }));
  on('result:program_check', show);
  on('result:program_play', (m) => { toast(tServer(m.message), m.ok ? 'ok' : 'bad'); viewer.hidePreview(); });
  on('t:state', render);
}
