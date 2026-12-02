// Translations: English, French, Arabic (right to left). The choice is kept in localStorage and
// applied without reloading. Server messages are English text; the common ones are matched below
// and translated, anything else is shown as it came.
import en from './locales/en.js';
import fr from './locales/fr.js';
import ar from './locales/ar.js';

const LOCALES = { en, fr, ar };
const KEY = 'rv2aj.lang';
let lang = pickInitial();

function pickInitial() {
  const saved = localStorage.getItem(KEY);
  if (saved && LOCALES[saved]) return saved;
  const nav = (navigator.language || 'en').slice(0, 2);
  return LOCALES[nav] ? nav : 'en';
}

export const getLang = () => lang;
export const isRtl = () => lang === 'ar';

export function t(key, vars) {
  let s = LOCALES[lang][key];
  if (s === undefined) s = en[key];
  if (s === undefined) return key;
  return vars ? s.replace(/\{(\w+)\}/g, (_, k) => (vars[k] ?? '')) : s;
}

export function applyI18n(root = document) {
  root.querySelectorAll('[data-i18n]').forEach((el) => { el.textContent = t(el.dataset.i18n); });
  root.querySelectorAll('[data-i18n-html]').forEach((el) => { el.innerHTML = t(el.dataset.i18nHtml); });
  root.querySelectorAll('[data-i18n-title]').forEach((el) => { el.title = t(el.dataset.i18nTitle); });
  root.querySelectorAll('[data-i18n-aria]').forEach((el) => el.setAttribute('aria-label', t(el.dataset.i18nAria)));
  root.querySelectorAll('[data-i18n-ph]').forEach((el) => { el.placeholder = t(el.dataset.i18nPh); });
}

export function setLang(next) {
  if (!LOCALES[next]) return;
  lang = next;
  localStorage.setItem(KEY, next);
  document.documentElement.lang = next;
  document.documentElement.dir = next === 'ar' ? 'rtl' : 'ltr';
  applyI18n();
  document.querySelectorAll('.js-lang').forEach((s) => { s.value = next; });
  window.dispatchEvent(new CustomEvent('langchange', { detail: next }));
}

// English server message -> translation key; capture groups fill {1}, {2}, ...
const SERVER = [
  [/^take control first$/, 'srv.takeControl'],
  [/^another browser has control$/, 'srv.otherControl'],
  [/^type REAL to confirm control of the real robot$/, 'srv.typeReal'],
  [/^speed cap (\d+) %$/, 'srv.speed'],
  [/^speed (\d+) %: above (\d+) % the real arm moves fast\./, 'srv.speedFast'],
  [/^busy: (.+)$/, 'srv.busy'],
  [/^no joint states from the robot$/, 'srv.noJoints'],
  [/^cannot move in (.+) mode$/, 'srv.cannotMove'],
  [/^MoveIt \(move_group\) is not running$/, 'srv.noMoveit'],
  [/^preview ready: ([\d.]+) s at (\d+) %$/, 'srv.previewReady'],
  [/^no collision-free path/, 'srv.noPath'],
  [/^preview expired: preview again$/, 'srv.previewExpired'],
  [/^the robot moved since the preview: preview again$/, 'srv.movedSincePreview'],
  [/^hold the Move button to move the real robot$/, 'srv.holdMove'],
  [/^done$/, 'srv.done'],
  [/^stopped$/, 'srv.stopped'],
  [/^failed \(error (-?\d+)\)$/, 'srv.failedCode'],
  [/^opened$/, 'srv.opened'],
  [/^closed$/, 'srv.closed'],
  [/^no gripper controller$/, 'srv.noGripper'],
  [/^cannot use the gripper in (.+) mode$/, 'srv.gripperMode'],
  [/^driver servo service not available$/, 'srv.noServoSrv'],
  [/^only available on the real robot$/, 'srv.onlyReal'],
  [/^programs play in simulation only/, 'srv.simOnly'],
  [/^check the program first/, 'srv.checkFirst'],
  [/^program finished$/, 'srv.programFinished'],
  [/^check expired: check the program again$/, 'srv.checkExpired'],
  [/^the check found errors: fix them and check again$/, 'srv.checkErrors'],
  [/^the mode changed since the check: check again$/, 'srv.modeChanged'],
  [/^the speed changed since the check: check again$/, 'srv.speedChanged'],
  [/^collisions were not checked/, 'srv.noCollisionCheck'],
  [/^the robot moved since the check: check again$/, 'srv.movedSinceCheck'],
  [/^hold the Run button to run on the real robot$/, 'srv.holdRun'],
  [/^program checked: ([\d.]+) s at (\d+) %$/, 'srv.checked'],
  [/^(\d+) error\(s\)$/, 'srv.errors'],
  [/^(\d+) reachable points$/, 'srv.reachable'],
  [/^not reachable$/, 'srv.notReachable'],
  [/^Wrong password\./, 'srv.wrongPassword'],
  [/^please log in$/, 'srv.pleaseLogin'],
  [/^step (\d+): (.+)$/, 'srv.stepFailed', [2]],
  [/^the program has no steps$/, 'srv.noSteps'],
  [/^no gripper controller is running$/, 'srv.noGripperRunning'],
  [/^collision: (.+)$/, 'srv.collision'],
  [/^(J\d) would be (-?[\d.]+) deg \(range (-?\d+)\.\.(-?\d+)\)$/, 'srv.jointRange'],
  [/^\((-?[\d.]+), (-?[\d.]+), (-?[\d.]+)\) with B=.* is out of reach$/, 'srv.outOfReach'],
  [/^straight line breaks off at (\d+)%/, 'srv.lineBreaks'],
  [/^straight line needs a joint flip at (\d+)%/, 'srv.lineFlip'],
  [/^exported$/, 'srv.exported'],
  [/^servo on$/, 'srv.servoOn'],
  [/^servo off$/, 'srv.servoOff'],
  [/^alarm reset$/, 'srv.alarmReset'],
  [/^not connected$/, 'srv.notConnected'],
];

export function tServer(message) {
  if (!message) return '';
  for (const [re, key, nested = []] of SERVER) {
    const m = re.exec(message);
    if (!m) continue;
    const vars = {};
    m.slice(1).forEach((v, i) => { vars[i + 1] = nested.includes(i + 1) ? tServer(v) : v; });
    return t(key, vars);
  }
  return message;
}
