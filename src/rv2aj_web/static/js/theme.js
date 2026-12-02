// Light / dark theme: kept in localStorage; follows the system until the user picks one.
import { icon } from './icons.js';
import { t } from './i18n.js';

const KEY = 'rv2aj.theme';

export const getTheme = () => document.documentElement.dataset.theme || 'light';

export function setTheme(theme, persist = true) {
  document.documentElement.dataset.theme = theme;
  if (persist) localStorage.setItem(KEY, theme);
  refreshButtons();
  window.dispatchEvent(new CustomEvent('themechange', { detail: theme }));
}

function refreshButtons() {
  const dark = getTheme() === 'dark';
  document.querySelectorAll('.js-theme').forEach((b) => {
    b.innerHTML = icon(dark ? 'sun' : 'moon');
    b.dataset.i18nAria = dark ? 'prefs.toLight' : 'prefs.toDark';
    b.setAttribute('aria-label', t(b.dataset.i18nAria));
    b.title = t(b.dataset.i18nAria);
  });
}

export function initTheme() {
  document.querySelectorAll('.js-theme').forEach((b) =>
    b.addEventListener('click', () => setTheme(getTheme() === 'dark' ? 'light' : 'dark')));
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', (e) => {
    if (!localStorage.getItem(KEY)) setTheme(e.matches ? 'dark' : 'light', false);
  });
  window.addEventListener('langchange', refreshButtons);
  refreshButtons();
}
