// The one WebSocket to the server: login, commands out, state / results / log in.
import { emit, store } from './store.js';

let sock = null;
let password = null;
let retry = null;

export function connect(pw) {
  password = pw;
  clearTimeout(retry);
  if (sock) { sock.onclose = null; sock.close(); }
  emit('conn', 'connecting');
  sock = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  sock.onopen = () => send({ cmd: 'login', password });
  sock.onmessage = (e) => {
    let m;
    try { m = JSON.parse(e.data); } catch { return; }
    emit(`t:${m.t}`, m);
    if (m.t === 'result') emit(`result:${m.cmd}`, m);
  };
  sock.onclose = () => {
    store.connected = false;
    emit('conn', 'closed');
    if (password) retry = setTimeout(() => connect(password), 1500);
  };
}

export function forget() {
  password = null;
  clearTimeout(retry);
}

// commands worth a line in the log ("You: ...")
const LOGGED = new Set(['take_control', 'release_control', 'set_speed', 'plan', 'execute', 'stop', 'servo',
  'reset_alarm', 'gripper', 'program_play', 'sequence_run']);

export function send(obj) {
  if (!sock || sock.readyState !== 1) return false;
  sock.send(JSON.stringify(obj));
  if (LOGGED.has(obj.cmd)) emit('sent', obj);
  return true;
}
