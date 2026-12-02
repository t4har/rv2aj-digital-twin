// Shared state and a tiny event bus between the modules of the page.
export const ARM = ['j1', 'j2', 'j3', 'j5', 'j6'];
export const LIMITS = { j1: [-150, 150], j2: [-60, 120], j3: [-110, 120], j5: [-90, 90], j6: [-200, 200] };
export const deg = (r) => (r * 180) / Math.PI;

export const store = {
  state: {},           // last 'state' broadcast from the server
  connected: false,
};

const bus = new EventTarget();
export const on = (name, fn) => bus.addEventListener(name, (e) => fn(e.detail));
export const emit = (name, detail) => bus.dispatchEvent(new CustomEvent(name, { detail }));

// what this browser may do right now (the server checks again; this only greys out controls)
export function canMove(s = store.state) {
  return s.control === 'you' && !!s.moveit && (s.mode === 'SIM' || s.mode === 'REAL');
}
export function canGrip(s = store.state) {
  return s.control === 'you' && (s.mode === 'SIM' || s.mode === 'REAL');
}
