// 3D view of the twin: live robot, transparent preview ("ghost"), planned path, workspace map.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { STLLoader } from 'three/addons/STLLoader.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);   // ROS: z up

export class Viewer {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xeef1f4);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.05, 0, 0.3);
    this.setView('iso');

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xb0b8c4, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(1.5, -1.0, 2.5);
    this.scene.add(sun);
    const fill = new THREE.DirectionalLight(0xffffff, 0.6);
    fill.position.set(-1.5, 1.5, 1.0);
    this.scene.add(fill);

    const grid = new THREE.GridHelper(1.6, 16, 0x9aa4ae, 0xd3d8de);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);
    this.scene.add(new THREE.AxesHelper(0.12));

    this.loader = new STLLoader();
    this.geomCache = new Map();
    this.live = null;
    this.ghost = null;
    this.path = null;
    this.ws = null;
    this.wsCells = [];
    this.anim = null;
    this.onWorkspaceClick = null;

    new ResizeObserver(() => this.resize()).observe(container);
    this.renderer.domElement.addEventListener('click', (e) => this._click(e));
    this.resize();
    this.renderer.setAnimationLoop(() => this._frame());
  }

  resize() {
    const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  setView(name) {
    const t = this.controls.target;
    const views = { iso: [1.45, -1.2, 1.0], front: [2.0, 0, 0.4], side: [0, -2.0, 0.4], top: [-0.001, 0, 2.3] };   // tiny -x offset: robot front (+x) points up on screen
    const v = views[name] || views.iso;
    this.camera.position.set(t.x + v[0], t.y + v[1], v[2]);
    this.camera.lookAt(t);
    this.controls.update();
  }

  // ---- robot model -------------------------------------------------------------------------
  async buildRobot(visuals) {
    for (const r of [this.live, this.ghost]) if (r) this.scene.remove(r.root);
    this.live = await this._makeRobot(visuals, false);
    this.ghost = await this._makeRobot(visuals, true);
    this.ghost.root.visible = false;
    this.scene.add(this.live.root, this.ghost.root);
  }

  async _makeRobot(visuals, ghost) {
    const root = new THREE.Group();
    const links = {};
    const ghostMat = new THREE.MeshStandardMaterial({ color: 0x2f7be0, transparent: true, opacity: 0.28,
                                                      depthWrite: false, roughness: 0.6 });
    for (const v of visuals) {
      if (!links[v.link]) { links[v.link] = new THREE.Group(); root.add(links[v.link]); }
      const geom = await this._geometry(v);
      if (!geom) continue;
      const [r, g, b] = v.color;
      const mat = ghost ? ghostMat : new THREE.MeshStandardMaterial({ color: new THREE.Color(r, g, b),
                                                                       roughness: 0.55, metalness: 0.05 });
      const mesh = new THREE.Mesh(geom, mat);
      mesh.position.fromArray(v.origin.xyz);
      mesh.rotation.set(v.origin.rpy[0], v.origin.rpy[1], v.origin.rpy[2], 'ZYX');
      if (v.type === 'mesh') mesh.scale.fromArray(v.scale);
      links[v.link].add(mesh);
    }
    return { root, links };
  }

  async _geometry(v) {
    if (v.type === 'box') return new THREE.BoxGeometry(...v.size);
    if (v.type === 'sphere') return new THREE.SphereGeometry(v.radius, 24, 16);
    if (v.type === 'cylinder') {
      const g = new THREE.CylinderGeometry(v.radius, v.radius, v.length, 32);
      g.rotateX(Math.PI / 2);                       // URDF cylinders run along z
      return g;
    }
    if (v.type === 'mesh') {
      const url = v.url.replace(/^package:\/\//, '/pkg/');
      if (!this.geomCache.has(url)) {
        this.geomCache.set(url, this.loader.loadAsync(url).then((g) => { g.computeVertexNormals(); return g; })
          .catch(() => null));
      }
      return this.geomCache.get(url);
    }
    return null;
  }

  static _apply(robot, poses) {
    if (!robot || !poses) return;
    for (const [name, p] of Object.entries(poses)) {
      const g = robot.links[name];
      if (!g) continue;
      g.position.set(p[0], p[1], p[2]);
      g.quaternion.set(p[3], p[4], p[5], p[6]);
    }
  }

  setLive(poses) { Viewer._apply(this.live, poses); }

  // ---- preview ------------------------------------------------------------------------------
  showGhost(frames, { animate = false, seconds = 3, path = true } = {}) {
    if (!this.ghost || !frames || !frames.length) return;
    this.ghost.root.visible = this.ghostEnabled !== false;
    Viewer._apply(this.ghost, frames[frames.length - 1]);
    this.anim = animate && frames.length > 1 ? { frames, start: performance.now(), seconds } : null;
    if (this.path) { this.scene.remove(this.path); this.path = null; }
    if (path && frames.length > 1) {
      const pts = frames.map((f) => new THREE.Vector3(...(f.tcp || f.tool0).slice(0, 3)));
      this.path = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
                                 new THREE.LineBasicMaterial({ color: 0x1f5fbf }));
      this.path.visible = this.pathEnabled !== false;
      this.scene.add(this.path);
    }
  }

  hideGhost() {
    if (this.ghost) this.ghost.root.visible = false;
    this.anim = null;
    if (this.path) { this.scene.remove(this.path); this.path = null; }
  }

  setGhostEnabled(on) { this.ghostEnabled = on; if (!on && this.ghost) this.ghost.root.visible = false; }
  setPathEnabled(on) { this.pathEnabled = on; if (this.path) this.path.visible = on; }

  // ---- workspace map ------------------------------------------------------------------------
  showWorkspace(cells, zMm, stepMm) {
    this.clearWorkspace();
    const times = cells.map((c) => c[2]).filter((t) => t !== null);
    const lo = Math.min(...times), hi = Math.max(...times);
    const s = (stepMm / 1000) * 0.92;
    const mesh = new THREE.InstancedMesh(new THREE.PlaneGeometry(s, s),
                                         new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.75,
                                                                       side: THREE.DoubleSide }), cells.length);
    const m = new THREE.Matrix4(), color = new THREE.Color();
    cells.forEach((c, i) => {
      m.makeTranslation(c[0] / 1000, c[1] / 1000, zMm / 1000);
      mesh.setMatrixAt(i, m);
      mesh.setColorAt(i, c[2] === null ? color.set(0xb0b8c4) : viridis(1 - (c[2] - lo) / Math.max(hi - lo, 1e-6), color));
    });
    this.ws = mesh;
    this.wsCells = cells;
    this.ws.visible = this.wsEnabled !== false;
    this.scene.add(mesh);
    return { lo, hi };
  }

  clearWorkspace() { if (this.ws) { this.scene.remove(this.ws); this.ws = null; this.wsCells = []; } }
  setWorkspaceEnabled(on) { this.wsEnabled = on; if (this.ws) this.ws.visible = on; }

  _click(e) {
    if (!this.ws || !this.ws.visible || !this.onWorkspaceClick) return;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1,
                                        -((e.clientY - rect.top) / rect.height) * 2 + 1), this.camera);
    const hit = ray.intersectObject(this.ws)[0];
    if (hit && hit.instanceId !== undefined) this.onWorkspaceClick(this.wsCells[hit.instanceId]);
  }

  _frame() {
    if (this.anim) {
      const { frames, start, seconds } = this.anim;
      const k = ((performance.now() - start) / 1000 / seconds) % 1.25;   // short pause at the end
      Viewer._apply(this.ghost, frames[Math.min(frames.length - 1, Math.floor(Math.min(k, 1) * (frames.length - 1)))]);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}

// viridis colour map (t: 0..1)
const VIRIDIS = [[0.267, 0.005, 0.329], [0.231, 0.322, 0.545], [0.129, 0.569, 0.549], [0.369, 0.788, 0.384],
                 [0.993, 0.906, 0.144]];
export function viridis(t, out = new THREE.Color()) {
  t = Math.max(0, Math.min(1, t)) * (VIRIDIS.length - 1);
  const i = Math.min(VIRIDIS.length - 2, Math.floor(t)), f = t - i;
  const a = VIRIDIS[i], b = VIRIDIS[i + 1];
  return out.setRGB(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f);
}
