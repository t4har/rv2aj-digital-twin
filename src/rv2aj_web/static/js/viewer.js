// 3D view of the twin: live robot, transparent preview ("ghost") with its path, program waypoints,
// workspace map. Same model, frames and coordinates as before (ROS base_link, metres, z up).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { STLLoader } from 'three/addons/STLLoader.js';
import { RoomEnvironment } from 'three/addons/RoomEnvironment.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);   // ROS: z up
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const VIEWS = { iso: [1.45, -1.2, 1.0], front: [2.0, 0, 0.4], side: [0, -2.0, 0.4], top: [-0.001, 0, 2.3] };  // tiny -x: robot front (+x) up on screen

const THEMES = {
  light: { grid: [0.36, 0.42, 0.5], gridOpacity: 0.55, shadow: 0.18, env: 0.55, accent: 0x0a66f5, go: 0x16a05c, marker: 0xffffff, path: 0x0a66f5 },
  dark: { grid: [0.62, 0.68, 0.76], gridOpacity: 0.32, shadow: 0.45, env: 0.38, accent: 0x3d8bff, go: 0x1fae67, marker: 0xe9edf2, path: 0x5b9dff },
};

const GRID_VERT = `
varying vec3 vPos;
void main() { vPos = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`;
const GRID_FRAG = `
uniform vec3 uColor; uniform float uOpacity;
varying vec3 vPos;
float line(vec2 p, float size, float width) {
  vec2 c = p / size;
  vec2 g = abs(fract(c - 0.5) - 0.5) / (fwidth(c) * width);
  return 1.0 - min(min(g.x, g.y), 1.0);
}
void main() {
  float minor = line(vPos.xy, 0.05, 1.0) * 0.35;
  float major = line(vPos.xy, 0.25, 1.3);
  float d = length(vPos.xy);
  float fade = 1.0 - smoothstep(0.45, 1.5, d);
  float a = max(minor, major) * fade * uOpacity;
  if (a < 0.004) discard;
  gl_FragColor = vec4(uColor, a);
}`;

const easeOut = (k) => 1 - Math.pow(1 - k, 3);

export class Viewer {
  constructor(container, labelLayer) {
    this.container = container;
    this.labelLayer = labelLayer;
    const r = this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
    r.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    r.setClearColor(0x000000, 0);
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.05;
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(r.domElement);

    this.scene = new THREE.Scene();
    const pmrem = new THREE.PMREMGenerator(r);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

    this.camera = new THREE.PerspectiveCamera(38, 1, 0.01, 20);
    this.controls = new OrbitControls(this.camera, r.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.09;
    this.controls.target.set(0.05, 0, 0.3);
    this.controls.addEventListener('start', () => { this.camAnim = null; this.onViewChange?.(null); });
    this.setView('iso', false);

    this.hemi = new THREE.HemisphereLight(0xffffff, 0x8a96a6, 0.55);
    this.scene.add(this.hemi);
    const key = this.key = new THREE.DirectionalLight(0xffffff, 1.9);
    key.position.set(1.2, -0.9, 2.4);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    Object.assign(key.shadow.camera, { left: -0.9, right: 0.9, top: 0.9, bottom: -0.9, near: 0.5, far: 5 });
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.015;
    this.scene.add(key);
    const fill = new THREE.DirectionalLight(0xdfe8ff, 0.45);
    fill.position.set(-1.6, 1.3, 1.0);
    this.scene.add(fill);

    this.shadowMat = new THREE.ShadowMaterial({ opacity: 0.18 });
    const catcher = new THREE.Mesh(new THREE.PlaneGeometry(4, 4), this.shadowMat);
    catcher.receiveShadow = true;
    this.scene.add(catcher);
    this.gridMat = new THREE.ShaderMaterial({ vertexShader: GRID_VERT, fragmentShader: GRID_FRAG, transparent: true, depthWrite: false,
                                              uniforms: { uColor: { value: new THREE.Vector3() }, uOpacity: { value: 0.5 } } });
    const grid = new THREE.Mesh(new THREE.PlaneGeometry(3.2, 3.2), this.gridMat);
    grid.position.z = 0.0005;
    grid.renderOrder = -1;
    this.scene.add(grid);
    const axes = new THREE.AxesHelper(0.12);
    axes.position.z = 0.001;
    this.scene.add(axes);

    this.loader = new STLLoader();
    this.geomCache = new Map();
    this.live = null;
    this.ghost = null;
    this.path = null;
    this.anim = null;
    this.camAnim = null;
    this.ws = null;
    this.wsCells = [];
    this.markers = [];
    this.markerGroup = new THREE.Group();
    this.scene.add(this.markerGroup);
    this.ghostEnabled = true;
    this.pathEnabled = true;
    this.wsEnabled = false;
    this.onWorkspaceClick = null;
    this.onMarkerClick = null;
    this.onViewChange = null;
    this.onPreviewStep = null;

    this.ghostMat = new THREE.MeshPhysicalMaterial({ transparent: true, opacity: 0.3, roughness: 0.25, metalness: 0,
                                                     clearcoat: 1, depthWrite: false });
    this.pathMat = new THREE.MeshBasicMaterial({ toneMapped: false });
    this.setTheme(document.documentElement.dataset.theme || 'light');

    new ResizeObserver(() => this.resize()).observe(container);
    let down = null;
    r.domElement.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
    r.domElement.addEventListener('pointerup', (e) => {
      if (down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 5) this._click(e);
      down = null;
    });
    this.resize();
    r.setAnimationLoop(() => this._frame());
  }

  setTheme(name) {
    const th = THEMES[name] || THEMES.light;
    this.theme = th;
    this.gridMat.uniforms.uColor.value.set(...th.grid);
    this.gridMat.uniforms.uOpacity.value = th.gridOpacity;
    this.shadowMat.opacity = th.shadow;
    this.scene.environmentIntensity = th.env;
    this.ghostMat.color.set(th.accent);
    this.pathMat.color.set(th.path);
    this._styleMarkers();
  }

  resize() {
    const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  setView(name, animate = true) {
    const t = this.controls.target;
    const v = VIEWS[name] || VIEWS.iso;
    const to = new THREE.Vector3(t.x + v[0], t.y + v[1], v[2]);
    if (!animate || reducedMotion.matches) {
      this.camera.position.copy(to);
      this.camera.lookAt(t);
      this.controls.update();
      return;
    }
    this.camAnim = { from: this.camera.position.clone(), to, start: performance.now(), ms: 520 };
  }

  // ---- robot model -------------------------------------------------------------------------
  async buildRobot(visuals) {
    for (const rb of [this.live, this.ghost]) if (rb) this.scene.remove(rb.root);
    this.live = await this._makeRobot(visuals, false);
    this.ghost = await this._makeRobot(visuals, true);
    this.ghost.root.visible = false;
    this.scene.add(this.live.root, this.ghost.root);
  }

  async _makeRobot(visuals, ghost) {
    const root = new THREE.Group();
    const links = {};
    for (const v of visuals) {
      if (!links[v.link]) { links[v.link] = new THREE.Group(); root.add(links[v.link]); }
      const geom = await this._geometry(v);
      if (!geom) continue;
      const [cr, cg, cb] = v.color;
      const mat = ghost ? this.ghostMat : new THREE.MeshPhysicalMaterial({
        color: new THREE.Color().setRGB(cr, cg, cb, THREE.SRGBColorSpace),
        roughness: 0.4, metalness: 0.12, clearcoat: 0.6, clearcoatRoughness: 0.25 });
      const mesh = new THREE.Mesh(geom, mat);
      mesh.position.fromArray(v.origin.xyz);
      mesh.rotation.set(v.origin.rpy[0], v.origin.rpy[1], v.origin.rpy[2], 'ZYX');
      if (v.type === 'mesh') mesh.scale.fromArray(v.scale);
      if (!ghost) { mesh.castShadow = true; mesh.receiveShadow = true; }
      links[v.link].add(mesh);
    }
    return { root, links };
  }

  async _geometry(v) {
    if (v.type === 'box') return new THREE.BoxGeometry(...v.size);
    if (v.type === 'sphere') return new THREE.SphereGeometry(v.radius, 32, 20);
    if (v.type === 'cylinder') {
      const g = new THREE.CylinderGeometry(v.radius, v.radius, v.length, 40);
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

  // ---- preview: ghost robot + tool path ------------------------------------------------------
  // frames: link poses; times (s from start) and steps (program step per frame) are optional.
  showPreview(frames, { seconds = 3, times = null, steps = null, loop = true } = {}) {
    if (!this.ghost || !frames || !frames.length) return;
    this.ghost.root.visible = this.ghostEnabled;
    Viewer._apply(this.ghost, frames[frames.length - 1]);
    const total = times ? Math.max(times[times.length - 1], 0.5) : seconds;
    this.anim = frames.length > 1 && !reducedMotion.matches
      ? { frames, times, steps, total, start: performance.now(), loop, lastStep: null } : null;
    this.preview = { frames, steps };
    this._setPath(frames);
  }

  showGhostPose(frame) {
    if (!this.ghost || !frame) return;
    this.anim = null;
    this.ghost.root.visible = this.ghostEnabled;
    Viewer._apply(this.ghost, frame);
  }

  // freeze the preview at the end of one program step (when a step is selected)
  showPreviewStep(step) {
    const p = this.preview;
    if (!p || !p.steps) return false;
    let idx = -1;
    p.steps.forEach((s, i) => { if (s === step) idx = i; });
    if (idx < 0) return false;
    this.showGhostPose(p.frames[idx]);
    return true;
  }

  // keep the planned path but hide the moving preview robot (while the real one runs it)
  hideGhost() {
    if (this.ghost) this.ghost.root.visible = false;
    this.anim = null;
  }

  hidePreview() {
    if (this.ghost) this.ghost.root.visible = false;
    this.anim = null;
    this.preview = null;
    this._setPath(null);
  }

  _setPath(frames) {
    if (this.path) { this.scene.remove(this.path); this.path.geometry.dispose(); this.path = null; }
    if (!frames || frames.length < 2) return;
    const pts = [];
    for (const f of frames) {
      const p = new THREE.Vector3(...(f.tcp || f.tool0).slice(0, 3));
      if (!pts.length || pts[pts.length - 1].distanceTo(p) > 0.0005) pts.push(p);
    }
    if (pts.length < 2) return;
    const curve = new THREE.CatmullRomCurve3(pts, false, 'catmullrom', 0);
    const geom = new THREE.TubeGeometry(curve, Math.min(800, pts.length * 4), 0.0022, 8, false);
    this.path = new THREE.Mesh(geom, this.pathMat);
    this.path.visible = this.pathEnabled;
    this.scene.add(this.path);
  }

  setGhostEnabled(on) { this.ghostEnabled = on; if (this.ghost && !on) this.ghost.root.visible = false; if (on && this.preview && this.ghost) this.ghost.root.visible = true; }
  setPathEnabled(on) { this.pathEnabled = on; if (this.path) this.path.visible = on; }

  // ---- program waypoints ----------------------------------------------------------------------
  // items: [{ step, label, pos: [x, y, z] mm }]
  setMarkers(items) {
    for (const m of this.markers) { this.markerGroup.remove(m.mesh); m.el.remove(); }
    this.markers = items.map((it) => {
      const mesh = new THREE.Mesh(new THREE.SphereGeometry(0.0085, 24, 16),
                                  new THREE.MeshPhysicalMaterial({ roughness: 0.2, clearcoat: 1, metalness: 0 }));
      mesh.position.set(it.pos[0] / 1000, it.pos[1] / 1000, it.pos[2] / 1000);
      mesh.userData.step = it.step;
      this.markerGroup.add(mesh);
      const el = document.createElement('span');
      el.className = 'marker-label';
      el.textContent = it.label;
      this.labelLayer.append(el);
      return { ...it, mesh, el };
    });
    this._styleMarkers();
  }

  setMarkerState({ selected = this.markerSel, running = this.markerRun } = {}) {
    this.markerSel = selected;
    this.markerRun = running;
    this._styleMarkers();
  }

  setMarkersVisible(on) { this.markerGroup.visible = on; this.labelLayer.hidden = !on; }

  _styleMarkers() {
    const th = this.theme;
    if (!th) return;
    for (const m of this.markers) {
      const sel = m.step === this.markerSel, run = m.step === this.markerRun;
      m.mesh.material.color.set(run ? th.go : sel ? th.accent : th.marker);
      m.mesh.scale.setScalar(sel || run ? 1.45 : 1);
      m.el.classList.toggle('selected', sel && !run);
      m.el.classList.toggle('running', run);
    }
  }

  _placeLabels() {
    if (!this.markers.length || this.labelLayer.hidden) return;
    const w = this.container.clientWidth, h = this.container.clientHeight;
    const v = new THREE.Vector3();
    for (const m of this.markers) {
      v.copy(m.mesh.position).project(this.camera);
      m.el.style.left = `${((v.x + 1) / 2) * w}px`;
      m.el.style.top = `${((1 - v.y) / 2) * h}px`;
      m.el.classList.toggle('behind', v.z > 1);
    }
  }

  // ---- workspace map ------------------------------------------------------------------------
  showWorkspace(cells, zMm, stepMm) {
    this.clearWorkspace();
    const times = cells.map((c) => c[2]).filter((t) => t !== null);
    const lo = Math.min(...times), hi = Math.max(...times);
    const s = (stepMm / 1000) * 0.92;
    const mesh = new THREE.InstancedMesh(new THREE.PlaneGeometry(s, s),
                                         new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.8, side: THREE.DoubleSide,
                                                                       toneMapped: false }), cells.length);
    const m = new THREE.Matrix4(), color = new THREE.Color();
    cells.forEach((c, i) => {
      m.makeTranslation(c[0] / 1000, c[1] / 1000, zMm / 1000);
      mesh.setMatrixAt(i, m);
      mesh.setColorAt(i, c[2] === null ? color.set(0xb0b8c4) : viridis(1 - (c[2] - lo) / Math.max(hi - lo, 1e-6), color));
    });
    this.ws = mesh;
    this.wsCells = cells;
    this.ws.visible = this.wsEnabled;
    this.scene.add(mesh);
    return { lo, hi };
  }

  clearWorkspace() { if (this.ws) { this.scene.remove(this.ws); this.ws = null; this.wsCells = []; } }
  setWorkspaceEnabled(on) { this.wsEnabled = on; if (this.ws) this.ws.visible = on; }

  _click(e) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1,
                                        -((e.clientY - rect.top) / rect.height) * 2 + 1), this.camera);
    if (this.markerGroup.visible && this.markers.length && this.onMarkerClick) {
      const hit = ray.intersectObjects(this.markerGroup.children)[0];
      if (hit) { this.onMarkerClick(hit.object.userData.step); return; }
    }
    if (this.ws && this.ws.visible && this.onWorkspaceClick) {
      const hit = ray.intersectObject(this.ws)[0];
      if (hit && hit.instanceId !== undefined) this.onWorkspaceClick(this.wsCells[hit.instanceId]);
    }
  }

  _frame() {
    const now = performance.now();
    if (this.camAnim) {
      const a = this.camAnim;
      const k = Math.min(1, (now - a.start) / a.ms);
      this.camera.position.lerpVectors(a.from, a.to, easeOut(k));
      this.camera.lookAt(this.controls.target);
      if (k >= 1) this.camAnim = null;
    }
    if (this.anim) {
      const { frames, times, steps, total, start, loop } = this.anim;
      let t = (now - start) / 1000;
      t = loop ? t % (total * 1.15 + 0.4) : Math.min(t, total);     // short pause at the end
      let i;
      if (times) {
        i = 0;
        while (i < times.length - 1 && times[i + 1] <= t) i++;
      } else {
        i = Math.min(frames.length - 1, Math.floor(Math.min(t / total, 1) * (frames.length - 1)));
      }
      Viewer._apply(this.ghost, frames[i]);
      if (steps && this.onPreviewStep && steps[i] !== this.anim.lastStep) {
        this.anim.lastStep = steps[i];
        this.onPreviewStep(steps[i]);
      }
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    this._placeLabels();
  }
}

// viridis colour map (t: 0..1), sRGB anchors
const VIRIDIS = [[0.267, 0.005, 0.329], [0.231, 0.322, 0.545], [0.129, 0.569, 0.549], [0.369, 0.788, 0.384],
                 [0.993, 0.906, 0.144]];
export function viridis(t, out = new THREE.Color()) {
  t = Math.max(0, Math.min(1, t)) * (VIRIDIS.length - 1);
  const i = Math.min(VIRIDIS.length - 2, Math.floor(t)), f = t - i;
  const a = VIRIDIS[i], b = VIRIDIS[i + 1];
  return out.setRGB(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, THREE.SRGBColorSpace);
}
