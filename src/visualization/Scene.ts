import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { makeAxes, makeLabelSprite } from './CoordinateFrames';
import { VISUAL_SETTINGS } from './VisualSettings';

export type Theme = 'light' | 'dark';
export type ViewPreset = 'iso' | 'front' | 'side' | 'top';

const THEME = {
  light: { bg: '#e9eef5', gridMain: '#8a97a8', grid: '#c3cdda', shadow: 0.22 },
  dark: { bg: '#0f141b', gridMain: '#556070', grid: '#252d3a', shadow: 0.5 },
} as const;

/**
 * Three.js scene host. Robot space is z-up (x forward, y left); `zUp` converts it to Three's y-up world.
 * Everything robot-related (robot, targets, paths, workspace) must be added to `zUp`.
 */
export class SceneView {
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly renderer: THREE.WebGLRenderer;
  readonly controls: OrbitControls;
  readonly zUp = new THREE.Group();
  private grid!: THREE.GridHelper;
  private ground: THREE.Mesh;
  private frameCallbacks: Array<(dt: number) => void> = [];
  private floorHeight = 0;
  private last = performance.now();
  private raf = 0;
  private ro: ResizeObserver;

  constructor(private container: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    // three r187 removed PCFSoftShadowMap and substitutes PCFShadowMap (with a console warning); request it directly.
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.domElement.className = 'viewport-canvas';
    container.prepend(this.renderer.domElement);

    this.camera = new THREE.PerspectiveCamera(42, 1, 0.01, 50);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.499;
    this.controls.minDistance = 0.4;
    this.controls.maxDistance = 12;

    // z-up robot space
    this.zUp.rotation.x = -Math.PI / 2;
    this.scene.add(this.zUp);

    // lighting + image-based environment
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    pmrem.dispose();
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8899aa, 0.5));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2);
    sun.position.set(2.2, 4, 1.6);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const sc = sun.shadow.camera;
    sc.left = -VISUAL_SETTINGS.shadowBounds; sc.right = VISUAL_SETTINGS.shadowBounds;
    sc.top = VISUAL_SETTINGS.shadowBounds; sc.bottom = -VISUAL_SETTINGS.shadowBounds;
    sc.near = VISUAL_SETTINGS.shadowNear; sc.far = VISUAL_SETTINGS.shadowFar;
    sun.shadow.bias = -0.0004;
    this.scene.add(sun);

    // ground (shadow catcher) + grid
    this.ground = new THREE.Mesh(
      new THREE.PlaneGeometry(VISUAL_SETTINGS.groundSize, VISUAL_SETTINGS.groundSize),
      new THREE.ShadowMaterial({ opacity: 0.22 }),
    );
    this.ground.rotation.x = -Math.PI / 2;
    this.ground.position.y = -0.002;
    this.ground.receiveShadow = true;
    this.scene.add(this.ground);

    // world axes (robot frame) with labels
    const axes = makeAxes(0.35);
    this.zUp.add(axes);
    for (const [t, p] of [['X', [0.4, 0, 0]], ['Y', [0, 0.4, 0]], ['Z', [0, 0, 0.4]]] as const) {
      const s = makeLabelSprite(t, 0.06);
      if (s) { s.position.set(p[0], p[1], p[2]); this.zUp.add(s); }
    }

    this.setTheme('light');
    this.setView('iso');
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(container);
    this.resize();
  }

  setTheme(theme: Theme): void {
    const t = THEME[theme];
    this.scene.background = new THREE.Color(t.bg);
    if (this.grid) { this.scene.remove(this.grid); this.grid.geometry.dispose(); (this.grid.material as THREE.Material).dispose(); }
    this.grid = new THREE.GridHelper(VISUAL_SETTINGS.gridSize, VISUAL_SETTINGS.gridDivisions, t.gridMain, t.grid);
    this.grid.position.y = -this.floorHeight + VISUAL_SETTINGS.gridFloorOffset;
    this.scene.add(this.grid);
    (this.ground.material as THREE.ShadowMaterial).opacity = t.shadow;
  }

  /** Places the shadow catcher and scene grid on the configured floor in robot coordinates. */
  setFloorHeight(height: number): void {
    this.floorHeight = height;
    this.ground.position.y = -height - VISUAL_SETTINGS.floorShadowOffset;
    this.grid.position.y = -height + VISUAL_SETTINGS.gridFloorOffset;
  }

  /** Camera presets, expressed in robot (z-up) coordinates. */
  setView(p: ViewPreset): void {
    const pos = VISUAL_SETTINGS.cameraPresets[p];
    const tgt = VISUAL_SETTINGS.cameraTarget;
    const c = (a: readonly number[]) => new THREE.Vector3(a[0], a[2], -a[1]); // robot -> three
    this.camera.position.copy(c(pos));
    this.controls.target.copy(c(tgt));
    this.controls.update();
  }

  onFrame(cb: (dt: number) => void): void { this.frameCallbacks.push(cb); }

  start(): void {
    const loop = (now: number) => {
      const dt = Math.min(0.1, (now - this.last) / 1000);
      this.last = now;
      this.frameCallbacks.forEach((cb) => cb(dt));
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
      this.raf = requestAnimationFrame(loop);
    };
    this.raf = requestAnimationFrame(loop);
  }

  dispose(): void {
    cancelAnimationFrame(this.raf);
    this.ro.disconnect();
    this.renderer.dispose();
  }

  private resize(): void {
    const w = Math.max(1, this.container.clientWidth), h = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
}
