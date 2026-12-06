import * as THREE from 'three';

/** RGB axis triad (X red, Y green, Z blue), drawn on top of geometry. */
export function makeAxes(length: number): THREE.LineSegments {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0, length, 0, 0, 0, 0, 0, 0, length, 0, 0, 0, 0, 0, 0, length], 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute([1, 0.2, 0.2, 1, 0.2, 0.2, 0.2, 0.8, 0.2, 0.2, 0.8, 0.2, 0.25, 0.45, 1, 0.25, 0.45, 1], 3));
  const m = new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false, transparent: true });
  const l = new THREE.LineSegments(g, m);
  l.renderOrder = 20;
  return l;
}

/** Text sprite; returns null when no DOM is available (unit tests). */
export function makeLabelSprite(text: string, size = 0.07, options: { canvasWidth?: number } = {}): THREE.Sprite | null {
  if (typeof document === 'undefined') return null;
  const c = document.createElement('canvas');
  c.width = options.canvasWidth ?? 128; c.height = 64;
  const ctx = c.getContext('2d');
  if (!ctx) return null;
  ctx.font = 'bold 40px system-ui, sans-serif';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.lineWidth = 8; ctx.strokeStyle = 'rgba(0,0,0,0.75)';
  ctx.strokeText(text, c.width / 2, 32);
  ctx.fillStyle = '#ffffff';
  ctx.fillText(text, c.width / 2, 32);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  s.scale.set(size * 2 * c.width / 128, size, 1);
  s.renderOrder = 21;
  return s;
}

/** Axis triads + numbered labels attached to each DH frame (frame 0 = base ... frame 6 = tool). */
export class CoordinateFrames {
  private nodes: THREE.Object3D[] = [];
  private visible = false;

  constructor(private axisLength: number, private labels = true) {}

  attach(frames: THREE.Object3D[]): void {
    this.clear();
    frames.forEach((f, i) => {
      const holder = new THREE.Group();
      holder.name = `frameViz${i}`;
      holder.add(makeAxes(this.axisLength));
      if (this.labels) {
        const s = makeLabelSprite(String(i));
        if (s) { s.position.set(this.axisLength * 0.35, this.axisLength * 0.35, this.axisLength * 0.35); holder.add(s); }
      }
      holder.visible = this.visible;
      f.add(holder);
      this.nodes.push(holder);
    });
  }

  setVisible(v: boolean): void {
    this.visible = v;
    this.nodes.forEach((n) => (n.visible = v));
  }

  clear(): void {
    this.nodes.forEach((n) => n.parent?.remove(n));
    this.nodes = [];
  }
}
