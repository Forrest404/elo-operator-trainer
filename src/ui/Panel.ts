import * as THREE from 'three';

export interface Button {
  id: string;
  x: number;
  y: number;
  w: number;
  h: number;
  label: string;
}

const ORANGE = '#F0561C';

/**
 * A flat in-world UI panel drawn on a canvas (crisp in VR, no DOM). `widthM` is its size in metres.
 * Buttons are hit-tested through the UV of a ray intersection.
 */
export class Panel {
  readonly mesh: THREE.Mesh;
  readonly canvas: HTMLCanvasElement;
  readonly ctx: CanvasRenderingContext2D;
  readonly tex: THREE.CanvasTexture;
  buttons: Button[] = [];
  hover: string | null = null;
  /** Where the last ray hit the panel (for the pointer's cursor dot). */
  lastHit: { distance: number; point: THREE.Vector3 } | null = null;

  constructor(readonly px: number, readonly py: number, widthM: number) {
    this.canvas = document.createElement('canvas');
    this.canvas.width = px;
    this.canvas.height = py;
    this.ctx = this.canvas.getContext('2d')!;
    this.tex = new THREE.CanvasTexture(this.canvas);
    this.tex.colorSpace = THREE.SRGBColorSpace;
    this.tex.anisotropy = 4;
    // UI is always drawn on top of the scenery (a lamp or cabinet in front never hides it)
    const mat = new THREE.MeshBasicMaterial({ map: this.tex, transparent: true, depthWrite: false, depthTest: false, toneMapped: false });
    this.mesh = new THREE.Mesh(new THREE.PlaneGeometry(widthM, (widthM * py) / px), mat);
    this.mesh.renderOrder = 1000;
  }

  begin(alpha = 0.88) {
    const c = this.ctx;
    c.clearRect(0, 0, this.px, this.py);
    c.fillStyle = `rgba(20,22,26,${alpha})`;
    roundRect(c, 4, 4, this.px - 8, this.py - 8, 36);
    c.fill();
    c.strokeStyle = 'rgba(255,255,255,0.15)';
    c.lineWidth = 3;
    c.stroke();
    this.buttons = [];
    return c;
  }

  text(t: string, x: number, y: number, size = 40, color = '#fff', weight = 500, align: CanvasTextAlign = 'left') {
    const c = this.ctx;
    c.font = `${weight} ${size}px system-ui, -apple-system, Segoe UI, Roboto, sans-serif`;
    c.fillStyle = color;
    c.textAlign = align;
    c.textBaseline = 'alphabetic';
    c.fillText(t, x, y);
  }

  button(id: string, label: string, x: number, y: number, w: number, h: number) {
    const c = this.ctx;
    const hot = this.hover === id;
    c.fillStyle = hot ? '#ff7a45' : ORANGE;
    roundRect(c, x, y, w, h, h / 2);
    c.fill();
    this.text(label, x + w / 2, y + h / 2 + 16, 46, '#fff', 700, 'center');
    this.buttons.push({ id, x, y, w, h, label });
  }

  bar(x: number, y: number, w: number, h: number, frac: number, color = ORANGE) {
    const c = this.ctx;
    c.fillStyle = 'rgba(255,255,255,0.12)';
    roundRect(c, x, y, w, h, h / 2);
    c.fill();
    c.fillStyle = color;
    roundRect(c, x, y, Math.max(h, w * Math.min(1, frac)), h, h / 2);
    c.fill();
  }

  end() {
    this.tex.needsUpdate = true;
  }

  /** Which button (if any) a ray hits. Updates hover state. */
  hit(ray: THREE.Raycaster): string | null {
    if (!this.mesh.visible) return (this.hover = null);
    const h = ray.intersectObject(this.mesh, false)[0];
    this.lastHit = h ? { distance: h.distance, point: h.point.clone() } : null;
    let id: string | null = null;
    if (h?.uv) {
      const x = h.uv.x * this.px;
      const y = (1 - h.uv.y) * this.py;
      id = this.buttons.find((b) => x >= b.x && x <= b.x + b.w && y >= b.y && y <= b.y + b.h)?.id ?? null;
    }
    this.hover = id;
    return id;
  }
}

function roundRect(c: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number) {
  c.beginPath();
  c.moveTo(x + r, y);
  c.arcTo(x + w, y, x + w, y + h, r);
  c.arcTo(x + w, y + h, x, y + h, r);
  c.arcTo(x, y + h, x, y, r);
  c.arcTo(x, y, x + w, y, r);
  c.closePath();
}
