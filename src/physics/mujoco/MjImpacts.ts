import * as THREE from 'three';
import { PHYSICS } from '../../config';
import type { Prop } from '../props';
import type { MjWorld } from './MjWorld';

/**
 * MuJoCo version of ImpactMonitor: watches for contacts that start this step.
 *  - a dish whose new contact comes in faster than PHYSICS.dishBreakSpeed (relative) breaks,
 *  - any part of the robot newly touching fixed furniture (not the floor) while it drives faster
 *    than PHYSICS.bumpSpeed is a bump.
 * Velocities are sampled before each step so we see the pre-impact speed.
 */
export class MjImpactMonitor {
  onBreak: (p: Prop, speed: number) => void = () => {};
  onBump: (speed: number) => void = () => {};
  private propOfGeom = new Map<number, Prop>();
  private lastPairs = new Set<string>();
  private lastBump = -10;
  private time = 0;
  private baseSpeed = 0;

  constructor(private w: MjWorld, private props: Prop[], private robotBase: Set<number>) {
    for (const p of props) for (const g of p.geoms ?? []) this.propOfGeom.set(g, p);
  }

  /** Call before stepping. */
  sample(baseSpeed: number, dt: number) {
    this.time += dt;
    this.baseSpeed = baseSpeed;
    for (const p of this.props) {
      const v = p.body.linvel();
      p.prevVel.set(v.x, v.y, v.z);
    }
  }

  /** Call after stepping. */
  drain() {
    const pairs = new Set<string>();
    for (const c of this.w.contacts()) {
      if (c.depth < 0) continue; // within the margin, not touching yet
      const key = c.geom1 < c.geom2 ? `${c.geom1}:${c.geom2}` : `${c.geom2}:${c.geom1}`;
      pairs.add(key);
      if (this.lastPairs.has(key)) continue;
      for (const [a, b] of [[c.geom1, c.geom2], [c.geom2, c.geom1]]) {
        const p = this.propOfGeom.get(a);
        const other = this.propOfGeom.get(b);
        if (p && other === p) continue;
        if (p && p.kind === 'dish' && !p.broken) {
          const rel = other ? _v.copy(p.prevVel).sub(other.prevVel).length() : p.prevVel.length();
          if (rel > PHYSICS.dishBreakSpeed) {
            p.broken = true;
            this.onBreak(p, rel);
          }
        }
        if (this.robotBase.has(a)) {
          const isFixed = this.w.geomBody(b) === 0;
          const isFloor = c.pos.y < 0.01;
          if (isFixed && !isFloor && this.baseSpeed > PHYSICS.bumpSpeed && this.time - this.lastBump > 1) {
            this.lastBump = this.time;
            this.onBump(this.baseSpeed);
          }
        }
      }
    }
    this.lastPairs = pairs;
  }
}

const _v = new THREE.Vector3();
