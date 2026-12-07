import * as THREE from 'three';
import { RAPIER } from './Physics';
import type { Prop } from './ColliderLoader';
import { PHYSICS } from '../config';

/**
 * Watches collision-start events:
 *  - a dish that hits anything faster than PHYSICS.dishBreakSpeed (relative) breaks,
 *  - the robot base hitting fixed furniture faster than PHYSICS.bumpSpeed is a bump.
 * Velocities are sampled before each step so we see the pre-impact speed.
 */
export class ImpactMonitor {
  private byCollider = new Map<number, Prop>();
  readonly events = new RAPIER.EventQueue(true);
  onBreak: (p: Prop, speed: number) => void = () => {};
  onBump: (speed: number) => void = () => {};
  private lastBump = -10;
  private time = 0;
  private baseSpeed = 0;

  constructor(private world: RAPIER.World, private props: Prop[], private robotBase: Set<number>, private fixedBody: RAPIER.RigidBody) {
    for (const p of props) for (const c of p.colliders) this.byCollider.set(c.handle, p);
  }

  /** Call before world.step(). */
  sample(baseSpeed: number, dt: number) {
    this.time += dt;
    this.baseSpeed = baseSpeed;
    for (const p of this.props) {
      const v = p.body.linvel();
      p.prevVel.set(v.x, v.y, v.z);
    }
  }

  /** Call after world.step(this.events). */
  drain() {
    this.events.drainCollisionEvents((h1, h2, started) => {
      if (!started) return;
      for (const [a, b] of [[h1, h2], [h2, h1]]) {
        const p = this.byCollider.get(a);
        if (p && p.kind === 'dish' && !p.broken) {
          const other = this.byCollider.get(b);
          const rel = other ? _v.copy(p.prevVel).sub(other.prevVel).length() : p.prevVel.length();
          if (rel > PHYSICS.dishBreakSpeed) {
            p.broken = true;
            this.onBreak(p, rel);
          }
        }
        if (this.robotBase.has(a)) {
          const col = this.world.getCollider(b);
          const parent = col?.parent();
          // the floor is not "furniture": the base gliding over it must never count as a collision
          const isFloor = !!col && col.translation().y < 0;
          if (parent && parent.handle === this.fixedBody.handle && !isFloor && this.baseSpeed > PHYSICS.bumpSpeed && this.time - this.lastBump > 1) {
            this.lastBump = this.time;
            this.onBump(this.baseSpeed);
          }
        }
      }
    });
  }
}

const _v = new THREE.Vector3();
