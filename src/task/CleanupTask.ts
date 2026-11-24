import * as THREE from 'three';
import { TASK } from '../config';
import type { Zone } from '../physics/ColliderLoader';

export type ItemKind = 'trash' | 'dish' | 'item' | 'furniture';

export interface TaskItem {
  name: string;
  label: string;
  kind: ItemKind;
  pos: THREE.Vector3;
  speed: number;
  broken: boolean;
}

export type ItemStatus = 'todo' | 'done' | 'lost';

/** Which zones accept which kind of item. */
const TARGETS: Record<string, string[]> = { trash: ['Bin'], dish: ['Sink', 'Rack'] };

export function inZone(p: THREE.Vector3, z: Zone) {
  return Math.abs(p.x - z.center.x) <= z.half.x && Math.abs(p.y - z.center.y) <= z.half.y && Math.abs(p.z - z.center.z) <= z.half.z;
}

/**
 * Kitchen cleanup drill: throw every piece of trash in the bin and put every dish in the sink
 * or dish rack. The timer starts when the robot first moves. An item on the floor can't be
 * reached by the robot, so it counts as lost (+penalty). Broken dishes and collisions add time.
 */
export class CleanupTask {
  status = new Map<string, ItemStatus>();
  elapsed = 0;
  started = false;
  finished = false;
  bumps = 0;
  broken = new Set<string>();
  private settle = 0;

  constructor(private zones: Zone[], items: TaskItem[]) {
    for (const it of items) if (it.kind === 'trash' || it.kind === 'dish') this.status.set(it.name, 'todo');
  }

  get total() {
    return this.status.size;
  }
  get done() {
    return [...this.status.values()].filter((s) => s === 'done').length;
  }
  get lost() {
    return [...this.status.values()].filter((s) => s === 'lost').length;
  }
  get penalty() {
    return this.lost * TASK.dropPenalty + this.broken.size * TASK.breakPenalty + this.bumps * TASK.bumpPenalty;
  }
  get score() {
    return this.elapsed + this.penalty;
  }

  start() {
    this.started = true;
  }
  addBump() {
    if (this.started && !this.finished) this.bumps++;
  }
  markBroken(name: string) {
    if (this.status.has(name) && !this.finished) this.broken.add(name);
  }

  update(dt: number, items: TaskItem[]) {
    if (!this.started || this.finished) return;
    this.elapsed += dt;
    for (const it of items) {
      if (!this.status.has(it.name)) continue;
      const zones = this.zones.filter((z) => TARGETS[it.kind]?.includes(z.name));
      const placed = zones.some((z) => inZone(it.pos, z)) && it.speed < TASK.restSpeed;
      const onFloor = it.pos.y < 0.12 && it.speed < TASK.restSpeed;
      this.status.set(it.name, placed ? 'done' : onFloor ? 'lost' : 'todo');
    }
    const resolved = [...this.status.values()].every((s) => s !== 'todo');
    this.settle = resolved ? this.settle + dt : 0;
    if (this.settle > 1.0) this.finished = true;
  }

  grade() {
    const s = this.score;
    const perfect = this.lost === 0 && this.broken.size === 0;
    if (perfect && s < 150) return 'A';
    if (s < 240 && this.lost <= 1) return 'B';
    if (s < 360) return 'C';
    return 'D';
  }
}
