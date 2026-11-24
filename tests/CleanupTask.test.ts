import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { CleanupTask, type TaskItem } from '../src/task/CleanupTask';
import { TASK } from '../src/config';

const zones = [
  { name: 'Bin', center: new THREE.Vector3(-2.75, 0.33, 0.75), half: new THREE.Vector3(0.15, 0.31, 0.15) },
  { name: 'Sink', center: new THREE.Vector3(-0.9, 0.78, -2.17), half: new THREE.Vector3(0.28, 0.11, 0.21) },
];
const item = (name: string, kind: TaskItem['kind'], pos: [number, number, number], speed = 0): TaskItem => ({
  name, label: name, kind, pos: new THREE.Vector3(...pos), speed, broken: false,
});

describe('CleanupTask', () => {
  it('only counts trash and dishes, and only once the timer starts', () => {
    const items = [item('can', 'trash', [0, 0.9, 0]), item('mug', 'dish', [0, 0.9, 0]), item('apple', 'item', [0, 0.9, 0])];
    const t = new CleanupTask(zones, items);
    expect(t.total).toBe(2);
    t.update(1, items);
    expect(t.elapsed).toBe(0);
    t.start();
    t.update(1, items);
    expect(t.elapsed).toBe(1);
  });

  it('trash in the bin and dishes in the sink complete the task after settling', () => {
    const can = item('can', 'trash', [-2.75, 0.1, 0.75]);
    const mug = item('mug', 'dish', [-0.9, 0.75, -2.17]);
    const t = new CleanupTask(zones, [can, mug]);
    t.start();
    t.update(0.5, [can, mug]);
    expect(t.done).toBe(2);
    expect(t.finished).toBe(false);
    t.update(0.6, [can, mug]);
    expect(t.finished).toBe(true);
    expect(t.penalty).toBe(0);
  });

  it('moving items do not count; wrong zone does not count', () => {
    const can = item('can', 'trash', [-0.9, 0.75, -2.17]); // trash in the sink
    const mug = item('mug', 'dish', [-0.9, 0.75, -2.17], 1.0); // still moving
    const t = new CleanupTask(zones, [can, mug]);
    t.start();
    t.update(0.1, [can, mug]);
    expect(t.done).toBe(0);
  });

  it('items on the floor are lost and penalised; breaks and bumps add time', () => {
    const can = item('can', 'trash', [1, 0.03, 1]);
    const t = new CleanupTask(zones, [can]);
    t.start();
    t.markBroken('can');
    t.addBump();
    t.update(2, [can]);
    expect(t.lost).toBe(1);
    expect(t.finished).toBe(true);
    expect(t.score).toBeCloseTo(2 + TASK.dropPenalty + TASK.breakPenalty + TASK.bumpPenalty);
  });
});
