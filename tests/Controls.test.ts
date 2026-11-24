import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { mapControls, transition, deadzone } from '../src/app/Controls';
import { ButtonEdges, newInput } from '../src/input/InputState';
import { computeOffset, headYaw, leanFromHead, handsAligned } from '../src/app/Calibration';

const press = (p: Partial<ButtonEdges['pressed']>) => ({ a: false, b: false, x: false, y: false, lt: false, rt: false, ...p });

describe('control mapping', () => {
  it('left stick drives, right stick turns, A/B move the shaft, triggers grip', () => {
    const s = newInput();
    s.left.stickY = -1; // pushed forward
    s.left.stickX = 0;
    s.right.stickX = 1; // right
    s.right.secondary = true; // B
    s.left.trigger = 0.4;
    s.right.trigger = 1;
    const c = mapControls(s);
    expect(c.forward).toBeCloseTo(1);
    expect(c.strafe).toBeCloseTo(0);
    expect(c.turn).toBeLessThan(0); // turning right = clockwise
    expect(c.shaft).toBe(1);
    s.right.secondary = false;
    s.right.primary = true; // A
    expect(mapControls(s).shaft).toBe(-1);
    expect(c.gripL).toBe(0.4);
    expect(c.gripR).toBe(1);
  });

  it('ignores stick drift inside the deadzone', () => {
    expect(deadzone(0.05, 0.08)).toEqual([0, 0]);
    expect(deadzone(1, 0)[0]).toBeCloseTo(1);
  });
});

describe('app flow', () => {
  const ctx = { startClicked: false, aligned: false };
  it('Start goes from menu to align', () => {
    expect(transition('menu', press({}), { ...ctx, startClicked: true }).next).toBe('align');
  });
  it('A only starts once hands are aligned', () => {
    expect(transition('align', press({ a: true }), ctx).next).toBe('align');
    const t = transition('align', press({ a: true }), { ...ctx, aligned: true });
    expect(t.next).toBe('run');
    expect(t.calibrate).toBe(true);
  });
  it('A while running does not change state (it moves the shaft)', () => {
    expect(transition('run', press({ a: true }), ctx).next).toBe('run');
  });
  it('X returns to the menu from align and run', () => {
    expect(transition('align', press({ x: true }), ctx).next).toBe('menu');
    expect(transition('run', press({ x: true }), ctx).next).toBe('menu');
  });
  it('Y toggles the camera while running', () => {
    expect(transition('run', press({ y: true }), ctx).toggleCamera).toBe(true);
  });
  it('button edges fire once per press', () => {
    const e = new ButtonEdges();
    const s = newInput();
    s.right.primary = true;
    e.update(s);
    expect(e.pressed.a).toBe(true);
    e.update(s);
    expect(e.pressed.a).toBe(false);
  });
});

describe('calibration', () => {
  it('maps the operator head onto the robot eye and their facing onto robot forward', () => {
    const head = new THREE.Vector3(0.7, 1.72, -0.4);
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), 1.1);
    const eye = new THREE.Vector3(0, 0.5, -0.09);
    const O = computeOffset(head, q, eye);
    expect(head.clone().applyMatrix4(O).distanceTo(eye)).toBeLessThan(1e-9);
    const rq = new THREE.Quaternion().setFromRotationMatrix(O).multiply(q);
    expect(headYaw(rq)).toBeCloseTo(0, 6);
    // a hand 30 cm in front of the operator ends up 30 cm in front of the robot eye
    const handFwd = new THREE.Vector3(0, 0, -0.3).applyQuaternion(q).add(head);
    const h = handFwd.applyMatrix4(O);
    expect(h.z).toBeCloseTo(eye.z - 0.3, 6);
  });
  it('leaning the head forward leans the hip, clamped', () => {
    const eye = new THREE.Vector3(0, 0.5, 0);
    expect(leanFromHead(new THREE.Vector3(0, 0.5, 0.1), eye, 0.46, 0.7)).toBe(0);
    expect(leanFromHead(new THREE.Vector3(0, 0.5, -0.2), eye, 0.46, 0.7)).toBeCloseTo(Math.asin(0.2 / 0.46));
    expect(leanFromHead(new THREE.Vector3(0, 0.5, -0.9), eye, 0.46, 0.7)).toBe(0.7);
  });
  it('alignment needs both hands within tolerance', () => {
    const g = new THREE.Vector3();
    expect(handsAligned(new THREE.Vector3(0.05, 0, 0), new THREE.Vector3(), g, g, 0.1)).toBe(true);
    expect(handsAligned(new THREE.Vector3(0.2, 0, 0), new THREE.Vector3(), g, g, 0.1)).toBe(false);
  });
});
