import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { VRButton } from 'three/examples/jsm/webxr/VRButton.js';

import { initRapier, createWorld, FixedStepper } from './physics/Physics';
import { loadPhysicsFromScene, resetProp, type Prop } from './physics/ColliderLoader';
import { ImpactMonitor } from './physics/Impacts';
import { Robot } from './robot/Robot';
import type { Side } from './robot/ArmIK';
import { XRInput } from './input/XRInput';
import { DesktopInput, DESKTOP_HELP } from './input/DesktopInput';
import { ButtonEdges, type InputState } from './input/InputState';
import { mapControls, transition, zeroCommand, type AppState } from './app/Controls';
import { Calibration, handsAligned, panTilt, humanLean, robotLean, leanPoint } from './app/Calibration';
import { CleanupTask, type TaskItem } from './task/CleanupTask';
import { Panel } from './ui/Panel';
import { drawMenu, drawAlign, drawHud, drawResults } from './ui/Screens';
import { ROBOT, OPERATOR } from './config';
import { mergeStatic, mergeRigid } from './render/merge';

const SIDES: Side[] = ['L', 'R'];
/** Quest (standalone, mobile GPU): smaller shadow map, fewer lights, 90 Hz target. */
const IS_QUEST = /OculusBrowser|Quest|Pacific/i.test(navigator.userAgent) || new URLSearchParams(location.search).has('quest');
const HAND: Record<Side, 'left' | 'right'> = { L: 'left', R: 'right' };
const loadingEl = document.getElementById('loading')!;
const setLoading = (t: string) => (loadingEl.textContent = t);

async function main() {
  // ------------------------------------------------------------------ renderer + scene
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setSize(innerWidth, innerHeight);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.xr.enabled = true;
  renderer.xr.setReferenceSpaceType('local-floor');
  renderer.xr.setFoveation(1);
  document.body.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#dfe6ea');
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.45;

  const camera = new THREE.PerspectiveCamera(72, innerWidth / innerHeight, 0.03, 40);
  const rig = new THREE.Group();
  rig.matrixAutoUpdate = false;
  rig.add(camera);
  scene.add(rig);

  scene.add(new THREE.HemisphereLight('#fffaf0', '#8a7560', 1.1));
  const sun = new THREE.DirectionalLight('#fff4e5', 2.2);
  sun.position.set(1.2, 4.5, 1.6);
  sun.castShadow = true;
  sun.shadow.mapSize.setScalar(IS_QUEST ? 1024 : 2048);
  Object.assign(sun.shadow.camera, { left: -3.6, right: 3.6, top: 3.6, bottom: -3.6, near: 0.5, far: 9 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.02;
  scene.add(sun, sun.target);
  for (const x of IS_QUEST ? [] : [-0.5, 0.5]) {
    const pl = new THREE.PointLight('#ffd9a8', 1.2, 4, 2);
    pl.position.set(x, 1.8, -0.25);
    scene.add(pl);
  }

  // ------------------------------------------------------------------ assets + physics
  setLoading('Loading physics…');
  await initRapier();
  setLoading('Loading kitchen and robot…');
  const loader = new GLTFLoader();
  const [kitchenGltf, robotGltf] = await Promise.all([loader.loadAsync('assets/kitchen.glb'), loader.loadAsync('assets/robot.glb')]);
  const kitchen = kitchenGltf.scene;
  kitchen.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    m.receiveShadow = true;
    m.castShadow = !/Wall|Floor|Ceiling|Backsplash|Win_View|Light/.test(m.name);
    const mat = m.material as THREE.MeshStandardMaterial;
    if (mat?.transparent) mat.depthWrite = false;
  });
  scene.add(kitchen);
  const propRoot = new THREE.Group();
  scene.add(propRoot);

  const world = createWorld();
  const { fixed, props, zones, spawn } = loadPhysicsFromScene(world, kitchen, propRoot);
  // props are now out of the kitchen tree: bake the static room into one mesh per material
  const staticRoot = new THREE.Group();
  scene.add(staticRoot);
  const merged = mergeStatic(kitchen, staticRoot);
  console.info(`static kitchen: ${merged.before} meshes -> ${merged.after} draw calls`);
  props.forEach((p) => p.object.traverse((o) => ((o as THREE.Mesh).isMesh ? ((o.castShadow = true), (o.receiveShadow = true)) : 0)));
  props.forEach((p) => mergeRigid(p.object, () => false)); // e.g. a chair: 8 meshes -> 3

  const robot = new Robot(robotGltf.scene);
  scene.add(robotGltf.scene);
  robot.buildPhysics(world, spawn, 0);
  const impacts = new ImpactMonitor(world, props, robot.colliderHandles(), fixed);
  const stepper = new FixedStepper();

  // ------------------------------------------------------------------ operator + UI
  const xrInput = new XRInput(renderer, rig, camera);
  const desktop = new DesktopInput(renderer.domElement);
  const edges = new ButtonEdges();
  const calib = new Calibration();
  let state: AppState = 'menu';
  let chase = false;
  let task = newTask();
  const best = () => {
    const v = localStorage.getItem('elo.best');
    return v ? Number(v) : null;
  };
  let newBest = false;
  const log: string[] = [];
  const say = (m: string) => {
    log.push(m);
    if (log.length > 6) log.shift();
  };

  const anchor = new THREE.Group(); // carriage frame: things that ride with the robot
  anchor.matrixAutoUpdate = false;
  scene.add(anchor);
  const eye = robot.geo.eyeRest;
  const menu = new Panel(1024, 640, 1.0);
  const align = new Panel(1024, 520, 0.9);
  const results = new Panel(1024, 600, 0.95);
  const hud = new Panel(520, 440, 0.16);
  for (const p of [menu, align, results]) {
    p.mesh.position.set(0, eye.y - 0.1, eye.z - 1.15);
    anchor.add(p.mesh);
  }
  align.mesh.position.y += 0.25;

  // ghost hands: translucent copies of the robot's grippers at the rest pose
  const ghostMat = new THREE.MeshBasicMaterial({ color: '#59d7ff', transparent: true, opacity: 0.35, depthWrite: false });
  const ghosts = {} as Record<Side, THREE.Object3D>;
  for (const s of SIDES) {
    const g = robot.j[`JNT_WristYaw_${s}`].clone(true);
    g.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) {
        (o as THREE.Mesh).material = ghostMat.clone();
        o.castShadow = false;
      }
    });
    g.position.copy(robot.geo.wristRest[s]);
    g.quaternion.copy(robot.geo.wristRestQuat[s]);
    ghosts[s] = g;
    anchor.add(g);
  }
  // red markers when the operator reaches beyond what the arm can do
  const reachMarks = {} as Record<Side, THREE.Mesh>;
  for (const s of SIDES) {
    reachMarks[s] = new THREE.Mesh(new THREE.SphereGeometry(0.025, 16, 12), new THREE.MeshBasicMaterial({ color: '#ff3b30', transparent: true, opacity: 0.7 }));
    anchor.add(reachMarks[s]);
  }
  // pointer ray for menus (XR)
  const rayLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -3)]),
    new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.6 }),
  );
  // comfort vignette (darkens the edge of vision while the robot drives or turns)
  const vignette = makeVignette();
  camera.add(vignette);

  // calibration data captured when the operator presses A
  const calOffset = { L: new THREE.Vector3(), R: new THREE.Vector3() } as Record<Side, THREE.Vector3>;
  const calQuatInv = { L: new THREE.Quaternion(), R: new THREE.Quaternion() } as Record<Side, THREE.Quaternion>;

  // desktop: click on panels with the mouse
  let pendingClick: THREE.Vector2 | null = null;
  let downAt = new THREE.Vector2();
  renderer.domElement.addEventListener('pointerdown', (e) => downAt.set(e.clientX, e.clientY));
  renderer.domElement.addEventListener('pointerup', (e) => {
    if (Math.hypot(e.clientX - downAt.x, e.clientY - downAt.y) < 5)
      pendingClick = new THREE.Vector2((e.clientX / innerWidth) * 2 - 1, -(e.clientY / innerHeight) * 2 + 1);
  });

  function newTask() {
    return new CleanupTask(zones, props.map(toItem));
  }
  function toItem(p: Prop): TaskItem {
    const t = p.body.translation();
    const v = p.body.linvel();
    return { name: p.name, label: p.label, kind: p.kind, pos: new THREE.Vector3(t.x, t.y, t.z), speed: Math.hypot(v.x, v.y, v.z), broken: p.broken };
  }
  function resetWorld() {
    props.forEach(resetProp);
    props.forEach((p) => restoreLook(p));
    robot.reset();
    task = newTask();
    newBest = false;
    log.length = 0;
  }

  impacts.onBreak = (p, v) => {
    breakLook(p);
    if (state === 'run') {
      task.markBroken(p.name);
      say(`${p.label} broke (${v.toFixed(1)} m/s impact)`);
    }
  };
  impacts.onBump = (v) => {
    if (state === 'run' && task.started && !task.finished) {
      task.addBump();
      say(`Collision at ${v.toFixed(2)} m/s`);
    }
  };

  // ------------------------------------------------------------------ XR session
  const xrSupported = await navigator.xr?.isSessionSupported('immersive-vr').catch(() => false);
  if (!xrSupported) {
    // No headset: install Meta's WebXR emulator so "Enter VR" still works for testing.
    const { XRDevice, metaQuest3 } = await import('iwer');
    const device = new XRDevice(metaQuest3);
    device.installRuntime({ forceInstall: true } as any);
    const { DevUI } = await import('@iwer/devui');
    new DevUI(device);
    (window as any).xrDevice = device;
  }
  document.body.appendChild(VRButton.createButton(renderer));
  // Launched as the installed Quest app: the icon tap counts as the user gesture, so go straight into VR.
  const isQuestApp = (window as any).getDigitalGoodsService !== undefined || matchMedia('(display-mode: standalone)').matches;
  if (isQuestApp && xrSupported) {
    navigator.xr!
      .requestSession('immersive-vr', { optionalFeatures: ['local-floor', 'bounded-floor', 'layers'] })
      .then((session) => renderer.xr.setSession(session))
      .catch((e) => console.warn('Auto-enter VR failed; use the Enter VR button', e));
  }
  renderer.xr.addEventListener('sessionstart', () => {
    // ask the Quest for 90 Hz when available (72 Hz otherwise)
    const session = renderer.xr.getSession() as any;
    const rates: number[] = Array.from(session?.supportedFrameRates ?? []);
    const target = rates.includes(90) ? 90 : rates.filter((r) => r <= 90).sort((a, b) => b - a)[0];
    if (target && session?.updateTargetFrameRate) session.updateTargetFrameRate(target).catch(() => {});
    state = 'menu';
    calib.unlock();
    yawPending = true;
    hud.mesh.removeFromParent();
  });
  renderer.xr.addEventListener('sessionend', () => {
    state = 'menu';
    calib.unlock();
    yawPending = true;
    camera.position.set(0, 0, 0);
    camera.quaternion.identity();
  });
  let yawPending = true;

  buildHelp();
  loadingEl.remove();
  addEventListener('resize', () => {
    camera.aspect = innerWidth / innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(innerWidth, innerHeight);
  });

  // ------------------------------------------------------------------ frame loop
  const timer = new THREE.Timer();
  timer.connect(document);
  const raycaster = new THREE.Raycaster();
  const tmpV = new THREE.Vector3();
  const tmpQ = new THREE.Quaternion();
  const tmpA = new THREE.Vector3();
  const tmpB = new THREE.Vector3();
  const tmpC = new THREE.Vector3();
  const rigM = new THREE.Matrix4();
  const chaseM = new THREE.Matrix4();
  let cmd = zeroCommand();
  let fpsAcc = 0, fpsN = 0;
  (window as any).sim = { robot, props, world, renderer, get state() { return state; }, get task() { return task; }, zones, calib, desktop, fps: 0 };

  renderer.setAnimationLoop(() => {
    timer.update();
    const dt = Math.min(timer.getDelta(), 0.05);
    if (!renderer.xr.isPresenting && (renderer.domElement.width === 0 || Math.abs(camera.aspect - innerWidth / Math.max(1, innerHeight)) > 1e-3)) {
      camera.aspect = innerWidth / Math.max(1, innerHeight);
      camera.updateProjectionMatrix();
      renderer.setSize(innerWidth, innerHeight);
    }
    fpsAcc += dt; fpsN++;
    if (fpsAcc > 1) { (window as any).sim.fps = Math.round(fpsN / fpsAcc); fpsAcc = 0; fpsN = 0; }
    const xr = renderer.xr.isPresenting;
    const input: InputState = xr ? xrInput.read() : desktop.read(dt);
    if (!xr) {
      camera.position.copy(input.head.pos);
      camera.quaternion.copy(input.head.quat);
    }
    edges.update(input);

    // --- calibration frame (operator space -> robot carriage frame)
    if (yawPending) {
      calib.setYaw(input.head.quat);
      yawPending = false;
    }
    calib.update(input.head.pos, input.head.quat, eye);
    const Oq = calib.rotation;
    const toCarriage = (p: THREE.Vector3, out: THREE.Vector3) => out.copy(p).applyMatrix4(calib.O);

    // --- alignment check
    const ctrlC = { L: new THREE.Vector3(), R: new THREE.Vector3() } as Record<Side, THREE.Vector3>;
    for (const s of SIDES) toCarriage(input[HAND[s]].pos, ctrlC[s]);
    if (state === 'align' && !xr) {
      // desktop: snap virtual hands onto the ghosts
      const l = robot.geo.wristRest.L.clone().applyMatrix4(calib.Oinv);
      const r = robot.geo.wristRest.R.clone().applyMatrix4(calib.Oinv);
      const qi = Oq.clone().invert();
      desktop.placeHands(l, qi.clone().multiply(robot.geo.wristRestQuat.L), r, qi.clone().multiply(robot.geo.wristRestQuat.R));
      for (const s of SIDES) toCarriage(input[HAND[s]].pos, ctrlC[s]);
    }
    const alignedEach = {
      L: ctrlC.L.distanceTo(robot.geo.wristRest.L) < OPERATOR.alignTolerance,
      R: ctrlC.R.distanceTo(robot.geo.wristRest.R) < OPERATOR.alignTolerance,
    };
    const aligned = handsAligned(ctrlC.L, ctrlC.R, robot.geo.wristRest.L, robot.geo.wristRest.R, OPERATOR.alignTolerance);

    // --- menu pointer
    let startClicked = false;
    const activePanel = state === 'menu' ? menu : null;
    if (activePanel) {
      if (xr && xrInput.rays.right) {
        const r = xrInput.rays.right;
        r.updateMatrixWorld();
        raycaster.ray.origin.setFromMatrixPosition(r.matrixWorld);
        raycaster.ray.direction.set(0, 0, -1).applyQuaternion(r.getWorldQuaternion(tmpQ));
        const id = activePanel.hit(raycaster);
        if (id === 'start' && edges.pressed.rt) startClicked = true;
        if (rayLine.parent !== r) r.add(rayLine);
      } else if (pendingClick) {
        raycaster.setFromCamera(pendingClick, camera);
        if (activePanel.hit(raycaster) === 'start') startClicked = true;
      }
    } else rayLine.removeFromParent();
    pendingClick = null;

    // --- app state machine
    const prev = state;
    const t = transition(state, edges.pressed, { startClicked, aligned });
    state = t.next;
    if (t.resetWorld) resetWorld();
    if (state === 'align' && prev !== 'align') {
      yawPending = true;
      calib.unlock();
    }
    if (state === 'menu' && prev !== 'menu') {
      calib.unlock();
      yawPending = true;
      chase = false;
    }
    if (t.calibrate) {
      calib.lock();
      for (const s of SIDES) {
        calOffset[s].copy(robot.geo.wristRest[s]).sub(ctrlC[s]);
        calQuatInv[s].copy(Oq).multiply(input[HAND[s]].quat).invert();
      }
      task.start();
      say('Go! Clear the trash, then the dishes.');
    }
    if (t.toggleCamera) chase = !chase;

    // --- operator -> robot targets
    const headC = toCarriage(input.head.pos, new THREE.Vector3());
    const headQC = Oq.clone().multiply(input.head.quat);
    const pt = panTilt(headQC);
    robot.targets.pan = pt.pan;
    robot.targets.tilt = pt.tilt;
    if (state === 'run') {
      robot.targets.hip = robotLean(humanLean(headC, eye, OPERATOR.hipToEye), OPERATOR.leanDeadzone, ROBOT.hip.max);
      for (const s of SIDES) {
        const h = input[HAND[s]];
        if (!h.connected) continue;
        robot.targets.wristPos[s] = (robot.targets.wristPos[s] ?? new THREE.Vector3()).copy(ctrlC[s]).add(calOffset[s]);
        robot.targets.wristQuat[s] = (robot.targets.wristQuat[s] ?? new THREE.Quaternion())
          .copy(Oq).multiply(h.quat).multiply(calQuatInv[s]).multiply(robot.geo.wristRestQuat[s]);
      }
      cmd = mapControls(input, cmd);
    } else {
      robot.targets.hip = 0;
      robot.targets.wristPos = { L: null, R: null };
      cmd = zeroCommand();
    }
    robot.grip = { L: cmd.gripL, R: cmd.gripR };

    // --- physics (fixed 120 Hz)
    const alpha = stepper.advance(dt, (h) => {
      for (const p of props) {
        const tr = p.body.translation();
        const ro = p.body.rotation();
        p.prev.pos.set(tr.x, tr.y, tr.z);
        p.prev.quat.set(ro.x, ro.y, ro.z, ro.w);
      }
      robot.preStep(cmd, h);
      impacts.sample(robot.speed, h);
      world.step(impacts.events);
      impacts.drain();
      robot.postStep();
    });

    // --- visuals
    robot.syncRootToBase(alpha);
    robot.applyPose();
    for (const p of props) {
      const tr = p.body.translation();
      const ro = p.body.rotation();
      p.object.position.lerpVectors(p.prev.pos, tmpV.set(tr.x, tr.y, tr.z), alpha);
      p.object.quaternion.slerpQuaternions(p.prev.quat, tmpQ.set(ro.x, ro.y, ro.z, ro.w), alpha);
    }
    scene.updateMatrixWorld();
    const C = robot.carriageMatrix();
    anchor.matrix.copy(C);
    anchor.matrixWorldNeedsUpdate = true;
    if (chase) {
      const o = OPERATOR.chaseOffset;
      rigM.multiplyMatrices(C, chaseM.makeTranslation(o.x, o.y, o.z)).multiply(calib.O);
      // keep the chase camera inside the room
      const hw = tmpV.copy(input.head.pos).applyMatrix4(rigM);
      const cx = THREE.MathUtils.clamp(hw.x, -2.8, 2.8) - hw.x;
      const cz = THREE.MathUtils.clamp(hw.z, -2.3, 2.3) - hw.z;
      rigM.premultiply(chaseM.makeTranslation(cx, 0, cz));
    } else {
      // First person: keep the camera on the robot's real eye while leaning. If the robot's lean
      // lags or is blocked by a counter, the view stays with the robot instead of passing through.
      const lean = humanLean(headC, eye, OPERATOR.hipToEye);
      const robotEye = leanPoint(eye, robot.geo.hipInCarriage, robot.state.hip, tmpA);
      const humanEye = leanPoint(eye, tmpB.copy(eye).setY(eye.y - OPERATOR.hipToEye), lean, tmpC);
      const c = robotEye.sub(humanEye);
      rigM.multiplyMatrices(C, chaseM.makeTranslation(c.x, c.y, c.z)).multiply(calib.O);
    }
    rig.matrix.copy(rigM);
    rig.matrixWorldNeedsUpdate = true;

    // --- task + UI
    if (state === 'run') {
      const items = props.map(toItem);
      const wasFinished = task.finished;
      task.update(dt, items);
      if (task.finished && !wasFinished) {
        const b = best();
        newBest = b == null || task.score < b;
        if (newBest) localStorage.setItem('elo.best', task.score.toFixed(2));
        say(`Done! Score ${task.score.toFixed(1)} s`);
      }
    }
    menu.mesh.visible = state === 'menu';
    align.mesh.visible = state === 'align';
    results.mesh.visible = state === 'run' && task.finished;
    hud.mesh.visible = state === 'run';
    for (const s of SIDES) {
      ghosts[s].visible = state === 'align';
      ghosts[s].traverse((o) => {
        const m = (o as THREE.Mesh).material as THREE.MeshBasicMaterial | undefined;
        if (m?.color) m.color.set(alignedEach[s] ? '#43C463' : '#59d7ff');
      });
      const tp = robot.targets.wristPos[s];
      reachMarks[s].visible = state === 'run' && !!tp && !robot.reached[s];
      if (tp) reachMarks[s].position.copy(tp);
    }
    placeHud(xr);
    if (state === 'menu') drawMenu(menu, best(), xr);
    else if (state === 'align') drawAlign(align, alignedEach, xr);
    if (state === 'run') {
      const count = (kind: string) => props.filter((p) => p.kind === kind).length;
      const done = (kind: string) => props.filter((p) => p.kind === kind && task.status.get(p.name) === 'done').length;
      if (frameNo++ % 6 === 0) drawHud(hud, task, log, count('trash'), count('dish'), done('trash'), done('dish'));
      if (task.finished && results.mesh.visible && frameNo % 30 === 1) drawResults(results, task, best(), newBest, xr);
    }
    const motion = Math.min(1, robot.speed / ROBOT.base.maxSpeed + Math.abs(robot.base.angvel().y) / ROBOT.base.maxTurnRate);
    (vignette.material as THREE.ShaderMaterial).uniforms.strength.value = state === 'run' && !chase ? motion * 0.75 : 0;

    renderer.render(scene, camera);
  });
  let frameNo = 0;

  function placeHud(xr: boolean) {
    const grip = xrInput.grips.left;
    if (xr && grip) {
      if (hud.mesh.parent !== grip) {
        grip.add(hud.mesh);
        hud.mesh.position.set(0, 0.07, 0.03);
        hud.mesh.rotation.set(-1.0, 0, 0);
        hud.mesh.scale.setScalar(1);
      }
    } else if (hud.mesh.parent !== camera) {
      camera.add(hud.mesh);
      hud.mesh.position.set(-0.3, -0.17, -0.5);
      hud.mesh.rotation.set(0, 0.25, 0);
      hud.mesh.scale.setScalar(1.15);
    }
  }
}

// ---------------------------------------------------------------------- helpers
const brokenMats = new WeakMap<THREE.Mesh, THREE.Material | THREE.Material[]>();
function breakLook(p: Prop) {
  p.object.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh || brokenMats.has(m)) return;
    brokenMats.set(m, m.material);
    const mat = (m.material as THREE.MeshStandardMaterial).clone();
    mat.color.multiplyScalar(0.45);
    mat.emissive = new THREE.Color('#5a0d00');
    mat.roughness = 0.9;
    m.material = mat;
  });
}
function restoreLook(p: Prop) {
  p.object.traverse((o) => {
    const m = o as THREE.Mesh;
    const orig = brokenMats.get(m);
    if (orig) {
      m.material = orig;
      brokenMats.delete(m);
    }
  });
}

function makeVignette() {
  const mat = new THREE.ShaderMaterial({
    transparent: true,
    depthTest: false,
    depthWrite: false,
    uniforms: { strength: { value: 0 } },
    vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }',
    fragmentShader:
      'uniform float strength; varying vec2 vUv; void main(){ float d = length(vUv-0.5)*2.0; float a = smoothstep(0.45, 1.0, d) * strength; gl_FragColor = vec4(0.0,0.0,0.0,a); }',
  });
  const m = new THREE.Mesh(new THREE.PlaneGeometry(0.5, 0.5), mat);
  m.position.z = -0.1;
  m.renderOrder = 100;
  m.frustumCulled = false;
  return m;
}

function buildHelp() {
  const el = document.getElementById('help')!;
  el.innerHTML =
    '<b>Desktop controls</b><table>' +
    DESKTOP_HELP.map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join('') +
    '</table><p>On a Quest: open this page in the browser and press <b>Enter VR</b>.</p>';
}

main().catch((e) => {
  console.error(e);
  setLoading('Failed to start: ' + (e?.message ?? e));
});
