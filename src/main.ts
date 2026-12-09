import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { VRButton } from 'three/examples/jsm/webxr/VRButton.js';

import { FixedStepper } from './physics/FixedStepper';
import { resetProp, type Prop } from './physics/props';
import { addWristGear } from './robot/wristGear';
import type { Robot } from './robot/Robot';
import { MjRobot } from './robot/MjRobot';
import { readSceneMeta } from './physics/sceneMeta';
import { closeParts, mjParts } from './physics/mujoco/mjParts';
import { showPart, viewParts, type ViewPart } from './physics/parts';
import { stowedItems } from './render/stowed';
import { plainGlass } from './render/glass';
import { startScreen } from './app/startScreen';
import { pickEngine } from './app/engine';
import { leashed } from './app/leash';
import { fixedCastNoShadows } from './render/shadows';
import { buildWorldXml } from './physics/mujoco/buildWorldXml';
import { MjWorld } from './physics/mujoco/MjWorld';
import { mjProps } from './physics/mujoco/mjProps';
import { MjImpactMonitor } from './physics/mujoco/MjImpacts';
import { connectToMac } from './net/connect';
import type { RemoteSim } from './net/RemoteSim';
import type { RobotCommand } from './app/Controls';
import { SIDES, type Side } from './robot/elo/model';
import { BODY_RANGE } from './robot/elo/body';
import { TOP } from './robot/elo/kiwi';
import { XRInput } from './input/XRInput';
import { DesktopInput, DESKTOP_HELP } from './input/DesktopInput';
import { ButtonEdges, type InputState } from './input/InputState';
import { mapControls, transition, zeroCommand, type AppState } from './app/Controls';
import { Calibration, handsAligned, panTilt, humanLean, robotLean } from './app/Calibration';
import { firstPersonCorrection, blendRigid, ease } from './app/ViewRig';
import { CleanupTask, type TaskItem } from './task/CleanupTask';
import { Panel } from './ui/Panel';
import { drawMenu, drawAlign, drawHud, drawResults } from './ui/Screens';
import { OPERATOR, MUJOCO } from './config';
import { mergeStatic, mergeRigid, shadowProxy } from './render/merge';
import { applyBakedLighting } from './render/baked';
import { buildRoom, parseLayout, showScan, type ScannedRoom } from './world/scannedRoom';
import { makeAxes, makeHandMarker } from './ui/Gizmo';

/** Quest (standalone, mobile GPU): smaller shadow map, fewer lights, 90 Hz target. */
const IS_QUEST = /OculusBrowser|Quest|Pacific/i.test(navigator.userAgent) || new URLSearchParams(location.search).has('quest');
/** ?room=<id>: drive in a room scanned with a phone (roomscan/, served by `npm run room`) instead of the kitchen */
const ROOM_ID = ((r) => (r && /^[a-z0-9-]{4,40}$/.test(r) ? r : null))(new URLSearchParams(location.search).get('room'));
const HAND: Record<Side, 'left' | 'right'> = { L: 'left', R: 'right' };
const ARMS_ONLY: ReadonlySet<Side> = new Set(SIDES);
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

  /** lights used only without baked lighting */
  const liveFill: THREE.Light[] = [new THREE.HemisphereLight('#fffaf0', '#8a7560', 1.1)];
  scene.add(liveFill[0]);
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
    liveFill.push(pl);
  }

  // ------------------------------------------------------------------ assets + physics
  // the physics is MuJoCo, on the computer that served this page or on this device (see pickEngine)
  const ENGINE = pickEngine({ mac: import.meta.env.VITE_PHYSICS === 'mac' && !ROOM_ID }); // a scanned room's physics runs in the page
  setLoading(ROOM_ID ? 'Loading your room and the robot…' : 'Loading kitchen and robot…');
  const loader = new GLTFLoader();
  // a scanned room: its layout and the scan to look at (the bin and the props come from the kitchen file)
  if (ROOM_ID) document.getElementById('about')!.textContent = 'Drive the robot round the room you scanned and put the trash in the bin.';
  const roomFiles = ROOM_ID
    ? Promise.all([
        fetch(`rooms/${ROOM_ID}/layout.json`).then((r) => (r.ok ? r.json() : Promise.reject(new Error('this room was not found: scan it again')))),
        loader.loadAsync(`rooms/${ROOM_ID}/scan.glb`),
      ])
    : null;
  const [kitchenGltf, robotGltf] = await Promise.all([loader.loadAsync('assets/kitchen.glb'), loader.loadAsync('assets/robot.glb')]);
  let kitchen: THREE.Object3D = kitchenGltf.scene;
  let room: ScannedRoom | null = null;
  if (roomFiles) {
    const [raw, scanGltf] = await roomFiles;
    const layout = parseLayout(raw);
    room = buildRoom(layout, kitchenGltf.scene);
    kitchen = room.root;
    showScan(scanGltf.scene);
    scene.add(scanGltf.scene);
    // the scan is drawn unlit, so the robot's and the items' shadows fall on a see-through floor
    const [fx0, fz0] = layout.floor.min;
    const [fx1, fz1] = layout.floor.max;
    const catcher = new THREE.Mesh(new THREE.PlaneGeometry(fx1 - fx0, fz1 - fz0).rotateX(-Math.PI / 2), new THREE.ShadowMaterial({ opacity: 0.3 }));
    catcher.position.set(room.centre.x, 0.003, room.centre.z);
    catcher.receiveShadow = true;
    scene.add(catcher);
    const r = Math.max(room.half.x, room.half.z) + 0.6;
    sun.position.set(room.centre.x + 1.2, 4.5, room.centre.z + 1.6);
    sun.target.position.copy(room.centre);
    Object.assign(sun.shadow.camera, { left: -r, right: r, top: r, bottom: -r, far: 12 });
    sun.shadow.camera.updateProjectionMatrix();
    console.info(`room ${ROOM_ID}: ${layout.boxes.length} boxes, ${layout.props.length} items, scale ${layout.scale.factor.toFixed(2)}${layout.scale.guessed ? ' (guessed)' : ''}`, layout.notes);
  }
  kitchen.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    m.receiveShadow = true;
    m.castShadow = !/Wall|Floor|Ceiling|Backsplash|Win_View|Light/.test(m.name);
  });
  plainGlass(kitchen);
  scene.add(kitchen);
  // baked lighting (blender/bake_kitchen.py): the fixed kitchen is lit by its lightmaps, everything
  // else by the 360 degree image of the lit kitchen plus the one shadow light
  setLoading('Loading lighting…');
  const baked = room ? null : await applyBakedLighting(kitchen, renderer, 'assets/lightmaps');
  if (baked) {
    fixedCastNoShadows(kitchen);
    scene.environment = baked.env;
    scene.environmentIntensity = 1;
    scene.background = baked.env;
    for (const l of liveFill) scene.remove(l);
    sun.intensity = 0.9; // a little extra key light on the robot and items, and their shadows
    console.info(`baked lighting: ${baked.meshes} meshes`);
  }
  const propRoot = new THREE.Group();
  scene.add(propRoot);

  let props: Prop[];
  let zones: ReturnType<typeof readSceneMeta>['zones'];
  let robot: Robot;
  let impacts: { onBreak: (p: Prop, v: number) => void; onBump: (v: number) => void };
  /** advance the world by one rendered frame; returns the blend factor between physics steps */
  let tick: (dt: number, cmd: RobotCommand) => number;
  let remote: RemoteSim | null = null;
  /** shut every door and drawer */
  let closeAll = () => {};
  /** door and drawer nodes posed by the physics */
  let partViews: ViewPart[] = [];
  if (ENGINE === 'mac') {
    const sim = connectToMac(kitchen, robotGltf.scene, propRoot);
    remote = sim;
    partViews = sim.parts;
    ({ props, zones, robot } = sim);
    impacts = sim;
    tick = (_dt, cmd) => {
      const now = performance.now();
      sim.send(cmd, now);
      sim.frame(now);
      return 1;
    };
  } else {
    const meta = readSceneMeta(kitchen);
    const r = new MjRobot(robotGltf.scene);
    setLoading('Building the MuJoCo world…');
    const w = await MjWorld.create(buildWorldXml(meta, r.buildXml(meta.spawn)));
    r.attach(w);
    props = mjProps(w, meta, kitchen, propRoot);
    const parts = mjParts(w, meta);
    const views = (partViews = viewParts(meta, propRoot));
    (window as any).parts = parts;
    zones = meta.zones;
    robot = r;
    const mon = new MjImpactMonitor(w, props, r.colliderHandles());
    impacts = mon;
    const stepper = new FixedStepper(MUJOCO.hz, MUJOCO.maxSubsteps);
    tick = (dt, cmd) => {
      const k = stepper.advance(dt, (h) => {
        for (const p of props) {
          const tr = p.body.translation();
          const ro = p.body.rotation();
          p.prev.pos.set(tr.x, tr.y, tr.z);
          p.prev.quat.set(ro.x, ro.y, ro.z, ro.w);
        }
        r.preStep(cmd, h);
        mon.sample(r.speed, h);
        w.step();
        mon.drain();
        r.postStep();
      });
      parts.forEach((p, i) => showPart(views[i], p.q));
      return k;
    };
    closeAll = () => {
      closeParts(parts);
      w.forward();
    };
    (window as any).mj = w;
    console.info(`physics: MuJoCo ${MUJOCO.hz} Hz, ${w.model.nbody} bodies, ${w.model.ngeom} shapes`);
  }
  // what is shut away in the cupboards is not drawn until its door opens (measured before the kitchen is merged)
  const stowed = stowedItems(partViews, props);
  console.info(`stowed: ${stowed.count} items start behind shut doors`);
  // props are now out of the kitchen tree: bake the static room into one mesh per material
  const staticRoot = new THREE.Group();
  scene.add(staticRoot);
  const merged = mergeStatic(kitchen, staticRoot);
  console.info(`static kitchen: ${merged.before} meshes -> ${merged.after} draw calls`);
  props.forEach((p) => p.object.traverse((o) => ((o as THREE.Mesh).isMesh ? ((o.castShadow = true), (o.receiveShadow = true)) : 0)));
  props.forEach((p) => mergeRigid(p.object, () => false)); // e.g. a chair: 8 meshes -> 3
  // one live shadow per loose item, cast by a copy of its shape that only the shadow camera draws
  // (the wine bottles: 12 shadow draw calls -> 1)
  const SHADOW_ONLY_LAYER = 4;
  sun.shadow.camera.layers.enable(SHADOW_ONLY_LAYER);
  const proxies = props.filter((p) => shadowProxy(p.object, SHADOW_ONLY_LAYER)).length;
  console.info(`shadows: ${proxies} loose items cast through one shadow-only copy`);
  partViews.forEach((p) => {
    if (!baked) p.object.traverse((o) => ((o as THREE.Mesh).isMesh ? ((o.castShadow = true), (o.receiveShadow = true)) : 0));
    mergeRigid(p.object, () => false);
  });

  scene.add(robotGltf.scene);

  // ------------------------------------------------------------------ operator + UI
  const xrInput = new XRInput(renderer, rig, camera);
  const desktop = new DesktopInput(renderer.domElement);
  const edges = new ButtonEdges();
  const calib = new Calibration();
  let state: AppState = 'menu';
  // camera: 1 = third person (chase), 0 = in the robot's head. Starts in third person on the menu.
  let camTarget = 1;
  let camBlend = 1;
  const CAM_FLY_S = 1.4;
  let task = newTask();
  const BEST_KEY = ROOM_ID ? `elo.best.room.${ROOM_ID}` : 'elo.best';
  const best = () => {
    const v = localStorage.getItem(BEST_KEY);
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
  const menu = new Panel(1024, 640, 1.5); // big enough to read easily from the chase camera
  const align = new Panel(1024, 520, 0.9);
  const results = new Panel(1024, 600, 0.95);
  const hud = new Panel(520, 440, 0.16);
  for (const p of [menu, align, results]) {
    p.mesh.position.set(0, eye.y - 0.1, eye.z - 1.15);
    anchor.add(p.mesh);
  }
  align.mesh.position.y -= 0.05; // low enough that the panel and the hands below it are in view together
  align.mesh.position.z += 0.2;
  menu.mesh.position.set(0, eye.y + 0.45, eye.z - 1.45); // above the robot's head, seen from the chase camera

  // The robot's own neck and head are hidden from its own eye camera (layer 3), so first person
  // never sees the inside of them. Shadows still include them.
  const OWN_HEAD_LAYER = 3;
  robot.j.JNT_pan.traverse((o) => ((o as THREE.Mesh).isMesh ? o.layers.set(OWN_HEAD_LAYER) : 0));
  sun.shadow.camera.layers.enable(OWN_HEAD_LAYER);
  camera.layers.enable(OWN_HEAD_LAYER);

  // ghost hands: translucent copies of the robot's grippers at the rest pose
  const ghostMat = new THREE.MeshBasicMaterial({ color: '#59d7ff', transparent: true, opacity: 0.35, depthWrite: false });
  const ghosts = {} as Record<Side, THREE.Object3D>;
  for (const s of SIDES) {
    const g = robot.j[`JNT_${s}_j7`].clone(true); // the last arm joint: the hand and its claw
    g.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) {
        (o as THREE.Mesh).material = ghostMat.clone();
        o.castShadow = false;
      }
    });
    g.position.copy(robot.geo.wristRest[s]);
    g.quaternion.copy(robot.geo.wristRestQuat[s]);
    // the robot hand's X/Y/Z axes, in the same convention as a controller (blue runs back along the claw)
    const axes = makeAxes(0.14, 0.007, 0.6);
    axes.quaternion.copy(robot.geo.handFrame[s]);
    g.add(axes);
    ghosts[s] = g;
    anchor.add(g);
  }
  // the wrist cameras and their cables (after the ghost hands, which copy the claws without them)
  const wristGear = addWristGear(robot);

  // the operator's own hands (controller poses) with their X/Y/Z axes, shown while aligning
  const handMarkers = {} as Record<Side, THREE.Object3D>;
  for (const s of SIDES) {
    handMarkers[s] = makeHandMarker();
    handMarkers[s].visible = false;
    rig.add(handMarkers[s]);
  }
  const wasAligned = { L: false, R: false };
  // orange ghost on a paused arm's hand: put your hand back here to pick the arm up again
  const pauseMat = new THREE.MeshBasicMaterial({ color: '#ff8a3d', transparent: true, opacity: 0.45, depthWrite: false });
  const pauseGhosts = {} as Record<Side, THREE.Object3D>;
  for (const s of SIDES) {
    const g = robot.j[`JNT_${s}_j7`].clone(true); // the last arm joint: the hand and its claw
    g.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) {
        (o as THREE.Mesh).material = pauseMat;
        o.castShadow = false;
        o.layers.set(0);
      }
    });
    g.scale.setScalar(1.08);
    g.visible = false;
    pauseGhosts[s] = g;
    anchor.add(g);
  }
  robot.onArmPaused = (side, why) => {
    if (state !== 'run') return;
    say(`${side === 'L' ? 'Left' : 'Right'} arm paused (${why}): put your hand back on the orange hand`);
    xrInput.pulse(HAND[side], 0.8, 200);
  };
  robot.onArmResumed = (side) => {
    if (state !== 'run') return;
    say(`${side === 'L' ? 'Left' : 'Right'} arm following again`);
    xrInput.pulse(HAND[side], 0.4, 60);
  };
  // markers at the operator's hand target: red = out of reach, blue = arm paused (where your hand is)
  const reachMarks = {} as Record<Side, THREE.Mesh>;
  for (const s of SIDES) {
    reachMarks[s] = new THREE.Mesh(new THREE.SphereGeometry(0.025, 16, 12), new THREE.MeshBasicMaterial({ color: '#ff3b30', transparent: true, opacity: 0.7 }));
    anchor.add(reachMarks[s]);
  }
  // grip point: a small dot between the jaw tips, where an item ends up when the claw closes.
  // Drawn on top so it helps aim even when the claw is half inside a bowl or behind a rim.
  const gripDots = SIDES.map((s) => {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(0.006, 12, 8),
      new THREE.MeshBasicMaterial({ color: '#00e0ff', transparent: true, opacity: 0.85, depthTest: false, depthWrite: false }),
    );
    dot.renderOrder = 999;
    robot.j[`TCP_${s}`].add(dot);
    return dot;
  });
  let leanBlockedFor = 0;
  let leanHintAt = -10;
  let driveBlockedFor = 0;
  let driveHintAt = -10;
  // pointer ray for menus (XR)
  // a visible beam (not a 1 px line) that stops where it hits the menu, with a cursor dot there
  const rayLine = new THREE.Group();
  const beamGeo = new THREE.CylinderGeometry(0.0025, 0.0025, 1, 8).rotateX(Math.PI / 2).translate(0, 0, -0.5);
  const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.55, depthWrite: false }));
  const cursor = new THREE.Mesh(new THREE.SphereGeometry(0.02, 16, 12), new THREE.MeshBasicMaterial({ color: '#ffffff', depthTest: false }));
  cursor.renderOrder = 1001;
  rayLine.add(beam, cursor);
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
    closeAll();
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
  // No headset, while developing (or with ?emulate): install Meta's WebXR emulator so "Enter VR"
  // still works for testing. Visitors to the hosted app without a headset just get the desktop mode.
  const emulate = !xrSupported && (import.meta.env.DEV || new URLSearchParams(location.search).has('emulate'));
  if (emulate) {
    const { XRDevice, metaQuest3 } = await import('iwer');
    const device = new XRDevice(metaQuest3);
    device.installRuntime({ forceInstall: true } as any);
    const { DevUI } = await import('@iwer/devui');
    new DevUI(device);
    (window as any).xrDevice = device;
  }
  if (xrSupported || emulate) document.body.appendChild(VRButton.createButton(renderer));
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
  // the start screen: on a headset Start goes into VR (the menu and hand line-up continue there);
  // anywhere else it starts the drill straight away, driven from the keyboard
  let pageStart = false;
  const startUi = startScreen();
  const VR_SESSION = { optionalFeatures: ['local-floor', 'bounded-floor', 'layers'] };
  startUi.ready(
    async () => {
      if (xrSupported) {
        try {
          await renderer.xr.setSession(await navigator.xr!.requestSession('immersive-vr', VR_SESSION));
        } catch (e) {
          console.warn('could not enter VR', e);
          startUi.status('Could not start VR. Check the headset allows it for this page, then press Start again.');
          return;
        }
      } else pageStart = true;
      startUi.hide();
    },
    xrSupported
      ? 'Start opens the trainer in VR.'
      : matchMedia('(pointer: coarse)').matches && !matchMedia('(any-pointer: fine)').matches
        ? 'This needs a keyboard and mouse, or a Meta Quest headset.'
        : 'Keyboard: WASD to drive, IJKL to move the hand, M to squeeze the claw. The full list is at the top right. On a Meta Quest, open this page in its browser.',
  );
  renderer.xr.addEventListener('sessionstart', () => startUi.hide());
  renderer.xr.addEventListener('sessionend', () => startUi.show());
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
  const tmpQ2 = new THREE.Quaternion();
  const tmpA = new THREE.Vector3();
  const tmpM = new THREE.Matrix4();
  const chaseRig = new THREE.Matrix4();
  /** the third-person camera stays inside this part of the room */
  const camBox = room
    ? { x0: room.centre.x - room.half.x + 0.4, x1: room.centre.x + room.half.x - 0.4, z0: room.centre.z - room.half.z + 0.4, z1: room.centre.z + room.half.z - 0.4 }
    : { x0: -2.8, x1: 2.8, z0: -2.3, z1: 2.3 };
  const fpRig = new THREE.Matrix4();
  const rigM = new THREE.Matrix4();
  const chaseM = new THREE.Matrix4();
  let cmd = zeroCommand();
  let lastLink = 'connecting';
  const linkNote = () => {
    if (!remote) return '';
    const link = remote.status(performance.now());
    if (link === 'ok') return `Physics on your computer · ${Math.round(remote.rtt)} ms round trip`;
    if (link === 'busy') return 'Another headset or tab is driving';
    if (link === 'mismatch') return 'Your computer has a different kitchen or robot loaded: restart "npm run quest", then reload this page';
    return link === 'lost' ? 'Lost the connection to your computer' : 'Connecting to your computer…';
  };
  let fpsAcc = 0, fpsN = 0;
  (window as any).sim = { robot, props, remote, engine: ENGINE, world: (window as any).mj, renderer, get state() { return state; }, get task() { return task; }, zones, calib, desktop, fps: 0 };

  // ?view=<name>: look from one of the Cycles reference cameras (blender/bake_kitchen.py), to compare
  // the browser with blender/renders/ref_<name>.png. The robot and panels are hidden.
  const refViews = typeof kitchen.userData.ref_views === 'string' ? JSON.parse(kitchen.userData.ref_views) : {};
  const refView: [number[], number[], number] | null = refViews[new URLSearchParams(location.search).get('view') ?? ''] ?? null;
  const zUp = (v: number[]) => new THREE.Vector3(v[0], v[2], -v[1]);
  function showRefView([pos, target, lens]: [number[], number[], number]) {
    rig.matrix.identity();
    camera.position.copy(zUp(pos));
    camera.lookAt(zUp(target));
    camera.fov = THREE.MathUtils.radToDeg(2 * Math.atan(18 / lens / camera.aspect)); // Blender: 36 mm wide sensor
    camera.updateProjectionMatrix();
    robot.root.visible = false;
    for (const p of [menu, align, results, hud]) p.mesh.visible = false;
  }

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
      desktop.placeHands(l, qi.clone().multiply(robot.geo.restHandAxes.L), r, qi.clone().multiply(robot.geo.restHandAxes.R));
      for (const s of SIDES) toCarriage(input[HAND[s]].pos, ctrlC[s]);
    }
    // each hand must match the robot hand's position AND its X/Y/Z axes
    const alignStatus = {} as Record<Side, { pos: boolean; rot: boolean; dist: number; angle: number }>;
    for (const s of SIDES) {
      const dist = ctrlC[s].distanceTo(robot.geo.wristRest[s]);
      const angle = tmpQ2.copy(Oq).multiply(input[HAND[s]].quat).angleTo(robot.geo.restHandAxes[s]);
      alignStatus[s] = { pos: dist < OPERATOR.alignTolerance, rot: angle < OPERATOR.alignAngle, dist, angle };
    }
    const alignedEach = { L: alignStatus.L.pos && alignStatus.L.rot, R: alignStatus.R.pos && alignStatus.R.rot };
    const aligned = alignedEach.L && alignedEach.R && handsAligned(ctrlC.L, ctrlC.R, robot.geo.wristRest.L, robot.geo.wristRest.R, OPERATOR.alignTolerance);
    for (const s of SIDES) {
      if (state === 'align' && xr && alignedEach[s] && !wasAligned[s]) xrInput.pulse(HAND[s], 0.5, 80); // "locked in"
      wasAligned[s] = alignedEach[s];
      handMarkers[s].visible = state === 'align' || (state === 'menu' && xr);
      handMarkers[s].position.copy(input[HAND[s]].pos);
      handMarkers[s].quaternion.copy(input[HAND[s]].quat);
    }

    // --- menu pointer
    let startClicked = pageStart && state === 'menu';
    pageStart = false;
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
        const len = activePanel.lastHit?.distance ?? 2;
        beam.scale.set(1, 1, len);
        cursor.visible = !!activePanel.lastHit;
        cursor.position.set(0, 0, -len);
        (cursor.material as THREE.MeshBasicMaterial).color.set(id ? '#F0561C' : '#ffffff');
      } else if (pendingClick) {
        raycaster.setFromCamera(pendingClick, camera);
        if (activePanel.hit(raycaster) === 'start') startClicked = true;
      }
    } else rayLine.removeFromParent();
    pendingClick = null;

    // --- app state machine
    const prev = state;
    const t = transition(state, edges.pressed, { startClicked, aligned, autoAlign: !xr });
    state = t.next;
    if (t.resetWorld) resetWorld();
    if (state === 'align' && prev !== 'align') {
      yawPending = true;
      calib.unlock();
      camTarget = 0; // fly into the robot's head
    }
    if (state === 'menu' && prev !== 'menu') {
      calib.unlock();
      yawPending = true;
      camTarget = 1; // fly back out to third person
    }
    if (t.calibrate) {
      calib.lock();
      for (const s of SIDES) {
        calOffset[s].copy(robot.geo.wristRest[s]).sub(ctrlC[s]);
        calQuatInv[s].copy(Oq).multiply(input[HAND[s]].quat).invert();
      }
      task.start();
      say(props.some((p) => p.kind === 'dish') ? 'Go! Clear the trash, then the dishes.' : 'Go! Put the trash in the bin.');
    }
    if (t.toggleCamera) camTarget = camTarget > 0.5 ? 0 : 1;

    // --- operator -> robot targets
    const headC = toCarriage(input.head.pos, new THREE.Vector3());
    const headQC = Oq.clone().multiply(input.head.quat);
    const pt = panTilt(headQC);
    robot.targets.pan = pt.pan;
    // the head sits on the leaning torso: its tilt joint = where you look minus the torso's lean,
    // so bending forward and looking down adds up (that's how you see the base plate)
    robot.targets.tilt = pt.tilt + robot.state.lean;
    if (state === 'run') {
      robot.targets.lean = robotLean(humanLean(headC, eye, OPERATOR.hipToEye), OPERATOR.leanDeadzone, BODY_RANGE.lean[1]);
      for (const s of SIDES) {
        const h = input[HAND[s]];
        if (!h.connected) continue;
        robot.targets.wristPos[s] = (robot.targets.wristPos[s] ?? new THREE.Vector3()).copy(ctrlC[s]).add(calOffset[s]);
        robot.targets.wristQuat[s] = (robot.targets.wristQuat[s] ?? new THREE.Quaternion())
          .copy(Oq).multiply(h.quat).multiply(calQuatInv[s]).multiply(robot.geo.wristRestQuat[s]);
      }
      cmd = mapControls(input, cmd);
    } else {
      robot.targets.lean = 0;
      robot.targets.wristPos = { L: null, R: null };
      cmd = zeroCommand();
    }
    robot.grip = { L: cmd.gripL, R: cmd.gripR };
    // Desktop: the hands are moved by keys, so nothing stops them when the robot's hand is stopped by a
    // table. Keep each on a short leash from the robot's hand (and right on it while that arm is paused).
    if (!xr && state === 'run') {
      for (const s of SIDES) {
        const tp = robot.targets.wristPos[s];
        if (!tp) continue;
        const w = robot.wristInCarriage(s).pos.clone();
        const to = robot.engaged[s] ? leashed(tp, w, OPERATOR.desktopLeash) : w;
        if (to) desktop.snapHand(HAND[s], to.sub(calOffset[s]).applyMatrix4(calib.Oinv));
      }
    }

    // --- physics (here, or on the Mac)
    const alpha = tick(dt, cmd);
    if (remote) {
      const link = remote.status(performance.now());
      if (link === 'lost' && lastLink === 'ok') say('Lost the connection to your computer');
      if (link === 'ok' && lastLink === 'lost') say('Mac reconnected');
      if (link === 'mismatch' && lastLink !== 'mismatch') say('Your computer has a different kitchen or robot loaded. Restart npm run quest, then reload this page.');
      lastLink = link;
    }

    // --- visuals
    robot.syncRootToBase(alpha);
    robot.applyPose();
    wristGear.update();
    for (const p of props) {
      const tr = p.body.translation();
      const ro = p.body.rotation();
      p.object.position.lerpVectors(p.prev.pos, tmpV.set(tr.x, tr.y, tr.z), alpha);
      p.object.quaternion.slerpQuaternions(p.prev.quat, tmpQ.set(ro.x, ro.y, ro.z, ro.w), alpha);
    }
    scene.updateMatrixWorld();
    stowed.update();
    const C = robot.carriageMatrix();
    anchor.matrix.copy(C);
    anchor.matrixWorldNeedsUpdate = true;
    // third-person rig: behind and above the robot, kept inside the room
    const o = OPERATOR.chaseOffset;
    chaseRig.multiplyMatrices(C, chaseM.makeTranslation(o.x, o.y, o.z)).multiply(calib.O);
    const hw = tmpV.copy(input.head.pos).applyMatrix4(chaseRig);
    const cx = THREE.MathUtils.clamp(hw.x, camBox.x0, camBox.x1) - hw.x;
    const cz = THREE.MathUtils.clamp(hw.z, camBox.z0, camBox.z1) - hw.z;
    chaseRig.premultiply(chaseM.makeTranslation(cx, 0, cz));
    // first-person rig: camera locked to the robot's eye, head/neck limits stop the view
    const eyeNow = robot.j.EYE_Cam.getWorldPosition(tmpA).applyMatrix4(tmpM.copy(C).invert());
    const [panMin, panMax] = BODY_RANGE.pan;
    const [tiltMin, tiltMax] = BODY_RANGE.tilt;
    const headBlocked = robot.blocked.body;
    const lean = robot.state.lean; // view limits are the head limits on top of the torso's lean
    const stop = headBlocked
      ? { pan: Math.abs(robot.targets.pan - robot.state.pan) > 0.03 ? robot.state.pan : undefined,
          tilt: Math.abs(robot.targets.tilt - robot.state.tilt) > 0.03 ? robot.state.tilt - lean : undefined }
      : {};
    firstPersonCorrection(headC, headQC, eyeNow, { panMin, panMax, tiltMin: tiltMin - lean, tiltMax: tiltMax - lean }, stop, tmpM);
    fpRig.multiplyMatrices(C, tmpM).multiply(calib.O);
    // fly between them
    camBlend = THREE.MathUtils.clamp(camBlend + Math.sign(camTarget - camBlend) * (dt / CAM_FLY_S), 0, 1);
    if (Math.abs(camTarget - camBlend) < 1e-3) camBlend = camTarget;
    const k = ease(camBlend);
    blendRigid(fpRig, chaseRig, k, rigM);
    // hide the robot's own head once the camera is inside it
    if (camBlend < 0.35) camera.layers.disable(OWN_HEAD_LAYER);
    else camera.layers.enable(OWN_HEAD_LAYER);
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
        if (newBest) localStorage.setItem(BEST_KEY, task.score.toFixed(2));
        say(`Done! Score ${task.score.toFixed(1)} s`);
      }
    }
    menu.mesh.visible = state === 'menu';
    align.mesh.visible = state === 'align';
    results.mesh.visible = state === 'run' && task.finished;
    hud.mesh.visible = state === 'run';
    for (const d of gripDots) d.visible = state === 'run' || state === 'align';
    // tell the operator why leaning does nothing (instead of it silently not working)
    const leanShort = robot.targets.lean - robot.state.lean > 0.08;
    leanBlockedFor = state === 'run' && robot.blocked.lean && leanShort ? leanBlockedFor + dt : 0;
    if (leanBlockedFor > 0.5 && timer.getElapsed() - leanHintAt > 5) {
      leanHintAt = timer.getElapsed();
      say('Lean blocked: the torso or an arm is touching something');
    }
    const driving = Math.abs(cmd.forward) + Math.abs(cmd.strafe) + Math.abs(cmd.turn) > 0.3;
    driveBlockedFor = state === 'run' && robot.blocked.base && driving ? driveBlockedFor + dt : 0;
    if (driveBlockedFor > 0.7 && timer.getElapsed() - driveHintAt > 6) {
      driveHintAt = timer.getElapsed();
      const armTouching = robot.depth(ARMS_ONLY) > 0;
      say(armTouching ? 'Can\'t drive that way: an arm is touching something. Lift it or back up' : 'Can\'t drive that way: something is in the way');
    }
    for (const s of SIDES) {
      ghosts[s].visible = state === 'align';
      ghosts[s].traverse((o) => {
        const m = (o as THREE.Mesh).material as THREE.MeshBasicMaterial | undefined;
        if (m?.color) m.color.set(alignedEach[s] ? '#43C463' : '#59d7ff');
      });
      const tp = robot.targets.wristPos[s];
      const paused = state === 'run' && !robot.engaged[s];
      reachMarks[s].visible = state === 'run' && !!tp && (paused || !robot.reached[s]);
      (reachMarks[s].material as THREE.MeshBasicMaterial).color.set(paused ? '#3aa0ff' : '#ff3b30');
      if (tp) reachMarks[s].position.copy(tp);
      pauseGhosts[s].visible = paused;
      if (paused) {
        const w = robot.wristInCarriage(s);
        pauseGhosts[s].position.copy(w.pos);
        pauseGhosts[s].quaternion.copy(w.quat);
      }
    }
    placeHud(xr);
    if (state === 'menu') drawMenu(menu, best(), xr, linkNote(), room ? 'Your scanned room · trash drill' : undefined);
    else if (state === 'align') drawAlign(align, alignStatus, xr);
    if (state === 'run') {
      const count = (kind: string) => props.filter((p) => p.kind === kind).length;
      const done = (kind: string) => props.filter((p) => p.kind === kind && task.status.get(p.name) === 'done').length;
      if (frameNo++ % 6 === 0) drawHud(hud, task, log, count('trash'), count('dish'), done('trash'), done('dish'));
      if (task.finished && results.mesh.visible && frameNo % 30 === 1) drawResults(results, task, best(), newBest, xr);
    }
    const motion = Math.min(1, robot.speed / TOP.forward + Math.abs(robot.base.angvel().y) / TOP.turn);
    const flying = camBlend > 0 && camBlend < 1 ? Math.sin(Math.PI * camBlend) * 0.6 : 0; // comfort while the camera flies
    (vignette.material as THREE.ShaderMaterial).uniforms.strength.value = Math.max(flying, state === 'run' && camBlend === 0 ? motion * 0.75 : 0);

    if (refView) showRefView(refView);
    // debugging from the console: sim.cam = { pos: [x, y, z], target: [x, y, z], fov? } looks from anywhere
    const dbg = (window as any).sim.cam;
    if (dbg && !xr) {
      rig.matrix.identity();
      camera.layers.enable(OWN_HEAD_LAYER); // looking from outside: show the whole robot
      camera.position.fromArray(dbg.pos);
      camera.lookAt(tmpV.fromArray(dbg.target));
      if (dbg.fov) { camera.fov = dbg.fov; camera.updateProjectionMatrix(); }
    }
    renderer.render(scene, camera);
  });
  let frameNo = 0;

  function placeHud(xr: boolean) {
    // the desktop view looks down at the worktop, so there the results sit lower, facing it, and
    // their title is not cut off at the top of the screen; in a headset they stay at eye height
    results.mesh.position.y = eye.y - (xr ? 0.1 : 0.3);
    results.mesh.rotation.x = xr ? 0 : -0.3;
    const grip = xrInput.grips.left;
    if (xr && grip) {
      if (hud.mesh.parent !== grip) {
        // beside the outer side of the left wrist, tilted toward the eyes, so it never covers the
        // robot's claw (which extends forward from the controller in first person)
        grip.add(hud.mesh);
        hud.mesh.position.set(-0.085, 0.045, 0.06);
        hud.mesh.rotation.set(-0.7, 0.55, 0.15);
        hud.mesh.scale.setScalar(0.85);
      }
    } else if (hud.mesh.parent !== camera) {
      // top left of the screen: the robot's hands rest in the lower half of the view
      camera.add(hud.mesh);
      hud.mesh.position.set(-0.3, 0.15, -0.5);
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
    '</table><p>On a Quest: open this page in the headset\'s browser and press <b>Start</b>.</p>';
}

// Offline: cache the whole simulator on the device (production builds only). The first launch with
// Wi-Fi fills the cache; after that it starts without a connection and updates when online.
if (import.meta.env.PROD && 'serviceWorker' in navigator) {
  addEventListener('load', () => navigator.serviceWorker.register('./sw.js').catch((e) => console.warn('offline cache unavailable', e)));
}

main().catch((e) => {
  console.error(e);
  setLoading('Failed to start: ' + (e?.message ?? e));
});
