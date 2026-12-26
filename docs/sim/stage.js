// SoloXR project page: the simulator snippets.
//
// One mjswan engine (MuJoCo compiled to WebAssembly, drawn with three.js) serves every snippet on
// the page. It starts when the first snippet comes into view; its viewer then moves into whichever
// snippet is most visible, and the other snippets show a still. With no snippet in view it stops.
//
// The scene (data/scene.mjz) has two stations, each a Unitree G1 with Pika grippers at
// the paper's table (0.72 m high, 5 cm away): "stock" on the left and "soloxr" on the right, seen
// from the front. Every control step sets the arm and waist joints of both robots to the angles of
// the active snippet directly (contacts are off in the scene), so the robots show the recorded or
// planned angles exactly, at any replay speed; the grippers follow their openings by actuator.
// Each station also has tweezers and a basket, placed by the page (data/task.json): they were not
// recorded, so the tweezers follow the right gripper from the recorded grasp to the release.
// - sessions: both stations replay one episode each, or their whole sessions, on one
//   clock, with a timeline each, split into the paper's episode phases (data/phases.json);
// - reset: from the same start pose, a straight joint-space move (left) and SoloXR's planned route
//   (right), with the lowest table clearance of each, replayed from data/reset_moves.json (computed
//   in advance with the planner, for the launch move and all 301 recorded end poses, in the order
//   the button steps through them). Its tables carry a basket, tweezers, two blocks and a cup,
//   beyond the reach of every reset move.
// Recorded joint angles: data/comparison.json. Between SoloXR episodes the arms follow the reset
// route planned from the recorded end pose (data/soloxr_resets.json; recomputed, not recorded);
// between stock episodes nothing was recorded, so the last pose holds.
//
// The camera, renderer and orbit controls are read from `engine.runtime`, an internal of
// mjswan 0.14.0, the version in vendor/.
import { createEngine } from './vendor/mjswan/mjswan.js';

const here = (path) => new URL(path, import.meta.url).href;
const STATIONS = ['stock', 'soloxr'];
const CONTROL_DT = 0.02; // s, one control step of the engine
const ROUTE_SPEED = 1.0; // rad/s, fastest joint on a SoloXR route, as on the robot
const ARM = 15; // index of left_shoulder_pitch_joint among the 29 G1 joints; the 14 arm joints follow
const OPEN_M = 0.045; // gripper opening in the reset snippet, m
const ARM_JOINTS = /waist|shoulder|elbow|wrist/; // the joints set directly; legs and grippers follow their actuators
const LABEL_LIFT = 0.50; // m above the torso link where a station's label sits, below the switch at the top of the stage
const HOLD_S = 1.6; // pause at the end of a reset move before it plays again, s
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;
const clamp = (x, lo, hi) => Math.min(Math.max(x, lo), hi);
const pct = (x) => `${clamp(x, 0, 1) * 100}%`;
const fmtClock = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
const el = (tag, cls) => Object.assign(document.createElement(tag), { className: cls || '' });

// ---------------------------------------------------------------- data

const json = (p) => fetch(here(p)).then((r) => r.json());
const bytes = (p) => fetch(here(p)).then((r) => r.arrayBuffer()).then((b) => new Uint8Array(b));
let data = null;
const dataReady = Promise.all([
  json('data/scene_info.json'),
  json('data/comparison.json'),
  json('data/soloxr_resets.json'),
  json('data/phases.json'),
  json('data/task.json'),
  json('data/reset_moves.json'),
]).then(([info, sessions, resets, phases, task, moves]) => (data = { ...prepare(info, sessions, resets, phases, task), moves }));

function prepare(info, sessions, resets, phases, task) {
  const joints = info.joints.filter((n) => n.startsWith('stock_')).map((n) => n.slice('stock_'.length));
  const legs = new Set(joints.filter((n) => /hip|knee|ankle/.test(n)));
  // One entry per actuated joint, in model joint order (as joint_position_command reads it).
  const sources = info.command_order.map(({ joint, actuator }) => {
    const station = STATIONS.find((s) => actuator.startsWith(`${s}_`));
    const name = joint.slice(station.length + 1);
    if (actuator.endsWith('left_pika_opening')) return { station, ee: 0 };
    if (actuator.endsWith('right_pika_opening')) return { station, ee: 1 };
    if (legs.has(name)) return { station, fixed: info.stance[name] };
    return { station, q: joints.indexOf(name) };
  });
  const clocks = {};
  for (const s of STATIONS) {
    const origin = sessions[s][0].start;
    clocks[s] = sessions[s].map((e, i) => {
      const from = e.start - origin;
      const to = from + e.t.at(-1);
      const reset = s === 'soloxr' && resets[i]?.ok ? resets[i] : null;
      const resetEnd = reset ? to + (reset.path.length - 1) * reset.period_s : to;
      // The paper's phases; the failed stock episode has none (it is left out of the phase medians).
      const ph = phases[s][e.name.slice(0, 12)];
      const grasp = ph ? from + ph.grasp : null;
      const release = ph ? from + ph.release : null;
      return { ...e, index: i, from, to, grasp, release, reset, resetEnd, failed: !ph, task: task.stations[s].episodes[e.name.slice(0, 12)] };
    });
  }
  // The session ends with its last episode (7.6 min and 3.9 min in the paper); the clock runs on
  // through SoloXR's last reset.
  const end = { stock: clocks.stock.at(-1).to, soloxr: clocks.soloxr.at(-1).to };
  const clockEnd = Math.max(clocks.stock.at(-1).resetEnd, clocks.soloxr.at(-1).resetEnd);
  const direct = joints.flatMap((n, i) => (ARM_JOINTS.test(n) ? [i] : []));
  return { info, joints, legs, direct, sources, clocks, end, clockEnd, task, standing: joints.map((n) => info.stance[n] ?? 0) };
}

function sample(path, s) {
  const i0 = clamp(Math.floor(s), 0, path.length - 1);
  const i1 = Math.min(i0 + 1, path.length - 1);
  const f = clamp(s - i0, 0, 1);
  return path[i0].map((v, j) => v + (path[i1][j] - v) * f);
}

/** Last index k with t[k] <= x. */
function lowerIndex(t, x) {
  let lo = 0;
  let hi = t.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (t[mid] <= x) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

/** One station at session time t: joint angles, gripper openings, phase and finished episodes. */
function sessionFrame(station, t) {
  const eps = data.clocks[station];
  let e = eps[0];
  for (const ep of eps) if (ep.from <= t) e = ep;
  const local = clamp(t - e.from, 0, e.t.at(-1));
  const k = lowerIndex(e.t, local);
  const span = e.t[Math.min(k + 1, e.t.length - 1)] - e.t[k];
  const s = k + (span > 0 ? (local - e.t[k]) / span : 0);
  const q = sample(e.q, s);
  const ee = sample(e.ee, s);
  let phase = t > e.to ? 'gap' : e.failed ? 'failed' : t < e.grasp ? 'approach' : t < e.release ? 'carry' : 'after';
  if (e.reset && t > e.to) {
    const at = (t - e.to) / e.reset.period_s;
    q.splice(ARM, 14, ...sample(e.reset.path, at));
    if (t < e.resetEnd) phase = 'reset';
  }
  return { q, ee, phase, episode: e.index + 1, failed: e.failed, task: taskAt(station, e, t) };
}

// The tweezers and the basket, which were not recorded: the tweezers lie on the table where the
// gripper closed, move with it from the grasp to the release, and drop into the basket where it
// opened (sim/data/task.json, from the recorded arm and the paper's grasp and release times).
const DROP_S = 0.3;
function taskAt(station, e, t) {
  const T = data.task.stations[station];
  const fallback = Object.values(T.episodes)[0];
  const ep = e.task ?? fallback;
  let tweezers;
  if (e.failed || t < e.grasp) tweezers = (e.task ?? fallback).table;
  else if (t < e.release) tweezers = { held: ep.offset };
  else {
    const f = clamp((t - e.release) / DROP_S, 0, 1);
    tweezers = f < 1 ? blendPose(ep.letgo, ep.rest, f * f) : ep.rest;
  }
  return { basket: T.basket, tweezers };
}

function blendPose(a, b, f) {
  const sign = a.quat.reduce((acc, v, i) => acc + v * b.quat[i], 0) < 0 ? -1 : 1;
  const q = a.quat.map((v, i) => v + (sign * b.quat[i] - v) * f);
  const n = Math.hypot(...q);
  return { pos: a.pos.map((v, i) => v + (b.pos[i] - v) * f), quat: q.map((v) => v / n) };
}

// ---------------------------------------------------------------- reset moves

// pose_planner.timing.time_parameterize: each segment at a fixed period, fastest joint at `speed`.
function timeParameterize(start, waypoints, period = CONTROL_DT, speed = ROUTE_SPEED) {
  const out = [start];
  let prev = start;
  for (const end of waypoints) {
    const steps = Math.max(1, Math.ceil(Math.max(...end.map((v, j) => Math.abs(v - prev[j]))) / (speed * period)));
    for (let k = 1; k <= steps; k++) out.push(prev.map((v, j) => v + ((end[j] - v) * k) / steps));
    prev = end;
  }
  return out;
}

// ---------------------------------------------------------------- engine

const viewer = el('div', 'sim-viewer');
let engine = null;
let ctx = null; // the command term's context: mujoco, mjModel, mjData, bodies
let enginePromise = null;
let active = null; // the snippet the viewer is in
let driver = null; // the engine's command term, once the engine has loaded

class SnippetDriver {
  constructor(termName, config, context) {
    ctx = context;
    this.command = new Float32Array(data.sources.length);
    driver = this;
  }
  getCommand() {
    return this.command;
  }
  update(dt) {
    if (active) this.apply(active.step(dt));
  }
  apply(frames) {
    data.sources.forEach((src, a) => {
      const f = frames[src.station];
      this.command[a] = src.ee !== undefined ? f.ee[src.ee] : src.fixed !== undefined ? src.fixed : f.q[src.q];
    });
    setPose(frames);
  }
  reset() {}
}

// The arm and waist joints of both robots take the frame's angles, at rest; the rest of the body is
// left to its actuators.
let addr = null;
function setPose(frames) {
  const { mjData, mjModel, mujoco } = ctx;
  if (!mjData) return;
  addr ??= Object.fromEntries(
    STATIONS.map((s) => [
      s,
      data.direct.map((i) => {
        const joint = `${s}_${data.joints[i]}`;
        const id = mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_JOINT.value, joint);
        const actuator = data.info.command_order.find((c) => c.joint === joint).actuator;
        const a = mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_ACTUATOR.value, actuator);
        return { i, q: mjModel.jnt_qposadr[id], v: mjModel.jnt_dofadr[id], a };
      }),
    ]),
  );
  for (const s of STATIONS) {
    // The motor target too: the engine may apply the previous command after this step's pose.
    for (const { i, q, v, a } of addr[s]) {
      mjData.qpos[q] = frames[s].q[i];
      mjData.qvel[v] = 0;
      mjData.ctrl[a] = frames[s].q[i];
    }
  }
  mujoco.mj_forward(mjModel, mjData);
  placeTask(frames);
}

// Mocap bodies: each station's basket and tweezers, where held tweezers follow the right tool centre point,
// and the objects on the reset snippet's tables.
let taskIds = null;
function placeTask(frames) {
  const { mjData, mjModel, mujoco } = ctx;
  const id = (type, name) => mujoco.mj_name2id(mjModel, mujoco.mjtObj[type].value, name);
  taskIds ??= Object.fromEntries(
    STATIONS.map((s) => [
      s,
      {
        bodies: [id('mjOBJ_BODY', `${s}_basket`), id('mjOBJ_BODY', `${s}_tweezers`), id('mjOBJ_BODY', `${s}_props`)],
        basket: mjModel.body_mocapid[id('mjOBJ_BODY', `${s}_basket`)],
        tweezers: mjModel.body_mocapid[id('mjOBJ_BODY', `${s}_tweezers`)],
        props: mjModel.body_mocapid[id('mjOBJ_BODY', `${s}_props`)],
        table: id('mjOBJ_BODY', `${s}_table`),
        tcp: id('mjOBJ_SITE', `${s}_right_pika_tcp`),
      },
    ]),
  );
  for (const s of STATIONS) {
    const task = frames[s].task;
    const ids = taskIds[s];
    // The reset snippet's table layout, in the station frame.
    const y = mjData.xpos[3 * ids.table + 1];
    setMocap(ids.props, frames[s].props ? [0, y, 0] : [0, 0, -2], [1, 0, 0, 0]);
    if (!task) {
      setMocap(ids.basket, [0, 0, -2], [1, 0, 0, 0]);
      setMocap(ids.tweezers, [0, 0, -2], [1, 0, 0, 0]);
      continue;
    }
    setMocap(ids.basket, task.basket, [1, 0, 0, 0]);
    let pose = task.tweezers;
    if (pose.held) {
      const p = Array.from(mjData.site_xpos.subarray(3 * ids.tcp, 3 * ids.tcp + 3));
      const R = Array.from(mjData.site_xmat.subarray(9 * ids.tcp, 9 * ids.tcp + 9));
      const off = pose.held;
      const Ro = quatToMat(off.quat);
      pose = {
        pos: [0, 1, 2].map((r) => p[r] + R[3 * r] * off.pos[0] + R[3 * r + 1] * off.pos[1] + R[3 * r + 2] * off.pos[2]),
        quat: matToQuat(matMul(R, Ro)),
      };
    }
    setMocap(ids.tweezers, pose.pos, pose.quat);
  }
  mujoco.mj_kinematics(mjModel, mjData);
  // The renderer moves only the bodies it found to have joints when the scene loaded.
  const moving = engine?.runtime.dynamicBodyIds;
  if (moving) for (const s of STATIONS) for (const b of taskIds[s].bodies) moving.add(b);
}

function setMocap(k, pos, quat) {
  ctx.mjData.mocap_pos.set(pos, 3 * k);
  ctx.mjData.mocap_quat.set(quat, 4 * k);
}

const matMul = (A, B) => [0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c]));
function quatToMat([w, x, y, z]) {
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}
function matToQuat(m) {
  const [a, b, c, d, e, f, g, h, i] = m;
  const tr = a + e + i;
  let q;
  if (tr > 0) {
    const k = Math.sqrt(tr + 1) * 2;
    q = [k / 4, (h - f) / k, (c - g) / k, (d - b) / k];
  } else if (a > e && a > i) {
    const k = Math.sqrt(1 + a - e - i) * 2;
    q = [(h - f) / k, k / 4, (b + d) / k, (c + g) / k];
  } else if (e > i) {
    const k = Math.sqrt(1 + e - a - i) * 2;
    q = [(c - g) / k, (b + d) / k, k / 4, (f + h) / k];
  } else {
    const k = Math.sqrt(1 + i - a - e) * 2;
    q = [(d - b) / k, (c + g) / k, (f + h) / k, k / 4];
  }
  return q;
}

function ensureEngine() {
  enginePromise ??= (async () => {
    const [, scene, onnx] = await Promise.all([dataReady, bytes('data/scene.mjz'), bytes('data/passthrough.onnx')]);
    const e = await createEngine(viewer);
    await e.loadScene({ model: scene, modelFormat: 'mjz', controlDt: CONTROL_DT });
    await e.setPolicy({
      config: {
        policy_num_actions: 1,
        commands: { drive: { name: 'SnippetDriver' } },
        observations: { actor: [{ name: 'zero', native: 'constant', value: [0], size: 1 }] },
        actions: { drive: { type: 'joint_position_command', command_name: 'drive', actuator_names: ['.*'], use_default_offset: false } },
      },
      onnx,
      plugins: { commands: { SnippetDriver } },
    });
    const controls = e.runtime.controls;
    controls.enableZoom = false; // the wheel scrolls the page
    controls.enablePan = false;
    if (matchMedia('(pointer: coarse)').matches) controls.enabled = false; // a touch drag scrolls the page
    e.camera.setTracking(false);
    whiteStage(e.runtime.scene);
    noGrab(e.runtime.scene);
    pressSlack(controls.domElement);
    oneUpdatePerFrame(controls);
    engine = e;
    return e;
  })();
  return enginePromise;
}

// A white stage: the floor lit from within so only the shadows darken it, on a white background,
// so the floor has no visible edge against the sky (the engine does not read material emission).
const FLOOR_GLOW = 0.41; // 0.47 minus what the scene's front light adds on the floor
function whiteStage(scene) {
  scene.traverse((o) => {
    if (!o.isMesh || o.userData.geomId !== 0) return;
    const m = o.material;
    m.map = null;
    m.color.setRGB(1, 1, 1);
    m.emissive?.setRGB(FLOOR_GLOW, FLOOR_GLOW, FLOOR_GLOW);
    m.roughness = 1;
    m.specularIntensity = 0;
    m.needsUpdate = true;
    scene.background = m.color.clone();
  });
}

// A drag always turns the view. The engine would otherwise grab the body under the pointer and pull it with a
// spring: the arms are set every frame and barely move, but the legs follow their actuators and bend, and the view
// stays still. The engine skips objects marked ignoreDragForce when it picks one (it marks terrain that way).
function noGrab(scene) {
  scene.traverse((o) => {
    if (o.isMesh) o.userData.ignoreDragForce = true;
  });
}

// A press turns the view only once the pointer has moved PRESS_SLACK pixels. One pixel turns the view by about
// 0.66°, and a trackpad click, or a hand resting on the mouse, moves the pointer by a pixel or two, so every press made
// the view jump, the floor in front of the robots most. The canvas does not see the press until then; the orbit
// controls then get it at the current pointer position, so the turn starts from there without a jump.
const PRESS_SLACK = 5;
function pressSlack(canvas) {
  let press = null;
  let forwarding = false;
  canvas.parentElement.addEventListener('pointerdown', (e) => {
    if (forwarding || e.target !== canvas || e.pointerType === 'touch') return;
    e.stopPropagation();
    press = { x: e.clientX, y: e.clientY, id: e.pointerId, button: e.button };
  }, true);
  addEventListener('pointermove', (e) => {
    if (!press || e.pointerId !== press.id || Math.hypot(e.clientX - press.x, e.clientY - press.y) < PRESS_SLACK) return;
    const { id, button } = press;
    press = null;
    forwarding = true;
    canvas.dispatchEvent(new PointerEvent('pointerdown', {
      bubbles: true, cancelable: true, isPrimary: true, pointerId: id, pointerType: e.pointerType,
      button, buttons: e.buttons, clientX: e.clientX, clientY: e.clientY,
    }));
    forwarding = false;
  });
  const end = (e) => { if (press && e.pointerId === press.id) press = null; };
  addEventListener('pointerup', end);
  addEventListener('pointercancel', end);
}

// The camera moves once per frame. The orbit controls (three.js OrbitControls) update the camera inside every pointer
// move as well as in the engine's frame loop, and with the engine's damping each update covers a tenth of the remaining
// turn, so a frame that received a pointer move turned about twice as far as one that did not. Pointer moves and frames
// do not arrive in step, so a steady drag turned in alternating steps (24 and 57 mm of camera travel in Chrome) and the
// view shook, the floor and the feet most, since they are farthest from the point the view turns around.
function oneUpdatePerFrame(controls) {
  for (const key of ['_onMouseMove', '_onTouchMove']) {
    const handler = controls[key];
    controls[key] = (e) => {
      const update = controls.update;
      controls.update = () => false;
      try {
        handler(e);
      } finally {
        controls.update = update;
      }
    };
  }
}

function showStations(list) {
  for (const group of Object.values(ctx?.bodies ?? {})) {
    const s = STATIONS.find((x) => group.name?.startsWith(`${x}_`));
    if (s) group.visible = list.includes(s);
  }
}

function sleep() {
  engine.pause();
  engine.runtime.renderer.setAnimationLoop(null);
}

function wake() {
  engine.runtime.renderer.setAnimationLoop(engine.runtime.render);
  engine.play();
}

let pending = null; // the snippet waiting for the engine to load
async function activate(snippet) {
  if (snippet === active) return;
  active?.frame.classList.remove('live');
  active = null;
  if (!snippet) {
    pending = null;
    if (engine) sleep();
    return;
  }
  snippet.frame.prepend(viewer);
  const pendingFor = snippet;
  pending = snippet;
  await ensureEngine();
  if (pending !== pendingFor) return;
  wake();
  showStations(snippet.stations);
  snippet.enter?.();
  driver?.apply(snippet.step(0)); // the first frame drawn shows this snippet's pose, not the previous one's
  engine.camera.set(snippet.camera);
  active = snippet;
  snippet.frame.classList.add('live');
}

// Each label sits above its robot, wherever the reader turns the camera.
function project(p, w, h) {
  const cam = engine.runtime.camera;
  const v = [p[0], p[2], -p[1], 1]; // MuJoCo to three.js coordinates
  const mul = (m, x) => [0, 1, 2, 3].map((r) => m[r] * x[0] + m[4 + r] * x[1] + m[8 + r] * x[2] + m[12 + r] * x[3]);
  const c = mul(cam.projectionMatrix.elements, mul(cam.matrixWorldInverse.elements, v));
  if (c[3] <= 0) return null;
  return [((c[0] / c[3] + 1) / 2) * w, ((1 - c[1] / c[3]) / 2) * h];
}

const torsoIds = {};
function placeLabels() {
  requestAnimationFrame(placeLabels);
  if (!active || !ctx?.mjData) return;
  const { mujoco, mjModel, mjData } = ctx;
  const w = active.frame.clientWidth;
  const h = active.frame.clientHeight;
  for (const tag of active.frame.querySelectorAll('.tag[data-station]')) {
    const s = tag.dataset.station;
    torsoIds[s] ??= mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_BODY.value, `${s}_torso_link`);
    const b = torsoIds[s];
    const at = project([mjData.xpos[3 * b], mjData.xpos[3 * b + 1], mjData.xpos[3 * b + 2] + LABEL_LIFT], w, h);
    tag.hidden = !at;
    if (at) tag.style.transform = `translate(${at[0]}px, ${at[1]}px) translate(-50%, -100%)`;
  }
}
requestAnimationFrame(placeLabels);

// Each table top turns red while its robot's pose is below it (reset snippet).
const tableTops = {};
function tintTables(below) {
  if (!ctx?.mjModel) return;
  const { mujoco, mjModel } = ctx;
  const root = ctx.mujocoRoot ?? ctx.scene;
  for (const s of STATIONS) {
    if (!tableTops[s]) {
      const id = mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_GEOM.value, `${s}_table_top`);
      root?.traverse((o) => {
        if (o.isMesh && o.userData.geomId === id && !tableTops[s]) {
          o.material = o.material.clone();
          tableTops[s] = { mesh: o, color: o.material.color.clone() };
        }
      });
    }
    const t = tableTops[s];
    if (!t) continue;
    // Red and see-through while the robot is inside, so the part in the tabletop shows.
    const m = t.mesh.material;
    m.color.copy(below[s] ? t.color.clone().setRGB(0.86, 0.22, 0.18) : t.color);
    if (m.transparent !== Boolean(below[s])) {
      m.transparent = Boolean(below[s]);
      m.opacity = below[s] ? 0.55 : 1;
      m.depthWrite = !below[s];
      m.needsUpdate = true;
    }
  }
}

// ---------------------------------------------------------------- snippets

// What each robot is doing, in the paper's phases of an episode (sessionFrame's `phase`).
const PHASE_TEXT = {
  approach: 'before the grasp',
  carry: 'grasp to release',
  after: 'after the release',
  failed: 'failed episode',
  reset: 'planned reset',
};

// Sessions: both stations on one clock, a timeline per station in the paper's phases.
// "cycle": from the start of the episode of each session closest to its median phases
// (phases.json: stock episode_0010, SoloXR episode_0007) until SoloXR starts its second episode after
// it, which is when XR-Teleoperate starts its next one. "session": both whole sessions from their starts.
const CYCLE = { stock: 'episode_0010', soloxr: 'episode_0007' };
const CYCLE_EPISODES = 2; // SoloXR episodes in the window
function spans() {
  const at = (s, name) => data.clocks[s].findIndex((e) => e.name.startsWith(name));
  const i = at('soloxr', CYCLE.soloxr);
  const origin = { stock: data.clocks.stock[at('stock', CYCLE.stock)].from, soloxr: data.clocks.soloxr[i].from };
  return {
    cycle: { origin, length: data.clocks.soloxr[i + CYCLE_EPISODES].from - origin.soloxr },
    session: { origin: { stock: 0, soloxr: 0 }, length: data.clockEnd },
  };
}

function sessions(root) {
  const frame = root.querySelector('.frame');
  const state = { t: 0, speed: 4, playing: !reduceMotion, span: 'cycle' }; // both spans start at 4x; a switch keeps the speed
  const heads = {};
  const counts = {};
  const phases = {};
  const clockEl = root.querySelector('[data-clock]');
  const playBtn = root.querySelector('[data-act="play"]');
  let SPANS = null;
  let span = null;

  const local = (s, t) => span.origin[s] + t; // session time of station s at span time t

  function drawTracks() {
    span = SPANS[state.span];
    const L = span.length;
    for (const s of STATIONS) {
      const track = root.querySelector(`.track[data-row="${s}"]`);
      track.replaceChildren();
      const o = span.origin[s];
      const add = (a, b, kind, title) => {
        const x0 = clamp(a - o, 0, L);
        const x1 = clamp(b - o, 0, L);
        if (x1 <= x0) return;
        const seg = el('span', `seg ${kind}`);
        seg.style.left = pct(x0 / L);
        seg.style.width = pct((x1 - x0) / L);
        seg.title = title;
        track.append(seg);
      };
      data.clocks[s].forEach((e, i) => {
        const n = `Episode ${i + 1}`;
        if (e.failed) add(e.from, e.to, 'failed', `${n}: failed`);
        else {
          add(e.from, e.grasp, 'approach', `${n}: before the grasp`);
          add(e.grasp, e.release, 'carry', `${n}: grasp to release`);
          add(e.release, e.to, 'after', `${n}: after the release`);
        }
        if (e.reset) add(e.to, e.resetEnd, 'reset', `${n}: planned reset`);
      });
      if (state.span === 'session') {
        // The shorter session's bar stops at its end, so the empty rest does not read as a scene reset.
        if (data.end[s] < L) {
          const over = el('span', 'over');
          over.style.left = pct(data.end[s] / L);
          track.append(over);
        }
        const end = el('span', 'end');
        end.style.left = pct(data.end[s] / L);
        end.textContent = fmtClock(data.end[s]);
        track.append(end);
      }
      heads[s] = el('span', 'head');
      track.append(heads[s]);
      counts[s] = root.querySelector(`.count[data-row="${s}"] b`);
      phases[s] = root.querySelector(`.tag[data-station="${s}"] span`);
    }
  }

  for (const track of root.querySelectorAll('.track')) {
    const seek = (e) => {
      if (!span) return;
      const r = track.getBoundingClientRect();
      state.t = clamp((e.clientX - r.left) / r.width, 0, 1) * span.length;
      show();
    };
    track.addEventListener('pointerdown', (e) => {
      track.setPointerCapture(e.pointerId);
      seek(e);
      track.onpointermove = seek;
    });
    track.addEventListener('pointerup', () => {
      track.onpointermove = null;
    });
  }

  function phaseText(s, f) {
    if (state.span === 'session' && state.t > data.end[s]) return 'all 11 episodes done';
    if (f.phase === 'gap') return s === 'stock' ? 'scene reset, not recorded' : 'scene reset';
    if (f.phase === 'reset') return PHASE_TEXT.reset;
    return `episode ${f.episode}: ${PHASE_TEXT[f.phase]}`;
  }

  // Successful episodes finished since the start of the span.
  const finished = (s, t) => data.clocks[s].filter((e) => !e.failed && e.from >= span.origin[s] && e.to <= local(s, t)).length;

  function show(frames) {
    for (const b of root.querySelectorAll('[data-span]')) {
      if (b.tagName === 'BUTTON') b.setAttribute('aria-pressed', String(b.dataset.span === state.span));
      else b.hidden = b.dataset.span !== state.span;
    }
    if (!span) return;
    for (const s of STATIONS) {
      if (!heads[s]) continue;
      heads[s].style.left = pct(state.t / span.length);
      const f = frames?.[s] ?? sessionFrame(s, local(s, state.t));
      counts[s].textContent = finished(s, state.t);
      if (phases[s]) phases[s].textContent = phaseText(s, f);
    }
    if (clockEl) clockEl.textContent = `${fmtClock(state.t)} of ${fmtClock(span.length)}`;
    if (playBtn) playBtn.textContent = state.playing ? 'Pause' : 'Play';
    for (const b of root.querySelectorAll('[data-speed]')) b.setAttribute('aria-pressed', String(Number(b.dataset.speed) === state.speed));
  }

  root.addEventListener('click', (ev) => {
    const b = ev.target.closest('button');
    if (!b || !SPANS) return;
    if (b.dataset.span && b.dataset.span !== state.span) {
      state.span = b.dataset.span;
      state.t = 0;
      state.playing = !reduceMotion;
      drawTracks();
    }
    if (b.dataset.speed) state.speed = Number(b.dataset.speed);
    if (b.dataset.act === 'play') state.playing = !state.playing;
    if (b.dataset.act === 'restart') {
      state.t = 0;
      state.playing = true;
    }
    show();
  });

  dataReady.then(() => {
    SPANS = spans();
    drawTracks();
    show();
  });

  return {
    root,
    frame,
    state,
    stations: STATIONS,
    camera: { lookat: [0.3, 0, 0.97], distance: 2.55, azimuth: 186, elevation: -17, fovy: 40 },
    step(dt) {
      if (state.playing && span) {
        state.t += dt * state.speed;
        if (state.t > span.length + 2 * state.speed) state.t = 0;
      }
      const t = Math.min(state.t, span?.length ?? 0);
      const frames = Object.fromEntries(STATIONS.map((s) => [s, sessionFrame(s, span ? local(s, t) : 0)]));
      show(frames);
      tintTables({});
      return frames;
    },
  };
}

// Reset: from one start pose, a straight joint-space move (left) and the planned route (right).
// "launch": from the resting pose, XR-Teleoperate's move to its default pose against SoloXR's first
// reset to the ready pose. "episode": from the final arm pose of a recorded episode, both to the
// resting pose, which every straight move from a working pose passes through the tabletop to reach.
function resets(root) {
  const frame = root.querySelector('.frame');
  const st = { case: 'launch', rank: 0, t: 0, paths: null, inside: null, results: null };
  const tags = Object.fromEntries(STATIONS.map((s) => [s, root.querySelector(`.tag[data-station="${s}"] b`)]));
  const rows = Object.fromEntries(STATIONS.map((s) => [s, root.querySelector(`.readout[data-row="${s}"]`)]));
  const NAMES = {
    launch: { stock: 'XR-Teleoperate, straight to its default start pose', soloxr: 'SoloXR, planned to the ready pose' },
    episode: { stock: 'Straight to the resting pose', soloxr: 'SoloXR, planned to the resting pose' },
  };
  const TAGS = {
    launch: { stock: 'XR-Teleoperate', soloxr: 'SoloXR' },
    episode: { stock: 'Straight move', soloxr: 'SoloXR' },
  };

  // The move to show, from data/reset_moves.json: its start pose, SoloXR's route, the lowest clearance of
  // each move and the shown steps during which each arm is inside the tabletop.
  function prepare() {
    const launch = st.case === 'launch';
    const m = launch ? data.moves.launch : data.moves.episodes[st.rank];
    const routes = { stock: [launch ? new Array(14).fill(0) : data.moves.home], soloxr: m.plan.ok ? m.plan.waypoints : [] };
    st.paths = Object.fromEntries(STATIONS.map((s) => [s, timeParameterize(m.start, routes[s])]));
    st.inside = m.inside;
    st.results = { plan: m.plan, stock: m.low.stock, soloxr: m.plan.ok ? m.low.soloxr : null };
    st.t = -HOLD_S / 2;
    show();
  }

  function show() {
    for (const b of root.querySelectorAll('[data-case]')) b.setAttribute('aria-pressed', String(b.dataset.case === st.case));
    for (const n of root.querySelectorAll('[data-show]')) n.hidden = n.dataset.show !== st.case;
    for (const s of STATIONS) {
      if (tags[s]) tags[s].textContent = TAGS[st.case][s];
      const row = rows[s];
      if (!row || !st.results) continue;
      row.querySelector('b').textContent = NAMES[st.case][s];
      const low = row.querySelector('[data-low]');
      if (s === 'soloxr' && !st.results.plan.ok) {
        low.textContent = `no safe route (${st.results.plan.reason}); the arms hold`;
        low.className = '';
        continue;
      }
      const v = Math.round(st.results[s]);
      low.textContent = v < 0 ? `${-v} mm into the tabletop` : `clear of the table by ${v} mm`;
      low.className = v < 0 ? 'bad' : 'good';
    }
  }

  root.addEventListener('click', (ev) => {
    const b = ev.target.closest('button');
    if (!b || b.disabled || !data) return;
    if (b.dataset.case) {
      if (b.dataset.case === st.case) return;
      st.case = b.dataset.case;
    }
    if (b.dataset.pose === 'next') st.rank = (st.rank + 1) % data.moves.episodes.length;
    if (b.dataset.case || b.dataset.pose) prepare();
  });

  const insideAt = (runs, i) => runs.some(([a, b]) => i >= a && i <= b);

  return {
    root,
    frame,
    state: st,
    stations: STATIONS,
    camera: { lookat: [0.2, 0, 0.89], distance: 2.45, azimuth: 186, elevation: -9, fovy: 40 },
    enter() {
      if (!st.paths) prepare();
    },
    step(dt) {
      if (!st.paths) prepare(); // the first frame already shows the start pose
      const frames = {};
      let moving = false;
      for (const s of STATIONS) {
        const path = st.paths[s];
        const k = Math.max(st.t, 0) / CONTROL_DT;
        const q = data.standing.slice();
        q.splice(ARM, 14, ...sample(path, k));
        const i = Math.min(Math.round(k), path.length - 1);
        moving ||= k < path.length - 1;
        frames[s] = { q, ee: [OPEN_M, OPEN_M], props: true, inside: insideAt(st.inside[s], i) };
      }
      if (!reduceMotion) {
        st.t += dt;
        if (!moving && st.t > (Math.max(st.paths.stock.length, st.paths.soloxr.length) - 1) * CONTROL_DT + HOLD_S) st.t = -HOLD_S / 2;
      }
      tintTables({ stock: frames.stock.inside, soloxr: frames.soloxr.inside });
      return frames;
    },
  };
}

// ---------------------------------------------------------------- wiring

const KINDS = { sessions, reset: resets };
const snippets = [...document.querySelectorAll('[data-sim]')].map((root) => KINDS[root.dataset.sim](root));

// The view button puts the camera back where the snippet starts.
for (const s of snippets) {
  s.frame.querySelector('.view')?.addEventListener('click', () => engine?.camera.set(s.camera));
}

const ratios = new Map();
const seen = new IntersectionObserver(
  (entries) => {
    for (const e of entries) ratios.set(e.target, e.isIntersecting ? e.intersectionRatio : 0);
    let best = null;
    let bestRatio = 0.3;
    for (const s of snippets) {
      const r = ratios.get(s.frame) ?? 0;
      if (r > bestRatio) {
        best = s;
        bestRatio = r;
      }
    }
    activate(best);
  },
  { threshold: [0, 0.3, 0.5, 0.7, 0.9, 1] },
);
for (const s of snippets) seen.observe(s.frame);

window.soloxr = { snippets, get engine() { return engine; }, get active() { return active; }, tableTops };
