// SoloXR project page: the simulator snippets.
//
// One mjswan engine (MuJoCo compiled to WebAssembly, drawn with three.js) serves every snippet on
// the page. It loads, with the replay data, once the page has loaded and a snippet is within one
// screen height of view; its viewer then moves into whichever snippet is most visible, and the other
// snippets show a still. With no snippet in view it stops drawing.
//
// The scene (data/scene.mjz) has two stations, each a Unitree G1 with Pika grippers at
// the paper's table (0.72 m high, 5 cm away): "stock" on the left and "soloxr" on the right, seen
// from the front. The engine never steps the physics: every frame, the page sets the joints of both
// robots to the active snippet's pose (legs in the measured stance, arms and waist at the recorded or
// planned angles, gripper fingers at half the recorded opening each), computes the body poses with
// mj_kinematics, and draws, so the robots show the recorded or planned angles exactly at any replay
// speed.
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
// The camera, renderer, orbit controls, body poses and frame drawing are read from `engine.runtime`,
// an internal of mjswan 0.14.0, the version in vendor/.

const here = (path) => new URL(path, import.meta.url).href;
const STATIONS = ['stock', 'soloxr'];
const CONTROL_DT = 0.02; // s, the step of the planned routes (pose_planner's control period)
const ROUTE_SPEED = 1.0; // rad/s, fastest joint on a SoloXR route, as on the robot
const ARM = 15; // index of left_shoulder_pitch_joint among the 29 G1 joints; the 14 arm joints follow
const OPEN_M = 0.045; // gripper opening in the reset snippet, m
const ARM_JOINTS = /waist|shoulder|elbow|wrist/; // the joints that take the snippet's angles; the legs hold the stance
const FINGER_MAX = 0.045; // m, the slide range of one Pika finger; each finger slides half the opening
const MAX_FRAME_S = 0.1; // s, the longest time one drawn frame advances a replay (after a hidden tab, for example)
const LABEL_LIFT = 0.50; // m above the torso link where a station's label sits, below the switch at the top of the stage
const HOLD_S = 1.6; // pause at the end of a reset move before it plays again, s
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;
const clamp = (x, lo, hi) => Math.min(Math.max(x, lo), hi);
const pct = (x) => `${clamp(x, 0, 1) * 100}%`;
const fmtClock = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
const el = (tag, cls) => Object.assign(document.createElement(tag), { className: cls || '' });
// Writes that skip an unchanged value, for the timeline, which updates every frame.
const setText = (node, text) => {
  if (node.textContent !== text) node.textContent = text;
};
const setPressed = (button, on) => {
  if (button.getAttribute('aria-pressed') !== String(on)) button.setAttribute('aria-pressed', String(on));
};

// ---------------------------------------------------------------- data

// GitHub Pages can stop sending a file partway: on 1 January 2027 the 4.2 MB scene stalled for over two
// minutes while the next request for it took 0.7 s. A download that receives nothing for STALL_MS is dropped and
// started again, up to TRIES times. A slow download that keeps receiving is never cut off.
const STALL_MS = 15000;
const TRIES = 3;
async function download(p) {
  for (let attempt = 1; ; attempt++) {
    const abort = new AbortController();
    let timer = setTimeout(() => abort.abort(), STALL_MS);
    try {
      const response = await fetch(here(p), { signal: abort.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const reader = response.body.getReader();
      const parts = [];
      let size = 0;
      for (;;) {
        const { done, value } = await reader.read();
        if (done) break;
        parts.push(value);
        size += value.length;
        clearTimeout(timer);
        timer = setTimeout(() => abort.abort(), STALL_MS);
      }
      const out = new Uint8Array(size);
      let at = 0;
      for (const part of parts) {
        out.set(part, at);
        at += part.length;
      }
      return out;
    } catch (err) {
      if (attempt >= TRIES) throw new Error(`${p}: ${err.name === 'AbortError' ? 'stalled' : err.message}`);
    } finally {
      clearTimeout(timer);
    }
  }
}
const json = (p) => download(p).then((b) => JSON.parse(new TextDecoder().decode(b)));
const bytes = download;
let data = null;
let dataLoaded;
const dataReady = new Promise((resolve) => (dataLoaded = resolve)); // resolves once the replay data has loaded
let dataPromise = null;
function loadData() {
  dataPromise ??= Promise.all([
    json('data/scene_info.json'),
    json('data/comparison.json'),
    json('data/soloxr_resets.json'),
    json('data/phases.json'),
    json('data/task.json'),
    json('data/reset_moves.json'),
  ])
    .then(([info, sessions, resets, phases, task, moves]) => {
      data = { ...prepare(info, sessions, resets, phases, task), moves };
      dataLoaded();
    })
    .catch((err) => {
      dataPromise = null; // the next attempt downloads again
      throw err;
    });
  return dataPromise;
}

function prepare(info, sessions, resets, phases, task) {
  const joints = info.joints.filter((n) => n.startsWith('stock_')).map((n) => n.slice('stock_'.length));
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
  return { info, joints, direct, clocks, end, clockEnd, task, standing: joints.map((n) => info.stance[n] ?? 0) };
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
let ctx = null; // engine.runtime once the scene has loaded: mujoco, mjModel, mjData, bodies, scene
let enginePromise = null;
let active = null; // the snippet the viewer is in

// The qpos addresses setPose writes, per station: the leg joints with their stance angle, the arm and
// waist joints with their index in a frame's angles, and the two finger slides of each gripper.
function jointAddresses() {
  const { mujoco, mjModel } = ctx;
  const legs = data.joints.flatMap((n, i) => (/hip|knee|ankle/.test(n) ? [i] : []));
  return Object.fromEntries(
    STATIONS.map((s) => {
      const qpos = (name) => mjModel.jnt_qposadr[mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_JOINT.value, `${s}_${name}`)];
      return [
        s,
        {
          legs: legs.map((i) => ({ q: qpos(data.joints[i]), value: data.info.stance[data.joints[i]] })),
          arms: data.direct.map((i) => ({ q: qpos(data.joints[i]), i })),
          fingers: ['left', 'right'].map((side) => [qpos(`${side}_pika_finger_left`), qpos(`${side}_pika_finger_right`)]),
        },
      ];
    }),
  );
}

// Both robots in the frame's pose, then the body poses for drawing.
let addr = null;
function setPose(frames) {
  const { mjData, mjModel, mujoco } = ctx;
  addr ??= jointAddresses();
  for (const s of STATIONS) {
    const f = frames[s];
    for (const { q, value } of addr[s].legs) mjData.qpos[q] = value;
    for (const { q, i } of addr[s].arms) mjData.qpos[q] = f.q[i];
    addr[s].fingers.forEach((slides, k) => {
      const slide = clamp(f.ee[k] / 2, 0, FINGER_MAX);
      for (const q of slides) mjData.qpos[q] = slide;
    });
  }
  mujoco.mj_kinematics(mjModel, mjData);
  placeTask(frames);
  engine.runtime.updateCachedState(); // the body poses the next drawn frame uses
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

// The engine is created once; if a download fails, the next attempt reuses it. A failed module import stays failed
// for its address, so a retry imports the engine under a new one.
let engineCore = null;
let imports = 0;
function createOnce() {
  engineCore ??= import(`./vendor/mjswan/mjswan.js${imports++ ? `?retry=${imports}` : ''}`)
    .then(({ createEngine }) => createEngine(viewer))
    .catch((err) => {
      engineCore = null;
      throw err;
    });
  return engineCore;
}

function ensureEngine() {
  enginePromise ??= (async () => {
    if (!viewer.parentElement) snippets[0].frame.prepend(viewer); // under the still: the renderer takes its size from the viewer
    const [, scene, e] = await Promise.all([loadData(), bytes('data/scene.mjz'), createOnce()]);
    await e.loadScene({ model: scene, modelFormat: 'mjz', controlDt: CONTROL_DT });
    e.pause(); // the page poses the robots itself (setPose), so the physics never steps
    e.runtime.renderer.setAnimationLoop(null); // the page draws its own frames (drawFrame), only while a snippet is in view
    ctx = e.runtime;
    const controls = e.runtime.controls;
    controls.enableZoom = false; // the wheel scrolls the page
    controls.enablePan = false;
    controls.maxPolarAngle = Math.PI / 2; // the camera stays at or above the point it looks at (0.89 to 0.97 m), so above the tabletops (0.72 m) and never under the floor
    if (matchMedia('(pointer: coarse)').matches) controls.enabled = false; // a touch drag scrolls the page
    e.camera.setTracking(false);
    ctx.camera.near = NEAR; // activate() calls engine.camera.set, which updates the projection
    whiteStage(e.runtime.scene);
    noGrab(e.runtime.scene);
    pressSlack(controls.domElement);
    oneUpdatePerFrame(controls);
    engine = e;
    return e;
  })().catch((err) => {
    enginePromise = null; // the next snippet that comes into view tries again
    throw err;
  });
  return enginePromise;
}

// If the simulator cannot load, the still stays and says so.
function loadFailed(snippet, failed) {
  let note = snippet.frame.querySelector('.load-failed');
  if (failed && !note) {
    note = document.createElement('p');
    note.className = 'load-failed';
    note.setAttribute('role', 'status');
    note.textContent = 'The simulator could not load. Reload the page to try again.';
    snippet.frame.append(note);
  }
  if (!failed) note?.remove();
}

// The engine's camera sees from 1 mm to 1000 m. With that range the depth buffer cannot separate the floor (a 360 m
// square of two triangles) from the soles and table legs that stand on it, so as the view turned, the floor hid the
// bottom of each sole by up to 11 device pixels and showed it again a frame later: the feet and the floor shook while
// the view moved, and for the second it takes to slow down after a release. The camera orbits 2.45 to 2.55 m from
// the robots, and nothing drawn comes closer than 0.5 m, so a near limit of 0.25 m costs nothing and fixes the depth.
const NEAR = 0.25; // m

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

// A drag always turns the view. The engine would otherwise grab the body under the pointer to pull it with a
// spring, draw a force arrow, and keep the view still. The engine skips objects marked ignoreDragForce when it
// picks one (it marks terrain that way).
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

// One drawn frame: the active snippet advances by the time since the last frame, the robots take its
// pose, the engine draws (turning the camera if the reader drags), and the labels follow the robots.
let lastFrame = null; // time of the last drawn frame, ms
function drawFrame(now) {
  const dt = lastFrame === null ? 0 : Math.min((now - lastFrame) / 1000, MAX_FRAME_S);
  lastFrame = now;
  if (active) setPose(active.step(dt));
  engine.runtime.render();
  if (active) placeLabels(active);
}

function sleep() {
  engine.runtime.renderer.setAnimationLoop(null);
}

function wake() {
  lastFrame = null;
  engine.runtime.renderer.setAnimationLoop(drawFrame);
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
  try {
    await ensureEngine();
  } catch (err) {
    console.error('SoloXR simulator:', err);
    if (pending === pendingFor) {
      pending = null;
      loadFailed(snippet, true);
    }
    return;
  }
  if (pending !== pendingFor) return;
  loadFailed(snippet, false);
  showStations(snippet.stations);
  snippet.enter?.();
  setPose(snippet.step(0)); // the first frame drawn shows this snippet's pose, not the previous one's
  engine.camera.set(snippet.camera);
  active = snippet;
  wake();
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

// The frame sizes come from a ResizeObserver: reading them from the layout every frame would make the
// browser lay out the page again right after the timeline updates.
const frameSizes = new Map();
// How far down from a frame's top its labels must stay: below the switch at the top of the stage where that switch
// lies over the frame (wide layouts), otherwise just inside the frame. A robot close to the camera would otherwise
// put its label over the switch, or cut off at the frame's edge.
const LABEL_GAP = 6; // px
const labelTops = new Map();
const resized = new ResizeObserver((entries) => {
  for (const e of entries) {
    frameSizes.set(e.target, [e.contentRect.width, e.contentRect.height]);
    const hud = e.target.parentElement.querySelector(':scope > .hud.top');
    const over = hud && getComputedStyle(hud).position === 'absolute';
    labelTops.set(e.target, LABEL_GAP + (over ? hud.getBoundingClientRect().bottom - e.target.getBoundingClientRect().top : 0));
  }
});
const torsoIds = {};
function placeLabels(snippet) {
  const { mujoco, mjModel, mjData } = ctx;
  const [w, h] = frameSizes.get(snippet.frame) ?? [snippet.frame.clientWidth, snippet.frame.clientHeight];
  snippet.labels ??= [...snippet.frame.querySelectorAll('.tag[data-station]')];
  const top = labelTops.get(snippet.frame) ?? LABEL_GAP;
  for (const tag of snippet.labels) {
    const s = tag.dataset.station;
    torsoIds[s] ??= mujoco.mj_name2id(mjModel, mujoco.mjtObj.mjOBJ_BODY.value, `${s}_torso_link`);
    const b = torsoIds[s];
    const at = project([mjData.xpos[3 * b], mjData.xpos[3 * b + 1], mjData.xpos[3 * b + 2] + LABEL_LIFT], w, h);
    if (tag.hidden !== !at) tag.hidden = !at;
    if (at) tag.style.transform = `translate(${at[0]}px, max(${at[1]}px, calc(${top}px + 100%))) translate(-50%, -100%)`;
  }
}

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
      if (b.tagName === 'BUTTON') setPressed(b, b.dataset.span === state.span);
      else if (b.hidden !== (b.dataset.span !== state.span)) b.hidden = b.dataset.span !== state.span;
    }
    if (!span) return;
    for (const s of STATIONS) {
      if (!heads[s]) continue;
      heads[s].style.left = pct(state.t / span.length);
      const f = frames?.[s] ?? sessionFrame(s, local(s, state.t));
      setText(counts[s], String(finished(s, state.t)));
      if (phases[s]) setText(phases[s], phaseText(s, f));
    }
    if (clockEl) setText(clockEl, `${fmtClock(state.t)} of ${fmtClock(span.length)}`);
    if (playBtn) setText(playBtn, state.playing ? 'Pause' : 'Play');
    for (const b of root.querySelectorAll('[data-speed]')) setPressed(b, Number(b.dataset.speed) === state.speed);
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
for (const s of snippets) {
  seen.observe(s.frame);
  resized.observe(s.frame);
}

// The engine and the replay data start loading once the page itself has loaded (the hero video and the
// stills come first) and a snippet is within one screen height of view, so they are usually ready by the
// time the reader reaches it.
const near = new IntersectionObserver(
  (entries) => {
    if (!entries.some((e) => e.isIntersecting)) return;
    near.disconnect();
    ensureEngine().catch(() => {}); // a snippet that comes into view tries again and reports the failure
  },
  { rootMargin: '0px 0px 100% 0px' },
);
const watchNear = () => {
  for (const s of snippets) near.observe(s.frame);
};
if (document.readyState === 'complete') watchNear();
else addEventListener('load', watchNear, { once: true });

window.soloxr = { snippets, get engine() { return engine; }, get active() { return active; }, tableTops };
