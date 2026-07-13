import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { UR5E_JOINTS, solveDLS, forwardKinematics } from './ik.js';

let state = null; // singleton

export function initArm3D(container) {
  if (state) return state; // idempotent

  // WebGL capability check
  try {
    const test = document.createElement('canvas');
    const ok = !!(window.WebGLRenderingContext &&
      (test.getContext('webgl2') || test.getContext('webgl')));
    if (!ok) throw new Error('no webgl');
  } catch (e) {
    const fb = document.getElementById('a3Fallback');
    if (fb) fb.classList.remove('hidden');
    return null;
  }

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  const width = container.clientWidth || 720;
  const height = container.clientHeight || 560;
  renderer.setSize(width, height);
  renderer.domElement.style.width = '100%';
  renderer.domElement.style.height = '100%';
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  // URDF meshes are Z-up; rotate the world root so it displays Y-up.
  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2;
  scene.add(root);

  const camera = new THREE.PerspectiveCamera(45, width / height, 0.01, 100);
  camera.position.set(1.2, 1.0, 1.2);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.3, 0);
  controls.enableDamping = true;

  scene.add(new THREE.HemisphereLight(0xbfd4ff, 0x202830, 1.1));
  const key = new THREE.DirectionalLight(0xffffff, 1.4);
  key.position.set(2, 3, 2);
  scene.add(key);

  const grid = new THREE.GridHelper(2, 20, 0x2a3340, 0x161c24);
  scene.add(grid);

  let active = true;
  function loop() {
    requestAnimationFrame(loop);
    if (!active) return;
    controls.update();
    if (state && state.onFrame) state.onFrame();
    renderer.render(scene, camera);
  }
  loop();

  function onResize() {
    const w = container.clientWidth || 720, h = container.clientHeight || 560;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  window.addEventListener('resize', onResize);

  let tabActive = true, onScreen = true;
  const applyActive = () => { active = tabActive && onScreen; };

  state = {
    THREE, renderer, scene, root, camera, controls,
    onFrame: null,
    setActive(v) { tabActive = v; applyActive(); },
  };
  window.__arm3d = state;

  const io = new IntersectionObserver((entries) => {
    onScreen = entries[0].isIntersecting;
    applyActive();
  }, { threshold: 0.05 });
  io.observe(container);

  buildRobot(state);
  return state;
}

const HOME = [0, -Math.PI / 2, 0, -Math.PI / 2, 0, 0];
const HALF_PI = Math.PI / 2;

// [dae file, xyz offset (m), rpy offset (radians) in ZYX], index -1 = base (at root),
// indices 0..5 = the joint that carries this link's mesh.
const LINK_MESHES = [
  { file: 'base.dae',     xyz: [0, 0, 0],            rpy: [0, 0, Math.PI],       joint: -1 },
  { file: 'shoulder.dae', xyz: [0, 0, 0],            rpy: [0, 0, Math.PI],       joint: 0 },
  { file: 'upperarm.dae', xyz: [0, 0, 0.138],        rpy: [HALF_PI, 0, -HALF_PI],joint: 1 },
  { file: 'forearm.dae',  xyz: [0, 0, 0.007],        rpy: [HALF_PI, 0, -HALF_PI],joint: 2 },
  { file: 'wrist1.dae',   xyz: [0, 0, -0.127],       rpy: [HALF_PI, 0, 0],       joint: 3 },
  { file: 'wrist2.dae',   xyz: [0, 0, -0.0997],      rpy: [0, 0, 0],             joint: 4 },
  { file: 'wrist3.dae',   xyz: [0, -0.0005, -0.0989],rpy: [HALF_PI, 0, 0],       joint: 5 },
];

function buildRobot(st) {
  // 1) Build the kinematic chain of Groups from the URDF joint origins.
  const jointGroups = [];
  let parent = st.root;
  for (let i = 0; i < UR5E_JOINTS.length; i++) {
    const [, xyz, rpy] = UR5E_JOINTS[i];
    const origin = new st.THREE.Group();          // fixed joint-origin transform
    origin.position.set(xyz[0], xyz[1], xyz[2]);
    origin.rotation.set(rpy[0], rpy[1], rpy[2], 'ZYX');  // URDF rpy == Euler 'ZYX'
    const joint = new st.THREE.Group();           // rotates about local Z by q_i
    origin.add(joint);
    parent.add(origin);
    jointGroups.push(joint);
    parent = joint;
  }

  st.jointGroups = jointGroups;
  st.setJoints = (q) => {
    for (let i = 0; i < jointGroups.length; i++) jointGroups[i].rotation.z = q[i];
  };

  // 2) Interaction depends only on the chain (built above), not the visual meshes,
  //    so set the home pose and wire interaction synchronously. A mesh that fails
  //    to load then only leaves a missing visual link, not a dead demo.
  st.q = HOME.slice();
  st.setJoints(st.q);
  setupInteraction(st);

  // 3) Load each .dae and attach it to base (root) or its joint group as it arrives.
  const loader = new ColladaLoader();
  const onErr = (err) => {
    console.error('ur5e mesh load failed', err);
    const fb = document.getElementById('a3Fallback');
    if (fb) fb.classList.remove('hidden');
  };
  for (const m of LINK_MESHES) {
    loader.load('assets/ur5e/visual/' + m.file, ({ scene }) => {
      // ColladaLoader auto-applies a -90° X rotation to Z-up assets — cancel it.
      scene.rotation.set(0, 0, 0);
      const holder = new st.THREE.Group();          // carries the URDF visual offset
      holder.position.set(m.xyz[0], m.xyz[1], m.xyz[2]);
      holder.rotation.set(m.rpy[0], m.rpy[1], m.rpy[2], 'ZYX');
      holder.add(scene);
      const dest = m.joint < 0 ? st.root : jointGroups[m.joint];
      dest.add(holder);
    }, undefined, onErr);
  }
}

function setupInteraction(st) {
  const T = st.THREE;
  const opts = { lambda: 0.08, iters: 6 };

  // Target sphere (in root/URDF Z-up space).
  const target = new T.Mesh(
    new T.SphereGeometry(0.03, 24, 16),
    new T.MeshStandardMaterial({ color: 0x28c840, emissive: 0x0c3d16 })
  );
  const start = forwardKinematics(st.q).position;
  target.position.set(start[0], start[1], start[2]);
  st.root.add(target);

  // Drag: raycast onto a plane through the target, facing the camera.
  const ray = new T.Raycaster();
  const ndc = new T.Vector2();
  const dragPlane = new T.Plane();
  const hit = new T.Vector3();
  let dragging = false;
  const dom = st.renderer.domElement;

  function setNdc(e) {
    const r = dom.getBoundingClientRect();
    ndc.x = ((e.clientX - r.left) / r.width) * 2 - 1;
    ndc.y = -((e.clientY - r.top) / r.height) * 2 + 1;
  }
  const endDrag = () => { dragging = false; st.controls.enabled = true; };
  dom.addEventListener('pointerdown', (e) => {
    setNdc(e);
    ray.setFromCamera(ndc, st.camera);
    if (ray.intersectObject(target).length) {
      dragging = true;
      st.controls.enabled = false;
      if (dom.setPointerCapture) dom.setPointerCapture(e.pointerId);
      const n = st.camera.getWorldDirection(new T.Vector3());
      dragPlane.setFromNormalAndCoplanarPoint(n, target.getWorldPosition(new T.Vector3()));
    }
  });
  window.addEventListener('pointermove', (e) => {
    if (!dragging) return;
    setNdc(e);
    ray.setFromCamera(ndc, st.camera);
    if (ray.ray.intersectPlane(dragPlane, hit)) {
      // hit is in world space; target is a child of st.root, so convert to root-local.
      target.position.copy(st.root.worldToLocal(hit.clone()));
    }
  });
  window.addEventListener('pointerup', endDrag);
  window.addEventListener('pointercancel', endDrag);

  // EE trail — fixed-capacity, updated in place (no per-frame buffer reallocation)
  let showTrail = true;
  const TRAIL_MAX = 240;
  const trailArr = new Float32Array(TRAIL_MAX * 3);
  let trailCount = 0;                       // number of valid points in trailArr
  const trailGeom = new T.BufferGeometry();
  const trailAttr = new T.BufferAttribute(trailArr, 3);
  trailAttr.setUsage(T.DynamicDrawUsage);
  trailGeom.setAttribute('position', trailAttr);
  trailGeom.setDrawRange(0, 0);
  const trail = new T.Line(trailGeom, new T.LineBasicMaterial({ color: 0x6eb5ff }));
  st.root.add(trail);

  // Controls
  const el = (id) => document.getElementById(id);
  el('a3Lam').addEventListener('input', (e) => {
    opts.lambda = +e.target.value; el('a3LamVal').textContent = opts.lambda.toFixed(2);
  });
  el('a3Iters').addEventListener('input', (e) => {
    opts.iters = +e.target.value; el('a3ItersVal').textContent = opts.iters;
  });
  el('a3Trail').addEventListener('click', (e) => {
    showTrail = !showTrail; e.target.classList.toggle('on', showTrail);
    if (!showTrail) { trailCount = 0; trailGeom.setDrawRange(0, 0); }
  });

  st.onFrame = () => {
    const tp = [target.position.x, target.position.y, target.position.z];
    const res = solveDLS(st.q, tp, opts);
    st.q = res.q;
    st.setJoints(st.q);

    const ee = forwardKinematics(st.q).position;
    el('a3Err').textContent = res.error.toFixed(4);
    el('a3IterCount').textContent = res.iterations;
    // "reachable" = solver actually drove the EE to the target (honest workspace test).
    el('a3Reach').textContent = res.error < 5e-3 ? 'yes' : 'out of reach';

    if (showTrail) {
      if (trailCount < TRAIL_MAX) {
        trailArr.set([ee[0], ee[1], ee[2]], trailCount * 3);
        trailCount++;
      } else {
        // full: shift left by one point (copy tail over head), append newest at end
        trailArr.copyWithin(0, 3);
        trailArr.set([ee[0], ee[1], ee[2]], (TRAIL_MAX - 1) * 3);
      }
      trailAttr.needsUpdate = true;
      trailGeom.setDrawRange(0, trailCount);
    }
  };
}
