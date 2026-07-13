import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { UR5E_JOINTS } from './ik.js';

let state = null; // singleton

export function initArm3D(container) {
  if (state) return state; // idempotent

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
  let raf = 0;
  function loop() {
    raf = requestAnimationFrame(loop);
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

  state = {
    THREE, renderer, scene, root, camera, controls,
    onFrame: null,
    setActive(v) { active = v; },
  };
  window.__arm3d = state;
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

  // 2) Load each .dae and attach it to base (root) or its joint group.
  const loader = new ColladaLoader();
  let loaded = 0;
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
      if (++loaded === LINK_MESHES.length) {
        st.q = HOME.slice();
        st.setJoints(st.q);
        setupInteraction(st);                        // defined in Task 9
      }
    }, undefined, onErr);
  }
}
