import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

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
  return state;
}
