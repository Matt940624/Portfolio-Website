import { strict as assert } from 'node:assert';
import { test } from 'node:test';
import { forwardKinematics } from '../ik.js';

const near = (a, b, tol = 1e-3) => Math.abs(a - b) <= tol;
const vecNear = (v, w, tol = 1e-3) =>
  v.length === w.length && v.every((x, i) => near(x, w[i], tol));

test('FK zero config places EE at the known stretched-out pose', () => {
  const { position } = forwardKinematics([0, 0, 0, 0, 0, 0]);
  assert.ok(vecNear(position, [-0.8172, -0.2329, 0.0628]),
    `got ${position}`);
});

test('FK test config matches ground truth', () => {
  const { position } = forwardKinematics([0.5, -0.3, 0.4, 0.0, 0.2, 0.0]);
  assert.ok(vecNear(position, [-0.59662, -0.589061, 0.147764]),
    `got ${position}`);
});

test('shoulder frame sits at z=0.1625 and elbow frame at (-0.425,0,0.1625) for q=0', () => {
  const { frames } = forwardKinematics([0, 0, 0, 0, 0, 0]);
  // column-major 4x4: translation is elements [12],[13],[14]
  const shoulderZ = frames[0][14];
  const elbow = [frames[2][12], frames[2][13], frames[2][14]];
  assert.ok(near(shoulderZ, 0.1625), `shoulderZ=${shoulderZ}`);
  assert.ok(vecNear(elbow, [-0.425, 0.0, 0.1625]), `elbow=${elbow}`);
});
