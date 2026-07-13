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

import { jacobianPosition, forwardKinematics as fk2 } from '../ik.js';

test('Jacobian column matches a finite-difference EE displacement', () => {
  const q = [0.2, -0.5, 0.7, 0.1, -0.3, 0.4];
  const J = jacobianPosition(q);
  assert.equal(J.length, 3);
  assert.equal(J[0].length, 6);
  // Perturb joint 2 by h; the EE delta/h should match column 2 of J.
  const h = 1e-4;
  const qp = q.slice(); qp[2] += h;
  const p0 = fk2(q).position, p1 = fk2(qp).position;
  for (let r = 0; r < 3; r++) {
    const fd = (p1[r] - p0[r]) / h;
    assert.ok(Math.abs(fd - J[r][2]) < 1e-3, `row ${r}: fd=${fd} J=${J[r][2]}`);
  }
});

import { solveDLS, forwardKinematics as fk3, JOINT_LIMITS } from '../ik.js';

test('DLS converges toward a reachable target', () => {
  const start = [0.1, -0.6, 0.8, 0.0, 0.3, 0.0];
  const target = fk3([0.4, -0.3, 0.5, 0.2, -0.1, 0.0]).position; // reachable by construction
  let q = start, err = Infinity;
  for (let k = 0; k < 200 && err > 1e-3; k++) {
    const r = solveDLS(q, target, { lambda: 0.05, iters: 4 });
    q = r.q; err = r.error;
  }
  assert.ok(err < 1e-2, `did not converge, err=${err}`);
});

test('DLS never blows up on an unreachable target (no NaN, stays finite)', () => {
  const q0 = [0, -0.6, 0.8, 0, 0.3, 0];
  const far = [10, 10, 10]; // far outside the ~0.85 m reach
  let q = q0;
  for (let k = 0; k < 100; k++) q = solveDLS(q, far, { lambda: 0.2, iters: 4 }).q;
  assert.ok(q.every(Number.isFinite), `non-finite joints: ${q}`);
});

test('DLS respects joint limits (elbow clamped to ±π)', () => {
  let q = [0, 0, 3.0, 0, 0, 0];
  const target = [5, 5, 5];
  for (let k = 0; k < 100; k++) q = solveDLS(q, target, { lambda: 0.05, iters: 4 }).q;
  const [lo, hi] = JOINT_LIMITS[2];
  assert.ok(q[2] >= lo - 1e-9 && q[2] <= hi + 1e-9, `elbow out of range: ${q[2]}`);
});
