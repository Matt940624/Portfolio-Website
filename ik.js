// Pure kinematics/solver for the UR5e. NO 'three' import — node-testable and
// browser-loadable from the same file. Vectors are plain arrays.
// FK uses the URDF joint-origin convention (xyz/rpy origins + rotate q about local Z),
// NOT the DH table. rpy convention: R = Rz(yaw)*Ry(pitch)*Rx(roll).

const HALF_PI = 1.570796326589793; // matches URDF wrist_3 value; ~pi/2
const TWO_PI = 6.283185307179586;
const PI = 3.141592653589793;

// [name, xyz, rpy] — order base->wrist_3. Rotate q_i about local Z after this origin.
export const UR5E_JOINTS = [
  ['shoulder_pan',  [ 0.0,    0.0,     0.1625], [0.0,          0.0, 0.0]],
  ['shoulder_lift', [ 0.0,    0.0,     0.0   ], [1.570796327,  0.0, 0.0]],
  ['elbow',         [-0.425,  0.0,     0.0   ], [0.0,          0.0, 0.0]],
  ['wrist_1',       [-0.3922, 0.0,     0.1333], [0.0,          0.0, 0.0]],
  ['wrist_2',       [ 0.0,   -0.0997,  0.0   ], [1.570796327,  0.0, 0.0]],
  ['wrist_3',       [ 0.0,    0.0996,  0.0   ], [HALF_PI,      PI,  PI ]],
];

// joint limits (radians): all ±2π except elbow (index 2) ±π
export const JOINT_LIMITS = [
  [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI], [-PI, PI],
  [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI], [-TWO_PI, TWO_PI],
];

// --- 4x4 column-major matrix helpers (mat4[col*4 + row]) ---
function mat4Identity() {
  const m = new Float64Array(16);
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
}

// Multiply a*b (both column-major 4x4) -> new Float64Array(16)
function mat4Mul(a, b) {
  const out = new Float64Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
      out[c * 4 + r] = s;
    }
  }
  return out;
}

// Homogeneous transform from translation xyz and rpy (R = Rz*Ry*Rx).
function xyzRpyToMat4([x, y, z], [roll, pitch, yaw]) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const r00 = cy * cp;
  const r01 = cy * sp * sr - sy * cr;
  const r02 = cy * sp * cr + sy * sr;
  const r10 = sy * cp;
  const r11 = sy * sp * sr + cy * cr;
  const r12 = sy * sp * cr - cy * sr;
  const r20 = -sp;
  const r21 = cp * sr;
  const r22 = cp * cr;
  const m = mat4Identity();
  m[0] = r00; m[1] = r10; m[2] = r20;
  m[4] = r01; m[5] = r11; m[6] = r21;
  m[8] = r02; m[9] = r12; m[10] = r22;
  m[12] = x;  m[13] = y;  m[14] = z;
  return m;
}

// Rotation about local Z by q -> column-major 4x4.
function rotZMat4(q) {
  const c = Math.cos(q), s = Math.sin(q);
  const m = mat4Identity();
  m[0] = c; m[1] = s; m[4] = -s; m[5] = c;
  return m;
}

/**
 * Forward kinematics for the UR5e.
 * @param {number[]} q length-6 joint angles (radians)
 * @returns {{position:number[], frames:Float64Array[]}} EE position and per-link world frames
 */
export function forwardKinematics(q) {
  let world = mat4Identity();
  const frames = [];
  for (let i = 0; i < UR5E_JOINTS.length; i++) {
    const [, xyz, rpy] = UR5E_JOINTS[i];
    world = mat4Mul(world, xyzRpyToMat4(xyz, rpy));
    world = mat4Mul(world, rotZMat4(q[i]));
    frames.push(world.slice());
  }
  const last = frames[frames.length - 1];
  return { position: [last[12], last[13], last[14]], frames };
}

/**
 * 3x6 positional Jacobian by central finite differences of FK.
 * @param {number[]} q length-6 joint angles
 * @param {number} eps perturbation
 * @returns {number[][]} J[3][6], J[r][c] = d(EE_r)/d(q_c)
 */
export function jacobianPosition(q, eps = 1e-6) {
  const J = [new Array(6), new Array(6), new Array(6)];
  for (let c = 0; c < 6; c++) {
    const qp = q.slice(), qm = q.slice();
    qp[c] += eps; qm[c] -= eps;
    const pp = forwardKinematics(qp).position;
    const pm = forwardKinematics(qm).position;
    for (let r = 0; r < 3; r++) J[r][c] = (pp[r] - pm[r]) / (2 * eps);
  }
  return J;
}

// Solve the 3x3 system (J J^T + λ²I) x = e for x, then Δq = Jᵀ x.
// NOTE: this hand-expanded form assumes A is SYMMETRIC (true here: A = JJᵀ+λ²I).
// Do not reuse it for a general (non-symmetric) 3x3 matrix.
function solve3x3(A, b) {
  // A is 3x3 (row-major arrays), b length 3. Cramer's rule (well-conditioned via λ).
  const [a, d, g] = A[0], [bb, e, h] = A[1], [c, f, i] = A[2];
  const det = a * (e * i - f * h) - d * (bb * i - f * g) + g * (bb * h - e * g);
  // guard (λ² keeps det > 0 in practice)
  const inv = Math.abs(det) < 1e-12 ? 0 : 1 / det;
  const x0 = inv * ((e * i - f * h) * b[0] + (g * f - d * i) * b[1] + (d * h - g * e) * b[2]);
  const x1 = inv * ((h * c - bb * i) * b[0] + (a * i - g * c) * b[1] + (g * bb - a * h) * b[2]);
  const x2 = inv * ((bb * f - e * c) * b[0] + (d * c - a * f) * b[1] + (a * e - d * bb) * b[2]);
  return [x0, x1, x2];
}

/**
 * Damped-least-squares IK step(s) toward a 3D position target.
 * @param {number[]} q length-6 joint angles
 * @param {number[]} targetPos [x,y,z]
 * @param {object} [opts]
 * @returns {{q:number[], error:number, iterations:number}}
 */
export function solveDLS(q, targetPos, opts = {}) {
  const {
    lambda = 0.08, iters = 6, tol = 1e-4,
    fk = forwardKinematics, limits = JOINT_LIMITS,
  } = opts;
  let cur = q.slice();
  let error = Infinity;
  let step = 0;
  for (; step < iters; step++) {
    const p = fk(cur).position;
    const e = [targetPos[0] - p[0], targetPos[1] - p[1], targetPos[2] - p[2]];
    error = Math.hypot(e[0], e[1], e[2]);
    if (error < tol) break;
    const J = jacobianPosition(cur);
    // A = J J^T + λ²I  (3x3)
    const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let r = 0; r < 3; r++)
      for (let c = 0; c < 3; c++) {
        let s = 0;
        for (let k = 0; k < 6; k++) s += J[r][k] * J[c][k];
        A[r][c] = s + (r === c ? lambda * lambda : 0);
      }
    const x = solve3x3(A, e);               // (J J^T + λ²I)^{-1} e
    for (let c = 0; c < 6; c++) {           // Δq = J^T x
      let dq = 0;
      for (let r = 0; r < 3; r++) dq += J[r][c] * x[r];
      let v = cur[c] + dq;
      const [lo, hi] = limits[c];
      cur[c] = v < lo ? lo : v > hi ? hi : v;
    }
  }
  return { q: cur, error, iterations: step };
}
