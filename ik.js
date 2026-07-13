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
