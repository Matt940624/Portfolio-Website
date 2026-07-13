# 3D UR5e Arm — Manipulator Playground Upgrade

**Date:** 2026-07-13
**Author:** Min-Hong (Matt) Shih
**Status:** Approved design → ready for implementation plan
**Target repo:** `Matt940624.github.io` (zero-build static site on GitHub Pages)

---

## 1. Summary

Add a third tab — **`🤖 3D Arm (UR5e)`** — to the existing "Manipulator playground"
section of `index.html`, alongside the current `🎯 Inverse Kinematics` and
`🌀 Dynamics & Control` tabs.

When the tab is first clicked, the page lazy-loads Three.js and a lightweight
model of a real **Universal Robots UR5e** (6-DOF industrial arm). The viewer
drags a **3D target sphere** through the workspace; the **same damped-least-squares
(DLS) inverse-kinematics solver** demonstrated in the 2D IK tab runs live to
compute the six joint angles, and the real UR5e mesh tracks the target while the
viewer orbits the camera.

### Narrative goal

The 2D tab shows the solver in the abstract. This tab shows the *identical*
solver — `Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e` — driving a real 6-DOF robot in 3D, redundancy
and all. For a knowledgeable viewer (recruiter, grad admissions, robotics peer)
the signal is: *"I understand the math AND can lift it onto real robot geometry."*
That is a stronger signal than a prettier render, and it is deliberately chosen
over a cinematic/hero-only treatment which would read as shallow next to the
existing 2D demo.

### Non-goals (YAGNI)

- **No orientation control.** Target is **position-only** (3-DOF task on a 6-DOF
  arm). The resulting 3-dimensional null space is a feature, not a bug — it
  visibly demonstrates redundancy. (Full 6-DOF pose targeting is a possible
  future stretch, explicitly out of scope here.)
- **No 3D dynamics / PD control / RK4.** The dynamics story stays in the 2D tab.
- **No build step, bundler, or npm install.** The site remains zero-build.
- **No runtime URDF parsing** and **no collision-mesh rendering.**

---

## 2. Approach decision

Chosen: **Approach A — numerical DLS IK to a 3D position target**, a direct port
of the existing 2D solver.

Rejected alternatives:

- **B — full 6-DOF pose target** (position + orientation, 6×6 Jacobian, rotation
  gizmo). More complete but meaningfully more UI and numerical care for a
  portfolio piece; kept as a possible future extension.
- **C — UR5e closed-form analytic IK.** Exact and instant, but it throws away the
  DLS narrative that ties this tab to the 2D tab, and is less visually "alive"
  (no watching it converge).

---

## 3. Architecture & file layout

Zero-build, GitHub-Pages-friendly. Deployment is unchanged.

### New files

- **`arm3d.js`** — ES module containing all 3D + IK code. Exports a single
  `initArm3D(container)` and does nothing until called. Keeps the ~1,800-line
  `index.html` from absorbing a 3D engine.
- **`assets/ur5e/visual/*.dae`** — the 7 UR5e visual meshes (Collada), downloaded
  from the official ROS2 description and committed to the repo so they load
  **same-origin** and are loaded at runtime by Three.js `ColladaLoader` (no offline
  conversion / no Blender). ~9.3 MB raw, ~3.1 MB over the wire via GitHub Pages gzip.
  The meshes are self-contained (inline material colors, no external textures).
- **`assets/ur5e/LICENSE`** — BSD-3-Clause text + attribution for the UR5e model
  (see §5).
- **`assets/ur5e/fallback.png`** *(optional)* — static image shown if WebGL is
  unavailable or a mesh fails to load.

### `index.html` changes (small, surgical)

1. An **import map** in `<head>` mapping `three` and `three/addons/` to a pinned
   CDN version (jsdelivr or esm.sh). Version pinned for reproducibility.
2. A new tab button `🤖 3D Arm (UR5e)` with `data-mode="arm3d"` next to the
   existing `.pg-tab` buttons, plus a new side group `#pgGroupArm3D` and an empty
   stage container `<div id="arm3d-stage">` inside the existing `.pg-stage`.
3. Changes to the existing tab-switch handler:
   - The current handler only toggles the two side groups and the cursor; both
     `ik` and `dyn` share the single `#pgCanvas` and it is never hidden. This tab
     adds **new stage-visibility logic**: show `#pgCanvas`/`.pg-canvas-wrap` for
     `ik`/`dyn` and `#arm3d-stage` for `arm3d`, hiding the other.
   - The **first time** the `arm3d` tab activates, dynamically
     `import('./arm3d.js')` and call `initArm3D(container)`.
   - Subsequent switches only show/hide the stages and resume/pause the render
     loop.

### Module boundaries inside `arm3d.js`

| Unit | Responsibility | Depends on |
|------|----------------|-----------|
| **Scene** | Renderer, camera, `OrbitControls`, lights, grid floor, resize handling | three, OrbitControls addon |
| **Robot** | Load the 7 `.dae` meshes with `ColladaLoader`; build the explicit kinematic chain (joint origins, axes, limits transcribed from the UR5e URDF); parent each link mesh under its joint frame. Exposes `setJoints(q)`; FK lives in `ik.js` | three, ColladaLoader addon, Scene |
| **IK solver** | Pure, framework-free: `solveDLS(q, targetPos, fk, {lambda, iters, limits}) → q`. `fk` (a `q → EE position` function) and joint `limits` are **injected**, not imported. Numerical Jacobian via finite differences of the injected `fk`; joint-limit clamping | none (pure math; FK injected by caller) |
| **Interaction** | Draggable target gizmo (raycast against a drag plane), animation loop, wiring to side-panel controls and live readouts, EE trail | three, Scene, Robot, IK solver |

The **IK solver is a pure function of its inputs** (`q`, `target`, the injected
`fk`, and `limits`) — it imports nothing from three or the Robot module.
Injecting `fk` keeps it independently testable (pass a trivial FK in tests) and
structurally identical to the 2D solver, with the 2D FK swapped for the 3D FK.

---

## 4. Kinematics & asset pipeline

### Assets — download and commit, load at runtime (no conversion)

The 7 UR5e **visual** `.dae` meshes (~9.3 MB raw) are downloaded from
`UniversalRobots/Universal_Robots_ROS2_Description` (`meshes/ur5e/visual/*.dae`)
and committed under `assets/ur5e/visual/`. They are loaded at runtime by Three.js
`ColladaLoader`. No Blender, no offline conversion, no GLB/Draco step. GitHub
Pages auto-gzips the `.dae` (XML) to ~3.1 MB over the wire, and the lazy-load
(only on first 3D-tab click) keeps page load untouched. Collision `.stl` meshes
are **not** used. The meshes are self-contained (inline colors, no textures).

Two loader specifics that must be handled (verified against Three.js r0.185):
- `ColladaLoader` auto-applies a **−90° X rotation** to Z-up `.dae` assets. We
  pose links ourselves in URDF Z-up space, so this is **cancelled** on each loaded
  scene before applying the per-link visual offset.
- URDF `rpy` (`R = Rz·Ry·Rx`) maps to Three.js Euler order **`'ZYX'`** (with
  `x=roll, y=pitch, z=yaw`) — verified numerically. Using `'XYZ'` silently
  mangles the pose.

### Runtime kinematics — explicit chain, not a black-box loader

`arm3d.js` **builds the UR5e kinematic chain explicitly in code** from the
official joint origins, axes, and limits (transcribed from the URDF), then
parents each loaded link mesh under its corresponding joint frame. Rationale:

- FK/IK operate on **our own explicit joint chain** — that is the robotics
  content, and it is unit-testable (in `ik.js`, no `three` dependency).
- The meshes are only the visual skin; **kinematics and rendering are decoupled**,
  so the solver mirrors the 2D solver's shape exactly.
- Runtime CDN needs are just `three` + `ColladaLoader` + `OrbitControls`.

Rejected: shipping raw URDF + `urdf-loader` at runtime (extra loader + `package://`
rewriting), and the offline Blender→GLB/Draco pipeline (adds a non-automatable
build step and a binary asset for a ~2 MB transfer saving that gzip largely
recovers anyway). The explicit chain + committed `.dae` is simpler and fully
reproducible from a `curl`.

### IK method

Damped-least-squares (Levenberg–Marquardt), confirmed feasible in vanilla JS at
60 fps for 6 DOF:

- Compute the **3×6 positional Jacobian** numerically (finite differences of FK).
- `Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e`, where `e = targetPos − FK(q)`; iterate
  `iters`/frame.
- λ damps motion near singularities so joints never blow up.
- Clamp to joint limits each iteration.
- 6 DOF chasing a 3-DOF position target → 3-dim null space (visible redundancy).

`THREE.CCDIKSolver` exists but is intentionally not used — hand-rolled DLS is the
same solver family as the 2D tab and carries the narrative.

---

## 5. Licensing / attribution

UR5e URDF + meshes are **BSD-3-Clause**; UR5e is **not** in the restricted
"Graphical Documentation" carve-out (that covers only UR8LONG/UR15/UR18/UR20/UR30).
Redistribution on a personal website is permitted **with attribution**:
`assets/ur5e/LICENSE` retains the BSD-3-Clause copyright notice and conditions,
and does not use Universal Robots' name to endorse the derived work.

---

## 6. UI (reuses existing design language)

The 3D tab **reuses the existing `.pg-*` CSS classes** (styling), but lives in its
own `#pgGroupArm3D` side group with its **own new element IDs** — it does **not**
reuse the 2D DOM nodes, which belong to `#pgGroupIK` and are driven by the
existing 2D code. Right-side panels (new IDs, existing classes):

- **Parameters** — λ damping and iterations/frame sliders, styled like the 2D IK
  tab's `λ` and solver-speed controls (new IDs, e.g. `#a3Lam`, `#a3Iters`).
- **Live state** — target error, iterations, reachable readouts, styled like
  `#pgErr` / `#pgIters` / `#pgReachable` but with new IDs (e.g. `#a3Err`,
  `#a3Iters`... — final IDs chosen in the implementation plan).
- **About** — the `Δq = Jᵀ(JJᵀ+λ²I)⁻¹ e` equation and a one-line tie-back to the
  2D tab ("same solver, real robot, real 3D").

A **new** "EE trail" toggle (its own button in `#pgGroupArm3D`, styled like the
existing `#pgTrail` `.pg-chip-btn`) drives a 3D end-effector trail. The existing
`#pgTrail` stays wired to the 2D canvas and is not reused.

---

## 7. Performance & lazy-loading

- Nothing 3D loads until the tab is **first clicked** (`import('./arm3d.js')`).
- The render loop **pauses when the tab is not the active tab**, and also via
  `IntersectionObserver` when the section is scrolled off-screen — no background
  battery cost.
- Target 60 fps. Per iteration: a 3×6 Jacobian and a small (3×3) linear solve —
  cheap.

---

## 8. Error handling

- If **WebGL is unavailable** or a **mesh fails to load**, the stage shows a
  graceful fallback message (and the optional static image) — never a broken
  canvas or an uncaught error.
- The dynamic `import()` is wrapped so any failure is **contained to the tab** and
  cannot affect the rest of the page.

---

## 9. Testing

- **Pure IK/FK core (headless):**
  - FK of the zero configuration matches known UR5e link offsets.
  - IK drives `‖target − FK(q)‖` below tolerance for reachable targets.
  - Unreachable targets and near-singular configs degrade gracefully — no NaN,
    no blow-up.
  - Joint-limit clamping holds.
- **Interaction/render (manual, in-browser):** drag target → arm tracks; orbit
  works; tab lazy-loads exactly once; render loop pauses when hidden; fallback
  path renders when WebGL is forced off.

---

## 10. Open items — resolved in the implementation plan

All items below were resolved during planning and are now concrete in
`docs/superpowers/plans/2026-07-13-ur5e-3d-arm.md`:

- **Three.js pinned to `0.185.1`** on jsDelivr; import map maps `three` +
  `three/addons/`; runtime loaders are `ColladaLoader` + `OrbitControls`.
- **No conversion step** — the 7 `.dae` meshes are downloaded/committed and loaded
  at runtime (supersedes the earlier GLB/Draco idea). ColladaLoader Z-up rotation
  is cancelled; per-link visual offsets applied.
- **UR5e joint table** (URDF origins, axis (0,0,1), limits) transcribed verbatim
  into the plan's Global Constraints, with URDF `rpy` → Euler `'ZYX'` verified and
  FK ground-truth values computed for the unit tests.
- **Headless test harness:** Node built-in `node --test` + `node:assert` over the
  pure `ik.js` module (dev-only `package.json`, never served to the browser).
