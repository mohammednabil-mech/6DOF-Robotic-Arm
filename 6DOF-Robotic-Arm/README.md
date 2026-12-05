# 6-DOF Robotic Arm Simulator

Interactive, browser-based simulator of a six-axis industrial arm: 3D visualisation (Three.js), forward kinematics,
numerical inverse kinematics (damped least squares), editable standard-DH table, homogeneous matrices, joint-space
trajectories and an approximate workspace cloud. Stack: **TypeScript · Three.js · Vite · Vitest**.

## Run

```bash
npm install
npm run dev        # development server
npm run build      # type-check + production build into dist/
npm test           # automated engineering tests
```

Requires Node.js 18+ (developed with Node 22). The build uses a relative base (`base: './'`), so `dist/` can be served from any sub-path (e.g. GitHub Pages).

## Conventions (important)

| Item | Definition |
|---|---|
| DH convention | **Standard (distal)**: `A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i)`. The modified convention is not used anywhere. |
| Joint variable | `θ_i = q_i + offset_i`; joint *i* rotates about `z_{i-1}` |
| Units | metres; radians internally, degrees in the UI |
| World frame | = base frame, **z up**, x forward |
| Roll/Pitch/Yaw | `R = Rz(yaw)·Ry(pitch)·Rx(roll)` (fixed world axes). At gimbal lock (pitch = ±90°) yaw is reported as 0 |
| IK target | pose of the tool frame (frame 6 / TCP) in the base frame |

### Default robot (elbow arm, spherical wrist)

| Joint | θ offset | d [m] | a [m] | α |
|---|---|---|---|---|
| 1 | 0° | 0.40 | 0.10 | +90° |
| 2 | +90° | 0 | 0.45 | 0° |
| 3 | 0° | 0 | 0 | +90° |
| 4 | 0° | 0.45 | 0 | −90° |
| 5 | 0° | 0 | 0 | +90° |
| 6 | 0° | 0.12 | 0 | 0° |

Limits (°): J1 ±170, J2 ±110, J3 ±130, J4 ±180, J5 ±120, J6 ±360. Zero pose (q = 0): upper arm vertical, forearm/tool along +x,
TCP = (0.67, 0, 0.85) m. Rigorous reach bound Σ√(a²+d²) = 1.432 m. Masses, dynamics and collisions are not modelled.

The 3D model is **generated from the DH table** (`RobotModel.ts`), so geometry and kinematics cannot disagree; editing the DH table in the UI rebuilds the model. To use a CAD model later, attach the imported meshes to the DH frame groups exposed as `RobotModel.frames[i]` and remove the procedural meshes in `build()`.

## Architecture

```
src/
  core/           Robot, RobotConfig (DH, limits, visual dims), Simulation (state + events), Emitter
  kinematics/     Transformation, DHParameters, ForwardKinematics (+Jacobian), InverseKinematics, Limits, WorkspaceSampler
  math/           LinearAlgebra (solver, seeded PRNG)
  trajectory/     TrajectoryPlanner
  visualization/  Scene, RobotModel, CoordinateFrames, Overlays (target/path), Workspace, convert
  components/     JointControls, IKPanel, DHTable, MatrixPanel, StatusPanel, TrajectoryPanel, WorkspacePanel, ViewControls, RobotPanel
  styles/main.css
  main.ts
tests/            kinematics, ik, trajectory(+workspace), robotmodel
```
The mathematics (`kinematics/`, `trajectory/`, `math/`) has no dependency on Three.js or the DOM.

## Inverse kinematics — what it does and does not guarantee

* Damped least squares with Levenberg–Marquardt-style adaptive damping; joint limits are enforced by clamping each step.
* Modes: position-only (3 equations) and full pose (6 equations, orientation error = rotation vector of `R_target·R_currentᵀ`).
* Several seeds (current pose, centre of limits, home pose, N random) → distinct converged solutions are listed, closest first.
* Convergence is reported with position/orientation errors. If nothing converges you get the best attempt flagged **NOT converged**.
* A target is declared **unreachable** only when it is farther than the rigorous reach bound. Otherwise a failure means
  "not found" (limits, singularity or genuinely unreachable) — it is not a proof of unreachability, and not every solution is guaranteed to be found.

## Workspace

Random joint vectors within the limits are pushed through FK. The cloud is a Monte-Carlo **approximation**, not an analytic boundary.

## Tests (`npm test`)

* DH matrix = Rz·Tz·Tx·Rx (random cases), hand-computed matrix, independent Three.js matrix-chain comparison, orthonormality.
* FK: zero pose against hand-derived TCP, J1 rotation, frame chaining, analytic Jacobian vs. finite differences, RPY round trips.
* IK: FK→IK→FK round trips (full pose and position only) with errors printed against tolerances, multiple solutions,
  unreachable (beyond reach), non-convergence when limits make the target impossible, joint-limit enforcement.
* Trajectory: limit validation, endpoints, play/pause/resume/reset; workspace sampling bounds.
* 3D scene graph frames equal the FK frames (max deviation ~1e-15).

Default tolerances: 0.1 mm position, 0.057° orientation (configurable in the IK panel).

## Known limitations

No collision checking, dynamics, or velocity/acceleration limits. Trajectories are joint-space only (the Cartesian path between waypoints is not a straight line).
Gimbal-lock RPY targets are ambiguous by nature. The UI was verified by build/tests; visual rendering should be checked in your browser.
