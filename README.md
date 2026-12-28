# 6-DOF Robotic Arm Simulator

By **Mohammed Nabil**, Mechatronics Engineering, UET Peshawar.

![The simulator](docs/screenshot.png)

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
TCP = (0.67, 0, 0.85) m. Rigorous reach bound Σ√(a²+d²) = 1.432 m. Realistic motion uses configured joint velocity and acceleration limits (and optional jerk limits); it does not model rigid-body forces, gravity, or torque. Table collision checking uses an approximate capsule model.

The robot is mounted near the back edge of a configurable workbench (default: 2.0 m wide on Y × 1.3 m deep on X, 0.75 m high). The default robot axis is 0.30 m from the back edge. Its top surface is z = 0 in the robot base frame, and the floor is at z = −table height. The Environment card edits table dimensions in millimetres and offers back-centre, back-left, back-right and table-centre mount presets. The base plate must remain fully supported by the tabletop. Table, mount and reserved work objects are stored in `RobotConfig.environment`; work-object sizes are full XYZ extents in metres (cylinders use equal X/Y sizes and spheres equal XYZ sizes). The robot base frame remains the reference for all coordinates.

The IK target is one shared, size-adjustable ball. Its position and radius are validated against the configured reach, workbench, floor, and robot-base keep-out before being committed. Target XYZ, the FK pose readout, and dimension labels support mm and m display units; all stored lengths remain in metres. The target panel also provides live TCP error feedback, practice mode, table presets, and mouse dragging. Opening the preset list performs a silent position-only IK check using four random seeds; results are cached until the robot configuration or ball radius changes, and unsolved presets remain selectable.

The 3D model is **generated from the DH table** (`RobotModel.ts`), so geometry and kinematics cannot disagree; editing the DH table in the UI rebuilds the model. To use a CAD model later, attach the imported meshes to the DH frame groups exposed as `RobotModel.frames[i]` and remove the procedural meshes in `build()`.

## Architecture

```
src/
  core/           Robot, RobotConfig (DH, limits, visual/environment/target dims), Simulation, Collision, TargetValidation, Units, Emitter
  kinematics/     Transformation, DHParameters, ForwardKinematics (+Jacobian), InverseKinematics, AnalyticIK, WorkspaceSampler, WorkspaceSlice
  math/           LinearAlgebra (solver, seeded PRNG)
  trajectory/     TrajectoryPlanner, MotionProfile
  visualization/  Scene, Environment, RobotModel, Dimensions, CoordinateFrames, Overlays (target/path), Workspace, convert
  components/     JointControls, TargetPanel, IKPanel, GuidePanel, MotionPanel, DHTable, MatrixPanel, StatusPanel, TrajectoryPanel, WorkspacePanel, ViewControls, RobotPanel
  styles/main.css
  main.ts
tests/            kinematics, ik, trajectory(+workspace), robotmodel
```
The math/state layers (`core/`, `kinematics/`, `trajectory/`, `math/`) have no dependency on Three.js or the DOM.

## Inverse kinematics — what it does and does not guarantee

* Damped least squares with Levenberg–Marquardt-style adaptive damping; joint limits are enforced by clamping each step.
* Modes: position-only (3 equations) and full pose (6 equations, orientation error = rotation vector of `R_target·R_currentᵀ`).
* Several seeds (current pose, centre of limits, home pose, N random) → distinct converged solutions are listed, closest first.
* Convergence is reported with position/orientation errors. If nothing converges you get the best attempt flagged **NOT converged**.
* A target is declared **unreachable** only when it is farther than the rigorous reach bound. Otherwise a failure means
  "not found" (limits, singularity or genuinely unreachable) — it is not a proof of unreachability, and not every solution is guaranteed to be found.

## Workspace

Random joint vectors within the limits are pushed through FK. The cloud is a Monte-Carlo **approximation**, not an analytic boundary.
Per-axis min/max/extent, the wireframe bounds and cross-section slices use the measured sample bounds; the reported extent is a lower bound
on the true reachable extent and may be smaller where sampling missed an edge. Select an XZ, XY or YZ slab and adjust its offset and
thickness. A green target ring means its voxel contains a workspace sample; amber means no sample occupies that voxel. Neither color
proves reachability: confirm with IK.

The **Table reach map** checks tabletop grid points with the numeric IK solver and filters collision-rejected solutions. It runs in
small animation-frame chunks, can be cancelled, and reports sampled area coverage and maximum solved radius. Green cells have at least
one collision-free solution; red cells were not solved and do not prove unreachability. The mount comparison evaluates back-centre,
back-left, back-right and table-centre layouts on independent configuration copies. The default UI TCP height clears the configured
gripper capsule; lower heights may correctly show collision-limited cells.

## Analytic IK guide

The **IK Guide** is a teaching aid and does not replace the numeric damped-least-squares solver. For the configured standard-DH elbow
geometry and spherical wrist, it enumerates base, elbow and wrist branches, verifies them again with FK, and reports joint-limit and
table-collision status. Choose a tool approach direction (Down, Forward or Toward target), then use Direct mode to apply a safe branch,
Hints mode to reveal the wrist-centre / planar-triangle / wrist derivation in English or Arabic, or Check my answer to compare typed
joint angles with the nearest analytic branch and measure TCP-to-ball error. The guide disables itself when a DH edit no longer satisfies
the required structure; numeric IK remains available. Singular targets may have non-unique joint angles and are reported as such.

## Motion

Realistic mode is the default. Home, zero, random, and applied IK moves use a synchronized joint-space trapezoidal profile; setting
`maxJerk` in `RobotConfig.dynamics` selects a bounded quintic S-curve. Requested glide duration is a minimum, and the speed override
(0.1–1.0) scales the profile while preserving configured velocity/acceleration/jerk limits. The trajectory panel's **Profiled** easing
uses the same limits and comes to rest at every waypoint; existing linear and quintic-smooth timing remain available.

Joint sliders and numeric fields command angles in Realistic mode. The robot follows each command with a 240 Hz acceleration-limited
servo; the live angle is shown separately from the commanded marker. **Stop** decelerates at the configured maximum acceleration.
Instant mode restores immediate slider changes and the previous smooth glide behavior. The Motion tab plots the last ten seconds of
joint position, velocity, and acceleration, marks configured limits, reports TCP linear speed from the geometric Jacobian, and allows
editing per-joint kinematic motion limits. Optional limit arcs are available from the viewport's Joint limits toggle. These are
kinematic motion constraints, not a rigid-body dynamics or torque simulation.

## Tests (`npm test`)

* DH matrix = Rz·Tz·Tx·Rx (random cases), hand-computed matrix, independent Three.js matrix-chain comparison, orthonormality.
* FK: zero pose against hand-derived TCP, J1 rotation, frame chaining, analytic Jacobian vs. finite differences, RPY round trips.
* IK: FK→IK→FK round trips (full pose and position only) with errors printed against tolerances, multiple solutions,
  unreachable (beyond reach), non-convergence when limits make the target impossible, joint-limit enforcement.
* Trajectory: limit validation, endpoints, play/pause/resume/reset; workspace sampling bounds.
* Motion profiles: synchronized trapezoidal and jerk-bounded S-curve limits, triangular/zero moves, speed scaling, servo following,
  realistic/instant simulation controls, and profiled trajectory easing.
* Environment/collision/target: config cloning, collision-free home/zero poses, sampled capsule/table contacts, stop-at-contact, trajectory checks, IK solution filtering, target validation/presets, unit conversions, and TCP error calculation.
* Analytic IK: 200 deterministic FK→analytic IK→FK pose round trips, verification of every returned branch, unsupported DH structure, reach failure, approach frames, and numeric DLS agreement.
* Workspace slicing: XZ/XY/YZ slab membership and preservation of sampler bounds/radius.
* Table reach map: front-point solution, distant-point rejection, area coverage, and unchanged live simulation state.
* 3D scene graph frames equal the FK frames (max deviation ~1e-15).

Default tolerances: 0.1 mm position, 0.057° orientation (configurable in the IK panel).

## Known limitations

Collision checks approximate moving parts as capsules against table AABBs and a floor plane; they do not detect self-collision and may miss details of the visual model. Target validation checks the target ball against the table, legs, rails, floor, and a base keep-out cylinder, but not against moving arm links. The gripper is modelled as a 50 mm radius capsule that ends at the TCP, so a ball resting on the table can be reached, but thin finger contact is only approximated. Workspace guidance is sampled and approximate; displayed bounds can only underestimate the true extent. Analytic IK supports the current standard-DH elbow geometry and spherical wrist only, and reports singular configurations without claiming unique answers. Motion limits are kinematic; masses, gravity, torques, and self-collision are not modeled. Trajectories are joint-space only (the Cartesian path between waypoints is not a straight line).
Gimbal-lock RPY targets are ambiguous by nature.

## Licence

[MIT](LICENSE) © 2026 Mohammed Nabil
