# Bullet Soft Cube scene - reference parameters

Target values for tuning the XPBD Soft Body scene. Verified by reading the
code (not Bullet defaults):

- Scene: `renderer/test-app/src/BulletSoftBodyScene.cpp`
- Bullet wrapper: `renderer/src/opengl/physics/SoftBodyAdapter.cpp` (static lib `BulletSoftBodyAdapter`)
- Bullet source: FetchContent tag `3.25` (commit `2c204c49e56ed15ec5fcfa71d199ab6d6570b3f5`),
  `build/renderer/_deps/bullet3-src/src/BulletSoftBody/`

Both scenes call the same C API (`softWorldCreate`, `softBodyCreateCube`,
`softBodyCreateSphere`, ...). The Bullet scene links it statically; the XPBD
scene loads `soft_body_xpbd_adapter` at runtime from the absolute path
`$<TARGET_FILE:soft_body_xpbd_adapter>` baked in at compile time
(`XPBD_ADAPTER_SOURCE_DLL`), so rebuilding the adapter target reaches the app
directly. `dist/` is not used.

## Scene setup (identical in both scenes)

| Item | Value |
|---|---|
| Gravity | (0, -9.81, 0) (`softWorldCreate` argument, **not** Bullet's default -10) |
| Ground | `btStaticPlaneShape` y = 0, friction 0.8, restitution 0, margin 0 |
| Box ("orange box") | **soft body** `softBodyCreateCube(center (0,4,0), half extents 1.25, mass 4)` - it falls to the ground first |
| Ball | `softBodyCreateSphere(center (0,7.5,0), radius 1.75, resolution 256, mass 0.6)` |
| Camera | (0,4,12) looking at (0,2,0) |
| Colors | ball (0.95, 0.95, 0.98), box (1.0, 0.35, 0.18), ground (0.22, 0.28, 0.34) |

## Time stepping

| Item | Bullet scene | XPBD scene (before) |
|---|---|---|
| Frame step | fixed 1/60 s accumulator | fixed `fixed_timestep` (default 1/120 s) accumulator |
| Accumulator clamp | 0.25 s, no cap on steps per frame | 0.25 s, cap `max_substeps` (8) steps per frame, excess dropped |
| Call | `stepSimulation(1/60, 0, 1/60)` (maxSubSteps 0 -> exactly one internal step of 1/60) | `softWorldStep(world, 1/120)` |
| Internal substeps | none | none (one XPBD step per call) |
| Position iterations | `piterations = 4` | `solver_iterations = 12` |

## Ball (soft body)

| Parameter | Bullet value | XPBD (before) | Notes |
|---|---|---|---|
| Mesh | `CreateEllipsoid(res 256)`: 259 Hammersley points -> convex hull | icosphere, frequency 7 | |
| Nodes / faces | 259 / 514 | 492 / 980 | the UI's 267 / 526 = ball + 8-node box |
| Links | hull edges (771 expected) | 1470 edges | |
| Bending | `generateBendingConstraints(2, material 0)`: distance-2 graph links, **same material (kLST 0.1)** | distance links between the 2 vertices opposite each edge, own compliance | |
| Total mass | 0.6, `setTotalMass(0.6, fromfaces = true)` (node mass proportional to sum of adjacent 2x face areas) | 0.6, area-weighted (1/3 face area) | same distribution |
| m_kLST | 0.1 | edge compliance 1e-7 | |
| m_kAST, m_kVST | 0.08, 0.08 | - | **no effect** in Bullet 3.25 (only serialized) |
| piterations | 4 | 12 iterations | |
| viterations, diterations | 2, 2 | - | **no effect**: the default `Positions` solver preset has empty velocity/drift sequences |
| citerations | 4 | - | clusters only, no clusters exist -> no effect |
| kDP (damping) | 0.001: `v = (x - q)(1 - kDP)/dt` | `velocity_damping` 0.004, applied after velocity update | |
| kDF (dynamic friction) | 1.0 | `ground_friction` 0.35 (velocity scaling) | ground contact friction = kDF * 0.8 = 0.8 |
| kPR (pressure) | **35** - force `f_i = n_i * area_i * kPR / V` every step | global surface-volume constraint, compliance 1e-8 (nearly incompressible) | ideal-gas pressure P = 35 / V; ~1.56 Pa at r = 1.75 |
| kVC (volume conservation) | 0 | - | |
| kMT / setPose | 0 / not called | - | |
| kCHR (dynamic rigid hardness) | 0.8 | - | no dynamic rigid bodies in the scene |
| kKHR (static rigid hardness) | **0.8** | hard clamp y = 0 after solve | ground contact |
| kSHR (soft-soft hardness) | 0.8 | - | ball <-> box contact |
| Collision margin | **0.05** | soft-soft thickness 0.02 | soft-soft margin = 0.05 + 0.05 = 0.1 (+ 2 |x - q|) |
| Collision flags | `VF_SS | SDF_RS` | ground clamp + soft-soft point-triangle | |
| randomizeConstraints | not called | - | |
| Restitution | none (soft contacts have no restitution; ground restitution 0) | `restitution` 0.12, applied when vy < -0.5 | |

### Stiffness mapping (starting point only)

Bullet link projection with `kst = 1`: each iteration removes a fraction
kLST of the constraint error; after p iterations, beta = 1 - (1 - kLST)^p =
1 - 0.9^4 = 0.344.

Equivalent XPBD compliance for an isolated link over one 1/60 s frame:
compliance = dt^2 * w * (1 - beta) / beta, with w = 2 / m_node = 2 * 259 / 0.6 ~ 863:

compliance ~ (1/60)^2 * 863 * 1.908 ~ **0.46** (bending links: same value).

XPBD compliance is physical (1/stiffness), so this value stays the same when
the frame is split into substeps.

## Box (soft body, 8 nodes)

| Parameter | Bullet value | XPBD (before) |
|---|---|---|
| Mesh | `CreateFromConvexHull` of 8 corners: 12 faces, 18 hull-edge links (12 edges + 6 face diagonals) | 8 particles, 12 faces, 28 all-pairs links |
| Mass | 4, fromfaces = true | 4, uniform (0.5 per node) |
| m_kLST | 0.08 | compliance 1e-5 |
| piterations | 4 | 10 iterations |
| Bending | none | (all-pairs links act as bending) |
| kPR | 12 | - |
| kDP / kDF / kCHR / kKHR / kSHR | 0.001 / 1.0 / 0.8 / 0.8 / 0.8 | - |
| Margin | 0.05 | - |

## Rendering

| Item | Bullet scene | XPBD scene (before) |
|---|---|---|
| Shader | `basic.vert/frag` | `xpbd_ball.vert/frag` |
| Normals | **flat**, computed per pixel from `cross(dFdx(p), dFdy(p))` | smooth, area-weighted vertex normals on the CPU |
| Lighting | same light (3.5, 8, 5), same attenuation and ambient 0.16 | same |

## New XPBD defaults (`BulletPreset()` in `renderer/test-app/src/XpbdSceneConfig.h`)

| Parameter | Bullet value | Old XPBD default | New XPBD default |
|---|---|---|---|
| Mesh | CreateEllipsoid res 256 (259 nodes, 514 faces) | icosphere f = 7 (492 / 980) | same Hammersley points + convex hull (259 / 514) |
| Gravity | -9.81 | -9.81 | -9.81 |
| Total mass / distribution | 0.6, from faces | 0.6, area-weighted | 0.6, from faces (Bullet formula) |
| Frame step | 1/60 s | 1/120 s, up to 8 per frame | 1/60 s, up to 4 per frame, excess dropped |
| Substeps x iterations | 1 x 4 (piterations) | 1 x 12 | 5 x 1 |
| Edge links | kLST 0.1 | compliance 1e-7 | compliance 0.4575 (kLST mapping, no fudge factor) |
| Bending | distance-2 links, kLST 0.1 | opposite-vertex links, 2e-5 | distance-2 links (1602), compliance 0.4575 |
| Pressure | kPR 35 | - | 35 (same force formula) |
| Volume constraint | none (kVC 0) | on, 1e-8 | off (toggle, 1e-6 when enabled) |
| Damping | kDP 0.001 | 0.004 per step | 0.005 per 1/60 s (see below), stored per substep: 1 - 0.995^(1/5) = 0.001 |
| Friction | kDF 1.0 x ground 0.8; soft-soft max(kDF) = 1 | velocity scaling 0.35 | 1.0 x ground 0.8; soft-soft max = 1 |
| Restitution | none | 0.12 | 0 |
| Margin | 0.05 per body | soft-soft 0.02 | 0.05 per body (0.1 soft-soft) |
| Contact hardness | kKHR / kSHR 0.8 over 4 iterations (~hard) | hard clamp | compliance 0 (hard) |
| Box | soft hull: 18 links kLST 0.08, kPR 12, mass 4 | 28 all-pair links, 1e-5 | own parameters, see "Box tuning" below |
| Shading | flat (dFdx/dFdy) | smooth | flat (toggle) |

Damping is the only fitted value. With XPBD substeps the solve has less
numerical dissipation than Bullet's 4-iteration position solve, so with
kDP = 0.001 the ball bounced higher (apex 5.45 vs 4.93). A grid over
substeps {5, 8, 10}, friction {1, 1.5, 2}, damping {0.001 .. 0.01} and edge
compliance {0.65x, 1x, 1.4x} picked 5 substeps, damping 0.005, friction 1
and the plain mapping.

## Measured comparison (softbody-compare, 5 s from the same start state)

| Metric | Bullet | Old XPBD | New XPBD |
|---|---|---|---|
| First contact with the box | 0.833 s | 0.850 s | 0.833 s |
| Max compression on impact (bbox height / rest) | 0.707 | 0.871 | 0.687 |
| Width at max compression | 4.01 | 3.54 | 4.03 |
| Volume ratio at max compression | 0.845 | 0.986 | 0.848 |
| Bounce apex (COM y, 1.2-2.5 s) | 4.93 | 4.60 | 4.85 |
| Volume ratio in free fall (pressure inflation) | 1.136 | 1.000 | 1.110 |
| Lowest node over the run | -10.6 (falls through floor) | 2.50 (never leaves box) | 0.048 (= margin) |
| Physics cost per 1/60 s frame, Release | 0.34 ms | 2.47 ms | 0.47 ms |
| Physics cost per 1/60 s frame, Debug | 1.96 ms | ~9 ms per 1/120 step | 2.51 ms |

### Bullet reference caveats

- **The Bullet ball never comes to rest.** Alone on the ground it keeps
  bouncing (COM 1.25 - 2.84 m at 4 - 5 s): its pressure-driven soft contacts
  lose almost no energy. A final rest shape / settling time does not exist.
- **In the scene it falls through the floor.** After draping over the box
  (about 1 - 3 s) the box corners poke through the ball (VF_SS only tests
  nodes against faces) and from about 3.5 s the ball sinks through the
  ground plane (COM -8.8 at 5 s). Visible in the app as the ball
  disappearing. Likely cause: Bullet's `btSparseSdf::DistanceToShape`
  returns 0 for non-convex shapes and the ground is a `btStaticPlaneShape`.
- Therefore the useful comparison window is 0 - 2.5 s. After that both
  simulations are chaotic (a ball balanced on a box slides off one side).

### Remaining differences and likely causes

- Free-fall inflation 1.110 vs 1.136: XPBD's converged links are a bit
  stiffer than Bullet's 4-iteration Gauss-Seidel sweep over the whole mesh.
- Slide-off direction/time after 2.5 s differs from run to run of parameters
  (symmetry breaking); the Bullet ball stays on the box slightly longer.

## Box tuning (`XpbdBoxParams` / `BoxPreset()`)

The box has its own parameter set (Physics panel -> Box). Topology is
unchanged: 8 nodes, 12 triangles, 18 edge links (12 box edges + 6 face
diagonals, like Bullet's convex hull, not 28 all-pairs), no bending links,
one global volume constraint. Node masses from faces: 0.667 kg for the two
corners with 6 triangles, 0.444 kg for the others (w = 1.5 / 2.25).

**Why it wobbled:** with the old setup (kLST mapped at 1/60 s, kPR force,
no internal damping) an XPBD link is almost undamped, while Bullet also runs
`viterations = 2` velocity sweeps along every link (VSolve_Links) and drift
correction, which kill relative link velocities. The box's strain oscillated
8 times for 1.1 s; Bullet's deformation dies after one peak (0.1 s).

**Fix:** XPBD constraint damping (Macklin et al. 2016) on links and volume,
gamma = compliance * beta / dt. It damps only relative motion along each
constraint, which is what Bullet's velocity sweeps do, so the fall speed and
rigid tumbling are untouched (landing time unchanged at 0.75 s). Rigid-mode
shape damping (Mueller 2007, 3.5) gives similar box-only numbers (0.05 per
substep ~ beta 5) and is available, but it is per-substep (changes with the
substep count) and acts on the whole body at once, so constraint damping is
the default. Global damping is not used for this: 0.01 per substep delays
the landing from 0.75 s to 1.13 s.

| Parameter | Bullet | Old XPBD box | New default |
|---|---|---|---|
| Edge compliance | kLST 0.08, 4 piterations | 2.81e-3 | 1.4e-3 |
| Volume | kPR 12 (force) | kPR 12 force, no constraint | volume constraint on, compliance 1e-6, pressure factor 1.0, kPR 0 |
| Constraint damping beta | (viterations 2) | 0 | 5 (gamma = 2.1 on the links at 1/300 s) |
| Shape damping | - | 0 | 0 |
| Global damping | kDP 0.001 per frame | 0.001 per frame | 0.0002 per substep (same) |
| Friction / restitution / margin | 1 / 0 / 0.05 | 1 / 0 / 0.05 | 1 / 0 / 0.05 |

kLST mapping sanity check (beta_B = 1 - 0.92^4 = 0.284, w = 4 for two
mean-mass corners, 3.75 - 4.5 for the real masses): compliance =
dt^2 w (1 - beta_B) / beta_B = **2.81e-3** at dt = 1/60 s (Bullet-like strain)
and **1.12e-4** at the substep dt = 1/300 s (nearly rigid: 0.3 % peak strain).
The default 1.4e-3 is half the frame mapping: a bit firmer than Bullet.
Volume compliance has no visible effect anywhere in 1e-8 .. 1e-4 (the
soft reference h^2 w A^2 / N is ~4e-3), so 1e-6 is effectively incompressible.

Measured (softbody-compare, 6 s, deterministic - 3 runs gave identical CSVs;
"shape" = RMS node-pair strain, rotation invariant):

| Box metric | Bullet | Old XPBD | New XPBD |
|---|---|---|---|
| Landing (box only) | 0.733 s | 0.750 s | 0.750 s |
| Max compression (bbox height) | 3.2 % | 7.6 % | 3.0 % |
| Height oscillations (1 % band), box only / scene | 1 / 1 | 1 / 2 | 1 / 1 |
| Height settled after landing, box only / scene | 0.65 / 0.53 s | 1.32 / 1.23 s | 0.28 / 0.22 s |
| Peak shape strain / strain peaks | 2.5 % / 1 | 3.8 % / 8 | 1.8 % / 1 |
| Shape settled after landing | 0.10 s | 1.12 s | 0.07 s |
| Max node speed at 6 s (jitter), box only | 0.13 m/s (drift) | 0.18 m/s | 0.0002 m/s |
| Lowest node (margin 0.05) | 0.098 | 0.048 | 0.044 |

The ball is unchanged: a ball-only run matches the previous adapter to
3e-5 (CSV rounding). In the scene it lands on a different box, and from
~1 s the ball-on-box balance is chaotic (a 2e-5 change of the ball damping in
the old code moves it as much), so scene trajectories are not comparable
after that; its impact compression is 0.716 (old 0.681, Bullet 0.707).

The often-quoted "10 - 20 % compression" target does not match the
reference: Bullet's box compresses ~3 % in this drop; 10 - 20 % would need
links ~5x softer than Bullet's, i.e. more jelly-like.

## Reproducing

```
cmake --build build/renderer --config Release --target SoftBodyCompare
build/renderer/softbody-compare/Release/SoftBodyCompare.exe bullet --out bullet.csv
build/renderer/softbody-compare/Release/SoftBodyCompare.exe xpbd --out xpbd.csv [--substeps 8 --damping 0.003 ...]
# box: box-only drop, old vs new defaults, box CSV
SoftBodyCompare.exe bullet --no-ball 1 --seconds 6 --box-out bullet_box.csv
SoftBodyCompare.exe xpbd --no-ball 1 --seconds 6 --box-preset legacy --box-out old_box.csv
SoftBodyCompare.exe xpbd --no-ball 1 --seconds 6 --box-out new_box.csv [--box-cdamp 10 --box-edge 2.81e-3 ...]
```

In the app: Physics panel -> Debug metrics -> Record CSV (+ "Log box too"),
or start the app with `XPBD_METRICS_CSV=<path>` (and optionally
`XPBD_BOX_METRICS_CSV=<path>`); both reset the scene and save 5 s of data.
