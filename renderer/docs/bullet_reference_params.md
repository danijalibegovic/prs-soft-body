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
