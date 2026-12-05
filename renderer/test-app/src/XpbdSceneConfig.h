#pragma once

// Configuration of the "XPBD Soft Body" scene, shared by the scene and the
// headless softbody-compare tool so both run exactly the same setup.
// Reference values: renderer/docs/bullet_reference_params.md

#include "soft_body/xpbd_params.h"

#include <cmath>

namespace xpbd_scene
{
    // Same start state as the Bullet Soft Cube scene.
    constexpr float kGravityY = -9.81f;
    constexpr float kBallCenter[3] = {0.0f, 7.5f, 0.0f};
    constexpr float kBallRadius = 1.75f;
    constexpr float kBoxCenter[3] = {0.0f, 4.0f, 0.0f};
    constexpr float kBoxHalfExtent = 1.25f;
    constexpr float kBoxMass = 4.0f;
    constexpr float kBulletFrameDt = 1.0f / 60.0f;

    /// XPBD compliance that removes the same fraction of an isolated link's
    /// error per 1/60 s frame as Bullet's PSolve_Links (material kLST,
    /// `iterations` position iterations); w = sum of the link's inverse masses.
    inline float BulletLinkCompliance(double klst, int iterations, double w)
    {
        const double beta = 1.0 - std::pow(1.0 - klst, iterations);
        const double dt = kBulletFrameDt;
        return static_cast<float>(dt * dt * w * (1.0 - beta) / beta);
    }

    inline int SphereNodeCount(int mesh_type, int resolution)
    {
        return mesh_type == SOFT_SPHERE_MESH_BULLET_ELLIPSOID
                   ? resolution + 3
                   : 10 * resolution * resolution + 2;
    }

    /// Same mapping with an arbitrary step (e.g. the XPBD substep dt).
    inline float BulletLinkComplianceAt(double klst, int iterations, double w, double dt)
    {
        const double beta = 1.0 - std::pow(1.0 - klst, iterations);
        return static_cast<float>(dt * dt * w * (1.0 - beta) / beta);
    }

    /// Per-substep velocity damping equivalent to `per_frame` applied once per
    /// 1/60 s frame: (1 - d_sub)^substeps = 1 - per_frame.
    inline float PerSubstepDamping(double per_frame, int substeps)
    {
        return static_cast<float>(1.0 - std::pow(1.0 - per_frame, 1.0 / substeps));
    }

    // Optional correction on top of the isolated-link mapping. A sweep with
    // softbody-compare (0.65x .. 1.4x) fitted best at 1.0, so the plain
    // mapping is used (see docs/bullet_reference_params.md).
    constexpr float kBallComplianceScale = 1.0f;
    constexpr int kDefaultSubsteps = 5;
    // Box links: Bullet kLST 0.08 with 4 piterations, two corner nodes of mean
    // mass kBoxMass / 8 -> w = 2 * 8 / kBoxMass.
    constexpr double kBoxLinkW = 2.0 * 8.0 / kBoxMass;
}

struct XpbdBallParams
{
    // Mesh (reset required).
    int mesh_type = SOFT_SPHERE_MESH_BULLET_ELLIPSOID;
    int mesh_resolution = 256;          // Bullet CreateEllipsoid res -> 259 nodes

    // Constraints. Higher compliance = softer.
    float edge_compliance = 0.0f;       // set by BulletPreset()
    float bending_compliance = 0.0f;
    float volume_compliance = 1e-6f;
    float pressure = 35.0f;             // Bullet kPR
    bool enable_bending = true;         // Bullet generateBendingConstraints(2)
    bool enable_volume = false;         // Bullet has no volume constraint (kVC = 0)

    // Solver (substeps, step and ground friction are world settings shared by both bodies).
    int substeps = xpbd_scene::kDefaultSubsteps; // per 1/60 s frame (calibrated)
    int solver_iterations = 1;          // per substep
    float frame_timestep = 1.0f / 60.0f;
    int max_frame_steps = 4;            // frames simulated per rendered frame, rest dropped

    // Damping (0 = off; the calibrated ball uses only global velocity damping).
    float constraint_damping = 0.0f;    // Macklin 2016 beta on links + volume
    float shape_damping = 0.0f;         // Mueller rigid-mode damping per substep

    // Material / contacts.
    float total_mass = 0.6f;
    // Bullet kDP is 0.001; XPBD with substeps has less numerical dissipation
    // than Bullet's 4-iteration solve, 0.005 per 1/60 s matches its bounce
    // height. Applied once per substep: set by BulletPreset() from 0.005/frame.
    float damping = 0.0f;               // per substep
    float friction = 1.0f;              // Bullet kDF
    float ground_friction = 0.8f;       // Bullet ground body friction
    float restitution = 0.0f;           // Bullet soft contacts have none
    float contact_margin = 0.05f;       // Bullet collision margin
    float contact_compliance = 0.0f;    // Bullet kKHR/kSHR 0.8 over 4 iterations ~ hard

    // Rendering.
    bool flat_shading = true;           // Bullet scene shades per face
};

/// Calibrated defaults that reproduce the Bullet Soft Cube ball.
inline XpbdBallParams BulletPreset()
{
    XpbdBallParams p;
    const int nodes = xpbd_scene::SphereNodeCount(p.mesh_type, p.mesh_resolution);
    const double link_w = 2.0 * nodes / p.total_mass; // two nodes of mean mass
    // Bullet: kLST = 0.1, piterations = 4; bending links use the same material.
    p.edge_compliance = xpbd_scene::kBallComplianceScale *
                        xpbd_scene::BulletLinkCompliance(0.1, 4, link_w);
    p.bending_compliance = p.edge_compliance;
    // 0.005 per 1/60 s frame, applied per substep (same total damping).
    p.damping = xpbd_scene::PerSubstepDamping(0.005, p.substeps);
    return p;
}

inline SoftBodyParams ToBallBodyParams(const XpbdBallParams& p)
{
    SoftBodyParams out{};
    out.total_mass = p.total_mass;
    out.edge_compliance = p.edge_compliance;
    out.bending_compliance = p.bending_compliance;
    out.volume_compliance = p.volume_compliance;
    out.pressure = p.pressure;
    out.damping = p.damping;
    out.friction = p.friction;
    out.restitution = p.restitution;
    out.contact_margin = p.contact_margin;
    out.contact_compliance = p.contact_compliance;
    out.solver_iterations = p.solver_iterations;
    out.enable_bending = p.enable_bending ? 1 : 0;
    out.enable_volume = p.enable_volume ? 1 : 0;
    out.constraint_damping = p.constraint_damping;
    out.shape_damping = p.shape_damping;
    out.volume_rest_scale = 1.0f;
    return out;
}

inline SoftSphereDesc ToBallDesc(const XpbdBallParams& p)
{
    SoftSphereDesc desc{};
    desc.center_x = xpbd_scene::kBallCenter[0];
    desc.center_y = xpbd_scene::kBallCenter[1];
    desc.center_z = xpbd_scene::kBallCenter[2];
    desc.radius = xpbd_scene::kBallRadius;
    desc.mesh_type = p.mesh_type;
    desc.resolution = p.mesh_resolution;
    desc.params = ToBallBodyParams(p);
    return desc;
}

/// Box (8-node soft hull: 12 triangles, 18 edge links = 12 box edges + 6 face
/// diagonals, 1 global volume constraint). Reference: Bullet CreateFromConvexHull,
/// mass 4, kLST 0.08, piterations 4, viterations 2, kPR 12, kDP 0.001, kDF 1,
/// margin 0.05. Defaults below are tuned with softbody-compare against the
/// Bullet box (docs/bullet_reference_params.md, "Box tuning").
struct XpbdBoxParams
{
    float total_mass = xpbd_scene::kBoxMass;
    int solver_iterations = 1;          // per substep (world substeps are shared)

    // Links. Higher compliance = softer. The kLST 0.08 mapping gives 2.81e-3 at
    // the 1/60 s frame dt (Bullet-like strain) and 1.12e-4 at the 1/300 s
    // substep dt (nearly rigid); half the frame mapping is slightly firmer than Bullet.
    float edge_compliance = 1.4e-3f;

    // Volume / pressure.
    bool enable_volume = true;          // XPBD equivalent of Bullet's kPR inflation
    float volume_compliance = 1e-6f;    // m^3/N; anything <= 1e-4 is effectively incompressible
    float volume_rest_scale = 1.0f;     // "pressure factor": target = scale * rest volume
    float pressure = 0.0f;              // Bullet kPR force; the volume constraint replaces it

    // Damping.
    float constraint_damping = 5.0f;    // Macklin 2016 beta on links + volume (the main fix)
    float shape_damping = 0.0f;         // Mueller rigid-mode damping per substep (alternative)
    float damping = 0.0002f;            // global v *= (1 - d) per substep (= Bullet kDP 0.001/frame)

    // Contacts.
    float friction = 1.0f;              // Bullet kDF
    float restitution = 0.0f;
    float contact_margin = 0.05f;       // Bullet collision margin
    float contact_compliance = 0.0f;    // hard
};

/// Box tuned to look like the Bullet box (scene default).
inline XpbdBoxParams BoxPreset()
{
    return XpbdBoxParams{};
}

/// Previous box setup (before the box got its own parameters): kLST mapped at
/// the 1/60 s frame dt, kPR 12 force, no volume constraint, no constraint damping.
inline XpbdBoxParams LegacyBoxPreset()
{
    XpbdBoxParams p;
    p.edge_compliance = xpbd_scene::BulletLinkCompliance(0.08, 4, xpbd_scene::kBoxLinkW);
    p.enable_volume = false;
    p.volume_compliance = 0.0f;
    p.pressure = 12.0f;
    p.constraint_damping = 0.0f;
    p.shape_damping = 0.0f;
    p.damping = xpbd_scene::PerSubstepDamping(0.001, xpbd_scene::kDefaultSubsteps);
    return p;
}

inline SoftBodyParams ToBoxBodyParams(const XpbdBoxParams& p)
{
    SoftBodyParams out{};
    out.total_mass = p.total_mass;
    out.edge_compliance = p.edge_compliance;
    out.bending_compliance = p.edge_compliance; // the box has no bending links
    out.volume_compliance = p.volume_compliance;
    out.pressure = p.pressure;
    out.damping = p.damping;
    out.friction = p.friction;
    out.restitution = p.restitution;
    out.contact_margin = p.contact_margin;
    out.contact_compliance = p.contact_compliance;
    out.solver_iterations = p.solver_iterations;
    out.enable_bending = 0;
    out.enable_volume = p.enable_volume ? 1 : 0;
    out.constraint_damping = p.constraint_damping;
    out.shape_damping = p.shape_damping;
    out.volume_rest_scale = p.volume_rest_scale;
    return out;
}

inline SoftWorldSettings ToWorldSettings(const XpbdBallParams& p)
{
    SoftWorldSettings s{};
    s.substeps = p.substeps;
    s.ground_friction = p.ground_friction;
    return s;
}
