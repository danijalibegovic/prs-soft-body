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

    // Optional correction on top of the isolated-link mapping. A sweep with
    // softbody-compare (0.65x .. 1.4x) fitted best at 1.0, so the plain
    // mapping is used (see docs/bullet_reference_params.md).
    constexpr float kBallComplianceScale = 1.0f;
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

    // Solver.
    int substeps = 5;                   // per 1/60 s frame (calibrated)
    int solver_iterations = 1;          // per substep
    float frame_timestep = 1.0f / 60.0f;
    int max_frame_steps = 4;            // frames simulated per rendered frame, rest dropped

    // Material / contacts.
    float total_mass = 0.6f;
    // Bullet kDP is 0.001; XPBD with substeps has less numerical dissipation
    // than Bullet's 4-iteration solve, 0.005 matches its bounce height.
    float damping = 0.005f;             // per 1/60 s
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

/// Bullet box: CreateFromConvexHull, mass 4, kLST 0.08, piterations 4, kPR 12,
/// kDP 0.001, kDF 1, margin 0.05, no bending links. Shares the ball's solver
/// iterations and contact compliance.
inline SoftBodyParams ToBoxBodyParams(const XpbdBallParams& p)
{
    SoftBodyParams out{};
    out.total_mass = xpbd_scene::kBoxMass;
    const double link_w = 2.0 * 8.0 / xpbd_scene::kBoxMass;
    out.edge_compliance = xpbd_scene::BulletLinkCompliance(0.08, 4, link_w);
    out.bending_compliance = out.edge_compliance;
    out.volume_compliance = 0.0f;
    out.pressure = 12.0f;
    out.damping = 0.001f;
    out.friction = 1.0f;
    out.restitution = 0.0f;
    out.contact_margin = 0.05f;
    out.contact_compliance = p.contact_compliance;
    out.solver_iterations = p.solver_iterations;
    out.enable_bending = 0;
    out.enable_volume = 0;
    return out;
}

inline SoftWorldSettings ToWorldSettings(const XpbdBallParams& p)
{
    SoftWorldSettings s{};
    s.substeps = p.substeps;
    s.ground_friction = p.ground_friction;
    return s;
}
