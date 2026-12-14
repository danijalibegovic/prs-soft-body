#pragma once

#include <stddef.h>

#include "soft_body/xpbd_params.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SoftWorld SoftWorld;
typedef struct SoftBody SoftBody;
typedef struct SoftRigidBody SoftRigidBody;

typedef struct SoftVec3 {
    float x;
    float y;
    float z;
} SoftVec3;

typedef struct SoftWorldStats {
    float total_ms;
    float prediction_ms;
    float constraints_ms;
    float collision_ms;
    float update_ms;
    size_t node_count;
    size_t face_count;
} SoftWorldStats;

SoftWorld* softWorldCreate(SoftVec3 gravity);
void softWorldDestroy(SoftWorld* world);
void softWorldSetGravity(SoftWorld* world, SoftVec3 gravity);
int softWorldStep(SoftWorld* world, float timestep_seconds);
int softWorldGetStats(const SoftWorld* world, SoftWorldStats* out_stats);

SoftBody* softBodyCreateCloth(SoftWorld* world,
                              SoftVec3 origin,
                              float width,
                              float height,
                              size_t segments_x,
                              size_t segments_y,
                              float total_mass);
/* Creates the same cloth mesh in the horizontal XZ plane, with origin.y as its height. */
SoftBody* softBodyCreateClothHorizontal(SoftWorld* world,
                                       SoftVec3 origin,
                                       float width,
                                       float height,
                                       size_t segments_x,
                                       size_t segments_y,
                                       float total_mass);
/// Creates a welded geodesic icosphere; frequency must be from 1 through 16.
SoftBody* softBodyCreateSphere(SoftWorld* world,
                               SoftVec3 center,
                               float radius,
                               size_t frequency,
                               float total_mass,
                               float edge_compliance,
                               float bending_compliance,
                               float volume_compliance,
                               size_t solver_iterations,
                               float restitution,
                               float ground_friction,
                               float velocity_damping);
int softBodySetSphereParameters(SoftBody* body,
                                float total_mass,
                                float edge_compliance,
                                float bending_compliance,
                                float volume_compliance,
                                size_t solver_iterations,
                                float restitution,
                                float ground_friction,
                                float velocity_damping);
SoftBody* softBodyCreateCube(SoftWorld* world,
                             SoftVec3 center,
                             SoftVec3 half_extents,
                             float total_mass);
void softBodyDestroy(SoftBody* body);

SoftRigidBody* softRigidBodyCreateSphere(SoftWorld* world,
                                         SoftVec3 center,
                                         float radius,
                                         float mass);
void softRigidBodyDestroy(SoftRigidBody* body);
int softRigidBodyGetPosition(const SoftRigidBody* body, SoftVec3* out_position);

/* Extended API (see soft_body/xpbd_params.h). softWorldStep(world, dt) runs
 * settings.substeps XPBD substeps of dt / substeps each. */
int softWorldSetSettings(SoftWorld* world, const SoftWorldSettings* settings);
int softWorldGetSettings(const SoftWorld* world, SoftWorldSettings* out_settings);
SoftBody* softBodyCreateSphereEx(SoftWorld* world, const SoftSphereDesc* desc);
/* Bullet-style soft box: 12 faces, 18 edge links, no bending links. */
SoftBody* softBodyCreateCubeEx(SoftWorld* world,
                               SoftVec3 center,
                               SoftVec3 half_extents,
                               const SoftBodyParams* params);
int softBodySetParams(SoftBody* body, const SoftBodyParams* params);
int softBodyGetParams(const SoftBody* body, SoftBodyParams* out_params);
/* Pin at the current position; unpin restores the node's mass-derived inverse mass. */
int softBodySetNodePinned(SoftBody* body, size_t node_index, int pinned);
/* Sum of 1/m over particles divided by count (for compliance tooltips). */
float softBodyGetMeanInverseMass(const SoftBody* body);
float softBodyGetRestVolume(const SoftBody* body);
size_t softBodyGetEdgeConstraintCount(const SoftBody* body);
size_t softBodyGetBendingConstraintCount(const SoftBody* body);

size_t softBodyGetNodeCount(const SoftBody* body);
size_t softBodyGetFaceCount(const SoftBody* body);
size_t softBodyCopyNodePositions(const SoftBody* body,
                                 SoftVec3* destination,
                                 size_t destination_count);
size_t softBodyCopyIndices(const SoftBody* body,
                           unsigned int* destination,
                           size_t destination_count);

#ifdef __cplusplus
}
#endif
