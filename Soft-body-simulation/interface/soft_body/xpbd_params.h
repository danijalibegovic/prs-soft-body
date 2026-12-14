#pragma once

/* Plain C parameter structs shared by the XPBD adapter DLL and its runtime
 * loaders. Kept in a separate include root so consumers do not pick up the
 * adapter's physics/SoftBodyAdapter.h (the renderer ships a different header
 * with the same path for the Bullet backend). */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SoftBodyParams {
    float total_mass;          /* kg, distributed from face areas (Bullet fromfaces = true) */
    float edge_compliance;     /* m/N, one distance constraint per unique mesh edge */
    float bending_compliance;  /* m/N, distance constraints between graph-distance-2 nodes */
    float volume_compliance;   /* m^3/N, global volume constraint (only when enable_volume) */
    float pressure;            /* Bullet kPR: outward force area_i * pressure / |V| per node */
    float damping;             /* global velocity damping: v *= (1 - damping) once per substep */
    float friction;            /* Bullet kDF: contact friction coefficient factor */
    float restitution;         /* normal restitution at contacts, 0 = none (Bullet) */
    float contact_margin;      /* Bullet collision margin (m) */
    float contact_compliance;  /* m/N, 0 = hard contact */
    int solver_iterations;     /* iterations per substep */
    int enable_bending;        /* 0/1, runtime toggle */
    int enable_volume;         /* 0/1, runtime toggle */
    /* Appended fields (keep the layout above stable). */
    float constraint_damping;  /* Macklin 2016 damping beta (N s/m) on links and volume, 0 = off:
                                  gamma = compliance * beta / dt, damps only motion along each
                                  constraint gradient (no effect on free fall / rigid motion) */
    float shape_damping;       /* Mueller 2007 sec. 3.5 rigid-mode velocity damping, 0..1 per
                                  substep: v += k * (v_cm + w x r - v) */
    float volume_rest_scale;   /* volume constraint target = scale * rest volume (> 0, 1 = rest) */
} SoftBodyParams;

enum {
    SOFT_SPHERE_MESH_ICOSPHERE = 0,       /* resolution = icosphere frequency (1..16) */
    SOFT_SPHERE_MESH_BULLET_ELLIPSOID = 1 /* resolution = Bullet CreateEllipsoid res (3 + res nodes) */
};

enum {
    SOFT_PARALLEL_SERIAL = 0,      /* deterministic single-thread execution */
    SOFT_PARALLEL_INTRA_BODY = 1,  /* parallel work within one soft body */
    SOFT_PARALLEL_INTER_BODY = 2   /* parallel work across independent bodies */
};

typedef struct SoftSphereDesc {
    float center_x, center_y, center_z;
    float radius;
    int mesh_type;
    int resolution;
    SoftBodyParams params;
} SoftSphereDesc;

typedef struct SoftWorldSettings {
    int substeps;              /* XPBD substeps per softWorldStep call (>= 1) */
    float ground_friction;     /* friction of the y = 0 ground (Bullet ground body: 0.8) */
    int parallel_mode;         /* SOFT_PARALLEL_*; SOFT_PARALLEL_SERIAL by default */
} SoftWorldSettings;

#ifdef __cplusplus
}
#endif
