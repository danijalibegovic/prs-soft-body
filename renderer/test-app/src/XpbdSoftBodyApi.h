#pragma once

#include "physics/SoftBodyAdapter.h"
#include "soft_body/xpbd_params.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#ifdef GetObject
#undef GetObject
#endif
#endif

#include <string>

class XpbdSoftBodyApi
{
public:
    XpbdSoftBodyApi() = default;
    ~XpbdSoftBodyApi();

    XpbdSoftBodyApi(const XpbdSoftBodyApi&) = delete;
    XpbdSoftBodyApi& operator=(const XpbdSoftBodyApi&) = delete;

    /// Loads the adapter built with this app (XPBD_ADAPTER_SOURCE_DLL).
    bool Load();
    /// Loads an adapter from an explicit path. Extended exports are optional so
    /// older adapter builds still load (HasExtendedApi() reports them).
    bool Load(const std::wstring& path);
    bool HasExtendedApi() const { return softBodyCreateSphereEx != nullptr; }
    bool IsLoaded() const { return m_module != nullptr; }

    SoftWorld* (*softWorldCreate)(SoftVec3) = nullptr;
    void (*softWorldDestroy)(SoftWorld*) = nullptr;
    void (*softWorldSetGravity)(SoftWorld*, SoftVec3) = nullptr;
    int (*softWorldStep)(SoftWorld*, float) = nullptr;
    int (*softWorldGetStats)(const SoftWorld*, SoftWorldStats*) = nullptr;
    SoftBody* (*softBodyCreateCloth)(SoftWorld*, SoftVec3, float, float, size_t, size_t, float) = nullptr;
    SoftBody* (*softBodyCreateClothHorizontal)(
        SoftWorld*, SoftVec3, float, float, size_t, size_t, float) = nullptr;
    SoftBody* (*softBodyCreateSphere)(SoftWorld*, SoftVec3, float, size_t,
                                      float, float, float, float, size_t,
                                      float, float, float) = nullptr;
    int (*softBodySetSphereParameters)(SoftBody*, float, float, float, float,
                                       size_t, float, float, float) = nullptr;
    SoftBody* (*softBodyCreateCube)(SoftWorld*, SoftVec3, SoftVec3, float) = nullptr;
    void (*softBodyDestroy)(SoftBody*) = nullptr;
    SoftRigidBody* (*softRigidBodyCreateSphere)(SoftWorld*, SoftVec3, float, float) = nullptr;
    void (*softRigidBodyDestroy)(SoftRigidBody*) = nullptr;
    int (*softRigidBodyGetPosition)(const SoftRigidBody*, SoftVec3*) = nullptr;
    size_t (*softBodyGetNodeCount)(const SoftBody*) = nullptr;
    size_t (*softBodyGetFaceCount)(const SoftBody*) = nullptr;
    size_t (*softBodyCopyNodePositions)(const SoftBody*, SoftVec3*, size_t) = nullptr;
    size_t (*softBodyCopyIndices)(const SoftBody*, unsigned int*, size_t) = nullptr;

    // Extended API (optional).
    int (*softWorldSetSettings)(SoftWorld*, const SoftWorldSettings*) = nullptr;
    int (*softWorldGetSettings)(const SoftWorld*, SoftWorldSettings*) = nullptr;
    SoftBody* (*softBodyCreateSphereEx)(SoftWorld*, const SoftSphereDesc*) = nullptr;
    SoftBody* (*softBodyCreateCubeEx)(SoftWorld*, SoftVec3, SoftVec3, const SoftBodyParams*) = nullptr;
    int (*softBodySetParams)(SoftBody*, const SoftBodyParams*) = nullptr;
    int (*softBodyGetParams)(const SoftBody*, SoftBodyParams*) = nullptr;
    int (*softBodySetNodePinned)(SoftBody*, size_t, int) = nullptr;
    float (*softBodyGetMeanInverseMass)(const SoftBody*) = nullptr;
    float (*softBodyGetRestVolume)(const SoftBody*) = nullptr;
    size_t (*softBodyGetEdgeConstraintCount)(const SoftBody*) = nullptr;
    size_t (*softBodyGetBendingConstraintCount)(const SoftBody*) = nullptr;

private:
#ifdef _WIN32
    HMODULE m_module = nullptr;
#endif
};
