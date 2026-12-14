#include "XpbdSoftBodyApi.h"

#include <spdlog/spdlog.h>

#ifdef _WIN32
#include <filesystem>
#include <system_error>

namespace
{
    std::filesystem::path GetExecutableDirectory()
    {
        std::wstring buffer(32768, L'\0');
        const DWORD length = GetModuleFileNameW(nullptr, buffer.data(),
                                                  static_cast<DWORD>(buffer.size()));
        if (length == 0 || length == buffer.size())
            return {};
        buffer.resize(length);
        return std::filesystem::path(buffer).parent_path();
    }
}
#endif

XpbdSoftBodyApi::~XpbdSoftBodyApi()
{
#ifdef _WIN32
    if (m_module != nullptr)
        FreeLibrary(m_module);
#endif
}

bool XpbdSoftBodyApi::Load()
{
#ifndef _WIN32
    spdlog::error("[XPBD] Runtime loading is currently supported on Windows only");
    return false;
#else
#ifdef XPBD_ADAPTER_SOURCE_DLL
    const std::filesystem::path path = XPBD_ADAPTER_SOURCE_DLL;
    spdlog::info("[XPBD] Loading configured adapter {}", path.string());
    return Load(path.wstring());
#else
    const std::filesystem::path executable_directory = GetExecutableDirectory();
    const std::filesystem::path adjacent_paths[] = {
        executable_directory / "soft_body_xpbd_adapter_Debug.dll",
        executable_directory / "soft_body_xpbd_adapter_Release.dll",
    };
    for (const auto& candidate : adjacent_paths)
    {
        spdlog::info("[XPBD] Looking for {}", candidate.string());
        if (std::filesystem::exists(candidate) && Load(candidate.wstring()))
            return true;
    }
    spdlog::error("[XPBD] No adapter DLL found next to the executable");
    return false;
#endif
#endif
}

bool XpbdSoftBodyApi::Load(const std::wstring& path_string)
{
#ifndef _WIN32
    (void)path_string;
    return false;
#else
    const std::filesystem::path path = path_string;
    if (m_module != nullptr)
    {
        FreeLibrary(m_module);
        m_module = nullptr;
    }
    m_module = LoadLibraryW(path.c_str());
    if (m_module == nullptr)
    {
        const DWORD error = GetLastError();
        spdlog::error("[XPBD] Could not load {} (Windows error {})",
                      path.string(), error);
        return false;
    }

#define XPBD_LOAD(name) \
    name = reinterpret_cast<decltype(name)>(GetProcAddress(m_module, #name)); \
    if (name == nullptr) \
    { \
        spdlog::error("[XPBD] Missing export {}", #name); \
        FreeLibrary(m_module); \
        m_module = nullptr; \
        return false; \
    }
#define XPBD_LOAD_OPTIONAL(name) \
    name = reinterpret_cast<decltype(name)>(GetProcAddress(m_module, #name));

    XPBD_LOAD(softWorldCreate)
    XPBD_LOAD(softWorldDestroy)
    XPBD_LOAD(softWorldSetGravity)
    XPBD_LOAD(softWorldStep)
    XPBD_LOAD(softWorldGetStats)
    XPBD_LOAD(softBodyCreateCloth)
    XPBD_LOAD_OPTIONAL(softBodyCreateClothHorizontal)
    XPBD_LOAD(softBodyCreateSphere)
    XPBD_LOAD(softBodySetSphereParameters)
    XPBD_LOAD(softBodyCreateCube)
    XPBD_LOAD(softBodyDestroy)
    XPBD_LOAD(softRigidBodyCreateSphere)
    XPBD_LOAD(softRigidBodyDestroy)
    XPBD_LOAD(softRigidBodyGetPosition)
    XPBD_LOAD(softBodyGetNodeCount)
    XPBD_LOAD(softBodyGetFaceCount)
    XPBD_LOAD(softBodyCopyNodePositions)
    XPBD_LOAD(softBodyCopyIndices)

    XPBD_LOAD_OPTIONAL(softWorldSetSettings)
    XPBD_LOAD_OPTIONAL(softWorldGetSettings)
    XPBD_LOAD_OPTIONAL(softBodyCreateSphereEx)
    XPBD_LOAD_OPTIONAL(softBodyCreateCubeEx)
    XPBD_LOAD_OPTIONAL(softBodySetParams)
    XPBD_LOAD_OPTIONAL(softBodyGetParams)
    XPBD_LOAD_OPTIONAL(softBodySetNodePinned)
    XPBD_LOAD_OPTIONAL(softBodyGetMeanInverseMass)
    XPBD_LOAD_OPTIONAL(softBodyGetRestVolume)
    XPBD_LOAD_OPTIONAL(softBodyGetEdgeConstraintCount)
    XPBD_LOAD_OPTIONAL(softBodyGetBendingConstraintCount)

#undef XPBD_LOAD_OPTIONAL
#undef XPBD_LOAD
    spdlog::info("[XPBD] Loaded {} ({} API)", path.string(),
                 HasExtendedApi() ? "extended" : "legacy");
    return true;
#endif
}
