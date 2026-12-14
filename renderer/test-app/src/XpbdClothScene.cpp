#include "XpbdClothScene.h"

#include "core/VertexLayout.h"

#include <imgui.h>
#include <spdlog/spdlog.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace
{
    constexpr float kClothWidth = 6.0f;
    constexpr float kClothHeight = 6.0f;
    constexpr float kClothOriginX = -3.0f;
    constexpr float kClothOriginY = 5.0f;
    constexpr float kClothOriginZ = -3.0f;
    constexpr float kSphereRadius = 1.0f;
    constexpr SoftVec3 kSphereCenter{0.0f, kSphereRadius, 0.0f};
    constexpr std::array<int, 7> kResolutions{16, 24, 32, 48, 64, 96, 128};

    glm::vec3 ToGlm(const SoftVec3& value)
    {
        return {value.x, value.y, value.z};
    }

    std::unique_ptr<MeshBuffer> CreateDynamicSurfaceMesh(
        const std::vector<XpbdClothVertex>& vertices,
        const std::vector<unsigned int>& indices)
    {
        const VertexLayout layout({
            {0, 3, GL_FLOAT, GL_FALSE},
            {1, 3, GL_FLOAT, GL_FALSE},
            {2, 3, GL_FLOAT, GL_FALSE},
        });
        return std::make_unique<MeshBuffer>(
            vertices.data(),
            static_cast<GLsizeiptr>(vertices.size() * sizeof(XpbdClothVertex)),
            static_cast<GLsizei>(vertices.size()),
            indices.data(),
            static_cast<GLsizei>(indices.size()),
            layout,
            GL_DYNAMIC_DRAW);
    }

    SoftBodyParams DefaultClothParams()
    {
        SoftBodyParams params{};
        params.total_mass = 1.0f;
        params.edge_compliance = 1e-6f;
        params.bending_compliance = 1e-3f;
        params.volume_compliance = 0.0f;
        params.pressure = 0.0f;
        params.damping = 0.002f;
        params.friction = 0.8f;
        params.restitution = 0.0f;
        params.contact_margin = 0.02f;
        params.contact_compliance = 0.0f;
        params.solver_iterations = 10;
        params.enable_bending = 1;
        params.enable_volume = 0;
        params.constraint_damping = 0.0f;
        params.shape_damping = 0.0f;
        params.volume_rest_scale = 1.0f;
        return params;
    }
}

XpbdClothScene::~XpbdClothScene()
{
    if (m_world != nullptr)
        m_api.softWorldDestroy(m_world);
}

bool XpbdClothScene::Setup()
{
    SetSceneName("XPBD Cloth");
    SetClearColor({0.025f, 0.035f, 0.055f, 1.0f});
    SetSkyboxVisible(false);
    SetAmbientLight({0.12f, 0.13f, 0.16f}, 1.0f);

    PointLight light;
    light.position = {3.5f, 8.0f, 5.0f};
    light.intensity = 35.0f;
    light.color = {1.0f, 0.92f, 0.82f};
    light.radius = 18.0f;
    light.name = "Cloth showcase key light";
    GetLights().AddPointLight(light);

    if (!m_api.Load())
        return false;
    if (!m_api.softBodyCreateClothHorizontal ||
        !m_api.softWorldSetSettings || !m_api.softBodySetParams ||
        !m_api.softBodySetNodePinned || !m_api.softBodyGetEdgeConstraintCount ||
        !m_api.softBodyGetBendingConstraintCount)
    {
        spdlog::error("[XPBD Cloth] Adapter DLL is missing required extended API");
        return false;
    }

    m_shader = std::make_unique<ShaderProgram>(
        "assets/shaders/basic.vert", "assets/shaders/basic.frag");
    m_clothShader = std::make_unique<ShaderProgram>(
        "assets/shaders/xpbd_ball.vert", "assets/shaders/xpbd_cloth.frag");
    if (!m_shader->IsValid() || !m_clothShader->IsValid())
    {
        spdlog::error("[XPBD Cloth] Required scene shader failed to load");
        return false;
    }

    Camera camera(CameraMode::FreeFly);
    camera.SetPosition({0.0f, 9.0f, 10.0f});
    camera.SetTarget({0.0f, 2.0f, 0.0f});
    SetCamera(camera);

    PrimitiveMeshData ground = GenerateQuad({
        .colorMode = ColorMode::Solid,
        .baseColor = {0.22f, 0.28f, 0.34f},
        .doubleSided = true,
    });
    m_groundMesh = std::make_unique<MeshBuffer>(ground.CreateMeshBuffer());

    PrimitiveMeshData sphere = GenerateSphere(
        kSphereRadius, 24, {.colorMode = ColorMode::Solid,
                            .baseColor = {0.92f, 0.52f, 0.16f}});
    m_sphereMesh = std::make_unique<MeshBuffer>(sphere.CreateMeshBuffer());
    m_clothParams = DefaultClothParams();

    if (!ResetSimulation())
        return false;

    RenderItem groundItem;
    groundItem.mesh = m_groundMesh.get();
    groundItem.shader = m_shader.get();
    groundItem.transform.SetScale({12.0f, 12.0f, 12.0f});
    groundItem.transform.SetRotationEulerDegrees({-90.0f, 0.0f, 0.0f});
    AddObject(groundItem);

    RenderItem clothItem;
    clothItem.mesh = m_clothMesh.get();
    clothItem.shader = m_clothShader.get();
    clothItem.flags.castShadow = false;
    clothItem.flags.doubleSided = true;
    clothItem.drawMode = DrawMode::Fill;
    m_clothItemIndex = AddObject(clothItem);

    RenderItem sphereItem;
    sphereItem.mesh = m_sphereMesh.get();
    sphereItem.shader = m_shader.get();
    sphereItem.flags.castShadow = false;
    sphereItem.flags.visible = m_showSphere;
    m_sphereItemIndex = AddObject(sphereItem);
    m_renderItemsCreated = true;
    UpdateRenderItems();
    return true;
}

void XpbdClothScene::OnActivated()
{
    if (!ResetSimulation())
        spdlog::error("[XPBD Cloth] Could not reset simulation on scene activation");
}

bool XpbdClothScene::ResetSimulation()
{
    if (m_world != nullptr)
        m_api.softWorldDestroy(m_world);
    m_world = nullptr;
    m_cloth = nullptr;
    m_sphere = nullptr;

    m_world = m_api.softWorldCreate({0.0f, -9.81f, 0.0f});
    if (m_world == nullptr)
    {
        spdlog::error("[XPBD Cloth] softWorldCreate returned null");
        return false;
    }
    if (m_api.softWorldSetSettings(m_world, &m_worldSettings) == 0)
    {
        spdlog::error("[XPBD Cloth] Could not apply world settings");
        m_api.softWorldDestroy(m_world);
        m_world = nullptr;
        return false;
    }

    m_cloth = m_api.softBodyCreateClothHorizontal(
        m_world, {kClothOriginX, kClothOriginY, kClothOriginZ},
        kClothWidth, kClothHeight,
        static_cast<size_t>(m_resolution), static_cast<size_t>(m_resolution),
        m_clothParams.total_mass);
    if (m_cloth == nullptr ||
        m_api.softBodySetParams(m_cloth, &m_clothParams) == 0 ||
        !ApplyPinningPreset())
    {
        spdlog::error("[XPBD Cloth] Cloth creation or configuration failed");
        m_api.softWorldDestroy(m_world);
        m_world = nullptr;
        m_cloth = nullptr;
        return false;
    }

    if (m_showSphere)
    {
        m_sphere = m_api.softRigidBodyCreateSphere(
            m_world, kSphereCenter, kSphereRadius, 0.0f);
        if (m_sphere == nullptr)
        {
            spdlog::error("[XPBD Cloth] Could not create sphere obstacle");
            m_api.softWorldDestroy(m_world);
            m_world = nullptr;
            m_cloth = nullptr;
            return false;
        }
    }

    m_accumulator = 0.0f;
    m_stepRequested = false;
    m_physicsStats = {};
    if (!RebuildClothMesh())
    {
        spdlog::error("[XPBD Cloth] Could not read the generated cloth mesh");
        m_api.softWorldDestroy(m_world);
        m_world = nullptr;
        m_cloth = nullptr;
        m_sphere = nullptr;
        return false;
    }
    UpdateRenderItems();
    return true;
}

bool XpbdClothScene::ApplyPinningPreset()
{
    if (m_cloth == nullptr)
        return false;

    const size_t columns = static_cast<size_t>(m_resolution) + 1;
    const size_t nodeCount = m_api.softBodyGetNodeCount(m_cloth);
    for (size_t node = 0; node < nodeCount; ++node)
    {
        if (m_api.softBodySetNodePinned(m_cloth, node, 0) == 0)
            return false;
    }

    const size_t topLeft = static_cast<size_t>(m_resolution) * columns;
    const size_t topRight = topLeft + static_cast<size_t>(m_resolution);
    const size_t bottomRight = static_cast<size_t>(m_resolution);
    switch (m_pinningPreset)
    {
    case 0: // Top corners
        return m_api.softBodySetNodePinned(m_cloth, topLeft, 1) != 0 &&
               m_api.softBodySetNodePinned(m_cloth, topRight, 1) != 0;
    case 1: // Top edge
        for (size_t x = 0; x < columns; ++x)
            if (m_api.softBodySetNodePinned(m_cloth, topLeft + x, 1) == 0)
                return false;
        return true;
    case 2: // Four corners
        return m_api.softBodySetNodePinned(m_cloth, 0, 1) != 0 &&
               m_api.softBodySetNodePinned(m_cloth, bottomRight, 1) != 0 &&
               m_api.softBodySetNodePinned(m_cloth, topLeft, 1) != 0 &&
               m_api.softBodySetNodePinned(m_cloth, topRight, 1) != 0;
    case 3: // Free drop
        return true;
    default:
        return false;
    }
}

bool XpbdClothScene::SetSphereObstacleEnabled(bool enabled)
{
    if (enabled == m_showSphere)
        return true;

    if (enabled)
    {
        if (m_world == nullptr)
            return false;
        m_sphere = m_api.softRigidBodyCreateSphere(
            m_world, kSphereCenter, kSphereRadius, 0.0f);
        if (m_sphere == nullptr)
        {
            spdlog::error("[XPBD Cloth] Could not create sphere obstacle");
            return false;
        }
        m_showSphere = true;
    }
    else
    {
        if (m_sphere != nullptr)
            m_api.softRigidBodyDestroy(m_sphere);
        m_sphere = nullptr;
        m_showSphere = false;
    }
    UpdateRenderItems();
    return true;
}

bool XpbdClothScene::ApplyRuntimeSettings()
{
    if (m_world == nullptr || m_cloth == nullptr)
        return false;
    if (m_api.softWorldSetSettings(m_world, &m_worldSettings) == 0 ||
        m_api.softBodySetParams(m_cloth, &m_clothParams) == 0)
        return false;
    return true;
}

bool XpbdClothScene::RebuildClothMesh()
{
    if (m_cloth == nullptr)
        return false;
    const size_t nodeCount = m_api.softBodyGetNodeCount(m_cloth);
    const size_t indexCount = m_api.softBodyGetFaceCount(m_cloth) * 3;
    m_positions.resize(nodeCount);
    m_indices.resize(indexCount);
    m_normals.resize(nodeCount);
    m_vertices.resize(nodeCount);

    if (m_api.softBodyCopyIndices(m_cloth, m_indices.data(), m_indices.size()) != indexCount)
        return false;

    if (!UpdateClothMesh(false))
        return false;
    auto replacement = CreateDynamicSurfaceMesh(m_vertices, m_indices);
    if (m_clothMesh == nullptr)
        m_clothMesh = std::move(replacement);
    else
        *m_clothMesh = std::move(*replacement);
    return true;
}

bool XpbdClothScene::UpdateClothMesh(bool updateGpu)
{
    if (m_cloth == nullptr ||
        m_api.softBodyCopyNodePositions(m_cloth, m_positions.data(), m_positions.size()) !=
            m_positions.size())
        return false;

    std::fill(m_normals.begin(), m_normals.end(), glm::vec3(0.0f));
    for (size_t i = 0; i + 2 < m_indices.size(); i += 3)
    {
        const size_t ia = m_indices[i];
        const size_t ib = m_indices[i + 1];
        const size_t ic = m_indices[i + 2];
        const glm::vec3 a = ToGlm(m_positions[ia]);
        const glm::vec3 normal = glm::cross(
            ToGlm(m_positions[ib]) - a, ToGlm(m_positions[ic]) - a);
        m_normals[ia] += normal;
        m_normals[ib] += normal;
        m_normals[ic] += normal;
    }

    for (size_t i = 0; i < m_positions.size(); ++i)
    {
        const float lengthSquared = glm::dot(m_normals[i], m_normals[i]);
        m_normals[i] = lengthSquared > 1e-16f
                           ? m_normals[i] / std::sqrt(lengthSquared)
                           : glm::vec3(0.0f, 0.0f, 1.0f);
        m_vertices[i] = {
            ToGlm(m_positions[i]), m_normals[i], {0.18f, 0.68f, 0.82f}};
    }

    if (updateGpu && m_clothMesh != nullptr)
        m_clothMesh->UpdateVertexData(
            m_vertices.data(),
            static_cast<GLsizeiptr>(m_vertices.size() * sizeof(XpbdClothVertex)));
    return true;
}

void XpbdClothScene::UpdateRenderItems()
{
    if (!m_renderItemsCreated)
        return;
    auto& clothItem = GetObject(m_clothItemIndex);
    clothItem.mesh = m_clothMesh.get();
    clothItem.drawMode = m_wireframe ? DrawMode::Wireframe : DrawMode::Fill;
    auto& sphereItem = GetObject(m_sphereItemIndex);
    sphereItem.flags.visible = m_showSphere && m_sphere != nullptr;
    if (m_sphere != nullptr)
    {
        SoftVec3 position{};
        if (m_api.softRigidBodyGetPosition(m_sphere, &position) != 0)
            sphereItem.transform.SetTranslation(ToGlm(position));
        else
            spdlog::error("[XPBD Cloth] Could not read sphere obstacle position");
    }
}

void XpbdClothScene::OnImGuiRender()
{
    ImGui::Begin("XPBD Cloth", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::Text("Frame: %.1f FPS", ImGui::GetIO().Framerate);
    ImGui::Text("XPBD step: %.3f ms", m_physicsStats.total_ms);
    ImGui::Text("  Prediction: %.3f ms", m_physicsStats.prediction_ms);
    ImGui::Text("  Constraints: %.3f ms", m_physicsStats.constraints_ms);
    ImGui::Text("  Contacts: %.3f ms", m_physicsStats.collision_ms);
    ImGui::Text("  Velocity/update: %.3f ms", m_physicsStats.update_ms);
    ImGui::Text("Nodes: %zu  Triangles: %zu", m_positions.size(), m_indices.size() / 3);
    ImGui::Text("Distance constraints: %zu (structural/shear), %zu bending",
                m_cloth != nullptr ? m_api.softBodyGetEdgeConstraintCount(m_cloth) : 0,
                m_cloth != nullptr ? m_api.softBodyGetBendingConstraintCount(m_cloth) : 0);

    bool resetRequested = false;
    int resolutionIndex = 2;
    for (size_t i = 0; i < kResolutions.size(); ++i)
        if (kResolutions[i] == m_resolution)
            resolutionIndex = static_cast<int>(i);
    if (ImGui::Combo("Mesh resolution", &resolutionIndex,
                     "16\0" "24\0" "32\0" "48\0" "64\0" "96\0" "128\0"))
    {
        m_resolution = kResolutions[static_cast<size_t>(resolutionIndex)];
        resetRequested = true;
    }

    const char* pinningPresets[] = {
        "Top Corners", "Top Edge", "Four Corners", "None (Free Drop)"};
    if (ImGui::Combo("Pinning preset", &m_pinningPreset, pinningPresets, 4))
        resetRequested = true;

    bool paramsChanged = false;
    paramsChanged |= ImGui::SliderInt(
        "Solver iterations", &m_clothParams.solver_iterations, 1, 30);
    paramsChanged |= ImGui::SliderFloat(
        "Stretch compliance", &m_clothParams.edge_compliance,
        1e-8f, 1e-2f, "%.2e", ImGuiSliderFlags_Logarithmic);
    paramsChanged |= ImGui::SliderFloat(
        "Bending compliance", &m_clothParams.bending_compliance,
        1e-7f, 1e-1f, "%.2e", ImGuiSliderFlags_Logarithmic);
    bool enableBending = m_clothParams.enable_bending != 0;
    if (ImGui::Checkbox("Enable bending constraints", &enableBending))
    {
        m_clothParams.enable_bending = enableBending ? 1 : 0;
        paramsChanged = true;
    }
    ImGui::Checkbox("Wireframe", &m_wireframe);

    bool settingsChanged = ImGui::SliderInt("Substeps", &m_worldSettings.substeps, 1, 10);
    const char* parallelModes[] = {"Serial", "IntraBody", "InterBody"};
    settingsChanged |= ImGui::Combo(
        "Parallel mode", &m_worldSettings.parallel_mode, parallelModes, 3);

    bool showSphere = m_showSphere;
    if (ImGui::Checkbox("Show sphere obstacle", &showSphere))
    {
        if (!SetSphereObstacleEnabled(showSphere))
            spdlog::error("[XPBD Cloth] Could not change sphere obstacle state");
    }

    if (ImGui::Button(m_paused ? "Resume" : "Pause"))
        m_paused = !m_paused;
    ImGui::SameLine();
    if (ImGui::Button("Single Step"))
        m_stepRequested = true;
    ImGui::SameLine();
    if (ImGui::Button("Reset"))
        resetRequested = true;

    if (resetRequested)
    {
        if (!ResetSimulation())
            spdlog::error("[XPBD Cloth] Reset failed");
    }
    else if ((paramsChanged || settingsChanged) && !ApplyRuntimeSettings())
    {
        spdlog::error("[XPBD Cloth] Failed to apply solver settings");
    }

    UpdateRenderItems();
    ImGui::End();
}

void XpbdClothScene::OnUpdate(float deltaTime, IInputProvider& input)
{
    UpdateStandardCameraAndPlayer(deltaTime, input, m_playerPosition, m_moveDirection);
    if (m_world == nullptr)
        return;

    bool stepped = false;
    if (m_stepRequested)
    {
        m_stepRequested = false;
        if (m_api.softWorldStep(m_world, m_frameTimestep) == 0)
            spdlog::error("[XPBD Cloth] Single-step simulation failed");
        else
            stepped = true;
    }
    else if (!m_paused)
    {
        m_accumulator = std::min(m_accumulator + deltaTime, 0.25f);
        int steps = 0;
        while (m_accumulator >= m_frameTimestep && steps < m_maxFrameSteps)
        {
            if (m_api.softWorldStep(m_world, m_frameTimestep) == 0)
            {
                spdlog::error("[XPBD Cloth] Simulation step failed");
                break;
            }
            m_accumulator -= m_frameTimestep;
            ++steps;
            stepped = true;
        }
        if (m_accumulator >= m_frameTimestep)
            m_accumulator = std::fmod(m_accumulator, m_frameTimestep);
    }

    if (stepped)
    {
        if (m_api.softWorldGetStats(m_world, &m_physicsStats) == 0)
            spdlog::error("[XPBD Cloth] Could not read simulation statistics");
    }
    if (!UpdateClothMesh())
        spdlog::error("[XPBD Cloth] Could not update cloth vertex positions");
    UpdateRenderItems();
}
