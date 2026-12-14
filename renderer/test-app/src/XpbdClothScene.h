#pragma once

#include "scene/Scene.h"
#include "core/MeshBuffer.h"
#include "core/Primitives.h"
#include "core/ShaderProgram.h"
#include "XpbdSoftBodyApi.h"

#include <glm/vec3.hpp>
#include <memory>
#include <vector>

struct XpbdClothVertex
{
    glm::vec3 position{0.0f};
    glm::vec3 normal{0.0f, 0.0f, 1.0f};
    glm::vec3 color{0.18f, 0.68f, 0.82f};
};

class XpbdClothScene : public Scene
{
public:
    ~XpbdClothScene() override;

    bool Setup();
    void OnActivated() override;
    void OnImGuiRender() override;
    void OnUpdate(float deltaTime, IInputProvider& input) override;

private:
    bool ResetSimulation();
    bool SetSphereObstacleEnabled(bool enabled);
    bool ApplyPinningPreset();
    bool ApplyRuntimeSettings();
    bool RebuildClothMesh();
    bool UpdateClothMesh(bool updateGpu = true);
    void UpdateRenderItems();

    XpbdSoftBodyApi m_api;
    std::unique_ptr<ShaderProgram> m_shader;
    std::unique_ptr<ShaderProgram> m_clothShader;
    std::unique_ptr<MeshBuffer> m_groundMesh;
    std::unique_ptr<MeshBuffer> m_clothMesh;
    std::unique_ptr<MeshBuffer> m_sphereMesh;

    std::vector<SoftVec3> m_positions;
    std::vector<unsigned int> m_indices;
    std::vector<glm::vec3> m_normals;
    std::vector<XpbdClothVertex> m_vertices;

    SoftWorld* m_world = nullptr;
    SoftBody* m_cloth = nullptr;
    SoftRigidBody* m_sphere = nullptr;

    SoftBodyParams m_clothParams{};
    SoftWorldSettings m_worldSettings{2, 0.8f, SOFT_PARALLEL_SERIAL};
    SoftWorldStats m_physicsStats{};
    std::size_t m_clothItemIndex = 0;
    std::size_t m_sphereItemIndex = 0;
    bool m_renderItemsCreated = false;

    int m_resolution = 32;
    int m_pinningPreset = 3;
    float m_accumulator = 0.0f;
    float m_frameTimestep = 1.0f / 60.0f;
    int m_maxFrameSteps = 4;
    bool m_paused = false;
    bool m_stepRequested = false;
    bool m_showSphere = true;
    bool m_wireframe = false;
    glm::vec3 m_playerPosition{0.0f, 3.0f, 10.0f};
    glm::vec3 m_moveDirection{0.0f};
};
