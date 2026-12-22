#pragma once
#include "scene/Scene.h"
#include "core/MeshBuffer.h"
#include "core/Primitives.h"
#include "core/ShaderProgram.h"
#include "SoftBodyMetrics.h"
#include "XpbdSceneConfig.h"
#include "XpbdSoftBodyApi.h"

#include <glm/vec3.hpp>
#include <memory>
#include <string>
#include <vector>

struct XpbdSurfaceVertex
{
    glm::vec3 position{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
    glm::vec3 color{1.0f};
};

class XpbdSoftBodyScene : public Scene
{
public:
    ~XpbdSoftBodyScene() override;

    bool Setup();
    void OnActivated() override;
    void OnImGuiRender() override;
    void OnUpdate(float deltaTime, IInputProvider& input) override;

private:
    void UpdateBodyMesh(SoftBody* body,
                        std::vector<VertexPC>& vertices,
                        MeshBuffer& mesh);
    bool RebuildBallMesh();
    void UpdateBallMesh();
    void ResetSimulation();
    void ResetBall();
    bool ApplyParameters();
    SoftBody* CreateBall();
    SoftBody* CreateBox();
    void DrawBoxPanel();
    void StartRecording();
    void RecordMetrics();
    void SaveMetrics();

    XpbdSoftBodyApi m_api;
    std::unique_ptr<ShaderProgram> m_shader;
    std::unique_ptr<ShaderProgram> m_ballShader;
    std::unique_ptr<MeshBuffer> m_groundMesh;
    std::unique_ptr<MeshBuffer> m_cubeMesh;
    std::unique_ptr<MeshBuffer> m_ballMesh;
    std::vector<VertexPC> m_cubeVertices;
    // The ball is drawn unindexed (3 vertices per triangle) so the same buffer
    // can carry flat (per-face) or smooth (per-node) normals.
    std::vector<XpbdSurfaceVertex> m_ballVertices;
    std::vector<unsigned int> m_ballIndices;      // simulation triangles
    std::vector<glm::vec3> m_ballNodeNormals;
    std::vector<SoftVec3> m_cubePositions;
    std::vector<SoftVec3> m_ballPositions;
    SoftWorld* m_world = nullptr;
    SoftBody* m_cube = nullptr;
    SoftBody* m_ball = nullptr;

    XpbdBallParams m_ballParams = BulletPreset();
    XpbdBoxParams m_boxParams = BoxPreset();
    // Mesh settings of the ball that currently exists (UI edits need a reset).
    int m_activeMeshType = 0;
    int m_activeMeshResolution = 0;

    float m_accumulator = 0.0f;
    float m_simTime = 0.0f;
    int m_droppedFrames = 0;
    glm::vec3 m_playerPosition{0.0f, 3.0f, 10.0f};
    glm::vec3 m_moveDirection{0.0f};
    SoftWorldStats m_physicsStats{};

    // Debug metrics logger.
    bool m_recordMetrics = false;
    float m_recordSeconds = 5.0f;
    SoftBodyMetricsRecorder m_recorder;
    bool m_recordBox = true;
    SoftBodyMetricsRecorder m_boxRecorder;
    std::vector<SoftVec3> m_boxScratch;
    std::string m_metricsPath = "xpbd_metrics.csv";
    std::string m_boxMetricsPath = "xpbd_box_metrics.csv";
    std::string m_metricsStatus;
};
