// Headless comparison of the "Bullet Soft Cube" and "XPBD Soft Body" scenes.
//
//   SoftBodyCompare bullet  [--seconds 5] [--out bullet.csv]
//   SoftBodyCompare xpbd    [--seconds 5] [--out xpbd.csv] [overrides...]
//   SoftBodyCompare legacy  --dll <old adapter.dll> [--out legacy.csv]
//
// The Bullet setup mirrors BulletSoftBodyScene::ResetSimulation (keep in sync);
// the XPBD setup comes from XpbdSceneConfig.h, shared with the scene.
// Overrides for xpbd: --substeps N --iters N --edge C --bend C --volume-compliance C
//   --pressure P --volume 0|1 --bending 0|1 --margin M --contact-compliance C
//   --friction F --ground-friction F --damping D --restitution E --mass M
//   --mesh ico:<freq>|bullet:<res>

#include "SoftBodyMetrics.h"
#include "XpbdSceneConfig.h"
#include "XpbdSoftBodyApi.h"

#include "physics/SoftBodyAdapter.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{
    struct StepFns
    {
        int (*step)(SoftWorld*, float);
        size_t (*copy)(const SoftBody*, SoftVec3*, size_t);
        size_t (*nodes)(const SoftBody*);
        size_t (*faces)(const SoftBody*);
        size_t (*indices)(const SoftBody*, unsigned int*, size_t);
    };

    float BoxTop(const StepFns& f, SoftBody* box, std::vector<SoftVec3>& scratch)
    {
        if (box == nullptr)
            return -1e9f;
        scratch.resize(f.nodes(box));
        f.copy(box, scratch.data(), scratch.size());
        float top = -1e9f;
        for (const auto& p : scratch)
            top = std::max(top, p.y);
        return top;
    }

    // Runs `frames` frames, calling `frame_step` once per 1/60 s frame.
    template <typename FrameStep>
    SoftBodyMetricsSummary Run(const StepFns& f, SoftWorld* world, SoftBody* ball,
                               SoftBody* box, float mass, int frames,
                               FrameStep frame_step, const std::string& out,
                               double& ms_per_frame)
    {
        std::vector<SoftVec3> positions(f.nodes(ball));
        std::vector<unsigned int> indices(f.faces(ball) * 3);
        f.copy(ball, positions.data(), positions.size());
        f.indices(ball, indices.data(), indices.size());
        std::vector<SoftVec3> box_positions;
        SoftBodyMetricsRecorder recorder;
        recorder.Begin(positions, indices, mass);
        recorder.Record(0.0f, 0.0f, positions, BoxTop(f, box, box_positions));

        constexpr float frame_dt = 1.0f / 60.0f;
        double total_ms = 0.0;
        for (int frame = 1; frame <= frames; ++frame)
        {
            const auto start = std::chrono::steady_clock::now();
            frame_step(world);
            total_ms += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            f.copy(ball, positions.data(), positions.size());
            recorder.Record(frame * frame_dt, frame_dt, positions,
                            BoxTop(f, box, box_positions));
        }
        ms_per_frame = total_ms / frames;
        if (!out.empty() && !recorder.WriteCsv(out))
            std::fprintf(stderr, "Could not write %s\n", out.c_str());
        return recorder.Summarize();
    }

    void Print(const char* name, const SoftBodyMetricsSummary& s, size_t nodes,
               double ms_per_frame)
    {
        std::printf("%s: nodes=%zu ms/frame=%.3f\n", name, nodes, ms_per_frame);
        std::printf("  first_contact=%.3f s  max_compression=%.3f  min_bottom_y=%.4f\n",
                    s.first_contact_time, s.max_compression, s.min_bottom_y);
        std::printf("  final: height=%.3f (%.3f of rest) width_x=%.3f width_z=%.3f "
                    "volume=%.3f com_y=%.3f\n",
                    s.final_height, s.final_height / s.rest_height, s.final_width_x,
                    s.final_width_z, s.final_volume_ratio, s.final_com_y);
        std::printf("  settling_time=%.3f s  final_max_speed=%.4f m/s\n",
                    s.settling_time, s.final_max_speed);
    }

    const char* Arg(int argc, char** argv, const char* name)
    {
        for (int i = 2; i + 1 < argc; ++i)
            if (std::strcmp(argv[i], name) == 0)
                return argv[i + 1];
        return nullptr;
    }

    void Override(int argc, char** argv, const char* name, float& value)
    {
        if (const char* v = Arg(argc, argv, name))
            value = static_cast<float>(std::atof(v));
    }

    void Override(int argc, char** argv, const char* name, int& value)
    {
        if (const char* v = Arg(argc, argv, name))
            value = std::atoi(v);
    }

    void Override(int argc, char** argv, const char* name, bool& value)
    {
        if (const char* v = Arg(argc, argv, name))
            value = std::atoi(v) != 0;
    }
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: %s bullet|xpbd|legacy [options]\n", argv[0]);
        return 2;
    }
    const std::string mode = argv[1];
    const float seconds = Arg(argc, argv, "--seconds")
        ? static_cast<float>(std::atof(Arg(argc, argv, "--seconds"))) : 5.0f;
    const int frames = static_cast<int>(seconds * 60.0f + 0.5f);
    const std::string out = Arg(argc, argv, "--out") ? Arg(argc, argv, "--out") : "";
    double ms = 0.0;

    if (mode == "bullet")
    {
        // == BulletSoftBodyScene::ResetSimulation ==
        SoftWorld* world = softWorldCreate({0.0f, -9.81f, 0.0f});
        // --no-box: diagnostic run of the ball alone.
        SoftBody* cube = Arg(argc, argv, "--no-box")
            ? nullptr
            : softBodyCreateCube(world, {0.0f, 4.0f, 0.0f}, {1.25f, 1.25f, 1.25f}, 4.0f);
        SoftBody* ball = softBodyCreateSphere(world, {0.0f, 7.5f, 0.0f}, 1.75f, 256, 0.6f);
        const StepFns f{softWorldStep, softBodyCopyNodePositions, softBodyGetNodeCount,
                        softBodyGetFaceCount, softBodyCopyIndices};
        const auto summary = Run(f, world, ball, cube, 0.6f, frames,
                                 [](SoftWorld* w) { softWorldStep(w, 1.0f / 60.0f); },
                                 out, ms);
        Print("bullet", summary, softBodyGetNodeCount(ball), ms);
        softWorldDestroy(world);
        return 0;
    }

    XpbdSoftBodyApi api;
    if (mode == "legacy")
    {
        const char* dll = Arg(argc, argv, "--dll");
        if (dll == nullptr)
            return 2;
        const std::string narrow = dll;
        if (!api.Load(std::wstring(narrow.begin(), narrow.end())))
            return 1;
    }
    else if (!api.Load() || !api.HasExtendedApi())
    {
        return 1;
    }
    const StepFns f{api.softWorldStep, api.softBodyCopyNodePositions, api.softBodyGetNodeCount,
                    api.softBodyGetFaceCount, api.softBodyCopyIndices};

    if (mode == "legacy")
    {
        // Old XPBD scene: icosphere f=7, old slider defaults, 1/120 s steps
        // (2 per 1/60 s frame), 12 iterations, no internal substeps.
        SoftWorld* world = api.softWorldCreate({0.0f, -9.81f, 0.0f});
        SoftBody* cube = api.softBodyCreateCube(world, {0.0f, 4.0f, 0.0f}, {1.25f, 1.25f, 1.25f}, 4.0f);
        SoftBody* ball = api.softBodyCreateSphere(world, {0.0f, 7.5f, 0.0f}, 1.75f, 7, 0.6f,
                                                  1e-7f, 2e-5f, 1e-8f, 12, 0.12f, 0.35f, 0.004f);
        if (cube == nullptr || ball == nullptr)
            return 1;
        const auto step = api.softWorldStep;
        const auto summary = Run(f, world, ball, cube, 0.6f, frames,
                                 [step](SoftWorld* w) {
                                     step(w, 1.0f / 120.0f);
                                     step(w, 1.0f / 120.0f);
                                 },
                                 out, ms);
        Print("xpbd-legacy", summary, api.softBodyGetNodeCount(ball), ms);
        api.softWorldDestroy(world);
        return 0;
    }

    XpbdBallParams p = BulletPreset();
    Override(argc, argv, "--substeps", p.substeps);
    Override(argc, argv, "--iters", p.solver_iterations);
    Override(argc, argv, "--edge", p.edge_compliance);
    Override(argc, argv, "--bend", p.bending_compliance);
    Override(argc, argv, "--volume-compliance", p.volume_compliance);
    Override(argc, argv, "--pressure", p.pressure);
    Override(argc, argv, "--volume", p.enable_volume);
    Override(argc, argv, "--bending", p.enable_bending);
    Override(argc, argv, "--margin", p.contact_margin);
    Override(argc, argv, "--contact-compliance", p.contact_compliance);
    Override(argc, argv, "--friction", p.friction);
    Override(argc, argv, "--ground-friction", p.ground_friction);
    Override(argc, argv, "--damping", p.damping);
    Override(argc, argv, "--restitution", p.restitution);
    Override(argc, argv, "--mass", p.total_mass);
    if (const char* mesh = Arg(argc, argv, "--mesh"))
    {
        const std::string m = mesh;
        const auto colon = m.find(':');
        p.mesh_type = m.rfind("ico", 0) == 0 ? SOFT_SPHERE_MESH_ICOSPHERE
                                              : SOFT_SPHERE_MESH_BULLET_ELLIPSOID;
        if (colon != std::string::npos)
            p.mesh_resolution = std::atoi(m.c_str() + colon + 1);
    }

    SoftWorld* world = api.softWorldCreate({0.0f, xpbd_scene::kGravityY, 0.0f});
    const SoftWorldSettings settings = ToWorldSettings(p);
    api.softWorldSetSettings(world, &settings);
    const SoftBodyParams box_params = ToBoxBodyParams(p);
    SoftBody* cube = api.softBodyCreateCubeEx(
        world,
        {xpbd_scene::kBoxCenter[0], xpbd_scene::kBoxCenter[1], xpbd_scene::kBoxCenter[2]},
        {xpbd_scene::kBoxHalfExtent, xpbd_scene::kBoxHalfExtent, xpbd_scene::kBoxHalfExtent},
        &box_params);
    const SoftSphereDesc desc = ToBallDesc(p);
    SoftBody* ball = api.softBodyCreateSphereEx(world, &desc);
    if (cube == nullptr || ball == nullptr)
    {
        std::fprintf(stderr, "body creation failed\n");
        return 1;
    }
    std::printf("xpbd config: substeps=%d iters=%d edge=%.3e bend=%.3e pressure=%.1f "
                "bending=%d volume=%d margin=%.3f links=%zu bending_links=%zu\n",
                p.substeps, p.solver_iterations, p.edge_compliance, p.bending_compliance,
                p.pressure, p.enable_bending, p.enable_volume, p.contact_margin,
                api.softBodyGetEdgeConstraintCount(ball),
                api.softBodyGetBendingConstraintCount(ball));
    const auto step = api.softWorldStep;
    const float frame_dt = p.frame_timestep;
    const auto summary = Run(f, world, ball, cube, p.total_mass, frames,
                             [step, frame_dt](SoftWorld* w) { step(w, frame_dt); }, out, ms);
    Print("xpbd", summary, api.softBodyGetNodeCount(ball), ms);
    api.softWorldDestroy(world);
    return 0;
}
