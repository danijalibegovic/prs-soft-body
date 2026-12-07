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
//   --mesh ico:<freq>|bullet:<res> --ball-cdamp B --ball-shape-damp K
// Box (xpbd): --box-preset default|legacy --box-edge C --box-volume 0|1
//   --box-volume-compliance C --box-pressure-factor S --box-kpr P --box-cdamp B
//   --box-shape-damp K --box-damping D --box-iters N --box-friction F
//   --box-restitution E --box-mass M
// Diagnostics: --no-ball 1 / --no-box 1, --box-out <csv> (box metrics).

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

    struct BodyTrace
    {
        SoftBody* body = nullptr;
        std::vector<SoftVec3> positions;
        SoftBodyMetricsRecorder recorder;

        void Begin(const StepFns& f, SoftBody* b, float mass)
        {
            body = b;
            if (body == nullptr)
                return;
            positions.resize(f.nodes(body));
            std::vector<unsigned int> indices(f.faces(body) * 3);
            f.copy(body, positions.data(), positions.size());
            f.indices(body, indices.data(), indices.size());
            recorder.Begin(positions, indices, mass);
        }

        void Record(const StepFns& f, float time, float dt, float box_top)
        {
            if (body == nullptr)
                return;
            f.copy(body, positions.data(), positions.size());
            recorder.Record(time, dt, positions, box_top);
        }
    };

    struct RunResult
    {
        SoftBodyMetricsSummary ball;
        SoftBodyLandingSummary box;
    };

    // Runs `frames` frames, calling `frame_step` once per 1/60 s frame. Either
    // body may be null (box-only or ball-only runs).
    template <typename FrameStep>
    RunResult Run(const StepFns& f, SoftWorld* world, SoftBody* ball,
                  SoftBody* box, float ball_mass, float box_mass, int frames,
                  FrameStep frame_step, const std::string& out,
                  const std::string& box_out, double& ms_per_frame)
    {
        std::vector<SoftVec3> box_scratch;
        BodyTrace ball_trace, box_trace;
        ball_trace.Begin(f, ball, ball_mass);
        box_trace.Begin(f, box, box_mass);
        ball_trace.Record(f, 0.0f, 0.0f, BoxTop(f, box, box_scratch));
        box_trace.Record(f, 0.0f, 0.0f, 0.0f);

        constexpr float frame_dt = 1.0f / 60.0f;
        double total_ms = 0.0;
        for (int frame = 1; frame <= frames; ++frame)
        {
            const auto start = std::chrono::steady_clock::now();
            frame_step(world);
            total_ms += std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            ball_trace.Record(f, frame * frame_dt, frame_dt, BoxTop(f, box, box_scratch));
            box_trace.Record(f, frame * frame_dt, frame_dt, 0.0f);
        }
        ms_per_frame = total_ms / frames;
        if (ball != nullptr && !out.empty() && !ball_trace.recorder.WriteCsv(out))
            std::fprintf(stderr, "Could not write %s\n", out.c_str());
        if (box != nullptr && !box_out.empty() && !box_trace.recorder.WriteCsv(box_out))
            std::fprintf(stderr, "Could not write %s\n", box_out.c_str());
        RunResult result;
        if (ball != nullptr)
            result.ball = ball_trace.recorder.Summarize();
        if (box != nullptr)
            result.box = AnalyzeLanding(box_trace.recorder.Rows(),
                                        box_trace.recorder.RestHeight());
        return result;
    }

    void PrintBox(const char* name, const SoftBodyLandingSummary& s)
    {
        std::printf("%s box: landing=%.3f s  max_compression=%.1f%%  oscillations=%d "
                    "(swings=%d)  settling=%.3f s after landing\n",
                    name, s.landing_time, 100.0f * s.max_compression, s.oscillations,
                    s.swings, s.settling_time);
        std::printf("  final_height=%.3f of rest  final_max_speed=%.4f m/s  min_bottom_y=%.4f\n",
                    s.final_height_ratio, s.final_max_speed, s.min_bottom_y);
        std::printf("  shape: peak_strain=%.1f%%  peaks=%d  settling=%.3f s  final=%.2f%%\n",
                    100.0f * s.peak_shape_error, s.shape_peaks, s.shape_settling_time,
                    100.0f * s.final_shape_error);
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
    const std::string box_out = Arg(argc, argv, "--box-out") ? Arg(argc, argv, "--box-out") : "";
    // --no-box / --no-ball: diagnostic runs of one body alone ("--no-ball 1").
    const bool no_box = Arg(argc, argv, "--no-box") != nullptr;
    const bool no_ball = Arg(argc, argv, "--no-ball") != nullptr;
    double ms = 0.0;

    if (mode == "bullet")
    {
        // == BulletSoftBodyScene::ResetSimulation ==
        SoftWorld* world = softWorldCreate({0.0f, -9.81f, 0.0f});
        SoftBody* cube = no_box
            ? nullptr
            : softBodyCreateCube(world, {0.0f, 4.0f, 0.0f}, {1.25f, 1.25f, 1.25f}, 4.0f);
        SoftBody* ball = no_ball
            ? nullptr
            : softBodyCreateSphere(world, {0.0f, 7.5f, 0.0f}, 1.75f, 256, 0.6f);
        const StepFns f{softWorldStep, softBodyCopyNodePositions, softBodyGetNodeCount,
                        softBodyGetFaceCount, softBodyCopyIndices};
        const auto result = Run(f, world, ball, cube, 0.6f, 4.0f, frames,
                                [](SoftWorld* w) { softWorldStep(w, 1.0f / 60.0f); },
                                out, box_out, ms);
        if (ball != nullptr)
            Print("bullet", result.ball, softBodyGetNodeCount(ball), ms);
        if (cube != nullptr)
            PrintBox("bullet", result.box);
        softWorldDestroy(world);
        return 0;
    }

    XpbdSoftBodyApi api;
    if (mode == "legacy" || (mode == "xpbd" && Arg(argc, argv, "--dll") != nullptr))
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
        const auto result = Run(f, world, ball, cube, 0.6f, 4.0f, frames,
                                [step](SoftWorld* w) {
                                    step(w, 1.0f / 120.0f);
                                    step(w, 1.0f / 120.0f);
                                },
                                out, box_out, ms);
        Print("xpbd-legacy", result.ball, api.softBodyGetNodeCount(ball), ms);
        PrintBox("xpbd-legacy", result.box);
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

    Override(argc, argv, "--ball-cdamp", p.constraint_damping);
    Override(argc, argv, "--ball-shape-damp", p.shape_damping);

    XpbdBoxParams b = BoxPreset();
    if (const char* preset = Arg(argc, argv, "--box-preset"))
        if (std::strcmp(preset, "legacy") == 0)
            b = LegacyBoxPreset();
    Override(argc, argv, "--box-edge", b.edge_compliance);
    Override(argc, argv, "--box-volume", b.enable_volume);
    Override(argc, argv, "--box-volume-compliance", b.volume_compliance);
    Override(argc, argv, "--box-pressure-factor", b.volume_rest_scale);
    Override(argc, argv, "--box-kpr", b.pressure);
    Override(argc, argv, "--box-cdamp", b.constraint_damping);
    Override(argc, argv, "--box-shape-damp", b.shape_damping);
    Override(argc, argv, "--box-damping", b.damping);
    Override(argc, argv, "--box-iters", b.solver_iterations);
    Override(argc, argv, "--box-friction", b.friction);
    Override(argc, argv, "--box-restitution", b.restitution);
    Override(argc, argv, "--box-mass", b.total_mass);

    SoftWorld* world = api.softWorldCreate({0.0f, xpbd_scene::kGravityY, 0.0f});
    const SoftWorldSettings settings = ToWorldSettings(p);
    api.softWorldSetSettings(world, &settings);
    const SoftBodyParams box_params = ToBoxBodyParams(b);
    SoftBody* cube = no_box ? nullptr : api.softBodyCreateCubeEx(
        world,
        {xpbd_scene::kBoxCenter[0], xpbd_scene::kBoxCenter[1], xpbd_scene::kBoxCenter[2]},
        {xpbd_scene::kBoxHalfExtent, xpbd_scene::kBoxHalfExtent, xpbd_scene::kBoxHalfExtent},
        &box_params);
    const SoftSphereDesc desc = ToBallDesc(p);
    SoftBody* ball = no_ball ? nullptr : api.softBodyCreateSphereEx(world, &desc);
    if ((cube == nullptr && !no_box) || (ball == nullptr && !no_ball))
    {
        std::fprintf(stderr, "body creation failed\n");
        return 1;
    }
    if (ball != nullptr)
        std::printf("xpbd config: substeps=%d iters=%d edge=%.3e bend=%.3e pressure=%.1f "
                    "bending=%d volume=%d margin=%.3f links=%zu bending_links=%zu\n",
                    p.substeps, p.solver_iterations, p.edge_compliance, p.bending_compliance,
                    p.pressure, p.enable_bending, p.enable_volume, p.contact_margin,
                    api.softBodyGetEdgeConstraintCount(ball),
                    api.softBodyGetBendingConstraintCount(ball));
    const auto step = api.softWorldStep;
    const float frame_dt = p.frame_timestep;
    if (cube != nullptr)
        std::printf("box config: edge=%.3e volume=%d vol_compliance=%.3e pressure_factor=%.3f "
                    "kPR=%.1f cdamp=%.3g shape_damp=%.3g damping=%.2e iters=%d\n",
                    b.edge_compliance, b.enable_volume, b.volume_compliance,
                    b.volume_rest_scale, b.pressure, b.constraint_damping, b.shape_damping,
                    b.damping, b.solver_iterations);
    const auto result = Run(f, world, ball, cube, p.total_mass, b.total_mass, frames,
                            [step, frame_dt](SoftWorld* w) { step(w, frame_dt); },
                            out, box_out, ms);
    if (ball != nullptr)
        Print("xpbd", result.ball, api.softBodyGetNodeCount(ball), ms);
    if (cube != nullptr)
        PrintBox("xpbd", result.box);
    api.softWorldDestroy(world);
    return 0;
}
