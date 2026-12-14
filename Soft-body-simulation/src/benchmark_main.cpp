
#include "physics/SoftBodyAdapter.h"
#include "benchmark_phase_timings.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr float dt = 1.0f / 60.0f;
constexpr int warmup_steps = 10;
constexpr int measured_steps = 100;
constexpr int large_warmup_steps = 3;
constexpr int large_measured_steps = 10;

struct Result {
    std::size_t nodes = 0;
    std::size_t faces = 0;
    std::size_t distance_constraints = 0;
    std::size_t surface_volume_constraints = 0;
    double total_ms = 0.0;
    double average_ms = 0.0;
    double steps_per_second = 0.0;
    soft_body::benchmark::PhaseTimings phase_timings{};
};

Result run_benchmark(
    const std::string& shape,
    std::size_t resolution,
    int parallel_mode = SOFT_PARALLEL_SERIAL
) {
    SoftWorld* world = softWorldCreate({0.0f, -9.81f, 0.0f});

    if (!world) {
        throw std::runtime_error("World creation failed");
    }
    const SoftWorldSettings settings{1, 1.0f, parallel_mode};
    if (!softWorldSetSettings(world, &settings)) {
        softWorldDestroy(world);
        throw std::runtime_error("World settings failed");
    }

    SoftBody* body = nullptr;

    if (shape == "cloth") {
        body = softBodyCreateCloth(
            world,
            {-2.0f, 5.0f, 0.0f},
            4.0f,
            4.0f,
            resolution,
            resolution,
            1.0f
        );
    } else if (shape == "sphere") {
        std::size_t frequency = 2;
        std::size_t threshold = 4;
        while (frequency < 16 && threshold <= resolution) {
            frequency *= 2;
            threshold *= 2;
        }
        body = softBodyCreateSphere(
            world,
            {0.0f, 5.0f, 0.0f},
            1.0f,
            frequency,
            1.0f,
            1e-7f,
            2e-5f,
            1e-8f,
            8,
            0.12f,
            0.35f,
            0.01f
        );
    } else {
        softWorldDestroy(world);
        throw std::runtime_error("Unknown shape");
    }

    if (!body) {
        softWorldDestroy(world);
        throw std::runtime_error("Body creation failed");
    }

    Result result;
    result.nodes = softBodyGetNodeCount(body);
    result.faces = softBodyGetFaceCount(body);
    result.distance_constraints =
        softBodyGetEdgeConstraintCount(body) + softBodyGetBendingConstraintCount(body);
    result.surface_volume_constraints = shape == "sphere" ? 1 : 0;

    for (int i = 0; i < warmup_steps; ++i) {
        if (!softWorldStep(world, dt)) {
            softWorldDestroy(world);
            throw std::runtime_error("Warmup step failed");
        }
    }

    const bool profile_phases = shape == "sphere" && resolution == 16;
    if (profile_phases)
        soft_body::benchmark::enable_phase_timings(world, true);

    const auto start = std::chrono::steady_clock::now();

    for (int i = 0; i < measured_steps; ++i) {
        if (!softWorldStep(world, dt)) {
            softWorldDestroy(world);
            throw std::runtime_error("Measured step failed");
        }
    }

    const auto end = std::chrono::steady_clock::now();

    if (profile_phases) {
        result.phase_timings = soft_body::benchmark::get_phase_timings(world);
        result.phase_timings.prediction_ms /= measured_steps;
        result.phase_timings.contacts_ms /= measured_steps;
        result.phase_timings.distance_constraints_ms /= measured_steps;
        result.phase_timings.surface_volume_constraints_ms /= measured_steps;
        result.phase_timings.velocity_update_ms /= measured_steps;
        soft_body::benchmark::enable_phase_timings(world, false);
    }

    result.total_ms =
        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    result.average_ms =
        result.total_ms / measured_steps;

    result.steps_per_second =
        1000.0 / result.average_ms;

    softWorldDestroy(world);
    return result;
}

Result run_large_benchmark(const std::string& case_name, int parallel_mode) {
    SoftWorld* world = softWorldCreate({0.0f, -9.81f, 0.0f});
    if (world == nullptr)
        throw std::runtime_error("World creation failed");

    const SoftWorldSettings settings{1, 1.0f, parallel_mode};
    if (!softWorldSetSettings(world, &settings)) {
        softWorldDestroy(world);
        throw std::runtime_error("World settings failed");
    }

    std::vector<SoftBody*> bodies;
    if (case_name == "cloth_256") {
        SoftBody* body = softBodyCreateCloth(
            world, {-2.0f, 5.0f, -2.0f}, 4.0f, 4.0f, 256, 256, 1.0f);
        if (body == nullptr) {
            softWorldDestroy(world);
            throw std::runtime_error("cloth_256 creation failed");
        }
        bodies.push_back(body);
    } else if (case_name == "multi_body_spheres") {
        bodies.reserve(100);
        constexpr std::size_t grid_width = 5;
        constexpr double spacing = 1.85;
        for (std::size_t i = 0; i < 100; ++i) {
            const std::size_t layer = i / (grid_width * grid_width);
            const std::size_t grid_index = i % (grid_width * grid_width);
            const std::size_t x = grid_index % grid_width;
            const std::size_t z = grid_index / grid_width;
            const SoftVec3 center{
                static_cast<float>((static_cast<double>(x) - 2.0) * spacing),
                static_cast<float>(1.05 + static_cast<double>(layer) * spacing),
                static_cast<float>((static_cast<double>(z) - 2.0) * spacing)
            };
            SoftBody* body = softBodyCreateSphere(
                world, center, 1.0f, 8, 1.0f,
                1e-7f, 2e-5f, 1e-8f, 8,
                0.12f, 0.35f, 0.01f);
            if (body == nullptr) {
                softWorldDestroy(world);
                throw std::runtime_error("multi_body_spheres creation failed");
            }
            bodies.push_back(body);
        }
    } else {
        softWorldDestroy(world);
        throw std::runtime_error("Unknown large benchmark case");
    }

    Result result;
    for (const SoftBody* body : bodies) {
        result.nodes += softBodyGetNodeCount(body);
        result.faces += softBodyGetFaceCount(body);
        result.distance_constraints +=
            softBodyGetEdgeConstraintCount(body) +
            softBodyGetBendingConstraintCount(body);
        if (case_name == "multi_body_spheres")
            ++result.surface_volume_constraints;
    }

    for (int i = 0; i < large_warmup_steps; ++i) {
        if (!softWorldStep(world, dt)) {
            softWorldDestroy(world);
            throw std::runtime_error("Large benchmark warmup step failed");
        }
    }

    soft_body::benchmark::enable_phase_timings(world, true);
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < large_measured_steps; ++i) {
        if (!softWorldStep(world, dt)) {
            softWorldDestroy(world);
            throw std::runtime_error("Large benchmark measured step failed");
        }
    }
    const auto end = std::chrono::steady_clock::now();
    result.phase_timings = soft_body::benchmark::get_phase_timings(world);
    result.phase_timings.prediction_ms /= large_measured_steps;
    result.phase_timings.contacts_ms /= large_measured_steps;
    result.phase_timings.distance_constraints_ms /= large_measured_steps;
    result.phase_timings.surface_volume_constraints_ms /= large_measured_steps;
    result.phase_timings.velocity_update_ms /= large_measured_steps;
    soft_body::benchmark::enable_phase_timings(world, false);

    result.total_ms =
        std::chrono::duration<double, std::milli>(end - start).count();
    result.average_ms = result.total_ms / large_measured_steps;
    result.steps_per_second = 1000.0 / result.average_ms;
    softWorldDestroy(world);
    return result;
}

void write_csv_row(std::ofstream& csv, const std::string& mode,
                   const std::string& case_name, std::size_t resolution,
                   const Result& result, int warmup, int measured,
                   double speedup) {
    csv << std::fixed << std::setprecision(6)
        << mode << ','
        << case_name << ','
        << resolution << ','
        << result.nodes << ','
        << result.faces << ','
        << result.distance_constraints << ','
        << result.surface_volume_constraints << ','
        << warmup << ','
        << measured << ','
        << result.total_ms << ','
        << result.average_ms << ','
        << result.steps_per_second << ','
        << speedup << ','
        << result.phase_timings.prediction_ms << ','
        << result.phase_timings.contacts_ms << ','
        << result.phase_timings.distance_constraints_ms << ','
        << result.phase_timings.surface_volume_constraints_ms << ','
        << result.phase_timings.velocity_update_ms << '\n';
}

} // namespace

int main() {
    try {
        std::ofstream csv("xpbd_benchmark.csv");

        if (!csv) {
            std::cerr << "Cannot create CSV file\n";
            return 1;
        }

        csv << "mode,case,resolution,nodes,faces,distance_constraints,"
               "surface_volume_constraints,warmup_steps,measured_steps,total_ms,"
               "average_ms,steps_per_second,speedup_vs_serial,prediction_ms,"
               "contacts_ms,distance_ms,surface_volume_ms,velocity_update_ms\n";

        std::cout << "XPBD CPU benchmark\n";
        std::cout << "------------------\n";

        for (const std::string shape : {"cloth", "sphere"}) {
            for (std::size_t resolution : {8, 16, 24}) {
                std::cout
                    << "Running " << shape
                    << " resolution=" << resolution
                    << " ... " << std::flush;

                const Result result =
                    run_benchmark(shape, resolution);

                write_csv_row(
                    csv, "Serial", shape, resolution, result,
                    warmup_steps, measured_steps, 1.0);

                std::cout
                    << std::fixed << std::setprecision(4)
                    << result.average_ms
                    << " ms/step\n";
                if (shape == "sphere" && resolution == 16) {
                    std::cout
                        << "  Phase averages (ms/step): prediction="
                        << std::setprecision(5) << result.phase_timings.prediction_ms
                        << ", contacts=" << result.phase_timings.contacts_ms
                        << ", distance=" << result.phase_timings.distance_constraints_ms
                        << ", surface-volume="
                        << result.phase_timings.surface_volume_constraints_ms
                        << ", velocity-update="
                        << result.phase_timings.velocity_update_ms << '\n';
                }
            }
        }

        struct Mode {
            int value;
            const char* name;
        };
        const std::array<Mode, 3> modes{{
            {SOFT_PARALLEL_SERIAL, "Serial"},
            {SOFT_PARALLEL_INTRA_BODY, "IntraBody"},
            {SOFT_PARALLEL_INTER_BODY, "InterBody"}
        }};
        for (const std::string case_name :
             {"cloth_256", "multi_body_spheres"}) {
            double serial_average_ms = 0.0;
            for (const Mode& mode : modes) {
                std::cout << "Running " << case_name << " mode=" << mode.name
                          << " ... " << std::flush;
                const Result result = run_large_benchmark(case_name, mode.value);
                if (mode.value == SOFT_PARALLEL_SERIAL)
                    serial_average_ms = result.average_ms;
                const double speedup =
                    serial_average_ms > 0.0
                        ? serial_average_ms / result.average_ms
                        : 0.0;
                const std::size_t resolution =
                    case_name == "cloth_256" ? 256 : 8;
                write_csv_row(
                    csv, mode.name, case_name, resolution, result,
                    large_warmup_steps, large_measured_steps, speedup);
                std::cout << std::fixed << std::setprecision(4)
                          << result.average_ms << " ms/step, speedup="
                          << std::setprecision(3) << speedup << "x\n"
                          << "  Phase averages (ms/step): prediction="
                          << std::setprecision(5) << result.phase_timings.prediction_ms
                          << ", contacts=" << result.phase_timings.contacts_ms
                          << ", distance="
                          << result.phase_timings.distance_constraints_ms
                          << ", surface-volume="
                          << result.phase_timings.surface_volume_constraints_ms
                          << ", velocity-update="
                          << result.phase_timings.velocity_update_ms << '\n';
            }
        }

        std::cout << "\nSaved: xpbd_benchmark.csv\n";
        return 0;
    }
    catch (const std::exception& error) {
        std::cerr << "Benchmark error: "
                  << error.what() << '\n';
        return 1;
    }
}
