
#pragma once

#include <vector>
#include <cstddef>
#include "soft_body/particle.hpp"

namespace soft_body {

struct DistanceConstraint {
    std::size_t particle_a;
    std::size_t particle_b;

    double rest_length;
    double compliance = 0.0;
    double lambda = 0.0;
    // XPBD constraint damping (Macklin et al. 2016): gamma = compliance * damping / dt.
    double damping = 0.0;
};



struct VolumeConstraint {
    std::size_t particle_a;
    std::size_t particle_b;
    std::size_t particle_c;
    std::size_t particle_d;

    double rest_volume;
    double compliance = 0.0;
    double lambda = 0.0;
};

struct SurfaceVolumeConstraint {
    std::vector<std::size_t> triangle_indices;
    std::vector<Vec3> gradient_scratch;
    double rest_volume = 0.0;
    double compliance = 0.0;
    double lambda = 0.0;
    // XPBD constraint damping (Macklin et al. 2016): gamma = compliance * damping / dt.
    double damping = 0.0;
    // Target volume = rest_scale * rest_volume (pressure-like inflation, 1 = rest).
    double rest_scale = 1.0;
};


class XPBDSolver {
public:
    std::vector<Particle> particles;
    std::vector<DistanceConstraint> distance_constraints;
    std::vector<VolumeConstraint> volume_constraints;
    std::vector<SurfaceVolumeConstraint> surface_volume_constraints;

    Vec3 gravity{0.0, -9.81, 0.0};

    int solver_iterations = 10;

    void step(double dt);
    void prepare_parallel_scratch();
    void set_worksharing_region_active(bool active) noexcept;

    // Exposed for adapters that need to insert collision handling between
    // prediction, constraint solving, and velocity integration.
    void predict_positions(double dt);
    void solve_distance_constraints(double dt);
    void update_velocities(double dt);
    void solve_volume_constraints(double dt);
    void solve_surface_volume_constraints(double dt);

private:
    std::vector<std::vector<std::size_t>> distance_constraint_colors_;
    std::vector<std::vector<std::size_t>> volume_constraint_colors_;
    std::vector<std::size_t> distance_constraint_topology_;
    std::vector<std::size_t> volume_constraint_topology_;
    std::vector<double> surface_delta_lambda_scratch_;
    std::vector<char> surface_constraint_active_;
    bool worksharing_region_active_ = false;
};

} // namespace soft_body
