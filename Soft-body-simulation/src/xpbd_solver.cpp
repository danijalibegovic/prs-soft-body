
#include "soft_body/xpbd_solver.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "constraint_coloring.hpp"

namespace soft_body {

void XPBDSolver::predict_positions(double dt) {
    const auto particle_count = static_cast<std::ptrdiff_t>(particles.size());
    if (worksharing_region_active_) {
#pragma omp for schedule(static)
        for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
            auto& p = particles[static_cast<std::size_t>(i)];
            p.previous_position = p.position;

            if (p.inverse_mass == 0.0)
                continue;

            p.velocity = p.velocity + gravity * dt;
            p.position = p.position + p.velocity * dt;
        }
    } else {
#pragma omp parallel for if(particles.size() > 1024) schedule(static)
        for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
            auto& p = particles[static_cast<std::size_t>(i)];
            p.previous_position = p.position;

            if (p.inverse_mass == 0.0)
                continue;

            p.velocity = p.velocity + gravity * dt;
            p.position = p.position + p.velocity * dt;
        }
    }
}

void XPBDSolver::solve_distance_constraints(double dt) {
    if (!worksharing_region_active_)
        prepare_parallel_scratch();
    constexpr double epsilon = 1e-12;
    const auto solve_colors = [&]() {
        for (const auto& color : distance_constraint_colors_) {
#pragma omp for schedule(static)
            for (std::ptrdiff_t j = 0;
                 j < static_cast<std::ptrdiff_t>(color.size()); ++j) {
                auto& c = distance_constraints[
                    color[static_cast<std::size_t>(j)]];
                Particle& a = particles[c.particle_a];
                Particle& b = particles[c.particle_b];

                const Vec3 delta = a.position - b.position;
                const double length = delta.length();
                if (length < epsilon)
                    continue;

                const double C = length - c.rest_length;
                const Vec3 gradient = delta / length;
                const double w = a.inverse_mass + b.inverse_mass;
                const double alpha = c.compliance / (dt * dt);
                const double gamma = c.compliance * c.damping / dt;
                const double rate = gradient.dot(
                    (a.position - a.previous_position) -
                    (b.position - b.previous_position));
                const double denominator = (1.0 + gamma) * w + alpha;
                if (denominator < epsilon)
                    continue;

                const double delta_lambda =
                    (-C - alpha * c.lambda - gamma * rate) / denominator;
                c.lambda += delta_lambda;
                a.position = a.position +
                    gradient * (a.inverse_mass * delta_lambda);
                b.position = b.position -
                    gradient * (b.inverse_mass * delta_lambda);
            }
        }
    };

    if (worksharing_region_active_) {
        solve_colors();
    } else {
#pragma omp parallel if(particles.size() > 1024 && !distance_constraint_colors_.empty())
        {
            solve_colors();
        }
    }
}



void XPBDSolver::solve_volume_constraints(double dt) {
    if (!worksharing_region_active_)
        prepare_parallel_scratch();
    constexpr double epsilon = 1e-12;
    const auto solve_colors = [&]() {
        for (const auto& color : volume_constraint_colors_) {
#pragma omp for schedule(static)
            for (std::ptrdiff_t j = 0;
                 j < static_cast<std::ptrdiff_t>(color.size()); ++j) {
                auto& c = volume_constraints[
                    color[static_cast<std::size_t>(j)]];
                Particle& p0 = particles[c.particle_a];
                Particle& p1 = particles[c.particle_b];
                Particle& p2 = particles[c.particle_c];
                Particle& p3 = particles[c.particle_d];

                const Vec3 e1 = p1.position - p0.position;
                const Vec3 e2 = p2.position - p0.position;
                const Vec3 e3 = p3.position - p0.position;
                const double volume = e1.dot(e2.cross(e3)) / 6.0;
                const double C = volume - c.rest_volume;

                const Vec3 g1 = e2.cross(e3) / 6.0;
                const Vec3 g2 = e3.cross(e1) / 6.0;
                const Vec3 g3 = e1.cross(e2) / 6.0;
                const Vec3 g0 = (g1 + g2 + g3) * (-1.0);

                const double w0 = p0.inverse_mass;
                const double w1 = p1.inverse_mass;
                const double w2 = p2.inverse_mass;
                const double w3 = p3.inverse_mass;
                const double sum =
                    w0 * g0.dot(g0) +
                    w1 * g1.dot(g1) +
                    w2 * g2.dot(g2) +
                    w3 * g3.dot(g3);
                const double alpha = c.compliance / (dt * dt);
                const double denominator = sum + alpha;
                if (denominator < epsilon)
                    continue;

                const double delta_lambda =
                    (-C - alpha * c.lambda) / denominator;
                c.lambda += delta_lambda;
                p0.position = p0.position + g0 * (w0 * delta_lambda);
                p1.position = p1.position + g1 * (w1 * delta_lambda);
                p2.position = p2.position + g2 * (w2 * delta_lambda);
                p3.position = p3.position + g3 * (w3 * delta_lambda);
            }
        }
    };

    if (worksharing_region_active_) {
        solve_colors();
    } else {
#pragma omp parallel if(particles.size() > 1024 && !volume_constraint_colors_.empty())
        {
            solve_colors();
        }
    }
}

void XPBDSolver::prepare_parallel_scratch() {
    detail::ensureConstraintColors<2>(
        particles.size(), distance_constraints.size(),
        [this](std::size_t i) {
            const auto& c = distance_constraints[i];
            return std::array<std::size_t, 2>{c.particle_a, c.particle_b};
        },
        distance_constraint_colors_, distance_constraint_topology_);
    detail::ensureConstraintColors<4>(
        particles.size(), volume_constraints.size(),
        [this](std::size_t i) {
            const auto& c = volume_constraints[i];
            return std::array<std::size_t, 4>{
                c.particle_a, c.particle_b, c.particle_c, c.particle_d};
        },
        volume_constraint_colors_, volume_constraint_topology_);

    surface_delta_lambda_scratch_.resize(surface_volume_constraints.size());
    surface_constraint_active_.resize(surface_volume_constraints.size());
    for (auto& constraint : surface_volume_constraints) {
        if (constraint.triangle_indices.size() % 3 != 0)
            throw std::invalid_argument("Surface volume indices must form triangles");
        for (std::size_t i = 0; i < constraint.triangle_indices.size(); ++i) {
            if (constraint.triangle_indices[i] >= particles.size())
                throw std::out_of_range("Invalid surface volume particle index");
        }
        if (constraint.gradient_scratch.size() != particles.size())
            constraint.gradient_scratch.resize(particles.size());
    }
}

void XPBDSolver::solve_surface_volume_constraints(double dt) {
    if (!worksharing_region_active_)
        prepare_parallel_scratch();

    constexpr double epsilon = 1e-12;
    const auto particle_count = static_cast<std::ptrdiff_t>(particles.size());
    const bool in_parallel = worksharing_region_active_;

    for (std::size_t constraint_index = 0;
         constraint_index < surface_volume_constraints.size(); ++constraint_index) {
        auto& constraint = surface_volume_constraints[constraint_index];
        const auto prepare_constraint = [&]() {
            std::fill(constraint.gradient_scratch.begin(),
                      constraint.gradient_scratch.end(), Vec3{});
            auto& gradients = constraint.gradient_scratch;
            double volume = 0.0;
            for (std::size_t i = 0; i < constraint.triangle_indices.size(); i += 3) {
                const std::size_t ia = constraint.triangle_indices[i];
                const std::size_t ib = constraint.triangle_indices[i + 1];
                const std::size_t ic = constraint.triangle_indices[i + 2];
                const Vec3& a = particles[ia].position;
                const Vec3& b = particles[ib].position;
                const Vec3& c = particles[ic].position;
                volume += a.dot(b.cross(c)) / 6.0;
                gradients[ia] = gradients[ia] + b.cross(c) / 6.0;
                gradients[ib] = gradients[ib] + c.cross(a) / 6.0;
                gradients[ic] = gradients[ic] + a.cross(b) / 6.0;
            }

            const double C = volume - constraint.rest_scale * constraint.rest_volume;
            double weighted_gradient_length_squared = 0.0;
            double rate = 0.0;
            for (std::size_t i = 0; i < particles.size(); ++i) {
                const double inverse_mass = particles[i].inverse_mass;
                weighted_gradient_length_squared +=
                    inverse_mass * gradients[i].dot(gradients[i]);
                rate += gradients[i].dot(
                    particles[i].position - particles[i].previous_position);
            }

            const double alpha = constraint.compliance / (dt * dt);
            const double gamma = constraint.compliance * constraint.damping / dt;
            const double denominator =
                (1.0 + gamma) * weighted_gradient_length_squared + alpha;
            surface_constraint_active_[constraint_index] = denominator >= epsilon;
            if (!surface_constraint_active_[constraint_index])
                return;

            const double delta_lambda =
                (-C - alpha * constraint.lambda - gamma * rate) / denominator;
            constraint.lambda += delta_lambda;
            surface_delta_lambda_scratch_[constraint_index] = delta_lambda;
        };

        if (in_parallel) {
#pragma omp single
            {
                prepare_constraint();
            }
        } else {
            prepare_constraint();
        }

        if (!surface_constraint_active_[constraint_index])
            continue;

        if (in_parallel) {
#pragma omp for schedule(static)
            for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
                const auto index = static_cast<std::size_t>(i);
                particles[index].position =
                    particles[index].position +
                    constraint.gradient_scratch[index] *
                        (particles[index].inverse_mass *
                         surface_delta_lambda_scratch_[constraint_index]);
            }
        } else {
#pragma omp parallel for if(particles.size() > 1024) schedule(static)
            for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
                const auto index = static_cast<std::size_t>(i);
                particles[index].position =
                    particles[index].position +
                    constraint.gradient_scratch[index] *
                        (particles[index].inverse_mass *
                         surface_delta_lambda_scratch_[constraint_index]);
            }
        }
    }
}

void XPBDSolver::update_velocities(double dt) {
    const auto particle_count = static_cast<std::ptrdiff_t>(particles.size());
    if (worksharing_region_active_) {
#pragma omp for schedule(static)
        for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
            auto& p = particles[static_cast<std::size_t>(i)];
            if (p.inverse_mass == 0.0) {
                p.velocity = {0.0, 0.0, 0.0};
                continue;
            }
            p.velocity = (p.position - p.previous_position) / dt;
        }
    } else {
#pragma omp parallel for if(particles.size() > 1024) schedule(static)
        for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
            auto& p = particles[static_cast<std::size_t>(i)];
            if (p.inverse_mass == 0.0) {
                p.velocity = {0.0, 0.0, 0.0};
                continue;
            }
            p.velocity = (p.position - p.previous_position) / dt;
        }
    }
}


void XPBDSolver::step(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument(
            "Time step must be positive and finite"
        );
    }

    prepare_parallel_scratch();
    worksharing_region_active_ = true;
#pragma omp parallel if(particles.size() > 1024)
    {
#pragma omp single
        {
            for (auto& c : distance_constraints)
                c.lambda = 0.0;
            for (auto& c : volume_constraints)
                c.lambda = 0.0;
            for (auto& c : surface_volume_constraints)
                c.lambda = 0.0;
        }

        predict_positions(dt);
        for (int i = 0; i < solver_iterations; ++i) {
            solve_distance_constraints(dt);
            solve_volume_constraints(dt);
            solve_surface_volume_constraints(dt);
        }
        update_velocities(dt);
    }
    worksharing_region_active_ = false;
}

void XPBDSolver::set_worksharing_region_active(bool active) noexcept {
    worksharing_region_active_ = active;
}


} // namespace soft_body
