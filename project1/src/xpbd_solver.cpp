
#include "soft_body/xpbd_solver.hpp"

#include <omp.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace soft_body {

void XPBDSolver::set_parallel_mode(ParallelMode mode) {
    parallel_mode_ = mode;
}

ParallelMode XPBDSolver::parallel_mode() const {
    return parallel_mode_;
}

void XPBDSolver::add_particle(const Particle& particle) {
    particles.push_back({particle.position, particle.inverse_mass});
    try {
        previous_positions.push_back(particle.previous_position);
    } catch (...) {
        particles.pop_back();
        throw;
    }
    try {
        velocities.push_back(particle.velocity);
    } catch (...) {
        previous_positions.pop_back();
        particles.pop_back();
        throw;
    }
}

void XPBDSolver::set_particles(std::initializer_list<Particle> new_particles) {
    particles.clear();
    previous_positions.clear();
    velocities.clear();
    particles.reserve(new_particles.size());
    previous_positions.reserve(new_particles.size());
    velocities.reserve(new_particles.size());
    for (const Particle& particle : new_particles)
        add_particle(particle);
}

void XPBDSolver::prepare_distance_coloring() {
    bool topology_unchanged =
        colored_particle_count_ == particles.size() &&
        colored_particle_a_.size() == distance_constraints.size() &&
        colored_particle_b_.size() == distance_constraints.size();
    if (topology_unchanged) {
        for (std::size_t i = 0; i < distance_constraints.size(); ++i) {
            if (colored_particle_a_[i] != distance_constraints[i].particle_a ||
                colored_particle_b_[i] != distance_constraints[i].particle_b) {
                topology_unchanged = false;
                break;
            }
        }
    }
    if (topology_unchanged)
        return;

    const std::size_t constraint_count = distance_constraints.size();
    if (constraint_count > std::numeric_limits<std::size_t>::max() / 2)
        throw std::length_error("Too many distance constraints to color");

    adjacency_offsets_.assign(particles.size() + 1, 0);
    for (const auto& constraint : distance_constraints) {
        if (constraint.particle_a >= particles.size() ||
            constraint.particle_b >= particles.size()) {
            throw std::out_of_range("Invalid particle index");
        }
        ++adjacency_offsets_[static_cast<std::size_t>(constraint.particle_a) + 1];
        ++adjacency_offsets_[static_cast<std::size_t>(constraint.particle_b) + 1];
    }
    for (std::size_t i = 1; i < adjacency_offsets_.size(); ++i)
        adjacency_offsets_[i] += adjacency_offsets_[i - 1];

    adjacency_constraints_.resize(constraint_count * 2);
    adjacency_cursor_.assign(adjacency_offsets_.begin(), adjacency_offsets_.end() - 1);
    for (std::size_t i = 0; i < constraint_count; ++i) {
        const auto& constraint = distance_constraints[i];
        adjacency_constraints_[adjacency_cursor_[constraint.particle_a]++] = i;
        adjacency_constraints_[adjacency_cursor_[constraint.particle_b]++] = i;
    }

    constraint_colors_.resize(constraint_count);
    color_marks_.assign(constraint_count, std::numeric_limits<std::size_t>::max());
    std::size_t color_count = 0;
    for (std::size_t i = 0; i < constraint_count; ++i) {
        const auto& constraint = distance_constraints[i];
        const auto mark_neighbor_colors = [&](std::uint32_t particle) {
            for (std::size_t j = adjacency_offsets_[particle];
                 j < adjacency_offsets_[static_cast<std::size_t>(particle) + 1]; ++j) {
                const std::size_t neighbor = adjacency_constraints_[j];
                if (neighbor < i)
                    color_marks_[constraint_colors_[neighbor]] = i;
            }
        };
        mark_neighbor_colors(constraint.particle_a);
        mark_neighbor_colors(constraint.particle_b);

        std::size_t color = 0;
        while (color < constraint_count && color_marks_[color] == i)
            ++color;
        if (color == constraint_count)
            throw std::logic_error("Unable to assign a distance constraint color");
        constraint_colors_[i] = color;
        color_count = std::max(color_count, color + 1);
    }

    distance_color_offsets_.resize(color_count + 1);
    color_counts_.assign(color_count, 0);
    for (const std::size_t color : constraint_colors_)
        ++color_counts_[color];

    distance_color_offsets_[0] = 0;
    for (std::size_t color = 0; color < color_count; ++color) {
        distance_color_offsets_[color + 1] =
            distance_color_offsets_[color] + color_counts_[color];
    }

    color_write_offsets_.resize(color_count);
    std::copy(distance_color_offsets_.begin(),
              distance_color_offsets_.end() - 1,
              color_write_offsets_.begin());
    distance_reorder_scratch_.resize(constraint_count);
    for (std::size_t i = 0; i < constraint_count; ++i) {
        distance_reorder_scratch_[color_write_offsets_[constraint_colors_[i]]++] =
            distance_constraints[i];
    }
    std::copy(distance_reorder_scratch_.begin(), distance_reorder_scratch_.end(),
              distance_constraints.begin());

    colored_particle_a_.resize(constraint_count);
    colored_particle_b_.resize(constraint_count);
    for (std::size_t i = 0; i < constraint_count; ++i) {
        colored_particle_a_[i] = distance_constraints[i].particle_a;
        colored_particle_b_[i] = distance_constraints[i].particle_b;
    }
    colored_particle_count_ = particles.size();
}

void XPBDSolver::prepare_distance_constraint_math(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Time step must be positive and finite");

    prepare_distance_coloring();
    constexpr double epsilon = 1e-12;
    const double inv_dt2 = 1.0 / (dt * dt);
    const double inv_dt = 1.0 / dt;
    has_distance_damping_ = false;

    for (auto& constraint : distance_constraints) {
        const auto& a = particles[constraint.particle_a];
        const auto& b = particles[constraint.particle_b];
        constraint.cached_alpha = constraint.compliance * inv_dt2;
        constraint.cached_gamma = constraint.compliance * constraint.damping * inv_dt;
        const double denominator =
            (1.0 + constraint.cached_gamma) *
                (a.inverse_mass + b.inverse_mass) +
            constraint.cached_alpha;
        constraint.cached_inv_denom =
            denominator >= epsilon ? 1.0 / denominator : 0.0;
        has_distance_damping_ =
            has_distance_damping_ || constraint.cached_gamma != 0.0;
    }
}

const std::vector<std::size_t>& XPBDSolver::distance_color_offsets() const {
    return distance_color_offsets_;
}

void XPBDSolver::predict_positions(double dt) {
    const Vec3 gravity_dt = gravity * dt;

    if (parallel_mode_ == ParallelMode::IntraBody && !particles.empty()) {
        const auto count = static_cast<std::ptrdiff_t>(particles.size());
#pragma omp parallel for schedule(static)
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            const auto index = static_cast<std::size_t>(i);
            auto& p = particles[index];
            previous_positions[index] = p.position;

            if (p.inverse_mass == 0.0)
                continue;

            velocities[index] = velocities[index] + gravity_dt;
            p.position = p.position + velocities[index] * dt;
        }
    } else {
        for (std::size_t i = 0; i < particles.size(); ++i) {
            auto& p = particles[i];
            previous_positions[i] = p.position;

            if (p.inverse_mass == 0.0)
                continue;

            velocities[i] = velocities[i] + gravity_dt;
            p.position = p.position + velocities[i] * dt;
        }
    }
}

void XPBDSolver::solve_distance_constraints(double dt) {
    prepare_distance_constraint_math(dt);
    solve_prepared_distance_constraints();
}

void XPBDSolver::solve_prepared_distance_constraints(
    const std::vector<std::uint8_t>* include_mask) {
    if (include_mask != nullptr &&
        include_mask->size() != distance_constraints.size()) {
        throw std::invalid_argument("Distance constraint mask size mismatch");
    }

    const auto solve_constraint = [&]<bool damped>(std::size_t i) {
        auto& constraint = distance_constraints[i];
        if (constraint.cached_inv_denom == 0.0)
            return;

        auto& a = particles[constraint.particle_a];
        auto& b = particles[constraint.particle_b];
        const Vec3 delta = a.position - b.position;
        const double length_squared = delta.dot(delta);
        if (length_squared < 1e-24)
            return;

        const double length = std::sqrt(length_squared);
        const Vec3 gradient = delta * (1.0 / length);
        const double C = length - constraint.rest_length;
        double delta_lambda =
            -C - constraint.cached_alpha * constraint.lambda;

        if constexpr (damped) {
            if (constraint.cached_gamma != 0.0) {
                const double rate = gradient.dot(
                    (a.position - previous_positions[constraint.particle_a]) -
                    (b.position - previous_positions[constraint.particle_b]));
                delta_lambda -= constraint.cached_gamma * rate;
            }
        }

        delta_lambda *= constraint.cached_inv_denom;
        constraint.lambda += delta_lambda;
        a.position = a.position +
            gradient * (a.inverse_mass * delta_lambda);
        b.position = b.position -
            gradient * (b.inverse_mass * delta_lambda);
    };

    const auto solve_color_ranges = [&]<bool damped, bool masked, bool parallel>() {
        const std::size_t color_count =
            distance_color_offsets_.empty() ? 0 : distance_color_offsets_.size() - 1;
        if constexpr (parallel) {
#pragma omp parallel
            {
                for (std::size_t color = 0; color < color_count; ++color) {
                    const auto begin = static_cast<std::ptrdiff_t>(
                        distance_color_offsets_[color]);
                    const auto end = static_cast<std::ptrdiff_t>(
                        distance_color_offsets_[color + 1]);
#pragma omp for schedule(static)
                    for (std::ptrdiff_t i = begin; i < end; ++i) {
                        const auto index = static_cast<std::size_t>(i);
                        if constexpr (masked) {
                            if ((*include_mask)[index] == 0)
                                continue;
                        }
                        solve_constraint.template operator()<damped>(index);
                    }
                }
            }
        } else {
            for (std::size_t color = 0; color < color_count; ++color) {
                for (std::size_t i = distance_color_offsets_[color];
                     i < distance_color_offsets_[color + 1]; ++i) {
                    if constexpr (masked) {
                        if ((*include_mask)[i] == 0)
                            continue;
                    }
                    solve_constraint.template operator()<damped>(i);
                }
            }
        }
    };

    const bool parallel = parallel_mode_ == ParallelMode::IntraBody;
    if (parallel) {
        if (has_distance_damping_) {
            if (include_mask == nullptr)
                solve_color_ranges.template operator()<true, false, true>();
            else
                solve_color_ranges.template operator()<true, true, true>();
        } else {
            if (include_mask == nullptr)
                solve_color_ranges.template operator()<false, false, true>();
            else
                solve_color_ranges.template operator()<false, true, true>();
        }
    } else {
        if (has_distance_damping_) {
            if (include_mask == nullptr)
                solve_color_ranges.template operator()<true, false, false>();
            else
                solve_color_ranges.template operator()<true, true, false>();
        } else {
            if (include_mask == nullptr)
                solve_color_ranges.template operator()<false, false, false>();
            else
                solve_color_ranges.template operator()<false, true, false>();
        }
    }
}



void XPBDSolver::solve_volume_constraints(double dt) {
    constexpr double epsilon = 1e-12;
    constexpr double inv_six = 1.0 / 6.0;
    const double inv_dt2 = 1.0 / (dt * dt);

    for (auto& c : volume_constraints) {
        if (c.particle_a >= particles.size() ||
            c.particle_b >= particles.size() ||
            c.particle_c >= particles.size() ||
            c.particle_d >= particles.size()) {
            throw std::out_of_range("Invalid particle index");
        }

        ParticleHot& p0 = particles[c.particle_a];
        ParticleHot& p1 = particles[c.particle_b];
        ParticleHot& p2 = particles[c.particle_c];
        ParticleHot& p3 = particles[c.particle_d];

        Vec3 e1 = p1.position - p0.position;
        Vec3 e2 = p2.position - p0.position;
        Vec3 e3 = p3.position - p0.position;

        const Vec3 cross23 = e2.cross(e3);

        double volume = e1.dot(cross23) * inv_six;
        double C = volume - c.rest_volume;

        Vec3 g1 = cross23 * inv_six;
        Vec3 g2 = e3.cross(e1) * inv_six;
        Vec3 g3 = e1.cross(e2) * inv_six;
        Vec3 g0 = (g1 + g2 + g3) * (-1.0);

        double w0 = p0.inverse_mass;
        double w1 = p1.inverse_mass;
        double w2 = p2.inverse_mass;
        double w3 = p3.inverse_mass;

        double sum =
            w0 * g0.dot(g0) +
            w1 * g1.dot(g1) +
            w2 * g2.dot(g2) +
            w3 * g3.dot(g3);

        double alpha = c.compliance * inv_dt2;
        double denominator = sum + alpha;

        if (denominator < epsilon)
            continue;

        double delta_lambda =
            (-C - alpha * c.lambda) / denominator;

        c.lambda += delta_lambda;

        p0.position = p0.position + g0 * (w0 * delta_lambda);
        p1.position = p1.position + g1 * (w1 * delta_lambda);
        p2.position = p2.position + g2 * (w2 * delta_lambda);
        p3.position = p3.position + g3 * (w3 * delta_lambda);
    }
}

void XPBDSolver::solve_surface_volume_constraints(double dt) {
    constexpr double epsilon = 1e-12;
    constexpr double inv6 = 1.0 / 6.0;
    constexpr double inv36 = 1.0 / 36.0;
    const double inv_dt = 1.0 / dt;
    const double inv_dt2 = 1.0 / (dt * dt);

    for (auto& constraint : surface_volume_constraints) {
        if (constraint.triangle_indices.size() % 3 != 0)
            throw std::invalid_argument("Surface volume indices must form triangles");

        for (const std::uint32_t index : constraint.triangle_indices) {
            if (index >= particles.size())
                throw std::out_of_range("Invalid surface volume particle index");
        }

        if (constraint.gradient_scratch.size() != particles.size())
            constraint.gradient_scratch.resize(particles.size());
        std::fill(constraint.gradient_scratch.begin(),
                  constraint.gradient_scratch.end(), Vec3{});
        auto& gradients = constraint.gradient_scratch;
        double volume6 = 0.0;
        const double alpha = constraint.compliance * inv_dt2;
        const double gamma = constraint.compliance * constraint.damping * inv_dt;
        if (parallel_mode_ == ParallelMode::IntraBody && !particles.empty()) {
            const std::size_t thread_count =
                static_cast<std::size_t>(omp_get_max_threads());
            if (particles.size() != 0 &&
                thread_count > std::numeric_limits<std::size_t>::max() / particles.size()) {
                throw std::length_error("Surface volume scratch size overflow");
            }
            const std::size_t scratch_size = thread_count * particles.size();
            surface_volume_thread_scratch_.resize(scratch_size);
            std::fill(surface_volume_thread_scratch_.begin(),
                      surface_volume_thread_scratch_.end(), Vec3{});
            const auto triangle_count = static_cast<std::ptrdiff_t>(
                constraint.triangle_indices.size() / 3);
#pragma omp parallel reduction(+:volume6)
            {
                const std::size_t thread = static_cast<std::size_t>(omp_get_thread_num());
                Vec3* thread_gradients =
                    surface_volume_thread_scratch_.data() + thread * particles.size();
#pragma omp for schedule(static)
                for (std::ptrdiff_t triangle = 0; triangle < triangle_count; ++triangle) {
                    const std::size_t i = static_cast<std::size_t>(triangle) * 3;
                    const std::uint32_t ia = constraint.triangle_indices[i];
                    const std::uint32_t ib = constraint.triangle_indices[i + 1];
                    const std::uint32_t ic = constraint.triangle_indices[i + 2];
                    const Vec3& a = particles[ia].position;
                    const Vec3& b = particles[ib].position;
                    const Vec3& c = particles[ic].position;
                    const Vec3 bc = b.cross(c);

                    volume6 += a.dot(bc);
                    thread_gradients[ia] = thread_gradients[ia] + bc;
                    thread_gradients[ib] = thread_gradients[ib] + c.cross(a);
                    thread_gradients[ic] = thread_gradients[ic] + a.cross(b);
                }
            }

            double weighted_gradient_length_squared = 0.0;
            double rate6 = 0.0;
            const auto particle_count = static_cast<std::ptrdiff_t>(particles.size());
#pragma omp parallel for schedule(static) reduction(+:weighted_gradient_length_squared,rate6)
            for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
                const auto index = static_cast<std::size_t>(i);
                Vec3 gradient{};
                for (std::size_t thread = 0; thread < thread_count; ++thread)
                    gradient = gradient +
                        surface_volume_thread_scratch_[thread * particles.size() + index];
                gradients[index] = gradient;
                const double inverse_mass = particles[index].inverse_mass;
                weighted_gradient_length_squared +=
                    inverse_mass * gradient.dot(gradient);
                if (gamma != 0.0) {
                    rate6 += gradient.dot(
                        particles[index].position - previous_positions[index]);
                }
            }

            const double C = volume6 * inv6 -
                             constraint.rest_scale * constraint.rest_volume;
            const double rate = rate6 * inv6;
            weighted_gradient_length_squared *= inv36;
            const double denominator =
                (1.0 + gamma) * weighted_gradient_length_squared + alpha;
            if (denominator < epsilon)
                continue;

            const double delta_lambda =
                (-C - alpha * constraint.lambda - gamma * rate) / denominator;
            constraint.lambda += delta_lambda;
            const double position_scale = delta_lambda * inv6;
#pragma omp parallel for schedule(static)
            for (std::ptrdiff_t i = 0; i < particle_count; ++i) {
                const auto index = static_cast<std::size_t>(i);
                particles[index].position =
                    particles[index].position +
                    gradients[index] *
                        (particles[index].inverse_mass * position_scale);
            }
        } else {
            for (std::size_t i = 0; i < constraint.triangle_indices.size(); i += 3) {
                const std::uint32_t ia = constraint.triangle_indices[i];
                const std::uint32_t ib = constraint.triangle_indices[i + 1];
                const std::uint32_t ic = constraint.triangle_indices[i + 2];
                const Vec3& a = particles[ia].position;
                const Vec3& b = particles[ib].position;
                const Vec3& c = particles[ic].position;
                const Vec3 bc = b.cross(c);

                volume6 += a.dot(bc);
                gradients[ia] = gradients[ia] + bc;
                gradients[ib] = gradients[ib] + c.cross(a);
                gradients[ic] = gradients[ic] + a.cross(b);
            }

            const double C = volume6 * inv6 -
                             constraint.rest_scale * constraint.rest_volume;

            double weighted_gradient_length_squared = 0.0;
            double rate6 = 0.0;
            for (std::size_t i = 0; i < particles.size(); ++i) {
                const double inverse_mass = particles[i].inverse_mass;
                weighted_gradient_length_squared +=
                    inverse_mass * gradients[i].dot(gradients[i]);

                if (gamma != 0.0) {
                    rate6 += gradients[i].dot(
                        particles[i].position - previous_positions[i]);
                }
            }
            weighted_gradient_length_squared *= inv36;
            const double rate = rate6 * inv6;

            const double denominator =
                (1.0 + gamma) * weighted_gradient_length_squared + alpha;
            if (denominator < epsilon)
                continue;

            const double delta_lambda =
                (-C - alpha * constraint.lambda - gamma * rate) / denominator;
            constraint.lambda += delta_lambda;

            const double position_scale = delta_lambda * inv6;
            for (std::size_t i = 0; i < particles.size(); ++i) {
                particles[i].position =
                    particles[i].position +
                    gradients[i] * (particles[i].inverse_mass * position_scale);
            }
        }
    }
}


void XPBDSolver::update_velocities(double dt) {
    const double inv_dt = 1.0 / dt;
    if (parallel_mode_ == ParallelMode::IntraBody) {
        const auto count = static_cast<std::ptrdiff_t>(particles.size());
#pragma omp parallel for schedule(static)
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            const auto index = static_cast<std::size_t>(i);
            auto& p = particles[index];
            if (p.inverse_mass == 0.0) {
                velocities[index] = {0.0, 0.0, 0.0};
                continue;
            }

            velocities[index] =
                (p.position - previous_positions[index]) * inv_dt;
        }
    } else {
        for (std::size_t i = 0; i < particles.size(); ++i) {
            auto& p = particles[i];
            if (p.inverse_mass == 0.0) {
                velocities[i] = {0.0, 0.0, 0.0};
                continue;
            }

            velocities[i] = (p.position - previous_positions[i]) * inv_dt;
        }
    }
}


void XPBDSolver::step(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument(
            "Time step must be positive and finite"
        );
    }

    prepare_distance_constraint_math(dt);

    for (auto& c : distance_constraints) {
        c.lambda = 0.0;
    }

    for (auto& c : volume_constraints) {
        c.lambda = 0.0;
    }
    for (auto& c : surface_volume_constraints) {
        c.lambda = 0.0;
    }

    predict_positions(dt);

    for (int i = 0; i < solver_iterations; ++i) {
        solve_prepared_distance_constraints();
        solve_volume_constraints(dt);
        solve_surface_volume_constraints(dt);
    }

    update_velocities(dt);
}


} // namespace soft_body
