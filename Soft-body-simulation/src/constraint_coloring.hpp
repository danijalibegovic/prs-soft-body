#pragma once

#include <array>
#include <limits>
#include <stdexcept>
#include <vector>

namespace soft_body::detail {

template <std::size_t Arity, typename GetIndices>
void ensureConstraintColors(
    std::size_t particle_count,
    std::size_t constraint_count,
    GetIndices get_indices,
    std::vector<std::vector<std::size_t>>& colors,
    std::vector<std::size_t>& topology) {
    if (constraint_count <= std::numeric_limits<std::size_t>::max() / Arity &&
        topology.size() == constraint_count * Arity) {
        bool matches = true;
        for (std::size_t i = 0; i < constraint_count && matches; ++i) {
            const auto indices = get_indices(i);
            for (std::size_t j = 0; j < Arity; ++j) {
                if (indices[j] >= particle_count ||
                    topology[i * Arity + j] != indices[j]) {
                    matches = false;
                    break;
                }
            }
        }
        if (matches)
            return;
    }

    if (constraint_count > std::numeric_limits<std::size_t>::max() / Arity)
        throw std::length_error("Constraint topology is too large");

    colors.clear();
    topology.clear();
    topology.reserve(constraint_count * Arity);

    std::vector<std::size_t> particle_colors(particle_count, 0);
    std::vector<std::size_t> color_marks(constraint_count, 0);
    for (std::size_t i = 0; i < constraint_count; ++i) {
        const auto indices = get_indices(i);
        for (const std::size_t particle : indices) {
            if (particle >= particle_count)
                throw std::out_of_range("Invalid particle index");
            topology.push_back(particle);
        }

        for (const std::size_t particle : indices) {
            const std::size_t color = particle_colors[particle];
            if (color != 0)
                color_marks[color - 1] = i + 1;
        }

        std::size_t color = 0;
        while (color < color_marks.size() && color_marks[color] == i + 1)
            ++color;
        if (color == colors.size())
            colors.emplace_back();
        colors[color].push_back(i);

        for (const std::size_t particle : indices)
            particle_colors[particle] = color + 1;
    }
}

} // namespace soft_body::detail
