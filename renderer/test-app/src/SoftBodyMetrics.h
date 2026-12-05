#pragma once

// Shape/motion metrics of a soft body, sampled once per simulated frame.
// Used by the XPBD scene's CSV logger and by the softbody-compare tool.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

struct SoftBodyMetricsRow
{
    float time = 0.0f;
    float com_y = 0.0f;
    float bbox_min_y = 0.0f;
    float bbox_max_y = 0.0f;
    float bbox_width_x = 0.0f;
    float bbox_width_z = 0.0f;
    float volume_ratio = 1.0f;
    float max_speed = 0.0f;
    float avg_speed = 0.0f;
    float kinetic_energy = 0.0f;
    float box_top_y = 0.0f;   // highest node of the box the ball lands on
};

struct SoftBodyMetricsSummary
{
    float first_contact_time = -1.0f;
    float max_compression = 1.0f;     // min bbox height / rest height
    float final_height = 0.0f;
    float final_width_x = 0.0f;
    float final_width_z = 0.0f;
    float final_volume_ratio = 1.0f;
    float final_com_y = 0.0f;
    float settling_time = -1.0f;      // avg speed stays below the threshold afterwards
    float final_max_speed = 0.0f;     // jitter indicator at the end of the run
    float min_bottom_y = 0.0f;        // lowest node over the run (ground penetration)
    float rest_height = 0.0f;
};

class SoftBodyMetricsRecorder
{
public:
    template <typename Vec3Like>
    void Begin(const std::vector<Vec3Like>& positions,
               const std::vector<unsigned int>& indices,
               float total_mass)
    {
        m_indices = indices;
        m_nodeMass = positions.empty() ? 0.0f : total_mass / positions.size();
        m_previous.resize(positions.size() * 3);
        for (size_t i = 0; i < positions.size(); ++i)
        {
            m_previous[i * 3 + 0] = positions[i].x;
            m_previous[i * 3 + 1] = positions[i].y;
            m_previous[i * 3 + 2] = positions[i].z;
        }
        m_restVolume = Volume(m_previous);
        float min_y = std::numeric_limits<float>::max();
        float max_y = std::numeric_limits<float>::lowest();
        for (const auto& p : positions)
        {
            min_y = std::min(min_y, p.y);
            max_y = std::max(max_y, p.y);
        }
        m_restHeight = max_y - min_y;
        m_rows.clear();
    }

    /// `dt` is the time since the previous sample (for finite-difference speeds).
    template <typename Vec3Like>
    const SoftBodyMetricsRow& Record(float time, float dt,
                                     const std::vector<Vec3Like>& positions,
                                     float box_top_y)
    {
        SoftBodyMetricsRow row;
        row.time = time;
        row.box_top_y = box_top_y;
        float min_x = std::numeric_limits<float>::max(), max_x = -min_x;
        float min_y = min_x, max_y = -min_x, min_z = min_x, max_z = -min_x;
        double com_y = 0.0, speed_sum = 0.0, speed_sq_sum = 0.0;
        float max_speed = 0.0f;
        std::vector<float> current(positions.size() * 3);
        for (size_t i = 0; i < positions.size(); ++i)
        {
            const auto& p = positions[i];
            current[i * 3 + 0] = p.x;
            current[i * 3 + 1] = p.y;
            current[i * 3 + 2] = p.z;
            min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
            min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
            min_z = std::min(min_z, p.z); max_z = std::max(max_z, p.z);
            com_y += p.y;
            if (dt > 0.0f)
            {
                const float dx = p.x - m_previous[i * 3 + 0];
                const float dy = p.y - m_previous[i * 3 + 1];
                const float dz = p.z - m_previous[i * 3 + 2];
                const float speed = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
                speed_sum += speed;
                speed_sq_sum += static_cast<double>(speed) * speed;
                max_speed = std::max(max_speed, speed);
            }
        }
        const double n = positions.empty() ? 1.0 : static_cast<double>(positions.size());
        row.com_y = static_cast<float>(com_y / n);
        row.bbox_min_y = min_y;
        row.bbox_max_y = max_y;
        row.bbox_width_x = max_x - min_x;
        row.bbox_width_z = max_z - min_z;
        row.volume_ratio = m_restVolume != 0.0
            ? static_cast<float>(Volume(current) / m_restVolume)
            : 1.0f;
        row.max_speed = max_speed;
        row.avg_speed = static_cast<float>(speed_sum / n);
        row.kinetic_energy = static_cast<float>(0.5 * m_nodeMass * speed_sq_sum);
        m_previous = std::move(current);
        m_rows.push_back(row);
        return m_rows.back();
    }

    SoftBodyMetricsSummary Summarize(float settle_speed = 0.05f,
                                     float contact_gap = 0.15f) const
    {
        SoftBodyMetricsSummary s;
        s.rest_height = m_restHeight;
        if (m_rows.empty())
            return s;
        s.min_bottom_y = std::numeric_limits<float>::max();
        for (const auto& r : m_rows)
        {
            const float height = r.bbox_max_y - r.bbox_min_y;
            s.max_compression = std::min(s.max_compression, height / m_restHeight);
            s.min_bottom_y = std::min(s.min_bottom_y, r.bbox_min_y);
            if (s.first_contact_time < 0.0f && r.bbox_min_y <= r.box_top_y + contact_gap)
                s.first_contact_time = r.time;
        }
        const auto& last = m_rows.back();
        s.final_height = last.bbox_max_y - last.bbox_min_y;
        s.final_width_x = last.bbox_width_x;
        s.final_width_z = last.bbox_width_z;
        s.final_volume_ratio = last.volume_ratio;
        s.final_com_y = last.com_y;
        s.final_max_speed = last.max_speed;
        for (size_t i = m_rows.size(); i-- > 0;)
        {
            if (m_rows[i].avg_speed > settle_speed)
            {
                s.settling_time = i + 1 < m_rows.size() ? m_rows[i + 1].time : -1.0f;
                break;
            }
            if (i == 0)
                s.settling_time = m_rows.front().time;
        }
        return s;
    }

    bool WriteCsv(const std::string& path) const
    {
        FILE* file = std::fopen(path.c_str(), "w");
        if (file == nullptr)
            return false;
        std::fprintf(file,
                     "time,com_y,bbox_min_y,bbox_max_y,bbox_width_x,bbox_width_z,"
                     "volume_ratio,max_speed,avg_speed,kinetic_energy,box_top_y\n");
        for (const auto& r : m_rows)
            std::fprintf(file, "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.5f\n",
                         r.time, r.com_y, r.bbox_min_y, r.bbox_max_y, r.bbox_width_x,
                         r.bbox_width_z, r.volume_ratio, r.max_speed, r.avg_speed,
                         r.kinetic_energy, r.box_top_y);
        std::fclose(file);
        return true;
    }

    const std::vector<SoftBodyMetricsRow>& Rows() const { return m_rows; }
    bool Empty() const { return m_rows.empty(); }

private:
    double Volume(const std::vector<float>& xyz) const
    {
        double volume = 0.0;
        for (size_t i = 0; i + 2 < m_indices.size(); i += 3)
        {
            const float* a = &xyz[m_indices[i] * 3];
            const float* b = &xyz[m_indices[i + 1] * 3];
            const float* c = &xyz[m_indices[i + 2] * 3];
            volume += static_cast<double>(a[0]) * (static_cast<double>(b[1]) * c[2] - static_cast<double>(b[2]) * c[1]) +
                      static_cast<double>(a[1]) * (static_cast<double>(b[2]) * c[0] - static_cast<double>(b[0]) * c[2]) +
                      static_cast<double>(a[2]) * (static_cast<double>(b[0]) * c[1] - static_cast<double>(b[1]) * c[0]);
        }
        return volume / 6.0;
    }

    std::vector<unsigned int> m_indices;
    std::vector<float> m_previous;
    std::vector<SoftBodyMetricsRow> m_rows;
    double m_restVolume = 0.0;
    float m_restHeight = 1.0f;
    float m_nodeMass = 0.0f;
};
