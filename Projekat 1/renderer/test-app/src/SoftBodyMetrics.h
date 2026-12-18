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
    // Rotation-invariant deformation: RMS relative change of all node-pair
    // distances vs. the rest state. Only for small meshes (the 8-node box).
    float shape_error = 0.0f;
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
        m_restPairs.clear();
        if (positions.size() <= kMaxShapeNodes)
            m_restPairs = PairDistances(m_previous);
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
        if (!m_restPairs.empty() && current.size() == m_previous.size())
        {
            const std::vector<double> pairs = PairDistances(current);
            double sum = 0.0;
            for (size_t k = 0; k < pairs.size(); ++k)
            {
                const double strain = m_restPairs[k] > 1e-9
                    ? (pairs[k] - m_restPairs[k]) / m_restPairs[k]
                    : 0.0;
                sum += strain * strain;
            }
            row.shape_error = static_cast<float>(std::sqrt(sum / pairs.size()));
        }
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
                     "volume_ratio,max_speed,avg_speed,kinetic_energy,box_top_y,"
                     "bbox_height,shape_error\n");
        for (const auto& r : m_rows)
            std::fprintf(file,
                         "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.5f,%.5f,%.6f\n",
                         r.time, r.com_y, r.bbox_min_y, r.bbox_max_y, r.bbox_width_x,
                         r.bbox_width_z, r.volume_ratio, r.max_speed, r.avg_speed,
                         r.kinetic_energy, r.box_top_y, r.bbox_max_y - r.bbox_min_y,
                         r.shape_error);
        std::fclose(file);
        return true;
    }

    const std::vector<SoftBodyMetricsRow>& Rows() const { return m_rows; }
    bool Empty() const { return m_rows.empty(); }
    float RestHeight() const { return m_restHeight; }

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

    static constexpr size_t kMaxShapeNodes = 64;

    static std::vector<double> PairDistances(const std::vector<float>& xyz)
    {
        const size_t n = xyz.size() / 3;
        std::vector<double> d;
        d.reserve(n * (n - 1) / 2);
        for (size_t i = 0; i < n; ++i)
            for (size_t j = i + 1; j < n; ++j)
            {
                const double dx = xyz[i * 3] - xyz[j * 3];
                const double dy = xyz[i * 3 + 1] - xyz[j * 3 + 1];
                const double dz = xyz[i * 3 + 2] - xyz[j * 3 + 2];
                d.push_back(std::sqrt(dx * dx + dy * dy + dz * dz));
            }
        return d;
    }

    std::vector<unsigned int> m_indices;
    std::vector<double> m_restPairs;
    std::vector<float> m_previous;
    std::vector<SoftBodyMetricsRow> m_rows;
    double m_restVolume = 0.0;
    float m_restHeight = 1.0f;
    float m_nodeMass = 0.0f;
};

/// Landing analysis of a body that drops onto the ground (y = 0), based on its
/// bounding-box height relative to the rest height.
struct SoftBodyLandingSummary
{
    float landing_time = -1.0f;     // first sample within ground_gap of the lowest bottom
    float max_compression = 0.0f;   // 1 - min height / rest height, after landing
    int swings = 0;                 // height crossings through the band around the final height
    int oscillations = 0;           // (swings + 1) / 2
    float settling_time = -1.0f;    // after landing: height stays inside the band
    float final_height_ratio = 1.0f;
    float final_max_speed = 0.0f;   // jitter / drift indicator at the end of the run
    float min_bottom_y = 0.0f;      // < contact margin means ground penetration
    // Rotation-invariant deformation (rows' shape_error), after landing.
    float peak_shape_error = 0.0f;
    int shape_peaks = 0;            // local maxima of shape_error above the final value + band
    float shape_settling_time = -1.0f;
    float final_shape_error = 0.0f;
};

/// `band` is the fraction of the rest height counted as a visible oscillation
/// (default 1 %). Landing is detected relative to the lowest bottom of the run,
/// so backends with different ground margins compare fairly.
inline SoftBodyLandingSummary AnalyzeLanding(const std::vector<SoftBodyMetricsRow>& rows,
                                             float rest_height,
                                             float ground_gap = 0.05f,
                                             float band = 0.01f)
{
    SoftBodyLandingSummary s;
    if (rows.empty() || rest_height <= 0.0f)
        return s;
    s.min_bottom_y = std::numeric_limits<float>::max();
    for (const auto& r : rows)
        s.min_bottom_y = std::min(s.min_bottom_y, r.bbox_min_y);
    size_t land = rows.size();
    for (size_t i = 0; i < rows.size() && land == rows.size(); ++i)
    {
        if (rows[i].bbox_min_y <= s.min_bottom_y + ground_gap)
            land = i;
    }
    const auto ratio = [&](size_t i)
    { return (rows[i].bbox_max_y - rows[i].bbox_min_y) / rest_height; };
    s.final_height_ratio = ratio(rows.size() - 1);
    s.final_max_speed = rows.back().max_speed;
    if (land == rows.size())
        return s;
    s.landing_time = rows[land].time;

    // Count swings: sign changes of (height - final) that leave the band
    // (hysteresis), two swings = one oscillation.
    int sign = 0;
    int swings = 0;
    float min_ratio = 1.0f;
    size_t last_out = land;
    for (size_t i = land; i < rows.size(); ++i)
    {
        const float r = ratio(i);
        min_ratio = std::min(min_ratio, r);
        const float d = r - s.final_height_ratio;
        if (std::abs(d) > band)
            last_out = i;
        if (d > band && sign <= 0)
        {
            swings += sign < 0 ? 1 : 0;
            sign = 1;
        }
        else if (d < -band && sign >= 0)
        {
            swings += sign > 0 ? 1 : 0;
            sign = -1;
        }
    }
    s.max_compression = 1.0f - min_ratio;
    s.swings = swings;
    s.oscillations = (swings + 1) / 2;
    s.settling_time = last_out + 1 < rows.size()
        ? rows[last_out + 1].time - s.landing_time
        : -1.0f;

    s.final_shape_error = rows.back().shape_error;
    size_t shape_out = land;
    for (size_t i = land; i < rows.size(); ++i)
    {
        const float e = rows[i].shape_error;
        s.peak_shape_error = std::max(s.peak_shape_error, e);
        if (e - s.final_shape_error > band)
            shape_out = i;
        if (i > land && i + 1 < rows.size() && e > rows[i - 1].shape_error &&
            e >= rows[i + 1].shape_error && e - s.final_shape_error > band)
            ++s.shape_peaks;
    }
    s.shape_settling_time = shape_out + 1 < rows.size()
        ? rows[shape_out + 1].time - s.landing_time
        : -1.0f;
    return s;
}
