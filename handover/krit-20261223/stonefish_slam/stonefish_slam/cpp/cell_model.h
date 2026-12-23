#pragma once
// Per-voxel observation model for the imaging sonar (no Python, no octree: unit-testable on its own).
// Description: docs/site/docs/methodology/mapping.md ("3D OctoMap")
//
// Forward model of one image pixel (beam b, range bin k). Its arc is the set of voxels the vertical
// aperture sweeps at that bearing and range. With m_j = 1 when voxel j holds a reflector:
//     P(pixel is a return | m) = 1 - (1 - p_fa) * prod_j (1 - p_d * m_j)
// A miss factorises over the voxels, so each unoccluded voxel gets ln(1 - p_d).
// A return, with the other voxels marginalised under their current occupancy p_j, gives voxel i
//     LR_i = [1 - (1 - p_fa)(1 - p_d) Q_i] / [1 - (1 - p_fa) Q_i],   Q_i = prod_{j != i} (1 - p_d p_j).
// p_j is the occupancy of voxel j: its stored evidence on top of the prior occupancy of a voxel
// (prior_occupancy below).

#include <cmath>
#include <cstdint>

namespace cell_model {

struct Sensor {
    double p_detect;       // P(return | one unoccluded reflecting voxel on the arc, nothing else)
    double p_false_alarm;  // P(return | no reflecting voxel on the arc)

    // The two probabilities are fixed by the configured increments, so that an arc holding a single
    // candidate voxel reproduces them exactly:
    //     miss:    ln(1 - p_d)                          = log_odds_free
    //     return:  ln([1 - (1 - p_fa)(1 - p_d)] / p_fa) = log_odds_occupied
    static Sensor from_log_odds(double log_odds_free, double log_odds_occupied) {
        const double p_detect = 1.0 - std::exp(log_odds_free);
        return {p_detect, p_detect / (std::exp(log_odds_occupied) - 1.0 + p_detect)};
    }

    double miss_log_odds() const { return std::log1p(-p_detect); }

    // q_others = prod over the other voxels of the arc of (1 - p_detect * occupancy)
    double return_log_odds(double q_others) const {
        const double a = (1.0 - p_false_alarm) * q_others;
        return std::log((1.0 - a * (1.0 - p_detect)) / (1.0 - a));
    }
};

// Prior occupancy of one voxel: with nothing known about where along a ray the first reflector lies
// within the sensor range, the chance that it lies in a given voxel.
inline double prior_occupancy(double voxel_size, double range_max) { return voxel_size / range_max; }

// Occupancy of a voxel as the sharing of a return sees it. The map stores evidence relative to the
// prior (0.5 as a stored probability = never observed), so the prior is put back here.
inline double occupancy(double stored_probability, double prior) {
    const double odds = stored_probability / (1.0 - stored_probability) * prior / (1.0 - prior);
    return odds / (1.0 + odds);
}

// Sonar frame: x forward along the beam axis, bearing about z, elevation positive towards +z.
struct Polar {
    double range, bearing, elevation;
};

inline Polar to_polar(double x, double y, double z) {
    const double range = std::sqrt(x * x + y * y + z * z);
    return {range, std::atan2(y, x), std::asin(z / range)};
}

inline void from_polar(const Polar& p, double& x, double& y, double& z) {
    const double c = std::cos(p.elevation);
    x = p.range * c * std::cos(p.bearing);
    y = p.range * c * std::sin(p.bearing);
    z = p.range * std::sin(p.elevation);
}

// Image columns: beam b looks at -fov/2 + b * fov / (num_beams - 1); every `step`-th beam is used.
struct BeamGrid {
    int num_beams;
    int step;
    double fov;  // radians

    double spacing() const { return fov / (num_beams - 1); }

    // Nearest used beam, or -1 when the bearing lies outside the sector the used beams cover.
    int nearest(double bearing) const {
        const long n = std::lround((bearing + fov / 2.0) / (spacing() * step));
        if (n < 0 || n * step > num_beams - 1) return -1;
        return static_cast<int>(n) * step;
    }
};

// Image rows: row 0 is range_max, each following row is one resolution step nearer.
struct RangeGrid {
    double range_max;
    double resolution;
    int num_rows;

    double range(int row) const { return range_max - row * resolution; }

    // Nearest row, or -1 when the range lies outside the image.
    int row(double range) const {
        const long n = std::lround((range_max - range) / resolution);
        if (n < 0 || n >= num_rows) return -1;
        return static_cast<int>(n);
    }
};

// Free-space cover of a voxel. "Free" means the whole voxel is empty, so the voxel is split into
// kSubdivision^3 sub-cells and one bit per sub-cell records that its centre has been seen empty.
// 3 per side: 0.1 m sub-cells in a 0.3 m voxel, the scale of one range bin (0.079 m).
constexpr int kSubdivision = 3;
constexpr int kSubCells = kSubdivision * kSubdivision * kSubdivision;
constexpr uint32_t kFullCover = (1u << kSubCells) - 1u;

// Voxel index (each within +-2^20) packed into one map key
inline uint64_t pack_key(int x, int y, int z) {
    const uint64_t offset = 1u << 20;
    return ((static_cast<uint64_t>(x + static_cast<int64_t>(offset)) & 0x1FFFFF) << 42) |
           ((static_cast<uint64_t>(y + static_cast<int64_t>(offset)) & 0x1FFFFF) << 21) |
           (static_cast<uint64_t>(z + static_cast<int64_t>(offset)) & 0x1FFFFF);
}

}  // namespace cell_model
