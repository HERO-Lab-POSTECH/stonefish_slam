#pragma once

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <Eigen/Dense>
#include <vector>
#include <array>
#include <cmath>
#include <memory>
#include <cstdint>
#include <unordered_map>

namespace py = pybind11;

// Forward declarations
class OctreeMapping;

/**
 * @brief Configuration for sonar ray processing
 *
 * Sonar geometry, the two log-odds increments the observation model is built from,
 * the range weighting, and the update method handed on to the octree.
 */
struct RayProcessorConfig {
    // Range parameters
    double range_max;                   // Maximum sonar range (m)
    double range_min;                   // Minimum valid range (m)
    double range_resolution;            // Range bin resolution (m)

    // Angular parameters
    double vertical_fov;           // Vertical beam aperture (radians)
    double horizontal_fov;              // Horizontal field of view (degrees)

    // Log-odds parameters
    double log_odds_occupied;           // Log-odds update for occupied voxels (default: 0.5)
    double log_odds_free;               // Log-odds update for free space (default: -5.0)

    // Weighting parameters
    bool use_range_weighting;           // Enable range-based weighting
    double lambda_decay;                // Exponential decay factor for range weighting

    // Processing parameters
    double voxel_resolution;            // Voxel size (m)
    int bearing_step;                   // Bearing sampling step (e.g., 2 = every 2nd bearing)
    uint8_t intensity_threshold;        // Intensity threshold for detection (0-255)

    // Update method parameters
    int update_method;                  // 0=LOG_ODDS, 1=WEIGHTED_AVG, 2=IWLO

    // Constructor with default values
    RayProcessorConfig()
        : range_max(40.0),
          range_min(0.5),
          range_resolution(0.06),
          vertical_fov(20.0 * M_PI / 180.0),
          horizontal_fov(130.0),
          log_odds_occupied(0.5),
          log_odds_free(-5.0),  // Strong free space clearing (balanced with occupied)
          use_range_weighting(true),
          lambda_decay(2.0),
          voxel_resolution(0.2),
          bearing_step(2),
          intensity_threshold(30),
          update_method(0)
    {}
};

/**
 * @brief High-performance sonar ray processor for 3D mapping
 *
 * Turns one sonar polar image into at most one piece of evidence per voxel and hands
 * the batch to the octree (observation model: cell_model.h, docs: methodology/mapping.md):
 * - free:   a voxel gets a miss once all of its 3x3x3 sub-cells have been seen empty,
 *           i.e. nearer than the first return of their beam; what was seen empty is
 *           remembered across images (free_cover_)
 * - return: a voxel whose centre falls on a return pixel shares that return with the
 *           other voxels on the same vertical arc
 * - range weighting scales both; the octree applies the update method (log-odds, IWLO)
 *
 * One C++ call per image, OpenMP over the voxel box around the field of view, the GIL
 * released while the octree is only read.
 */
class RayProcessor {
public:
    /**
     * @brief Constructor
     * @param octree Pointer to OctreeMapping instance (must remain valid)
     * @param config Processing configuration
     */
    RayProcessor(
        OctreeMapping* octree,
        const RayProcessorConfig& config
    );

    /**
     * @brief Process entire sonar polar image
     *
     * Main entry point from Python. Processes all bearings and updates octree.
     *
     * @param polar_image 2D NumPy array (num_range_bins × num_beams), uint8
     * @param T_sonar_to_world 4×4 transformation matrix (sonar → world frame)
     *
     * Example usage from Python:
     *   processor = RayProcessor(octree, config)
     *   processor.process_sonar_image(polar_img, T_sonar_world)
     */
    void process_sonar_image(
        py::array_t<uint8_t> polar_image,
        const Eigen::Matrix4d& T_sonar_to_world
    );

    /**
     * @brief Forget which parts of which voxels were seen empty
     *
     * The free-space cover belongs to the map: call this whenever the octree is cleared.
     */
    void clear_free_cover();

    /**
     * @brief Update configuration parameters
     * @param config New configuration
     */
    void set_config(const RayProcessorConfig& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    RayProcessorConfig get_config() const { return config_; }

    /**
     * @brief Compute first hit range map from polar image
     *
     * For each bearing, find the first range bin with intensity above threshold
     * and compute its horizontal range in meters.
     *
     * @param polar_image 2D NumPy array (num_range_bins × num_beams), uint8
     * @return Vector of first hit ranges (one per bearing, in meters)
     */
    std::vector<double> compute_first_hit_map(
        const py::array_t<uint8_t>& polar_image
    ) const;

    /**
     * @brief Generate hit map visualization image
     *
     * Creates RGB visualization image with same logic as actual voxel update
     * (process_sonar_image). Each pixel is colored based on:
     * - Black (0, 0, 0): Invalid range
     * - Red (255, 0, 0): First hit
     * - Yellow (255, 255, 0): Occupied (hit but not first)
     * - Green (0, 255, 0): Free space
     * - Blue (0, 0, 255): Shadow region
     *
     * @param polar_image 2D NumPy array (num_range_bins × num_beams), uint8
     * @return RGB image (num_range_bins × num_beams × 3), uint8
     */
    py::array_t<uint8_t> generate_hit_map_visualization(
        const py::array_t<uint8_t>& polar_image
    ) const;

private:
    // External dependencies (non-owning pointers)
    OctreeMapping* octree_;     // Octree for voxel updates

    // Configuration
    RayProcessorConfig config_;

    // Free-space cover: voxel key -> one bit per sub-cell already seen empty (cell_model.h)
    std::unordered_map<uint64_t, uint32_t> free_cover_;

    // Cached values for performance
    double half_aperture_;      // Cached vertical_fov / 2
};
