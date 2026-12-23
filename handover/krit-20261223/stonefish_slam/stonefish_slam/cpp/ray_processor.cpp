#include "ray_processor.h"
#include "octree_mapping.h"
#include "cell_model.h"
#include <algorithm>
#include <stdexcept>

#ifdef _OPENMP
#include <omp.h>
#endif

// The observation model divides by these and takes logarithms of what they imply, and a NaN
// written into the octree stays there. Refuse a configuration it cannot use.
static void require_usable(const RayProcessorConfig& config) {
    if (!(config.log_odds_free < 0.0 && config.log_odds_occupied > 0.0)) {
        throw std::invalid_argument("RayProcessor needs log_odds_free < 0 < log_odds_occupied");
    }
    if (!(config.vertical_fov > 0.0 && config.horizontal_fov > 0.0)) {
        throw std::invalid_argument("RayProcessor needs a positive vertical and horizontal field of view");
    }
    if (!(config.voxel_resolution > 0.0 && config.range_resolution > 0.0 &&
          config.range_min >= 0.0 && config.range_max > config.range_min)) {
        throw std::invalid_argument("RayProcessor needs positive resolutions and range_max > range_min >= 0");
    }
    if (config.bearing_step < 1) {
        throw std::invalid_argument("RayProcessor needs bearing_step >= 1");
    }
}

// Constructor
RayProcessor::RayProcessor(
    OctreeMapping* octree,
    const RayProcessorConfig& config
)
    : octree_(octree),
      config_(config),
      half_aperture_(config.vertical_fov / 2.0)
{
    if (!octree_) {
        throw std::invalid_argument("OctreeMapping pointer cannot be null");
    }
    require_usable(config_);
}

// Set configuration
void RayProcessor::set_config(const RayProcessorConfig& config) {
    require_usable(config);
    config_ = config;
    half_aperture_ = config_.vertical_fov / 2.0;
}

// Process entire sonar image.
// Every voxel gets at most one evidence per image (model: cell_model.h, docs/site/docs/methodology/mapping.md):
//   - free:   only when the WHOLE voxel has been seen empty. Its 3x3x3 sub-cells are tested one by one against
//             the free part of the image (nearer than the first return of their beam); what was seen empty is
//             kept across images in free_cover_, and the miss is given once all 27 are covered.
//   - return: when the voxel centre falls on a return pixel, shared with the other voxels of its arc.
void RayProcessor::process_sonar_image(
    py::array_t<uint8_t> polar_image,
    const Eigen::Matrix4d& T_sonar_to_world
) {
    auto img_buf = polar_image.request();
    if (img_buf.ndim != 2) {
        throw std::runtime_error("Polar image must be 2D array (num_range_bins × num_beams)");
    }
    const int num_range_bins = img_buf.shape[0];
    const int num_beams = img_buf.shape[1];
    const uint8_t* img = static_cast<const uint8_t*>(img_buf.ptr);
    if (num_beams < 2) {
        throw std::runtime_error("Polar image needs at least two beams");
    }
    if (!T_sonar_to_world.allFinite()) {
        throw std::runtime_error("Sonar pose is not finite");
    }

    const double res = config_.voxel_resolution;
    const cell_model::Sensor sensor =
        cell_model::Sensor::from_log_odds(config_.log_odds_free, config_.log_odds_occupied);
    const cell_model::BeamGrid beams{num_beams, config_.bearing_step, config_.horizontal_fov * M_PI / 180.0};
    const cell_model::RangeGrid ranges{config_.range_max, config_.range_resolution, num_range_bins};
    const double prior = cell_model::prior_occupancy(res, config_.range_max);

    // Per used beam: row of the nearest return. A beam without any return keeps row 0, which makes
    // every nearer row free space: a beam with no return is read as empty out to range_max.
    std::vector<int> first_return_row(num_beams, 0);
    double reach = 0.0;       // farthest range at which any used beam carries evidence
    double free_reach = 0.0;  // farthest range at which any used beam still sees water (its first return)
    for (int b = 0; b < num_beams; b += config_.bearing_step) {
        int nearest = -1, farthest = -1;
        for (int row = num_range_bins - 1; row >= 0; --row) {
            if (img[row * num_beams + b] > config_.intensity_threshold) {
                if (nearest < 0) nearest = row;
                farthest = row;
            }
        }
        if (nearest < 0) {
            reach = config_.range_max;
            free_reach = config_.range_max;
        } else {
            first_return_row[b] = nearest;
            free_reach = std::max(free_reach, ranges.range(nearest));
            reach = std::max(reach, ranges.range(farthest));
        }
    }

    // Per beam: the range of its first return, beyond which it sees no water (range_max without a return)
    std::vector<double> free_limit(num_beams, 0.0);
    for (int b = 0; b < num_beams; b += config_.bearing_step) free_limit[b] = ranges.range(first_return_row[b]);
    const double beam_unit = beams.spacing() * beams.step;
    const long last_used_beam = (num_beams - 1) / beams.step;

    const Eigen::Matrix3d rotation = T_sonar_to_world.block<3, 3>(0, 0);
    const Eigen::Vector3d sonar_origin_world = T_sonar_to_world.block<3, 1>(0, 3);
    const double sin_aperture = std::sin(half_aperture_);

    // Sub-cell centres relative to the voxel centre, in the sonar frame
    constexpr int n_sub = cell_model::kSubdivision;
    std::array<Eigen::Vector3d, cell_model::kSubCells> sub_offset;
    for (int i = 0; i < n_sub; ++i) {
        for (int j = 0; j < n_sub; ++j) {
            for (int k = 0; k < n_sub; ++k) {
                const Eigen::Vector3d offset_world =
                    (Eigen::Vector3d(i, j, k).array() + 0.5) / n_sub * res - 0.5 * res;
                sub_offset[(i * n_sub + j) * n_sub + k] = rotation.transpose() * offset_world;
            }
        }
    }
    const double half_diagonal = 0.5 * std::sqrt(3.0) * res;
    // Voxel centre to its farthest sub-cell centre
    const double sub_cell_reach = (0.5 - 0.5 / n_sub) * std::sqrt(3.0) * res;

    // True when the point (sonar frame) lies in the free part of the image
    auto seen_empty = [&](const Eigen::Vector3d& p) {
        const double range = p.norm();
        if (range <= config_.range_min || std::abs(p.z()) > range * sin_aperture) return false;
        const int beam = beams.nearest(std::atan2(p.y(), p.x()));
        if (beam < 0) return false;
        const int row = ranges.row(range);
        return row >= 0 && row > first_return_row[beam];
    };

    // Voxel index box around the field of view out to `reach`
    Eigen::Vector3d box_min = sonar_origin_world, box_max = sonar_origin_world;
    const double half_sector = beams.fov / 2.0 + beams.spacing() * config_.bearing_step / 2.0;
    for (int i = 0; i <= 64; ++i) {
        for (int j = 0; j <= 8; ++j) {
            Eigen::Vector3d corner;
            cell_model::from_polar({reach, -half_sector + 2.0 * half_sector * i / 64,
                                    -half_aperture_ + 2.0 * half_aperture_ * j / 8},
                                   corner.x(), corner.y(), corner.z());
            corner = rotation * corner + sonar_origin_world;
            box_min = box_min.cwiseMin(corner);
            box_max = box_max.cwiseMax(corner);
        }
    }
    const Eigen::Vector3i key_min = (box_min / res).array().floor().cast<int>() - 1;
    const Eigen::Vector3i key_max = (box_max / res).array().floor().cast<int>() + 1;

    struct CellEvidence {
        Eigen::Vector3i key;
        double log_odds;
        double intensity;
    };
    struct CoverUpdate {
        uint64_t key;
        uint32_t bits;
    };
    int num_threads = 1;
#ifdef _OPENMP
    num_threads = omp_get_max_threads();
#endif
    std::vector<std::vector<CellEvidence>> thread_evidence(num_threads);
    std::vector<std::vector<CoverUpdate>> thread_cover(num_threads);

    {
        // The loop reads the octree and free_cover_ and writes to neither.
        py::gil_scoped_release release;

#ifdef _OPENMP
        #pragma omp parallel for schedule(dynamic)
#endif
        for (int kx = key_min.x(); kx <= key_max.x(); ++kx) {
            int tid = 0;
#ifdef _OPENMP
            tid = omp_get_thread_num();
#endif
            std::vector<CellEvidence>& evidence = thread_evidence[tid];
            std::vector<CoverUpdate>& cover = thread_cover[tid];
            std::vector<Eigen::Vector3i> arc_keys;

            for (int ky = key_min.y(); ky <= key_max.y(); ++ky) {
                for (int kz = key_min.z(); kz <= key_max.z(); ++kz) {
                    const Eigen::Vector3i key(kx, ky, kz);
                    const Eigen::Vector3d centre_world = (key.cast<double>().array() + 0.5) * res;
                    const Eigen::Vector3d centre = rotation.transpose() * (centre_world - sonar_origin_world);
                    const double centre_range = centre.norm();

                    // No part of the voxel can be in view: skip
                    if (centre_range > reach + half_diagonal) continue;
                    if (std::abs(centre.z()) > centre_range * sin_aperture + half_diagonal) continue;

                    // Free cover: which sub-cells this image sees empty
                    const uint64_t packed = cell_model::pack_key(kx, ky, kz);
                    uint32_t before = 0u;
                    uint32_t now = 0u;
                    // Can any sub-cell be seen empty? Every sub-cell centre is within sub_cell_reach of the
                    // voxel centre, which bounds its range, its height and the beams it can fall on. Only a
                    // voxel that passes these bounds needs its cover read and its 27 sub-cells tested.
                    bool may_see_empty = centre_range - sub_cell_reach <= free_reach &&
                        std::abs(centre.z()) - sub_cell_reach <= (centre_range + sub_cell_reach) * sin_aperture;
                    const double horizontal = std::hypot(centre.x(), centre.y());
                    if (may_see_empty && horizontal > sub_cell_reach) {
                        const double bearing = std::atan2(centre.y(), centre.x());
                        const double spread = std::asin(sub_cell_reach / horizontal) + 1e-9;
                        const long lowest = std::lround((bearing - spread + beams.fov / 2.0) / beam_unit);
                        const long highest = std::lround((bearing + spread + beams.fov / 2.0) / beam_unit);
                        if (highest < 0 || lowest > last_used_beam) {
                            may_see_empty = false;  // wholly outside the sector
                        } else {
                            double limit = 0.0;
                            for (long n = std::max(lowest, 0L); n <= std::min(highest, last_used_beam); ++n) {
                                limit = std::max(limit, free_limit[n * beams.step]);
                            }
                            may_see_empty = centre_range - sub_cell_reach <= limit;  // else: behind the first returns
                        }
                    }
                    if (may_see_empty) {
                        const auto known = free_cover_.find(packed);
                        before = known == free_cover_.end() ? 0u : known->second;
                        for (int s = 0; s < cell_model::kSubCells; ++s) {
                            if (seen_empty(centre + sub_offset[s])) {
                                now |= 1u << s;
                                if (before == cell_model::kFullCover) break;  // one is enough to know it was looked at
                            }
                        }
                    }
                    if (now & ~before) cover.push_back({packed, now});

                    double log_odds;
                    double intensity;
                    if (now != 0u && (before | now) == cell_model::kFullCover) {
                        // The whole voxel has been seen empty, part of it by this image: one miss
                        log_odds = sensor.miss_log_odds();
                        intensity = 1.0;
                    } else {
                        // A return at the voxel centre, shared with the other voxels on its arc
                        const cell_model::Polar polar = cell_model::to_polar(centre.x(), centre.y(), centre.z());
                        if (polar.range <= config_.range_min || polar.range > reach) continue;
                        if (std::abs(polar.elevation) > half_aperture_) continue;
                        const int beam = beams.nearest(polar.bearing);
                        if (beam < 0) continue;
                        const int row = ranges.row(polar.range);
                        if (row < 0 || row > first_return_row[beam]) continue;
                        const uint8_t pixel = img[row * num_beams + beam];
                        if (pixel <= config_.intensity_threshold) continue;  // shadow: no evidence

                        double q_others = 1.0;
                        arc_keys.clear();
                        const int steps = static_cast<int>(
                            std::ceil(2.0 * half_aperture_ * polar.range / (0.5 * res)));
                        for (int e = 0; e <= steps; ++e) {
                            Eigen::Vector3d point;
                            cell_model::from_polar({polar.range, polar.bearing,
                                                    -half_aperture_ + 2.0 * half_aperture_ * e / steps},
                                                   point.x(), point.y(), point.z());
                            point = rotation * point + sonar_origin_world;
                            const Eigen::Vector3i other = (point / res).array().floor().cast<int>();
                            if (other == key ||
                                std::find(arc_keys.begin(), arc_keys.end(), other) != arc_keys.end()) {
                                continue;
                            }
                            arc_keys.push_back(other);
                            q_others *= 1.0 - sensor.p_detect * cell_model::occupancy(
                                octree_->query_cell(point.x(), point.y(), point.z()), prior);
                        }
                        log_odds = sensor.return_log_odds(q_others);
                        intensity = static_cast<double>(pixel);
                    }

                    if (config_.use_range_weighting) {
                        log_odds *= std::exp(-config_.lambda_decay * centre_range / config_.range_max);
                    }
                    evidence.push_back({key, log_odds, intensity});
                }
            }
        }
    }  // GIL reacquired here

    for (const auto& cover : thread_cover) {
        for (const auto& update : cover) free_cover_[update.key] |= update.bits;
    }

    size_t count = 0;
    for (const auto& evidence : thread_evidence) count += evidence.size();
    if (count == 0) return;

    py::array_t<double> points_np(std::vector<py::ssize_t>{static_cast<py::ssize_t>(count), 3});
    py::array_t<double> log_odds_np(static_cast<py::ssize_t>(count));
    py::array_t<double> intensities_np(static_cast<py::ssize_t>(count));
    py::array_t<double> origin_np(static_cast<py::ssize_t>(3));
    double* points_ptr = static_cast<double*>(points_np.request().ptr);
    double* log_odds_ptr = static_cast<double*>(log_odds_np.request().ptr);
    double* intensities_ptr = static_cast<double*>(intensities_np.request().ptr);
    double* origin_ptr = static_cast<double*>(origin_np.request().ptr);

    size_t i = 0;
    for (const auto& evidence : thread_evidence) {
        for (const auto& cell : evidence) {
            points_ptr[i * 3 + 0] = (cell.key.x() + 0.5) * res;
            points_ptr[i * 3 + 1] = (cell.key.y() + 0.5) * res;
            points_ptr[i * 3 + 2] = (cell.key.z() + 0.5) * res;
            log_odds_ptr[i] = cell.log_odds;
            intensities_ptr[i] = cell.intensity;
            ++i;
        }
    }
    origin_ptr[0] = sonar_origin_world[0];
    origin_ptr[1] = sonar_origin_world[1];
    origin_ptr[2] = sonar_origin_world[2];

    // Single batch insert to octree; the intensity-weighted methods take the intensity as well
    if (config_.update_method == 1 || config_.update_method == 2) {
        octree_->insert_point_cloud_with_intensity_and_logodds(
            points_np, intensities_np, log_odds_np, origin_np
        );
    } else {
        octree_->insert_point_cloud(points_np, log_odds_np, origin_np);
    }
}

// Forget which parts of which voxels were seen empty (call together with clearing the octree)
void RayProcessor::clear_free_cover() {
    free_cover_.clear();
}

// Compute first hit range map
std::vector<double> RayProcessor::compute_first_hit_map(
    const py::array_t<uint8_t>& polar_image
) const {
    // Extract image dimensions
    auto img_buf = polar_image.request();
    if (img_buf.ndim != 2) {
        throw std::runtime_error("Polar image must be 2D array (num_range_bins × num_beams)");
    }

    int num_range_bins = img_buf.shape[0];
    int num_beams = img_buf.shape[1];
    const uint8_t* img_ptr = static_cast<const uint8_t*>(img_buf.ptr);

    // Initialize with range_max (no hit by default)
    std::vector<double> first_hit_map(num_beams, config_.range_max);

    // Process each bearing
    for (int b_idx = 0; b_idx < num_beams; ++b_idx) {
        // Find first hit from near to far (closest object first)
        // FLS convention: row 0 = far, row max = near
        // So we iterate from row max (near) to row 0 (far)
        for (int r_idx = num_range_bins - 1; r_idx >= 0; --r_idx) {
            uint8_t intensity = img_ptr[r_idx * num_beams + b_idx];

            if (intensity > config_.intensity_threshold) {
                // Calculate horizontal range
                first_hit_map[b_idx] = config_.range_max - r_idx * config_.range_resolution;
                break;
            }
        }
    }

    return first_hit_map;
}

// Generate hit map visualization image
py::array_t<uint8_t> RayProcessor::generate_hit_map_visualization(
    const py::array_t<uint8_t>& polar_image
) const {
    // Extract image dimensions
    auto img_buf = polar_image.request();
    if (img_buf.ndim != 2) {
        throw std::runtime_error("Polar image must be 2D array (num_range_bins × num_beams)");
    }

    int num_range_bins = img_buf.shape[0];
    int num_beams = img_buf.shape[1];
    const uint8_t* img_ptr = static_cast<const uint8_t*>(img_buf.ptr);

    // Compute first_hit_map (same as actual voxel update)
    std::vector<double> first_hit_map = compute_first_hit_map(polar_image);

    // Create RGB image (num_range_bins x num_beams x 3)
    py::array_t<uint8_t> vis_image({num_range_bins, num_beams, 3});
    auto vis_buf = vis_image.mutable_unchecked<3>();

    // Process each bearing
    for (int b_idx = 0; b_idx < num_beams; ++b_idx) {
        double first_hit_range = first_hit_map[b_idx];

        // Process each range bin (per pixel, every beam: a picture of the image, not of the voxel update)
        for (int r_idx = 0; r_idx < num_range_bins; ++r_idx) {
            uint8_t pixel_intensity = img_ptr[r_idx * num_beams + b_idx];

            // Calculate range (FLS convention: row 0 = far, row max = near)
            double range_m = config_.range_max - r_idx * config_.range_resolution;

            uint8_t r = 0, g = 0, b = 0;

            // Skip invalid range → Black (0, 0, 0)
            if (range_m <= config_.range_min || range_m > config_.range_max) {
                // Keep black
            } else {
                // return / shadow / free by pixel, as process_sonar_image reads them before it works per voxel
                bool is_hit = (pixel_intensity > config_.intensity_threshold);
                bool is_shadow = (!is_hit && range_m >= first_hit_range);

                // Check if this is the first hit
                // First hit is the range bin closest to first_hit_range
                bool is_first_hit = is_hit &&
                    std::abs(range_m - first_hit_range) < config_.range_resolution;

                if (is_first_hit) {
                    // Red: First hit
                    r = 255; g = 0; b = 0;
                } else if (is_hit) {
                    // Yellow: Occupied (hit but not first)
                    r = 255; g = 255; b = 0;
                } else if (is_shadow) {
                    // Blue: Shadow region (behind first hit)
                    r = 0; g = 0; b = 255;
                } else {
                    // Green: Free space
                    r = 0; g = 255; b = 0;
                }
            }

            vis_buf(r_idx, b_idx, 0) = r;
            vis_buf(r_idx, b_idx, 1) = g;
            vis_buf(r_idx, b_idx, 2) = b;
        }
    }

    return vis_image;
}

// Pybind11 module definition
PYBIND11_MODULE(ray_processor, m) {
    m.doc() = "High-performance sonar ray processor for 3D mapping";

    // RayProcessorConfig struct
    py::class_<RayProcessorConfig>(m, "RayProcessorConfig")
        .def(py::init<>())
        .def_readwrite("range_max", &RayProcessorConfig::range_max)
        .def_readwrite("range_min", &RayProcessorConfig::range_min)
        .def_readwrite("range_resolution", &RayProcessorConfig::range_resolution)
        .def_readwrite("vertical_fov", &RayProcessorConfig::vertical_fov)
        .def_readwrite("horizontal_fov", &RayProcessorConfig::horizontal_fov)
        .def_readwrite("log_odds_occupied", &RayProcessorConfig::log_odds_occupied)
        .def_readwrite("log_odds_free", &RayProcessorConfig::log_odds_free)
        .def_readwrite("use_range_weighting", &RayProcessorConfig::use_range_weighting)
        .def_readwrite("lambda_decay", &RayProcessorConfig::lambda_decay)
        .def_readwrite("voxel_resolution", &RayProcessorConfig::voxel_resolution)
        .def_readwrite("bearing_step", &RayProcessorConfig::bearing_step)
        .def_readwrite("intensity_threshold", &RayProcessorConfig::intensity_threshold)
        .def_readwrite("update_method", &RayProcessorConfig::update_method);

    // RayProcessor class
    py::class_<RayProcessor>(m, "RayProcessor")
        // keep_alive<1, 2>: RayProcessor holds the OctreeMapping as a
        // non-owning raw pointer, so without this the Python-side octree can be
        // garbage collected while the processor still points at it and
        // process_sonar_image becomes a use-after-free.
        .def(py::init<OctreeMapping*, const RayProcessorConfig&>(),
             py::keep_alive<1, 2>(),
             py::arg("octree"),
             py::arg("config"),
             "Initialize ray processor with octree and configuration")
        .def("process_sonar_image",
             &RayProcessor::process_sonar_image,
             py::arg("polar_image"),
             py::arg("T_sonar_to_world"),
             "Process entire sonar polar image and update octree\n\n"
             "Args:\n"
             "    polar_image: 2D NumPy array (num_range_bins × num_beams), uint8\n"
             "    T_sonar_to_world: 4×4 transformation matrix (sonar → world frame)")
        .def("compute_first_hit_map",
             &RayProcessor::compute_first_hit_map,
             py::arg("polar_image"),
             "Compute first hit range for each bearing\n\n"
             "Args:\n"
             "    polar_image: 2D NumPy array (num_range_bins × num_beams), uint8\n"
             "Returns:\n"
             "    List of first hit ranges (meters) for each bearing")
        .def("generate_hit_map_visualization",
             &RayProcessor::generate_hit_map_visualization,
             py::arg("polar_image"),
             "Generate hit map visualization image with same logic as actual voxel update\n\n"
             "Args:\n"
             "    polar_image: 2D NumPy array (num_range_bins × num_beams), uint8\n"
             "Returns:\n"
             "    RGB image (num_range_bins × num_beams × 3), uint8\n"
             "Color codes:\n"
             "    Black (0,0,0): Invalid range\n"
             "    Red (255,0,0): First hit\n"
             "    Yellow (255,255,0): Occupied (hit but not first)\n"
             "    Green (0,255,0): Free space\n"
             "    Blue (0,0,255): Shadow region")
        .def("clear_free_cover",
             &RayProcessor::clear_free_cover,
             "Forget which parts of which voxels were seen empty (call when the octree is cleared)")
        .def("set_config",
             &RayProcessor::set_config,
             py::arg("config"),
             "Update configuration parameters")
        .def("get_config",
             &RayProcessor::get_config,
             "Get current configuration");
}
