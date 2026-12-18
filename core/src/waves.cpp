#include "uvd/waves.hpp"

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "uvd/marine.hpp"

namespace uvd {

double WaveTimeAlignment::advance(double original_time_s, double dt_s,
                                  double measured_offset_s) noexcept {
  if (!std::isfinite(original_time_s) || !std::isfinite(dt_s) || dt_s <= 0.0 ||
      !std::isfinite(measured_offset_s)) {
    return time_s;
  }
  if (!initialized) {
    time_s = original_time_s;
    initialized = true;
    return time_s;
  }
  const double nominal_s = time_s + dt_s;
  const double maximum_adjustment_s = 0.25 * dt_s;
  time_s =
      nominal_s + std::clamp(original_time_s + measured_offset_s - nominal_s,
                             -maximum_adjustment_s, maximum_adjustment_s);
  return time_s;
}

double wave_height_up_m(std::span<const WaveComponent> components,
                        const Eigen::Vector2d& position_ne_m, double time_s,
                        const Eigen::Vector2d& origin_ne_m,
                        double epoch_s) noexcept {
  const Eigen::Vector2d relative_position_ne_m = position_ne_m - origin_ne_m;
  const double elapsed_s = time_s - epoch_s;
  double height_up_m = 0.0;
  for (const WaveComponent& wave : components) {
    const double phase_rad =
        wave.wavenumber_radpm * wave.direction_ne.dot(relative_position_ne_m) -
        wave.omega_radps * elapsed_s + wave.phase_rad;
    height_up_m += wave.amplitude_m * std::cos(phase_rad);
  }
  return height_up_m;
}

WaterSamplePoints otter_water_sample_points_body_m(
    const FossenOtterParameters& parameters) {
  const double half_length_m = 0.5 * parameters.length_m;
  const double offset_m = parameters.pontoon_centerline_offset_m;
  if (!std::isfinite(half_length_m) || half_length_m <= 0.0 ||
      !std::isfinite(offset_m) || offset_m <= 0.0) {
    throw std::runtime_error(
        "Otter water sample dimensions must be positive and finite");
  }
  return {{{half_length_m, -offset_m},
           {-half_length_m, -offset_m},
           {half_length_m, offset_m},
           {-half_length_m, offset_m}}};
}

std::optional<LocalWaterPlane> fit_local_water_plane(
    const WaterSamplePoints& sample_points_body_m,
    const std::array<double, 4>& heights_up_m) noexcept {
  Eigen::Matrix<double, 4, 2> points_body_m;
  Eigen::Vector4d heights;
  for (int i = 0; i < 4; ++i) {
    points_body_m.row(i) = sample_points_body_m[i].transpose();
    heights(i) = heights_up_m[i];
  }
  if (!points_body_m.allFinite() || !heights.allFinite()) {
    return std::nullopt;
  }

  // Center and use one common length scale to avoid world-coordinate normal
  // equations and retain a rank check sensitive to very thin footprints.
  const Eigen::Vector2d centroid_body_m = points_body_m.colwise().mean();
  const Eigen::Matrix<double, 4, 2> centered_body_m =
      points_body_m.rowwise() - centroid_body_m.transpose();
  const double scale_m = centered_body_m.cwiseAbs().maxCoeff();
  if (!std::isfinite(scale_m) || scale_m <= 0.0) {
    return std::nullopt;
  }
  Eigen::Matrix<double, 4, 3> design;
  design.col(0).setOnes();
  design.rightCols<2>() = centered_body_m / scale_m;
  Eigen::ColPivHouseholderQR<Eigen::Matrix<double, 4, 3>> qr(design);
  // Relative pivot threshold after scaling; reject ill-conditioned geometry
  // instead of supplying an arbitrary zero slope for an unresolved axis.
  qr.setThreshold(1e-10);
  if (qr.rank() != 3) {
    return std::nullopt;
  }
  const double mean_height_up_m = heights.mean();
  const Eigen::Vector3d coefficients =
      qr.solve((heights.array() - mean_height_up_m).matrix());
  const Eigen::Vector2d slopes = coefficients.tail<2>() / scale_m;
  const double center_height_up_m =
      mean_height_up_m + coefficients(0) - slopes.dot(centroid_body_m);
  if (!slopes.allFinite() || !std::isfinite(center_height_up_m)) {
    return std::nullopt;
  }
  return LocalWaterPlane{.center_height_up_m = center_height_up_m,
                         .longitudinal_slope = slopes.x(),
                         .lateral_slope = slopes.y()};
}

FourPointWaterSample sample_local_water_plane(
    std::span<const WaveComponent> components,
    const WaterSamplePoints& sample_points_body_m,
    const Eigen::Vector2d& boat_position_ne_m, double yaw_rad, double time_s,
    const Eigen::Vector2d& origin_ne_m, double epoch_s) noexcept {
  FourPointWaterSample result;
  if (!boat_position_ne_m.allFinite() || !origin_ne_m.allFinite() ||
      !std::isfinite(yaw_rad) || !std::isfinite(time_s) ||
      !std::isfinite(epoch_s)) {
    return result;
  }
  const double cos_yaw = std::cos(yaw_rad);
  const double sin_yaw = std::sin(yaw_rad);
  Eigen::Matrix2d horizontal_body_to_ne;
  horizontal_body_to_ne << cos_yaw, -sin_yaw, sin_yaw, cos_yaw;
  std::array<double, 4> heights_up_m;
  for (int i = 0; i < 4; ++i) {
    WaterPointSample& sample = result.samples[i];
    sample.position_ne_m =
        boat_position_ne_m + horizontal_body_to_ne * sample_points_body_m[i];
    if (!sample.position_ne_m.allFinite()) {
      return result;
    }
    sample.height_up_m = wave_height_up_m(components, sample.position_ne_m,
                                          time_s, origin_ne_m, epoch_s);
    heights_up_m[i] = sample.height_up_m;
  }
  result.plane = fit_local_water_plane(sample_points_body_m, heights_up_m);
  return result;
}

}  // namespace uvd
