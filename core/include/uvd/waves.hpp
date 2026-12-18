#ifndef UNREALVEHICLEDYNAMICS_CORE_INCLUDE_UVD_WAVES_HPP_
#define UNREALVEHICLEDYNAMICS_CORE_INCLUDE_UVD_WAVES_HPP_

#include <Eigen/Core>
#include <array>
#include <optional>
#include <span>

namespace uvd {

struct WaveComponent {
  double omega_radps{};
  double wavenumber_radpm{};
  // Propagation vector in North/East axes. Preserve imported values; do not
  // renormalize rounded Unreal directions. Unreal XY (dx,dy) maps to (-dy,dx).
  Eigen::Vector2d direction_ne = Eigen::Vector2d::Zero();
  double amplitude_m{};
  // Added to k*d.dot(position-origin) - omega*(time-epoch).
  double phase_rad{};
};

// Raw upward-positive elevation relative to the mean surface, in meters.
// Inputs must be finite, with nonnegative frequency/wavenumber/amplitude and
// a unit propagation direction (up to import rounding). No normalization,
// dispersion inference, attenuation, tile blending, or clock access occurs.
double wave_height_up_m(
    std::span<const WaveComponent> components,
    const Eigen::Vector2d& position_ne_m, double time_s,
    const Eigen::Vector2d& origin_ne_m = Eigen::Vector2d::Zero(),
    double epoch_s = 0.0) noexcept;

struct FossenOtterParameters;
using WaterSamplePoints = std::array<Eigen::Vector2d, 4>;

// Horizontal FRD offsets from the midships body origin, not the CG or center
// of flotation. Order: fore-port, aft-port, fore-starboard, aft-starboard.
// Stations are x=+/-length/2 on y=+/-pontoon_centerline_offset. Throws for
// nonpositive/nonfinite dimensions; these are sampling stations, not forces.
WaterSamplePoints otter_water_sample_points_body_m(
    const FossenOtterParameters& parameters);

// eta_up(x,y) = center_height_up_m + longitudinal_slope*x + lateral_slope*y.
// x is forward, y is starboard in the yaw-aligned horizontal body frame.
// Slopes are dimensionless rises (upward meters per horizontal meter), not
// Euler angles. Center is the boat body origin, not the sample centroid.
struct LocalWaterPlane {
  double center_height_up_m{};
  double longitudinal_slope{};
  double lateral_slope{};
};

// Equal-weight least squares over all four heights. Returns no plane for
// nonfinite data, coincident/collinear points, or numerically deficient rank.
std::optional<LocalWaterPlane> fit_local_water_plane(
    const WaterSamplePoints& sample_points_body_m,
    const std::array<double, 4>& heights_up_m) noexcept;

struct WaterPointSample {
  Eigen::Vector2d position_ne_m = Eigen::Vector2d::Zero();
  double height_up_m{};
};

struct FourPointWaterSample {
  std::array<WaterPointSample, 4> samples;
  // An absent plane invalidates the batch; do not use it as flat water.
  std::optional<LocalWaterPlane> plane;
};

// Yaw-only projection: N=N0+cos(yaw)*x-sin(yaw)*y,
// E=E0+sin(yaw)*x+cos(yaw)*y. Positive yaw turns North toward East.
// All four raw wave elevations share the supplied time, origin, and epoch.
// Boat position and wave origin must use the same local NE frame. No mean
// water datum, roll/pitch projection, attenuation, or clock lookup is applied.
FourPointWaterSample sample_local_water_plane(
    std::span<const WaveComponent> components,
    const WaterSamplePoints& sample_points_body_m,
    const Eigen::Vector2d& boat_position_ne_m, double yaw_rad, double time_s,
    const Eigen::Vector2d& origin_ne_m = Eigen::Vector2d::Zero(),
    double epoch_s = 0.0) noexcept;

// Optional runtime clock correction. Caller supplies a measured water-minus-
// original-time offset; this type never reads a clock. Owned by the physics
// thread. Each active step advances by 0.75..1.25*dt, even after a pause or a
// discontinuous source clock. No calls while paused means phase stays frozen.
struct WaveTimeAlignment {
  double time_s{};
  bool initialized{};
  double advance(double original_time_s, double dt_s,
                 double measured_offset_s) noexcept;
};

}  // namespace uvd

#endif  // UNREALVEHICLEDYNAMICS_CORE_INCLUDE_UVD_WAVES_HPP_
