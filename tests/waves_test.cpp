#include "uvd/waves.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include "uvd/marine.hpp"

namespace {

void expect_near(double actual, double expected, const std::string& name) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-12) {
    throw std::runtime_error(name + ": expected " + std::to_string(expected) +
                             ", got " + std::to_string(actual));
  }
}

// Fixed measured UE components, not a recreation of the random generator.
// Keep the supplied omega and rounded directions rather than deriving them.
std::array<uvd::WaveComponent, 8> measured_components() {
  struct Measurement {
    double wavelength_cm;
    double amplitude_cm;
    double direction_x;
    double direction_y;
    double phase_rad;
    double omega_radps;
  };
  constexpr std::array<Measurement, 8> measured{{
      {1200, 15, 0.866025404, 0.5, 0, 2.26523018},
      {965.625, 12.65625, 0.50142228, 0.865202692, 0, 2.52521729},
      {762.5, 10.625, 0.985213665, -0.171330194, 0, 2.84173155},
      {590.625, 8.90625, 0.680438317, 0.732805361, 0, 3.22884417},
      {450, 7.5, 0.393839089, 0.919179402, 0, 3.6991055},
      {340.625, 6.40625, 0.292321115, 0.956320221, 0, 4.25172043},
      {262.5, 5.625, 0.961232034, 0.275740778, 0, 4.84326601},
      {215.625, 5.15625, 0.892582558, 0.450883995, 0, 5.34383965},
  }};
  std::array<uvd::WaveComponent, 8> components;
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const Measurement& row = measured[i];
    components[i] = {
        .omega_radps = row.omega_radps,
        .wavenumber_radpm = 2.0 * std::numbers::pi / (0.01 * row.wavelength_cm),
        .direction_ne = {-row.direction_y, row.direction_x},
        .amplitude_m = 0.01 * row.amplitude_cm,
        .phase_rad = row.phase_rad,
    };
  }
  return components;
}

void analytic_test() {
  const double pi = std::numbers::pi;
  const std::array<uvd::WaveComponent, 1> waves{{{
      .omega_radps = pi,
      .wavenumber_radpm = pi / 2.0,
      .direction_ne = {1.0, 0.0},
      .amplitude_m = 2.0,
      .phase_rad = pi / 2.0,
  }}};
  expect_near(uvd::wave_height_up_m(waves, {0, 0}, 0), 0, "phase offset");
  expect_near(uvd::wave_height_up_m(waves, {0, 0}, 0.5), 2,
              "negative time sign");
  expect_near(uvd::wave_height_up_m(waves, {1, 0}, 0), -2,
              "positive space sign");
  expect_near(uvd::wave_height_up_m(waves, {1, 7}, 0.5), 0, "cross direction");
  expect_near(uvd::wave_height_up_m(waves, {1, 0}, 2), -2, "periodicity");
  expect_near(uvd::wave_height_up_m(waves, {11, -3}, 4.5, {10, -3}, 4),
              uvd::wave_height_up_m(waves, {1, 0}, 0.5), "origin and epoch");
  // Along +North at speed omega/k = 2 m/s, phase is constant.
  expect_near(uvd::wave_height_up_m(waves, {1.6, 0}, 0.8), 0, "propagation");
}

void measured_test() {
  auto waves = measured_components();
  struct Sample {
    Eigen::Vector2d position_ne_m;
    double time_s;
    double expected_m;
  };
  // Independent reference values calculated in Python in Unreal XY centimeters
  // using X=100*East, Y=-100*North and the supplied decimal measurements.
  const std::array<Sample, 5> samples{{
      {{0, 0}, 0, 0.71875},
      {{0, 0}, 0.75, -0.39978994393185746},
      {{1.25, -2.5}, 0.75, -0.1708443197454448},
      {{-3.75, 4.125}, 2.25, -0.19430795193614372},
      {{10, -7}, 5, -0.10282691696149522},
  }};
  for (const Sample& sample : samples) {
    expect_near(
        uvd::wave_height_up_m(waves, sample.position_ne_m, sample.time_s),
        sample.expected_m, "measured fixed sample");
  }
  const Eigen::Vector2d position_ne_m{1.25, -2.5};
  const std::span<const uvd::WaveComponent> view{waves};
  expect_near(uvd::wave_height_up_m(view.first(3), position_ne_m, 0.75) +
                  uvd::wave_height_up_m(view.subspan(3), position_ne_m, 0.75),
              -0.1708443197454448, "multiple-wave superposition");
  for (uvd::WaveComponent& wave : waves) {
    wave.amplitude_m = 0;
  }
  expect_near(uvd::wave_height_up_m(waves, position_ne_m, 0.75), 0,
              "zero amplitudes");
  expect_near(uvd::wave_height_up_m({}, position_ne_m, 0.75), 0, "empty field");
}

void expect_plane(const std::optional<uvd::LocalWaterPlane>& plane,
                  double center_up_m, double forward_slope,
                  double starboard_slope, const std::string& name) {
  if (!plane) {
    throw std::runtime_error(name + ": missing plane");
  }
  expect_near(plane->center_height_up_m, center_up_m, name + " center");
  expect_near(plane->longitudinal_slope, forward_slope, name + " forward");
  expect_near(plane->lateral_slope, starboard_slope, name + " starboard");
}

void geometry_and_plane_test() {
  uvd::FossenOtterParameters parameters;
  const auto points = uvd::otter_water_sample_points_body_m(parameters);
  const uvd::WaterSamplePoints expected{
      {{1.0, -0.395}, {-1.0, -0.395}, {1.0, 0.395}, {-1.0, 0.395}}};
  for (int i = 0; i < 4; ++i) {
    expect_near(points[i].x(), expected[i].x(), "model station x");
    expect_near(points[i].y(), expected[i].y(), "model station y");
  }
  parameters.length_m = 3.0;
  parameters.pontoon_centerline_offset_m = 0.6;
  parameters.hull_cg_body_m.x() = 0.3;
  parameters.center_of_flotation_x_m = -0.4;
  const auto changed = uvd::otter_water_sample_points_body_m(parameters);
  expect_near(changed[0].x(), 1.5, "configured length, no CG shift");
  expect_near(changed[0].y(), -0.6, "configured pontoon offset");

  // Positive and negative rises, including flat water. These are exact planes,
  // not approximations to the derivative at the center of a curved wave.
  for (const Eigen::Vector2d slopes :
       {Eigen::Vector2d{0, 0}, Eigen::Vector2d{0.2, 0},
        Eigen::Vector2d{0, -0.3}, Eigen::Vector2d{0.2, -0.3},
        Eigen::Vector2d{-0.2, 0.3}}) {
    std::array<double, 4> heights;
    for (int i = 0; i < 4; ++i) {
      heights[i] = 0.7 + slopes.dot(points[i]);
    }
    expect_plane(uvd::fit_local_water_plane(points, heights), 0.7, slopes.x(),
                 slopes.y(), "affine water surface");
    // A checkerboard perturbation is orthogonal to all three design columns:
    // all four samples must contribute to this overdetermined fit.
    heights[0] += 0.1;
    heights[1] -= 0.1;
    heights[2] -= 0.1;
    heights[3] += 0.1;
    expect_plane(uvd::fit_local_water_plane(points, heights), 0.7, slopes.x(),
                 slopes.y(), "least-squares nonplanar residual");
  }

  // An asymmetric footprint distinguishes the body origin from the centroid
  // and exercises the full least-squares fit outside a symmetric rectangle.
  const uvd::WaterSamplePoints asymmetric{{{2, -1}, {0, -1}, {1, 2}, {-2, 1}}};
  std::array<double, 4> heights;
  for (int i = 0; i < 4; ++i) {
    heights[i] = 0.4 + 0.2 * asymmetric[i].x() - 0.3 * asymmetric[i].y();
  }
  expect_plane(uvd::fit_local_water_plane(asymmetric, heights), 0.4, 0.2, -0.3,
               "body-origin intercept");
}

void sampling_test() {
  const auto points =
      uvd::otter_water_sample_points_body_m(uvd::FossenOtterParameters{});
  const std::array<uvd::WaveComponent, 2> waves{{
      {.omega_radps = 0.7,
       .wavenumber_radpm = 0.8,
       .direction_ne = {1, 0},
       .amplitude_m = 0.3,
       .phase_rad = 0.2},
      {.omega_radps = 1.1,
       .wavenumber_radpm = 1.3,
       .direction_ne = {0, 1},
       .amplitude_m = 0.12,
       .phase_rad = -0.4},
  }};
  const Eigen::Vector2d center_ne_m{13, -7};
  const Eigen::Vector2d origin_ne_m{10, -9};
  constexpr double time_s = 8.5;
  constexpr double epoch_s = 7.0;
  const double pi = std::numbers::pi;
  for (double yaw_rad : {0.0, pi / 2, pi, -pi / 2, 0.63}) {
    const auto batch = uvd::sample_local_water_plane(
        waves, points, center_ne_m, yaw_rad, time_s, origin_ne_m, epoch_s);
    std::array<double, 4> expected_heights;
    for (int i = 0; i < 4; ++i) {
      const double north_m = 13 + points[i].x() * std::cos(yaw_rad) -
                             points[i].y() * std::sin(yaw_rad);
      const double east_m = -7 + points[i].x() * std::sin(yaw_rad) +
                            points[i].y() * std::cos(yaw_rad);
      expect_near(batch.samples[i].position_ne_m.x(), north_m, "sample North");
      expect_near(batch.samples[i].position_ne_m.y(), east_m, "sample East");
      expected_heights[i] =
          0.3 * std::cos(0.8 * (north_m - 10) - 0.7 * 1.5 + 0.2) +
          0.12 * std::cos(1.3 * (east_m + 9) - 1.1 * 1.5 - 0.4);
      expect_near(batch.samples[i].height_up_m, expected_heights[i],
                  "simultaneous Gerstner sample");
    }
    const auto& h = expected_heights;
    expect_plane(batch.plane, (h[0] + h[1] + h[2] + h[3]) / 4,
                 (h[0] - h[1] + h[2] - h[3]) / 4,
                 (-h[0] - h[1] + h[2] + h[3]) / (4 * 0.395),
                 "wave footprint plane at heading");
    expect_plane(uvd::sample_local_water_plane({}, points, center_ne_m, yaw_rad,
                                               time_s, origin_ne_m, epoch_s)
                     .plane,
                 0, 0, 0, "flat water at heading");
    const Eigen::Vector2d shift_m{100, -50};
    const auto shifted = uvd::sample_local_water_plane(
        waves, points, center_ne_m + shift_m, yaw_rad, time_s + 20,
        origin_ne_m + shift_m, epoch_s + 20);
    expect_plane(shifted.plane, batch.plane->center_height_up_m,
                 batch.plane->longitudinal_slope, batch.plane->lateral_slope,
                 "shared origin and epoch shift");
  }
  // Cardinal-heading convention checks independent of the trig expression.
  const auto east =
      uvd::sample_local_water_plane({}, points, center_ne_m, pi / 2, 0);
  expect_near(east.samples[0].position_ne_m.x(), 13.395,
              "east fore-port North");
  expect_near(east.samples[0].position_ne_m.y(), -6, "east fore-port East");
}

void invalid_plane_test() {
  const auto points =
      uvd::otter_water_sample_points_body_m(uvd::FossenOtterParameters{});
  const std::array<double, 4> flat{};
  const auto expect_invalid = [&](const uvd::WaterSamplePoints& geometry) {
    if (uvd::fit_local_water_plane(geometry, flat) ||
        uvd::sample_local_water_plane({}, geometry, {0, 0}, 0, 0).plane) {
      throw std::runtime_error("degenerate geometry produced a plane");
    }
  };
  expect_invalid({{{0, 0}, {0, 0}, {0, 0}, {0, 0}}});
  expect_invalid({{{-1, -2}, {0, 0}, {1, 2}, {2, 4}}});
  expect_invalid({{{1, -1e-12}, {-1, -1e-12}, {1, 1e-12}, {-1, 1e-12}}});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto nonfinite = points;
  nonfinite[0].x() = nan;
  expect_invalid(nonfinite);
  if (uvd::fit_local_water_plane(points, {0, nan, 0, 0}) ||
      uvd::sample_local_water_plane({}, points, {0, 0}, nan, 0).plane ||
      uvd::sample_local_water_plane({}, points, {0, 0}, 0, nan).plane ||
      uvd::sample_local_water_plane({}, points, {0, 0}, 0, 0, {nan, 0}).plane ||
      uvd::sample_local_water_plane({}, points, {0, 0}, 0, 0, {0, 0}, nan)
          .plane) {
    throw std::runtime_error("nonfinite input produced a plane");
  }
  for (double invalid :
       {0.0, -1.0, nan, std::numeric_limits<double>::infinity()}) {
    for (bool invalid_length : {false, true}) {
      uvd::FossenOtterParameters parameters;
      if (invalid_length) {
        parameters.length_m = invalid;
      } else {
        parameters.pontoon_centerline_offset_m = invalid;
      }
      bool rejected = false;
      try {
        uvd::otter_water_sample_points_body_m(parameters);
      } catch (const std::runtime_error&) {
        rejected = true;
      }
      if (!rejected) {
        throw std::runtime_error("invalid sample dimensions accepted");
      }
    }
  }
}

void time_alignment_test() {
  uvd::WaveTimeAlignment clock;
  constexpr double dt_s = 0.01;
  expect_near(clock.advance(0, dt_s, 0.2), 0.0,
              "alignment starts without a jump");
  for (int step = 1; step <= 200; ++step) {
    const double before = clock.time_s;
    const double after = clock.advance(step * dt_s, dt_s, 0.2);
    if (after - before < 0.75 * dt_s - 1e-12 ||
        after - before > 1.25 * dt_s + 1e-12) {
      throw std::runtime_error("wave time correction exceeded the slew bound");
    }
  }
  expect_near(clock.time_s, 2.2, "alignment converges to measured offset");
  const double paused = clock.time_s;  // No advance calls while paused.
  const double resumed = clock.advance(4.01, dt_s, 0.2);
  expect_near(resumed - paused, 1.25 * dt_s,
              "resume limits a two-second source jump");
  const double backward = clock.advance(0.0, dt_s, -10.0);
  expect_near(backward - resumed, 0.75 * dt_s,
              "no backward phase jump on a clock reset");
  expect_near(clock.advance(0.0, 0.0, 0.0), backward, "invalid dt holds phase");
  expect_near(
      clock.advance(std::numeric_limits<double>::quiet_NaN(), dt_s, 0.0),
      backward, "invalid clock holds phase");
}

void coupled_otter_test() {
  const auto waves = measured_components();
  const auto model = uvd::make_fossen_otter_model(uvd::FossenOtterParameters{});
  const auto points = uvd::otter_water_sample_points_body_m(model.parameters);
  uvd::OtterState state;
  state.body.position_ned_m.z() = 0.037712608567758;
  state.body.q_body_to_ned = {0.999915394282329, 0, -0.013007854443166792, 0};
  constexpr double dt_s = 1.0 / 120;
  Eigen::Vector3d minimum = Eigen::Vector3d::Constant(1e9);
  Eigen::Vector3d maximum = Eigen::Vector3d::Constant(-1e9);
  for (int step = 0; step < 30 * 120; ++step) {
    const auto rotation = state.body.q_body_to_ned.toRotationMatrix();
    const double yaw_rad = std::atan2(rotation(1, 0), rotation(0, 0));
    uvd::OtterEnvironment environment;
    environment.local_water_plane =
        uvd::sample_local_water_plane(waves, points,
                                      state.body.position_ned_m.head<2>(),
                                      yaw_rad, static_cast<float>(step * dt_s))
            .plane;
    if (!environment.local_water_plane) {
      throw std::runtime_error("coupled Otter plane invalid");
    }
    state =
        uvd::step_fossen_otter_rk4(state, {75, 75}, environment, model, dt_s);
    if (!uvd::is_finite(state)) {
      throw std::runtime_error("coupled Otter became nonfinite");
    }
    const auto attitude = state.body.q_body_to_ned.toRotationMatrix();
    const Eigen::Vector3d motion{
        -state.body.position_ned_m.z(),
        std::atan2(attitude(2, 1), attitude(2, 2)),
        -std::asin(std::clamp(attitude(2, 0), -1.0, 1.0))};
    minimum = minimum.cwiseMin(motion);
    maximum = maximum.cwiseMax(motion);
  }
  if (!((maximum - minimum).array() > 1e-3).all()) {
    throw std::runtime_error("coupled Otter did not respond in all three axes");
  }
  std::cout << "30 s Gerstner Otter ranges [up m, roll rad, pitch rad]: "
            << minimum.transpose() << " to " << maximum.transpose() << '\n';
}

}  // namespace

int main() {
  try {
    analytic_test();
    measured_test();
    geometry_and_plane_test();
    sampling_test();
    invalid_plane_test();
    time_alignment_test();
    coupled_otter_test();
    std::cout
        << "Wave mathematics tests passed (no Unreal runtime comparison).\n";
    return EXIT_SUCCESS;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
