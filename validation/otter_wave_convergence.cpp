// Offline experiment: refresh the plane once per outer step and call the
// existing integrator. Substeps deliberately retain that same plane.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "config.hpp"
#include "uvd/waves.hpp"

namespace {
constexpr double kOffsetS = 0.2;
constexpr int kOutputHz = 120;

double reference_time(double plant_time_s) {
  return plant_time_s + std::min(kOffsetS, 0.25 * plant_time_s);
}

void write_row(std::ostream& file, double time_s,
               const uvd::OtterState& state) {
  const auto r = state.body.q_body_to_ned.toRotationMatrix();
  constexpr double degrees = 180.0 / std::numbers::pi;
  file << time_s << ',' << reference_time(time_s) << ','
       << -state.body.position_ned_m.z() << ','
       << degrees * std::atan2(r(2, 1), r(2, 2)) << ','
       << degrees * std::asin(std::clamp(-r(2, 0), -1.0, 1.0)) << ','
       << degrees * std::atan2(r(1, 0), r(0, 0));
  for (double value : state.body.position_ned_m) {
    file << ',' << value;
  }
  for (double value : state.body.velocity_body_mps) {
    file << ',' << value;
  }
  for (double value : state.body.omega_body_radps) {
    file << ',' << value;
  }
  const auto& q = state.body.q_body_to_ned;
  file << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ','
       << state.actuators.left_propeller_speed_radps << ','
       << state.actuators.right_propeller_speed_radps << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 7) {
      throw std::runtime_error(
          "usage: otter_wave_convergence config.json baseline.json frequency "
          "substeps gerstner|calm|equilibrium output_directory");
    }
    auto run = uvd::cli::load_otter_run(argv[1]);
    const auto config = uvd::cli::load_json(argv[1]);
    const auto reference = uvd::cli::load_json(argv[2]);
    const int frequency = std::stoi(argv[3]);
    const int substeps = std::stoi(argv[4]);
    const std::string mode = argv[5];
    const std::filesystem::path output = argv[6];
    if (frequency < kOutputHz || frequency % kOutputHz || substeps < 1 ||
        (mode != "gerstner" && mode != "calm" && mode != "equilibrium")) {
      throw std::runtime_error(
          "Invalid frequency, substeps or experiment mode");
    }
    const double dt_s = 1.0 / frequency;
    const double integration_dt_s = dt_s / substeps;
    if (std::abs(config.at("fixed_dt_s").get<double>() - dt_s) > 1e-15) {
      throw std::runtime_error("Configuration and outer timestep differ");
    }
    const double duration_s = config.value("duration_s", 30.0);
    const auto steps = static_cast<int>(std::llround(duration_s * frequency));
    if (duration_s <= 0 || std::abs(steps * dt_s - duration_s) > 1e-10) {
      throw std::runtime_error("Duration must be a positive whole step count");
    }
    std::vector<uvd::WaveComponent> waves;
    uvd::cli::Json imported = uvd::cli::Json::array();
    for (const auto& row : reference.at("components")) {
      // Same realized UE field and float dispersion as the runtime importer.
      const float k_cm = 2.0F * std::numbers::pi_v<float> /
                         row.at("wavelength_cm").get<float>();
      waves.push_back(
          {.omega_radps = row.at("omega_radps").get<float>(),
           .wavenumber_radpm = 100.0 * k_cm,
           .direction_ne = {-row.at("direction_y").get<double>(),
                            row.at("direction_x").get<double>()},
           .amplitude_m = 0.01 * row.at("amplitude_cm").get<double>(),
           .phase_rad = 0.0});
      const auto& w = waves.back();
      imported.push_back(
          {{"omega_radps", w.omega_radps},
           {"wavenumber_radpm", w.wavenumber_radpm},
           {"direction_ne", {w.direction_ne.x(), w.direction_ne.y()}},
           {"amplitude_m", w.amplitude_m},
           {"phase_rad", 0.0}});
    }
    if (waves.size() != 8) {
      throw std::runtime_error("Expected eight waves");
    }
    const auto points =
        uvd::otter_water_sample_points_body_m(run.model.parameters);
    if (mode == "equilibrium") {
      run.command = {};
    }
    auto state = run.initial_state;
    uvd::WaveTimeAlignment clock;
    double clock_error_s = 0.0;
    double position_drift_m = 0.0;
    double attitude_drift_rad = 0.0;
    double maximum_speed_mps = 0.0;
    std::ofstream csv(output / "trajectory.csv");
    if (!csv) {
      throw std::runtime_error("Cannot open trajectory output");
    }
    csv << std::setprecision(17)
        << "time_s,reference_wave_time_s,heave_up_m,roll_deg,pitch_deg,yaw_deg,"
           "north_m,east_m,down_m,u_mps,v_mps,w_mps,p_radps,q_radps,r_radps,"
           "qw,qx,qy,qz,left_radps,right_radps\n";
    write_row(csv, 0, state);
    for (int step = 0; step < steps; ++step) {
      const double time_s = static_cast<double>(step) / frequency;
      const double wave_time_s = clock.advance(time_s, dt_s, kOffsetS);
      clock_error_s = std::max(clock_error_s,
                               std::abs(wave_time_s - reference_time(time_s)));
      auto environment = run.environment;
      if (mode == "gerstner") {
        const auto r = state.body.q_body_to_ned.toRotationMatrix();
        environment.local_water_plane =
            uvd::sample_local_water_plane(
                waves, points, state.body.position_ned_m.head<2>(),
                std::atan2(r(1, 0), r(0, 0)), wave_time_s)
                .plane;
        if (!environment.local_water_plane) {
          throw std::runtime_error("Invalid water plane");
        }
        environment.local_water_plane->center_height_up_m -=
            run.environment.water_surface_down_m;
      }
      for (int substep = 0; substep < substeps; ++substep) {
        state = uvd::step_fossen_otter_rk4(state, run.command, environment,
                                           run.model, integration_dt_s);
        if (!uvd::is_finite(state)) {
          throw std::runtime_error("Nonfinite state");
        }
      }
      position_drift_m = std::max(
          position_drift_m,
          (state.body.position_ned_m - run.initial_state.body.position_ned_m)
              .norm());
      attitude_drift_rad =
          std::max(attitude_drift_rad,
                   uvd::rotation_vector(
                       run.initial_state.body.q_body_to_ned.conjugate() *
                       state.body.q_body_to_ned)
                       .norm());
      maximum_speed_mps =
          std::max(maximum_speed_mps, state.body.velocity_body_mps.norm());
      if ((step + 1) % (frequency / kOutputHz) == 0) {
        write_row(csv,
                  static_cast<double>((step + 1) / (frequency / kOutputHz)) /
                      kOutputHz,
                  state);
      }
    }
    if (clock_error_s > 1e-9) {
      throw std::runtime_error("Reference clocks differ");
    }
    uvd::cli::write_json(
        output / "case.json",
        {{"mode", mode},
         {"finite", true},
         {"duration_s", duration_s},
         {"wave_update_hz", frequency},
         {"plane_hold_dt_s", dt_s},
         {"rk4_substeps", substeps},
         {"integration_dt_s", integration_dt_s},
         {"output_hz", kOutputHz},
         {"reference_clock_error_max_s", clock_error_s},
         {"reference_clock",
          "W(t)=t+min(0.2,0.25*t); constant measured offset from start"},
         {"maximum_position_change_m", position_drift_m},
         {"maximum_attitude_change_rad", attitude_drift_rad},
         {"maximum_speed_mps", maximum_speed_mps},
         {"components", imported}});
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
