#!/usr/bin/env python3
"""Fast checks for the dual launcher and synchronized-report contract."""

import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
import math


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "ardupilot"))

import run
from validation.water_surface_report import analyze, TERMS, term_key
from validation.otter_waves import compare_truth, wave_components
from report_common import (
    dual_lockstep_summary,
    lockstep_summary,
    run_coverage_summary,
)


def exchange_rows(count=4):
    return [
        {
            "time_s": f"{(index + 1) / 120.0:.9f}",
            "servo_frame": str(100 + index),
            "step": str(500 + index),
            "physics_time_s": f"{(500 + index) / 120.0:.9f}",
            "frame_rate_hz": "120",
            "missed_frames": "0",
            "duplicate_frames": "0",
        }
        for index in range(count)
    ]


def truth_rows(count=2, final_time_s=0.025):
    return [
        {"time_s": f"{index * final_time_s / (count - 1):.9f}", "value": "0.0"}
        for index in range(count)
    ]


class DualContractTest(unittest.TestCase):
    def test_otter_wave_baseline_modes_detect_regressions(self):
        baseline = [{"time_s": "0.000000", "down_m": "0.100000000"}]
        self.assertTrue(compare_truth(baseline, baseline, "exact")["exact"])
        rounded = [{"time_s": "0.000000", "down_m": "0.100000001"}]
        with self.assertRaises(ValueError):
            compare_truth(rounded, baseline, "exact")
        result = compare_truth(rounded, baseline, "tolerant")
        self.assertTrue(result["passed"])
        self.assertFalse(result["exact"])
        with self.assertRaises(ValueError):
            compare_truth([{"time_s": "0", "down_m": "0.11"}], baseline, "tolerant")
        with self.assertRaises(ValueError):
            compare_truth([], baseline, "exact")

    def test_otter_wave_log_requires_one_complete_generated_field(self):
        log = "\n".join(
            f"UVD visual wave component: ocean=Ocean index={index} wavelength=1200 cm "
            "amplitude=15 cm direction_xy=(1,0) (dimensionless) phase_offset=0 rad "
            "wave_speed=2.26523018 rad/s steepness=0 (dimensionless)"
            for index in range(8))
        self.assertEqual(len(wave_components(log)), 8)
        with self.assertRaises(ValueError):
            wave_components(log + "\n" + log)
        with self.assertRaises(ValueError):
            wave_components(log.splitlines()[0])

    def test_otter_diagnostic_launcher_is_opt_in_and_preserves_wave_physics(self):
        for options in (
            (),
            ("--waves",),
            ("--water-plane-diagnostics",),
            ("--waves", "--water-plane-diagnostics"),
            ("--waves", "--water-plane-diagnostics", "--wave-physics"),
            ("--gerstner-wave-physics",),
            ("--gerstner-wave-physics", "--water-surface-diagnostics"),
            ("--gerstner-wave-physics", "--align-wave-time"),
        ):
            with self.subTest(options=options), tempfile.TemporaryDirectory() as folder:
                process = mock.Mock()
                process.wait.return_value = 0
                with (
                    mock.patch.object(run, "ROOT", Path(folder)),
                    mock.patch.object(run, "load_local_env"),
                    mock.patch.object(
                        run, "unreal_editor", return_value=Path("UnrealEditor.exe")
                    ),
                    mock.patch.object(run, "build"),
                    mock.patch.object(
                        run.sys, "argv", ["run.py", "otter-open-loop", *options]
                    ),
                    mock.patch.object(
                        run.subprocess, "Popen", return_value=process
                    ) as launch,
                ):
                    self.assertEqual(run.main(), 0)
                command = launch.call_args.args[0]
                self.assertEqual(
                    sum(arg.startswith("-UvdWaterSurfaceCsv=") for arg in command),
                    int("--water-surface-diagnostics" in options),
                )
                self.assertEqual(
                    "-UvdVisualWaves" in command,
                    "--waves" in options or "--gerstner-wave-physics" in options,
                )
                for option, flag in (
                    ("--wave-physics", "-UvdWavePhysics"),
                    ("--gerstner-wave-physics", "-UvdGerstnerWavePhysics"),
                    ("--align-wave-time", "-UvdAlignWaveTime"),
                    ("--water-plane-diagnostics", "-UvdOtterWaterPlaneDiagnostics"),
                ):
                    self.assertEqual(flag in command, option in options)

    def test_sine_and_gerstner_modes_cannot_be_combined(self):
        with (
            mock.patch.object(run.sys, "argv", [
                "run.py", "otter-open-loop", "--wave-physics", "--gerstner-wave-physics"
            ]),
            mock.patch.object(run, "load_local_env"),
            mock.patch.object(run, "build") as build,
        ):
            with self.assertRaises(RuntimeError):
                run.main()
            build.assert_not_called()

    def test_surface_diagnostics_require_gerstner(self):
        with mock.patch.object(run.sys, "argv", [
            "run.py", "otter-open-loop", "--water-surface-diagnostics"
        ]), mock.patch.object(run, "load_local_env"), mock.patch.object(run, "build") as build:
            with self.assertRaises(RuntimeError):
                run.main()
            build.assert_not_called()

    def test_time_alignment_requires_gerstner(self):
        with mock.patch.object(run.sys, "argv", [
            "run.py", "otter-open-loop", "--align-wave-time"
        ]), mock.patch.object(run, "load_local_env"), mock.patch.object(run, "build") as build:
            with self.assertRaises(RuntimeError):
                run.main()
            build.assert_not_called()

    def test_surface_error_attribution_and_constant_clock_statistics(self):
        rows = []
        for index, clock in enumerate((0.2, -0.2)):
            row = dict.fromkeys(("raw_cpu_residual_m", "core_north_m", "core_east_m",
                                 "tangent_north_m", "tangent_east_m", "boat_up_m",
                                 "boat_world_up_m", "mean_up_m", "physics_mean_up_m",
                                 "roll_deg", "pitch_deg"), 0.0)
            row.update({term_key(t): 0.0 for t in TERMS})
            row.update(plant_time_s=index, game_time_s=index + 0.5, water_minus_physics_s=0.5,
                       attenuation=0.9, depth_m=30.0, clock_term_m=clock,
                       footprint_term_m=0.1, attenuation_term_m=-0.01,
                       datum_term_m=0.03, mean_up_m=0.03, signed_error_m=clock + 0.12)
            rows.append(row)
        result = analyze(rows)
        self.assertAlmostEqual(result["max_abs_error_m"], 0.32)
        self.assertAlmostEqual(result["rms_error_m"], math.sqrt(0.0544))
        self.assertAlmostEqual(result["terms"]["clock"]["rms_if_term_subtracted_m"], 0.12)
        self.assertIsNone(result["abs_clock_offset_vs_abs_error_r"])
        rows[0]["signed_error_m"] += 1.0
        with self.assertRaises(ValueError):
            analyze(rows)

    def test_example_endpoints_and_controller_command(self):
        profile = run.PROFILES["dual"]
        plane = json.loads(profile["plane_config"].read_text())
        otter = json.loads(profile["otter_config"].read_text())
        self.assertEqual(plane["fixed_dt_s"], 1.0 / 120.0)
        self.assertEqual(plane["fixed_dt_s"], otter["fixed_dt_s"])
        self.assertEqual(plane["duration_s"], otter["duration_s"])
        self.assertEqual(plane["origin"], otter["origin"])
        self.assertEqual(plane["controller"], {"udp_port": 9002, "control_port": 9003})
        self.assertEqual(otter["controller"], {"udp_port": 9012, "control_port": 9013})

        command = run.dual_controller_command(
            profile, "otter", otter, Path("/tmp/scenario"), "test-otter", 17
        )
        self.assertIn("UVD_SIM_PORT_IN=9013", command)
        self.assertIn("UVD_SIM_PORT_OUT=9012", command)
        self.assertIn("UVD_SYSID=17", command)
        self.assertIn("UVD_FINISH_FILE=/scenario/finish", command)

    def test_report_rejects_frame_fault_and_step_skew(self):
        plane = exchange_rows()
        otter = copy.deepcopy(plane)
        self.assertTrue(lockstep_summary(plane)["verified"])
        self.assertEqual(dual_lockstep_summary(plane, otter)["max_step_skew"], 0)

        plane[2]["missed_frames"] = "1"
        self.assertFalse(lockstep_summary(plane)["verified"])
        otter[0]["step"] = str(int(otter[0]["step"]) + 1)
        self.assertEqual(dual_lockstep_summary(plane, otter)["max_step_skew"], 1)

    def test_report_rejects_truncated_coverage(self):
        complete = run_coverage_summary(
            exchange_rows(6), truth_rows(final_time_s=0.05), 0.05, 1.0 / 120.0, 20
        )
        self.assertTrue(complete["exchange_complete"])
        self.assertTrue(complete["truth_complete"])

        truncated = run_coverage_summary(
            exchange_rows(5), truth_rows(final_time_s=0.05), 0.05, 1.0 / 120.0, 20
        )
        self.assertFalse(truncated["exchange_complete"])


if __name__ == "__main__":
    unittest.main()
