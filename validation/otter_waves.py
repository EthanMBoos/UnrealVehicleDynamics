#!/usr/bin/env python3
"""Build and reproduce the fixed Otter CPU Gerstner-wave experiment."""

import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run
from validation.processes import ManagedProcess, validation_session
from validation.water_surface_report import analyze, rms

REFERENCE = ROOT / "validation/reference/otter_waves"
CONFIG = ROOT / "examples/otter-wave-validation.json"
STEADY_START_S = 5.0
LIMITS = {"clock_rms_s": 0.05, "raw_cpu_residual_m": 1e-5,
          "regression_abs": 1e-6, "regression_rel": 1e-8}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def json_digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file))
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(f"Empty or incomplete CSV: {path}")
    if any(not math.isfinite(float(value)) for row in rows for value in row.values()):
        raise ValueError(f"Nonfinite CSV: {path}")
    return rows


def compare_truth(actual, expected, mode):
    if len(actual) != len(expected) or any(a.keys() != b.keys() for a, b in zip(actual, expected)):
        raise ValueError("Regression CSV shape differs from baseline")
    exact = actual == expected
    maximum = max(abs(float(a[key]) - float(b[key]))
                  for a, b in zip(actual, expected) for key in a)
    passed = exact if mode == "exact" else all(
        math.isclose(float(a[key]), float(b[key]),
                     rel_tol=LIMITS["regression_rel"], abs_tol=LIMITS["regression_abs"])
        for a, b in zip(actual, expected) for key in a)
    if not passed:
        raise ValueError(f"{mode} trajectory regression failed; maximum column difference {maximum:g}")
    return {"passed": True, "mode": mode, "exact": exact,
            "records": len(actual), "maximum_column_difference": maximum}


def wave_components(log):
    pattern = (r"UVD visual wave component:.*index=(\d+) wavelength=([^ ]+) cm "
               r"amplitude=([^ ]+) cm direction_xy=\(([^,]+),([^\)]+)\).*"
               r"phase_offset=([^ ]+) rad wave_speed=([^ ]+) rad/s steepness=([^ ]+)")
    fields = ("index", "wavelength_cm", "amplitude_cm", "direction_x", "direction_y",
              "phase_rad", "omega_radps", "steepness")
    components = [dict(zip(fields, map(float, match.groups())))
                  for match in re.finditer(pattern, log)]
    if len(components) != 8 or [r["index"] for r in components] != list(range(8)):
        raise ValueError("Expected exactly eight generated components in the game log")
    if any(not math.isfinite(v) for row in components for v in row.values()):
        raise ValueError("Nonfinite generated component")
    return components


def surface_summary(path, duration, result_path=None):
    raw = [{k: float(v) for k, v in row.items()} for row in read_csv(path)]
    window = [r for r in raw if 0 <= r["plant_time_s"] <= duration]
    rows = [r for r in window if r["valid"] == 1]
    if len(rows) != len(window) or len(rows) < 0.8 * 10 * duration:
        raise ValueError("Invalid or insufficient surface samples in the requested window")
    full = analyze(rows)
    steady = analyze([r for r in rows if r["plant_time_s"] >= STEADY_START_S])
    clock = rms([r["residual_clock_s"] for r in rows if r["plant_time_s"] >= STEADY_START_S])
    failures = []
    if full["terms"]["replay"]["max_abs_m"] > 1e-10:
        failures.append("Diagnostic replay differs from the actual solver input")
    if full["max_raw_cpu_residual_m"] > LIMITS["raw_cpu_residual_m"]:
        failures.append("Same-clock C++ and Unreal raw CPU equations differ")
    if steady["alignment_enabled"]:
        if clock > LIMITS["clock_rms_s"]:
            failures.append("Aligned steady clock RMS exceeds the diagnostic limit")
        if steady["raw_corrected_error_m"]["rms_m"] > steady["raw_original_error_m"]["rms_m"] + 1e-5:
            failures.append("Alignment worsened the same-position raw height comparison")
        for before, after in zip(rows, rows[1:]):
            dt = after["plant_time_s"] - before["plant_time_s"]
            dw = after["corrected_physics_wave_time_s"] - before["corrected_physics_wave_time_s"]
            if not 0.75 * dt - 1e-10 <= dw <= 1.25 * dt + 1e-10:
                failures.append("Wave phase advance exceeded its slew bound")
                break
    startup = []
    for start in range(0, math.ceil(duration), 5):
        selected = [r for r in rows if start <= r["plant_time_s"] < min(start + 5, duration)]
        if selected:
            startup.append({"window_s": [start, min(start + 5, duration)], "samples": len(selected),
                            "clock_rms_s": rms([r["residual_clock_s"] for r in selected]),
                            "clock_range_s": [min(r["residual_clock_s"] for r in selected), max(r["residual_clock_s"] for r in selected)],
                            "original_clock_lead_range_s": [min(r["water_minus_original_s"] for r in selected), max(r["water_minus_original_s"] for r in selected)]})
    summary = {
        "passed": not failures, "failures": failures,
        "full_window_s": [0, duration], "steady_window_s": [STEADY_START_S, duration],
        "samples": len(rows), "steady_samples": steady["samples"],
        "rows_outside_window": len(raw) - len(window),
        "clock_residual_range_s": steady["residual_clock_s"], "clock_residual_rms_s": clock,
        "raw_point_rms_m": steady["raw_corrected_error_m"]["rms_m"],
        "same_pose_original_time_raw_rms_m": steady["raw_original_error_m"]["rms_m"],
        "full_surface_rms_m": full["rms_error_m"],
        "raw_cpu_max_residual_m": full["max_raw_cpu_residual_m"],
        "term_rms_m": {name: value["rms_m"] for name, value in full["terms"].items()},
        "startup_clock_windows": startup,
    }
    if result_path:
        write_json(result_path, summary)
    if failures:
        raise ValueError("; ".join(failures))
    return summary


def logged_command(command, path):
    print("Running:", subprocess.list2cmdline(list(map(str, command))), flush=True)
    with path.open("w", encoding="utf-8") as file:
        process = ManagedProcess(command, cwd=ROOT, stdout=file, stderr=subprocess.STDOUT)
        try:
            with process:
                code = process.wait()
                if code:
                    raise subprocess.CalledProcessError(code, command)
        finally:
            write_json(path.with_suffix(".process.json"), process.cleanup)


def build_and_test(editor, output, skip_build):
    commands = []
    if not skip_build:
        engine = run.engine_root(editor)
        platform = {"win32": "Win64", "darwin": "Mac"}.get(sys.platform, "Linux")
        suffix = "Build.bat" if sys.platform == "win32" else f"{platform}/Build.sh"
        commands = [
            ["cmake", "-S", str(ROOT), "-B", str(ROOT / "build")],
            ["cmake", "--build", str(ROOT / "build"), "--config", "Debug", "--parallel", "4"],
            [str(engine / "Build/BatchFiles" / suffix), "UnrealVehicleDynamicsEditor", platform,
             "Development", f"-Project={ROOT / 'unreal/UnrealVehicleDynamics.uproject'}",
             "-WaitMutex", "-NoHotReloadFromIDE"],
        ]
    commands.append(["ctest", "--test-dir", str(ROOT / "build"), "-C", "Debug", "--output-on-failure"])
    write_json(output / "build-commands.json", commands)
    for index, command in enumerate(commands):
        logged_command(command, output / f"build-test-{index}.log")
    for manifest in (ROOT / "unreal/Binaries" / {"win32": "Win64", "darwin": "Mac"}.get(sys.platform, "Linux") / "UnrealEditor.modules",
                     ROOT / "unreal/Plugins/UnrealVehicleDynamics/Binaries" / {"win32": "Win64", "darwin": "Mac"}.get(sys.platform, "Linux") / "UnrealEditor.modules"):
        modules = json.loads(manifest.read_text())["Modules"]
        if any(re.search(r"-\d{4}\.", name) for name in modules.values()):
            raise ValueError(f"Hot Reload module in {manifest}")
    return {"cmake_and_unreal_build": "skipped" if skip_build else "passed", "ctest": "passed"}


def run_case(editor, output, name, config, baseline, reference, mode):
    folder = output / name
    folder.mkdir()
    try:
        return _run_case(editor, folder, name, config, baseline, reference, mode)
    except BaseException as error:
        write_json(folder / "failure.json", {"passed": False, "error": str(error), "exception": type(error).__name__})
        raise


def _run_case(editor, folder, name, config, baseline, reference, mode):
    effective = json.loads(json.dumps(config))
    legacy = name.startswith(("calm", "sine"))
    effective["duration_s"] = reference["legacy_duration_s"] if legacy else reference["gerstner_duration_s"]
    parameters = (CONFIG.parent / config["plant"]["parameters"]).resolve()
    shutil.copyfile(parameters, folder / "parameters.json")
    effective["plant"]["parameters"] = "parameters.json"
    write_json(folder / "run.json", effective)
    log, truth = folder / "game.log", folder / "truth.csv"
    command = [str(editor), str(ROOT / "unreal/UnrealVehicleDynamics.uproject"),
               "/Game/Tests/OtterWater", "-game", "-nosound", "-unattended", "-novsync", "-Multiprocess",
               "-UvdVisualWaves", "-UvdOpenLoop", f"-UvdRun={folder / 'run.json'}",
               f"-UvdFixedDt={effective['fixed_dt_s']}", f"-UvdTruth={truth}", f"-abslog={log}"]
    if legacy:
        command.append("-nullrhi")
        if name.startswith("sine"):
            command.append("-UvdWavePhysics")
        if name.endswith("-on"):
            command.append("-UvdOtterWaterPlaneDiagnostics")
    else:
        command += ["-UvdGerstnerWavePhysics", f"-UvdWaterSurfaceCsv={folder / 'water-surface.csv'}",
                    "-windowed", "-ResX=1280", "-ResY=720"]
        if name == "aligned":
            command.append("-UvdAlignWaveTime")
    write_json(folder / "command.json", command)
    environment = os.environ.copy()
    environment.pop("CESIUM_ION_TOKEN", None)  # No private .env or network terrain is required.
    with (folder / "stdout.log").open("w", encoding="utf-8") as file:
        process = ManagedProcess(command, cwd=ROOT, env=environment, stdout=file, stderr=subprocess.STDOUT)
        try:
            with process:
                deadline, ready_at = time.monotonic() + 180, None
                while time.monotonic() < deadline:
                    text = log.read_text(errors="replace") if log.exists() else ""
                    # Wait for initialization before counting the legacy run.
                    if ("UVD ready:" in text and "(Engine Initialization) Total time:" in text
                            and ready_at is None):
                        ready_at = time.monotonic()
                    times = re.findall(r"plant_time_s=([^\s]+)", text)
                    complete = (legacy and ready_at is not None and time.monotonic() - ready_at >= effective["duration_s"] + 4)
                    complete = complete or (not legacy and times and float(times[-1]) >= effective["duration_s"] + 0.5)
                    if complete:
                        break
                    if process.poll() is not None:
                        raise RuntimeError(f"{name}: Unreal exited early ({process.returncode})")
                    time.sleep(0.5)
                else:
                    raise RuntimeError(f"{name}: Unreal timed out")
        finally:
            write_json(folder / "process.json", process.cleanup)
    text = log.read_text(errors="replace")
    components = wave_components(text)
    write_json(folder / "waves.json", components)
    expected_components = reference["components"]
    same_components = components == expected_components
    if mode == "tolerant":
        same_components = all(math.isclose(a[k], b[k], rel_tol=1e-8, abs_tol=1e-8)
                              for a, b in zip(components, expected_components) for k in a)
    if not same_components:
        raise ValueError(f"{name}: generated components differ from the fixed fixture")
    rows = read_csv(truth)
    duration = effective["duration_s"]
    if len(rows) != round(duration * 20) + 1 or float(rows[-1]["time_s"]) != duration:
        raise ValueError(f"{name}: incomplete 20 Hz truth trajectory")
    if any(message in text for message in ("Otter model became invalid", "nonfinite state", "UVD startup failed")):
        raise ValueError(f"{name}: invalid simulation in game log")
    result = {"passed": True, "duration_s": duration, "truth_samples": len(rows), "finite": True,
              "motion_ranges": {key: [min(scale * float(r[field]) for r in rows),
                                      max(scale * float(r[field]) for r in rows)]
                                for key, field, scale in (("heave_up_m", "down_m", -1), ("roll_deg", "roll_deg", 1), ("pitch_deg", "pitch_deg", 1))}}
    if baseline:
        shutil.copyfile(REFERENCE / f"{baseline}.csv", folder / "baseline.csv")
        result["regression"] = compare_truth(rows, read_csv(folder / "baseline.csv"), mode)
    if legacy:
        diagnostic = "UVD Otter water plane batch:" in text
        if diagnostic != name.endswith("-on"):
            raise ValueError(f"{name}: diagnostic opt-in differs from the command")
    else:
        result["surface"] = surface_summary(folder / "water-surface.csv", duration, folder / "surface-result.json")
        result["historical_reference"] = reference["historical_rendered_reference"][name]
        result["historical_delta_m"] = {
            "steady_raw_point_rms": result["surface"]["raw_point_rms_m"] - result["historical_reference"]["steady_raw_point_rms_m"],
            "full_surface_rms": result["surface"]["full_surface_rms_m"] - result["historical_reference"]["full_surface_rms_m"],
        }
    write_json(folder / "result.json", result)
    print(f"{name}: passed; {len(rows)} finite truth records", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--editor", type=Path, help="UnrealEditor executable; otherwise UVD_UNREAL_EDITOR or launcher defaults")
    parser.add_argument("--output", type=Path, default=ROOT / "runs" / f"otter-wave-validation-{datetime.now():%Y%m%d-%H%M%S}")
    parser.add_argument("--skip-build", action="store_true", help="Use existing binaries; CTest still runs")
    parser.add_argument("--regression-mode", choices=("exact", "tolerant"), default="exact")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {"passed": False, "scope": "CPU queries and numerical trajectories; no GPU or physical validation",
              "regression_mode": args.regression_mode, "limits": LIMITS, "cases": {}}
    try:
        editor = (args.editor or run.unreal_editor()).resolve()
        reference = json.loads((REFERENCE / "baseline.json").read_text())
        config = json.loads(CONFIG.read_text())
        parameters = json.loads((CONFIG.parent / config["plant"]["parameters"]).read_text())
        if json_digest(config) != reference["configuration_sha256"] or json_digest(parameters) != reference["parameters_sha256"]:
            raise ValueError("Configuration/parameters differ from the baseline provenance")
        for name, fixture in reference["fixtures"].items():
            if json_digest(read_csv(REFERENCE / f"{name}.csv")) != fixture["records_sha256"]:
                raise ValueError(f"Modified baseline fixture: {name}")
        shutil.copyfile(REFERENCE / "baseline.json", output / "baseline.json")
        write_json(output / "invocation.json", {"argv": sys.argv, "editor": str(editor),
                   "python": sys.version, "platform": sys.platform, "cesium_token": "removed from child environment",
                   "engine": json.loads((run.engine_root(editor) / "Build/Build.version").read_text()),
                   "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()})
        inputs = [CONFIG, CONFIG.parent / config["plant"]["parameters"]]
        inputs += sorted((ROOT / "core").rglob("*.cpp")) + sorted((ROOT / "core").rglob("*.hpp"))
        inputs += sorted((ROOT / "unreal/Plugins/UnrealVehicleDynamics/Source").rglob("*.*"))
        write_json(output / "source-sha256.json", {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs})
        report["tests"] = build_and_test(editor, output, args.skip_build)
        for name, baseline in (("calm-off", "calm"), ("calm-on", "calm"), ("sine-off", "sine"),
                               ("sine-on", "sine"), ("unaligned", "gerstner"), ("aligned", None)):
            report["cases"][name] = run_case(editor, output, name, config, baseline, reference, args.regression_mode)
        # Diagnostics must not change either legacy trajectory, even in tolerant mode.
        for name in ("calm", "sine"):
            compare_truth(read_csv(output / f"{name}-on/truth.csv"), read_csv(output / f"{name}-off/truth.csv"), "exact")
        report["legacy_diagnostics_exact"] = True
        report["passed"] = True
    except BaseException as error:
        report["error"] = str(error)
        report["exception"] = type(error).__name__
        raise
    finally:
        write_json(output / "report.json", report)
    print(f"Validation passed: {output / 'report.json'}", flush=True)


if __name__ == "__main__":
    with validation_session(ROOT):
        main()
