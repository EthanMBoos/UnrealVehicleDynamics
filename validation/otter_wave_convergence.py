#!/usr/bin/env python3
"""Deterministic timestep/held-water-plane experiment; no Unreal clock needed."""

import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from validation.processes import ManagedProcess, validation_session
FIELDS = ("heave_up_m", "roll_deg", "pitch_deg")


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def execute(command, log):
    print(subprocess.list2cmdline(list(map(str, command))), flush=True)
    with log.open("w", encoding="utf-8") as file:
        process = ManagedProcess(command, cwd=ROOT, stdout=file, stderr=subprocess.STDOUT)
        try:
            with process:
                code = process.wait()
                if code:
                    raise subprocess.CalledProcessError(code, command)
        finally:
            save(log.with_suffix(".process.json"), process.cleanup)


def load_rows(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows or any(None in r or None in r.values() for r in rows):
        raise ValueError(f"Incomplete trajectory: {path}")
    rows = [{k: float(v) for k, v in r.items()} for r in rows]
    if any(not math.isfinite(v) for r in rows for v in r.values()):
        raise ValueError(f"Nonfinite trajectory: {path}")
    return rows


def rms(values):
    return math.sqrt(statistics.fmean(v*v for v in values))


def differences(coarse, fine, start=0, end=30):
    if len(coarse) != len(fine) or any(a["time_s"] != b["time_s"] for a, b in zip(coarse, fine)):
        raise ValueError("Output timestamps differ")
    selected = [(a, b) for a, b in zip(coarse, fine) if start <= a["time_s"] <= end]
    result = {}
    for field in FIELDS:
        delta = [a[field]-b[field] for a, b in selected]
        reference = [b[field] for a, b in selected]
        reference_mean = statistics.fmean(reference)
        reference_rms = rms([v-reference_mean for v in reference])
        result[field] = {"rms": rms(delta), "max_abs": max(map(abs, delta)),
                         "final_signed": delta[-1],
                         # Suppress ratios against numerical noise in calm controls.
                         "rms_percent_of_fine_demeaned_rms": 100*rms(delta)/reference_rms if reference_rms > 1e-12 else None}
    return result


def best_lag(coarse, fine, field, start, end):
    """Positive lag means the coarse curve trails the fine curve.

    Best constant shift of this irregular multiwave response, not an RAO phase.
    Linear interpolation permits shifts smaller than the 120 Hz output grid.
    """
    dt = coarse[1]["time_s"] - coarse[0]["time_s"]
    selected = [r for r in fine if start+.05 <= r["time_s"] <= end-.05]

    def error(lag):
        total = 0.0
        for row in selected:
            index = (row["time_s"]+lag)/dt
            i = min(len(coarse)-2, max(0, int(math.floor(index))))
            f = index-i
            value = coarse[i][field]+f*(coarse[i+1][field]-coarse[i][field])
            total += (value-row[field])**2
        return total/len(selected)

    grid = [i*.005 for i in range(-10, 11)]
    middle = min(range(len(grid)), key=lambda i: error(grid[i]))
    low, high = grid[max(0, middle-1)], grid[min(20, middle+1)]
    ratio = (math.sqrt(5)-1)/2
    for _ in range(40):
        left, right = high-ratio*(high-low), low+ratio*(high-low)
        if error(left) < error(right):
            high = right
        else:
            low = left
    lag = (low+high)/2
    return {"coarse_lag_s": lag, "rms_after_shift": math.sqrt(error(lag)),
            "search_bound_s": .05}


def plot(output, traces):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return "not generated; Matplotlib unavailable (CSV/JSON complete)"
    fig, axes = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
    t = [r["time_s"] for r in traces["held-120"]]
    for i, field in enumerate(FIELDS):
        for name in ("held-120", "held-240", "held-1920"):
            axes[i, 0].plot(t, [r[field] for r in traces[name]], label=name, linewidth=.9)
        for name in ("held-120", "held-240", "held-480"):
            axes[i, 1].plot(t, [a[field]-b[field] for a, b in zip(traces[name], traces["held-1920"])],
                            label=f"{name} - 1920", linewidth=.9)
        axes[i, 0].set_ylabel(field)
        axes[i, 1].set_ylabel(f"Difference ({'m' if i == 0 else 'deg'})")
        for ax in axes[i]:
            ax.grid(alpha=.25)
            ax.legend(fontsize=8)
    axes[0, 0].set_title("Same initial state, components, demands and prescribed wave clock")
    axes[0, 1].set_title("Finite 1920 Hz held-plane reference; not exact truth")
    for ax in axes[-1]:
        ax.set_xlabel("Plant time (s)")
    fig.tight_layout()
    fig.savefig(output/"convergence.png", dpi=160)
    return "convergence.png"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"runs"/f"otter-wave-convergence-{datetime.now():%Y%m%d-%H%M%S}")
    parser.add_argument("--skip-build", action="store_true")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    commands = []
    if not args.skip_build:
        commands += [["cmake", "-S", ROOT, "-B", ROOT/"build", "-DBUILD_TESTING=ON"],
                     ["cmake", "--build", ROOT/"build", "--config", "Debug", "--parallel", "4"]]
    commands.append(["ctest", "--test-dir", ROOT/"build", "-C", "Debug", "--output-on-failure"])
    save(output/"build-commands.json", [[str(a) for a in c] for c in commands])
    for i, command in enumerate(commands):
        execute(command, output/f"build-test-{i}.log")
    executable = ROOT/"build/Debug/otter_wave_convergence.exe" if sys.platform == "win32" else ROOT/"build/otter_wave_convergence"
    inputs = output/"inputs"
    inputs.mkdir()
    config = json.loads((ROOT/"examples/otter-wave-validation.json").read_text())
    config["plant"]["parameters"] = "parameters.json"
    save(inputs/"run.json", config)
    shutil.copyfile(ROOT/"examples/boats/fossen_otter.json", inputs/"parameters.json")
    shutil.copyfile(ROOT/"validation/reference/otter_waves/baseline.json", inputs/"baseline.json")
    source_paths = list((ROOT/"core").rglob("*.cpp")) + list((ROOT/"core").rglob("*.hpp"))
    source_paths += [ROOT/"unreal/Plugins/UnrealVehicleDynamics/Source/UnrealVehicleDynamics/Private/UvdVehicleComponent.cpp",
                     ROOT/"unreal/Plugins/UnrealVehicleDynamics/Source/UnrealVehicleDynamics/Private/UnrealVehicleDynamicsModule.cpp"]
    before = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
    save(output/"source-sha256.json", before)
    cases = [(f"held-{hz}", hz, 1, "gerstner") for hz in (120, 240, 480, 960, 1920)]
    cases += [("held-120-sub2", 120, 2, "gerstner"), ("held-120-sub4", 120, 4, "gerstner")]
    cases += [(f"{mode}-{hz}", hz, 1, mode) for mode in ("calm", "equilibrium") for hz in (120, 240)]
    traces, metadata = {}, {}
    for name, frequency, substeps, mode in cases:
        folder = output/name
        folder.mkdir()
        effective = json.loads(json.dumps(config))
        effective["plant"]["parameters"] = "../inputs/parameters.json"
        effective["fixed_dt_s"] = 1/frequency
        if mode == "equilibrium":
            effective["command"] = dict.fromkeys(effective["command"], 0)
        save(folder/"run.json", effective)
        command = [executable, folder/"run.json", inputs/"baseline.json", frequency, substeps, mode, folder]
        save(folder/"command.json", list(map(str, command)))
        execute(command, folder/"stdout.log")
        traces[name] = load_rows(folder/"trajectory.csv")
        if len(traces[name]) != 3601 or traces[name][-1]["time_s"] != 30:
            raise ValueError("Expected 30 seconds with 3601 common 120 Hz records")
        metadata[name] = json.loads((folder/"case.json").read_text())
        metadata[name]["samples"] = len(traces[name])
        metadata[name]["motion_ranges"] = {field: [min(r[field] for r in traces[name]), max(r[field] for r in traces[name])] for field in FIELDS}
        print(name, "finite and complete", flush=True)
    pairs = [("held-120", "held-240"), ("held-240", "held-480"),
             ("held-480", "held-960"), ("held-960", "held-1920"),
             ("held-120", "held-1920"), ("held-240", "held-1920"),
             ("held-120", "held-120-sub2"), ("held-120-sub2", "held-120-sub4"),
             ("held-120-sub2", "held-240"), ("calm-120", "calm-240"),
             ("equilibrium-120", "equilibrium-240")]
    comparisons = {f"{a}_vs_{b}": {"full_0_30": differences(traces[a], traces[b]),
                                   "steady_5_30": differences(traces[a], traces[b], 5, 30),
                                   "early_5_15": differences(traces[a], traces[b], 5, 15),
                                   "late_15_30": differences(traces[a], traces[b], 15, 30)} for a, b in pairs}
    phase = {field: {label: best_lag(traces["held-120"], traces["held-240"], field, a, b)
                    for label, a, b in (("steady", 5, 30), ("early", 5, 15), ("late", 15, 30))} for field in FIELDS}
    orders = {}
    for a, b, c in ((120, 240, 480), (240, 480, 960), (480, 960, 1920)):
        orders[str(a)] = {field: math.log2(comparisons[f"held-{a}_vs_held-{b}"]["full_0_30"][field]["rms"] /
                                         comparisons[f"held-{b}_vs_held-{c}"]["full_0_30"][field]["rms"]) for field in FIELDS}
    if any(hashlib.sha256((ROOT/p).read_bytes()).hexdigest() != h for p, h in before.items()):
        raise ValueError("Production sources changed during the experiment")
    report = {"passed": True, "scope": "Deterministic numerical refinement; no physical/GPU validation",
              "tests": "CTest passed", "production_sources_unchanged": True,
              "clock": "W(t)=t+min(0.2,0.25*t); identical prescribed bounded catch-up, no game-thread jitter",
              "duration_s": 30, "output_hz": 120, "cases": metadata,
              "comparisons": comparisons, "observed_rms_order": orders, "constant_lag_estimates": phase,
              "plot": plot(output, traces)}
    save(output/"report.json", report)
    print(json.dumps(comparisons["held-120_vs_held-240"], indent=2))
    print("Report:", output/"report.json", flush=True)


if __name__ == "__main__":
    with validation_session(ROOT):
        main()
