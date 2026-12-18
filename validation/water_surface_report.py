"""Plot the opt-in Unreal CPU surface/actual solver-plane diagnostic CSV."""

import argparse
import csv
import json
import math
from pathlib import Path
import statistics


TERMS = ("clock", "footprint", "attenuation", "datum", "replay", "cpu_residual")


def term_key(name):
    return f"{name}_m" if name == "cpu_residual" else f"{name}_term_m"


def rms(values):
    return math.sqrt(statistics.fmean(value * value for value in values))


def correlation(x, y):
    mx, my = statistics.fmean(x), statistics.fmean(y)
    xx = sum((v - mx) ** 2 for v in x)
    yy = sum((v - my) ** 2 for v in y)
    if xx < 1e-24 or yy < 1e-24:
        return None  # A constant offset/attenuation has no defined Pearson r.
    return sum((a - mx) * (b - my) for a, b in zip(x, y)) / math.sqrt(xx * yy)


def analyze(rows):
    if len(rows) < 2:
        raise ValueError("Need at least two valid diagnostic samples")
    errors = [row["signed_error_m"] for row in rows]
    residuals = [row["signed_error_m"] - sum(row[term_key(t)] for t in TERMS)
                 for row in rows]
    if max(map(abs, residuals)) > 1e-8:
        raise ValueError("Surface error decomposition does not reconstruct the measured error")
    summary = {
        "scope": "CPU water queries only; no GPU or physical validation",
        "samples": len(rows),
        "game_time_range_s": [rows[0]["game_time_s"], rows[-1]["game_time_s"]],
        "plant_time_range_s": [rows[0]["plant_time_s"], rows[-1]["plant_time_s"]],
        "signed_error_range_m": [min(errors), max(errors)],
        "max_abs_error_m": max(map(abs, errors)),
        "rms_error_m": rms(errors),
        "max_reconstruction_error_m": max(map(abs, residuals)),
        "terms": {},
    }
    for field in ("water_minus_physics_s", "attenuation", "depth_m", "mean_up_m",
                  "physics_mean_up_m", "boat_up_m", "roll_deg", "pitch_deg"):
        values = [row[field] for row in rows]
        summary[field] = [min(values), max(values)]
    peak_count = max(1, math.ceil(len(rows) * 0.1))
    peaks = sorted(rows, key=lambda row: abs(row["signed_error_m"]), reverse=True)[:peak_count]
    for term in TERMS:
        values = [row[term_key(term)] for row in rows]
        summary["terms"][term] = {
            "rms_m": rms(values), "max_abs_m": max(map(abs, values)),
            "abs_correlation_with_abs_error": correlation(list(map(abs, values)), list(map(abs, errors))),
            "peak_decile_mean_abs_m": statistics.fmean(abs(row[term_key(term)]) for row in peaks),
            # Algebraic same-pose counterfactual, not a corrected simulation.
            "rms_if_term_subtracted_m": rms([a - b for a, b in zip(errors, values)]),
        }
    summary["abs_clock_offset_vs_abs_error_r"] = correlation(
        [abs(row["water_minus_physics_s"]) for row in rows], list(map(abs, errors)))
    summary["max_raw_cpu_residual_m"] = max(abs(row["raw_cpu_residual_m"]) for row in rows)
    if "corrected_physics_wave_time_s" in rows[0]:
        summary["alignment_enabled"] = bool(rows[0]["alignment_enabled"])
        for field in ("water_minus_original_s", "residual_clock_s", "measured_offset_s",
                      "applied_offset_s"):
            values = [row[field] for row in rows]
            summary[field] = [min(values), max(values)]
        for field in ("raw_original_error_m", "raw_corrected_error_m", "uncorrected_full_error_m"):
            values = [row[field] for row in rows]
            summary[field] = {"rms_m": rms(values), "max_abs_m": max(map(abs, values))}
    summary["max_horizontal_frame_difference_m"] = max(math.hypot(
        row["core_north_m"] - row["tangent_north_m"],
        row["core_east_m"] - row["tangent_east_m"]) for row in rows)
    summary["max_vertical_frame_difference_m"] = max(
        abs(row["boat_up_m"] - row["boat_world_up_m"]) for row in rows)
    keys = ("plant_time_s", "water_minus_physics_s", "signed_error_m", "boat_up_m",
            "roll_deg", "pitch_deg", *(term_key(t) for t in TERMS))
    summary["largest_mismatches"] = [{key: row[key] for key in keys} for row in peaks[:5]]
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()
    with args.csv.open(newline="", encoding="utf-8-sig") as file:
        raw = list(csv.DictReader(file))
    if any(None in row or None in row.values() for row in raw):
        raise ValueError("Incomplete/misaligned CSV row (close the writer before analysis)")
    rows = [{key: float(value) for key, value in row.items()}
            for row in raw if float(row["valid"]) == 1]
    if any(not math.isfinite(value) for row in rows for value in row.values()):
        raise ValueError("Nonfinite valid diagnostic row")
    summary = analyze(rows)
    summary["invalid_rows"] = len(raw) - len(rows)
    prefix = args.csv.with_name(args.csv.stem + "-report")
    prefix.with_suffix(".json").write_text(json.dumps(summary, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times = [row["game_time_s"] for row in rows]
    fig, axes = plt.subplots(5, 1, figsize=(12, 12), sharex=True)
    for field, label in [("cpu_surface_up_m", "Unreal CPU point surface (water clock)"),
                         ("solver_plane_up_m", "Actual solver plane (physics clock)"),
                         ("boat_up_m", "Boat reference elevation")]:
        axes[0].plot(times, [r[field] for r in rows], label=label, linewidth=1)
    for field, label in [("signed_error_m", "CPU - solver"), ("abs_error_m", "Absolute error")]:
        axes[1].plot(times, [r[field] for r in rows], label=label, linewidth=1)
    for term in TERMS:
        axes[2].plot(times, [r[term_key(term)] for r in rows], label=term, linewidth=1)
    axes[3].plot(times, [r["water_minus_physics_s"] for r in rows], label="Water - actual wave clock")
    if "water_minus_original_s" in rows[0]:
        axes[3].plot(times, [r["water_minus_original_s"] for r in rows], label="Water - original physics clock", alpha=0.7)
    for field in ("roll_deg", "pitch_deg"):
        axes[4].plot(times, [r[field] for r in rows], label=field, linewidth=1)
    for ax, label in zip(axes, ("Elevation, up (m)", "Surface error (m)", "Error terms (m)", "Clock offset (s)", "Attitude (deg)")):
        ax.set_ylabel(label)
        ax.grid(alpha=0.25)
        ax.legend(loc="upper right", fontsize=8)
    axes[0].set_title("Otter CPU water surface vs actual solver plane — diagnostics only")
    axes[-1].set_xlabel("Game time at CPU query (s); boat/plane use the logged solver-input timestamp")
    fig.tight_layout()
    fig.savefig(prefix.with_suffix(".png"), dpi=160)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
