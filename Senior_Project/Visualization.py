"""Plots phyphox recordings together with what the C++ program detected.

Run the C++ program first: it writes results/<name>_maneuvers.csv (aggressive
maneuvers), results/<name>_windows.csv (30 s tailgating windows) and
results/<name>_events.csv (braking/acceleration events). This script only
draws those results; it does not detect anything itself.
"""
import argparse
from pathlib import Path
import re

import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import numpy as np
import pandas as pd


def load_acceleration(path):
    df = pd.read_csv(path, encoding="utf-8-sig")
    names = {str(col).strip().lower(): col for col in df.columns}
    if "time (s)" not in names:
        raise ValueError(f"Missing 'Time (s)' column in {path}")

    axes = []
    for axis in "xyz":
        options = [f"{axis} (m/s^2)", f"linear acceleration {axis} (m/s^2)"]
        key = next((names[k] for k in options if k in names), None)
        if key is None:
            raise ValueError(f"Missing {axis.upper()} acceleration column in {path}")
        axes.append(key)

    selected = df[[names["time (s)"], *axes]].apply(pd.to_numeric, errors="coerce")
    selected = selected.replace([np.inf, -np.inf], np.nan).dropna()
    selected = selected.sort_values(selected.columns[0]).drop_duplicates(
        subset=selected.columns[0]
    )
    if selected.empty:
        raise ValueError("The acceleration CSV has no usable rows")

    values = selected.to_numpy(dtype=float)
    times = values[:, 0]
    xyz = values[:, 1:4]
    magnitude = np.linalg.norm(xyz, axis=1)
    return times, xyz, magnitude


def load_gps(path):
    df = pd.read_csv(path, encoding="utf-8-sig")
    if "Time (s)" not in df or "Velocity (m/s)" not in df:
        raise ValueError("GPS CSV needs 'Time (s)' and 'Velocity (m/s)' columns")
    gps = df[["Time (s)", "Velocity (m/s)"]].apply(pd.to_numeric, errors="coerce")
    gps = gps.replace([np.inf, -np.inf], np.nan).dropna().sort_values("Time (s)")
    gps = gps.drop_duplicates(subset="Time (s)")
    gps = gps[gps["Velocity (m/s)"] >= 0]
    return gps["Time (s)"].to_numpy(), gps["Velocity (m/s)"].to_numpy() * 3.6


def preserve_extremes(times, values, max_points=8000):
    """Keep min/max in each block. Ordinary step sampling can erase brief spikes."""
    n = len(times)
    if n <= max_points:
        return times, values
    step = int(np.ceil(n / (max_points / 4)))
    indices = []
    for first in range(0, n, step):
        last = min(n, first + step)
        segment = values[first:last]
        indices.extend((first, first + int(np.argmin(segment)),
                        first + int(np.argmax(segment)), last - 1))
    indices = np.unique(indices)
    return times[indices], values[indices]



# Colours for aggressive maneuver types written by the C++ program.
MANEUVER_COLOURS = {"BRAKING": "crimson", "ACCELERATION": "seagreen",
                    "OTHER": "grey", "UNLABELLED": "darkorange"}
EDGE_SECONDS = 8.0  # same edge marker as the C++ report (possible phone handling)


def results_key(source):
    """Name used by the C++ program: recording folder, or file name for raw_data2."""
    if source.parent.parent.name == "recordings":
        return source.parent.name
    return source.stem


def load_results(results_dir, key):
    """Read the C++ result CSVs for one recording; missing files become None."""
    def read(suffix):
        path = Path(results_dir) / f"{key}_{suffix}.csv"
        return pd.read_csv(path) if path.exists() else None
    return {"maneuvers": read("maneuvers"), "windows": read("windows"),
            "events": read("events")}


def add_axes(ax, times, xyz, events=None, detail=False):
    for i, name in enumerate("XYZ"):
        x, y = (times, xyz[:, i]) if detail else preserve_extremes(times, xyz[:, i])
        ax.plot(x, y, linewidth=0.9 if detail else 0.65, label=f"{name} axis", alpha=0.85)
    ax.axhline(0, linewidth=0.7, color="grey")
    # In close-ups, shade the braking/acceleration events used for tailgating.
    if detail and events is not None:
        for _, e in events.iterrows():
            colour = "crimson" if e["type"] == "BRAKING" else "seagreen"
            ax.axvspan(e["start_s"], e["end_s"], color=colour, alpha=0.10, linewidth=0)
            if e["rapid_switch"] == 1:
                ax.axvline(e["start_s"], color="purple", linewidth=1.2, alpha=0.8)
        ax.plot([], [], color="crimson", alpha=0.3, linewidth=8, label="Braking event")
        ax.plot([], [], color="seagreen", alpha=0.3, linewidth=8, label="Acceleration event")
        ax.plot([], [], color="purple", linewidth=1.2, label="Rapid brake→accel switch")
    ax.set_ylabel("Linear acceleration (m/s²)")
    ax.legend(loc="upper left", bbox_to_anchor=(1.005, 1.0), fontsize=9)
    ax.grid(alpha=0.25)


def add_magnitude(ax, times, magnitude, maneuvers, detail=False):
    x, y = (times, magnitude) if detail else preserve_extremes(times, magnitude)
    ax.plot(x, y, color="black", linewidth=0.95 if detail else 0.7, label="3D magnitude")
    top = float(magnitude.max())
    if maneuvers is not None and len(maneuvers):
        threshold = float(maneuvers["threshold_m_s2"].iloc[0])
        top = max(top, threshold)
        # Only maneuvers inside the plotted time range.
        maneuvers = maneuvers[(maneuvers["end_s"] >= times[0]) &
                              (maneuvers["start_s"] <= times[-1])]
        ax.axhline(threshold, color="darkorange", linestyle="--", linewidth=1.0,
                   label=f"Kaggle threshold ({threshold:.2f} m/s²)")
        shown = set()
        for _, m in maneuvers.iterrows():
            colour = MANEUVER_COLOURS.get(m["type"], "grey")
            ax.axvspan(m["start_s"], max(m["end_s"], m["start_s"] + 0.05),
                       color=colour, alpha=0.25, linewidth=0)
            label = m["type"].capitalize() if m["type"] not in shown else None
            shown.add(m["type"])
            ax.scatter(m["peak_time_s"], m["peak_m_s2"], color=colour, s=40,
                       zorder=5, label=label)
    ax.set_ylabel("Magnitude (m/s²)")
    ax.set_ylim(0, top * 1.12)
    ax.legend(loc="upper left", bbox_to_anchor=(1.005, 1.0), fontsize=9)
    ax.grid(alpha=0.25)


def add_speed(ax, gps, windows, events, start, end):
    gps_time, gps_speed = gps
    mask = (gps_time >= start) & (gps_time <= end)
    ax.plot(gps_time[mask], gps_speed[mask], marker=".", markersize=3,
            linewidth=1.1, color="tab:green", label="GPS speed")
    ax.axhline(60, color="grey", linestyle=":", linewidth=1.0, label="60 km/h gate")
    if windows is not None:
        top = max(float(gps_speed[mask].max()) if mask.any() else 60.0, 60.0) * 1.15
        for _, w in windows.iterrows():
            if w["end_s"] < start or w["start_s"] > end:
                continue
            if w["warning"] == 1:
                ax.axvspan(w["start_s"], w["end_s"], color="red", alpha=0.18, linewidth=0)
            elif w["sustained_high_speed"] == 1:
                ax.axvspan(w["start_s"], w["end_s"], color="gold", alpha=0.12, linewidth=0)
            centre = (w["start_s"] + w["end_s"]) / 2
            if w["rapid_switches"] > 0 and start <= centre <= end:
                ax.text(centre, top * 0.97,
                        str(int(w["rapid_switches"])), ha="center", va="top",
                        fontsize=8, color="purple")
        ax.set_ylim(0, top)
        ax.plot([], [], color="red", alpha=0.4, linewidth=8,
                label="POSSIBLE_TAILGATING_PATTERN window")
        ax.plot([], [], color="gold", alpha=0.4, linewidth=8,
                label="High-speed window (no warning)")
    if events is not None:
        switches = events[(events["rapid_switch"] == 1) &
                          (events["start_s"] >= start) & (events["start_s"] <= end)]
        ax.plot(switches["start_s"], np.full(len(switches), 2.0), "|",
                color="purple", markersize=12, label="Rapid brake→accel switch")
    ax.set_ylabel("GPS speed (km/h)")
    ax.legend(loc="upper left", bbox_to_anchor=(1.005, 1.0), fontsize=8)
    ax.grid(alpha=0.25)


def plot_recording(times, xyz, magnitude, gps, results, output, title,
                   start=None, end=None, subtitle=None):
    """Full recording when start/end are None, otherwise a close-up."""
    detail = start is not None
    start = times[0] if start is None else max(times[0], start)
    end = times[-1] if end is None else min(times[-1], end)
    mask = (times >= start) & (times <= end)
    t, a, m = times[mask], xyz[mask], magnitude[mask]

    has_gps = gps is not None and len(gps[0]) > 0
    rows = 3 if has_gps else 2
    fig, axes = plt.subplots(rows, 1, figsize=(15, 9 if has_gps else 7.5),
                             sharex=True, layout="constrained")
    add_axes(axes[0], t, a, results["events"], detail=detail)
    add_magnitude(axes[1], t, m, results["maneuvers"], detail=detail)
    if detail:
        axes[0].set_ylim(*padded_limits(a))
    if has_gps:
        add_speed(axes[2], gps, results["windows"], results["events"], start, end)

    axes[-1].set_xlim(start, end)
    axes[-1].xaxis.set_major_formatter(FuncFormatter(mmss))
    axes[-1].set_xlabel("Elapsed time (mm:ss)")
    if subtitle is None:
        subtitle = "Full recording (min/max sampling preserves brief spikes)"
    fig.suptitle(f"{title}\n{subtitle}", fontsize=13)
    fig.savefig(output, dpi=200, bbox_inches="tight")
    plt.close(fig)


def plot_one(source, gps_path, results_dir, output_dir, details, window):
    times, xyz, magnitude = load_acceleration(source)
    if gps_path is None and (source.parent / "Location.csv").exists():
        gps_path = source.parent / "Location.csv"
    gps = load_gps(gps_path) if gps_path is not None else None
    key = results_key(source)
    results = load_results(results_dir, key)
    if all(r is None for r in results.values()):
        print(f"Warning: no C++ results for '{key}' in {results_dir}/ - "
              "run the C++ program first. Plotting raw data only.")

    output_dir.mkdir(parents=True, exist_ok=True)
    title = f"{key} ({source.name})"
    overview = output_dir / f"{key}_overview.png"
    plot_recording(times, xyz, magnitude, gps, results, overview, title)
    print(f"Saved: {overview}")

    # Close-ups of the strongest aggressive maneuvers away from the recording edges.
    maneuvers = results["maneuvers"]
    if maneuvers is not None and len(maneuvers):
        inner = maneuvers[(maneuvers["start_s"] - times[0] >= EDGE_SECONDS) &
                          (times[-1] - maneuvers["end_s"] >= EDGE_SECONDS)]
        for number, (_, m) in enumerate(
                inner.sort_values("peak_m_s2", ascending=False).head(details).iterrows(), 1):
            centre = m["peak_time_s"]
            path = output_dir / f"{key}_maneuver_{number:02d}.png"
            plot_recording(times, xyz, magnitude, gps, results, path, title,
                           centre - window / 2, centre + window / 2,
                           f"Aggressive maneuver at {mmss(centre)}: {m['type']}, "
                           f"peak {m['peak_m_s2']:.2f} m/s²")
            print(f"Saved: {path}")

    # Close-ups of every 30 s window that received a tailgating warning.
    windows = results["windows"]
    if windows is not None:
        for number, (_, w) in enumerate(windows[windows["warning"] == 1].iterrows(), 1):
            path = output_dir / f"{key}_tailgating_{number:02d}.png"
            plot_recording(times, xyz, magnitude, gps, results, path, title,
                           w["start_s"] - 2, w["end_s"] + 2,
                           f"POSSIBLE_TAILGATING_PATTERN {mmss(w['start_s'])}-"
                           f"{mmss(w['end_s'])}: {int(w['rapid_switches'])} rapid switches, "
                           f"mean {w['mean_speed_kmh']:.0f} km/h")
            print(f"Saved: {path}")


ALL_RECORDINGS = ["raw_data2.csv",
                  "recordings/traffic_accel_only/Raw Data.csv",
                  "recordings/traffic/Linear Accelerometer.csv",
                  "recordings/traffic_extra/Linear Accelerometer.csv",
                  "recordings/highway/Linear Accelerometer.csv",
                  "recordings/mixed/Linear Accelerometer.csv"]


def find(path):
    """Look next to the current folder first, then next to this script."""
    path = Path(path)
    if not path.exists():
        path = Path(__file__).resolve().parent / path
    return path


def padded_limits(values, minimum_span=0.5):
    lower, upper = float(np.min(values)), float(np.max(values))
    pad = 0.12 * max(upper - lower, minimum_span)
    return lower - pad, upper + pad


def mmss(value, _pos=None):
    minutes, seconds = divmod(max(0, int(value)), 60)
    return f"{minutes:02d}:{seconds:02d}"


def plot_reference(path, output):
    """Optional independent Kaggle X-axis plot, not time-aligned with the trip."""
    df = pd.read_csv(path, encoding="utf-8-sig")
    columns = {c.lower(): c for c in df.columns}
    if "accx" not in columns or "timestamp" not in columns:
        raise ValueError("Reference CSV needs 'AccX' and 'Timestamp' columns")
    subset = df[[columns["timestamp"], columns["accx"]]].apply(pd.to_numeric, errors="coerce")
    subset = subset.dropna().sort_values(columns["timestamp"])
    if subset.empty:
        raise ValueError("No valid reference measurements")
    t = subset.iloc[:, 0].to_numpy(dtype=float)
    t = t - t[0]
    x = subset.iloc[:, 1].to_numpy(dtype=float)
    fig, ax = plt.subplots(figsize=(14, 4.5), layout="constrained")
    tx, xx = preserve_extremes(t, x)
    ax.plot(tx, xx, linewidth=0.8)
    ax.set(title="Kaggle reference X acceleration (separate recording)",
           xlabel="Relative source timestamp units", ylabel="AccX (m/s²)")
    ax.grid(alpha=0.25)
    fig.savefig(output, dpi=200)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--file", help="Acceleration CSV (default: all recordings)")
    parser.add_argument("--gps", help="Location.csv (found automatically next to --file)")
    parser.add_argument("--all", action="store_true",
                        help="Plot raw_data2.csv and every recording in recordings/")
    parser.add_argument("--results", default="results",
                        help="Folder with the C++ result CSVs")
    parser.add_argument("--reference", help="Kaggle CSV for an independent reference plot")
    parser.add_argument("--output", default="graphs", help="PNG output folder")
    parser.add_argument("--details", type=int, default=4,
                        help="Maximum number of maneuver close-ups per recording")
    parser.add_argument("--window", type=float, default=16.0,
                        help="Total seconds shown in each maneuver close-up")
    args = parser.parse_args()
    if args.details < 0 or args.window <= 0:
        parser.error("--details must be >= 0 and --window positive")

    results_dir = find(args.results)
    output_dir = Path(args.output)
    files = [args.file] if args.file else ALL_RECORDINGS
    for name in files:
        source = find(name)
        if not source.exists():
            print(f"Skipped (not found): {name}")
            continue
        gps_path = find(args.gps) if args.gps and not args.all else None
        plot_one(source, gps_path, results_dir, output_dir, args.details, args.window)

    if args.reference:
        reference = output_dir / "kaggle_reference.png"
        plot_reference(find(args.reference), reference)
        print(f"Saved: {reference}")


if __name__ == "__main__":
    main()
