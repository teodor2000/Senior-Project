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


def choose_spikes(times, magnitude, count, window, threshold=None, edge_exclude=8.0):
    """Choose strong, separated magnitude peaks; guide line is not a classifier."""
    if threshold is None:
        threshold = float(np.quantile(magnitude, 0.995))

    # Find the maximum within each two-second interval.
    boundaries = np.searchsorted(times, np.arange(times[0], times[-1] + 2.0, 2.0))
    candidates = []
    for first, last in zip(boundaries[:-1], boundaries[1:]):
        if last <= first:
            continue
        index = first + int(np.argmax(magnitude[first:last]))
        # Start/end spikes can result from handling or attaching the phone.
        # They remain visible in the overview, but not selected by default.
        if times[0] + edge_exclude <= times[index] <= times[-1] - edge_exclude:
            candidates.append(index)
    if not candidates:
        candidates = [int(np.argmax(magnitude))]
    candidates.sort(key=lambda idx: magnitude[idx], reverse=True)

    chosen = []
    min_spacing = max(8.0, window)
    for index in candidates:
        if all(abs(times[index] - times[other]) >= min_spacing for other in chosen):
            chosen.append(index)
            if len(chosen) >= count:
                break
    return sorted(chosen, key=lambda idx: times[idx]), threshold


def padded_limits(values, minimum_span=0.5):
    lower, upper = float(np.min(values)), float(np.max(values))
    pad = 0.12 * max(upper - lower, minimum_span)
    return lower - pad, upper + pad


def mmss(value, _pos=None):
    minutes, seconds = divmod(max(0, int(value)), 60)
    return f"{minutes:02d}:{seconds:02d}"


def add_axes(ax, times, xyz, detail=False):
    for i, name in enumerate("XYZ"):
        x, y = (times, xyz[:, i]) if detail else preserve_extremes(times, xyz[:, i])
        ax.plot(x, y, linewidth=0.9 if detail else 0.65, label=f"{name} axis", alpha=0.85)
    ax.axhline(0, linewidth=0.7, color="grey")
    ax.set_ylabel("Linear acceleration (m/s²)")
    ax.legend(loc="upper right", ncol=3, fontsize=9)
    ax.grid(alpha=0.25)


def add_magnitude(ax, times, magnitude, spikes, threshold, detail=False):
    x, y = (times, magnitude) if detail else preserve_extremes(times, magnitude)
    ax.plot(x, y, color="black", linewidth=0.95 if detail else 0.7, label="3D magnitude")
    if threshold is not None:
        ax.axhline(threshold, color="darkorange", linestyle="--", linewidth=1.0,
                   label="Magnitude guide (not a warning)")
    if len(spikes):
        ax.scatter(times[spikes], magnitude[spikes], color="crimson", s=45,
                   zorder=5, label="Selected peaks")
    ax.set_ylabel("Magnitude (m/s²)")
    ax.set_ylim(bottom=0)
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(alpha=0.25)


def plot_recording(times, xyz, magnitude, spikes, threshold, gps, output, title,
                   half_width=None, chosen_index=None, focused=False):
    is_detail = chosen_index is not None
    has_gps = gps is not None and len(gps[0]) > 0
    rows = 3 if has_gps else 2
    fig, axes = plt.subplots(rows, 1, figsize=(15, 9 if has_gps else 7.5),
                             sharex=True, layout="constrained")
    ax_xyz, ax_mag = axes[:2]

    if is_detail:
        center = times[chosen_index]
        start = max(times[0], center - half_width)
        end = min(times[-1], center + half_width)
        mask = (times >= start) & (times <= end)
        t, a, m = times[mask], xyz[mask], magnitude[mask]
        # The local peak has a different index after slicing.
        local_spikes = np.array([int(np.searchsorted(t, center))])
        label = f"Spike close-up at {mmss(center)}  |  peak {magnitude[chosen_index]:.2f} m/s²"
    else:
        start, end = times[0], times[-1]
        t, a, m = times, xyz, magnitude
        local_spikes = np.asarray(spikes, dtype=int)
        label = ("Focused overview (extreme peaks deliberately clipped; see close-ups)"
                 if focused else "Full overview (min/max sampling preserves brief spikes)")

    add_axes(ax_xyz, t, a, detail=is_detail)
    add_magnitude(ax_mag, t, m, local_spikes, threshold, detail=is_detail)
    if focused and not is_detail:
        low, high = np.quantile(a, [0.005, 0.995])
        ax_xyz.set_ylim(low - 0.2, high + 0.2)
        ax_mag.set_ylim(0, max(float(np.quantile(m, 0.995)) * 1.25, 0.5))
    if is_detail:
        ax_xyz.set_ylim(*padded_limits(a))
        ax_mag.set_ylim(0, max(m.max(), threshold) * 1.12 if threshold is not None
                        else max(m.max() * 1.12, 0.5))
        ax_xyz.axvline(center, color="crimson", alpha=0.6, linestyle=":")
        ax_mag.axvline(center, color="crimson", alpha=0.6, linestyle=":")

    if has_gps:
        gps_time, gps_speed = gps
        gps_mask = (gps_time >= start) & (gps_time <= end)
        axes[2].plot(gps_time[gps_mask], gps_speed[gps_mask], marker=".",
                     markersize=3, linewidth=1.1, color="tab:green")
        axes[2].set_ylabel("GPS speed (km/h)")
        axes[2].grid(alpha=0.25)
        if is_detail:
            axes[2].axvline(center, color="crimson", alpha=0.6, linestyle=":")

    axes[-1].set_xlim(start, end)
    axes[-1].xaxis.set_major_formatter(FuncFormatter(mmss))
    axes[-1].set_xlabel("Elapsed time (mm:ss)")
    fig.suptitle(f"{title}\n{label}", fontsize=13)
    fig.savefig(output, dpi=200, bbox_inches="tight")
    plt.close(fig)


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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", default="raw_data2.csv", help="Acceleration CSV")
    parser.add_argument("--gps", help="Matching phyphox Location.csv (optional)")
    parser.add_argument("--reference", help="Kaggle CSV for an independent reference plot")
    parser.add_argument("--output", default="graphs", help="PNG output folder")
    parser.add_argument("--details", type=int, default=4, help="Number of close-up graphs")
    parser.add_argument("--window", type=float, default=16.0,
                        help="Total seconds shown in each close-up")
    parser.add_argument("--threshold", type=float, default=None,
                        help="Optional horizontal magnitude guide (m/s²); automatic guide is 99.5th percentile")
    parser.add_argument("--edge-exclude", type=float, default=8.0,
                        help="Ignore first/last N seconds when choosing peak close-ups")
    args = parser.parse_args()
    if args.details < 1 or args.window <= 0 or args.edge_exclude < 0:
        parser.error("--details must be >= 1, --window positive, and --edge-exclude >= 0")

    source = Path(args.file)
    if not source.exists():
        source = Path(__file__).resolve().parent / args.file
    if not source.exists():
        parser.error(f"Acceleration file not found: {args.file}")
    times, xyz, magnitude = load_acceleration(source)
    gps_path = Path(args.gps) if args.gps else None
    if gps_path is not None and not gps_path.exists():
        gps_path = Path(__file__).resolve().parent / args.gps
    gps = load_gps(gps_path) if gps_path is not None else None
    selected, threshold = choose_spikes(times, magnitude, args.details,
                                        args.window, args.threshold, args.edge_exclude)
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = re.sub(r"[^a-zA-Z0-9_-]+", "_", f"{source.parent.name}_{source.stem}")

    overview = output_dir / f"{stem}_overview.png"
    plot_recording(times, xyz, magnitude, selected, threshold, gps,
                   overview, f"{source.parent.name} / {source.name}")
    print(f"Saved: {overview}")
    focused = output_dir / f"{stem}_overview_focused.png"
    plot_recording(times, xyz, magnitude, selected, threshold, gps,
                   focused, f"{source.parent.name} / {source.name}", focused=True)
    print(f"Saved: {focused} (vertical scale clips extreme peaks; close-ups do not)")
    for number, index in enumerate(selected, 1):
        detail = output_dir / f"{stem}_spike_{number:02d}.png"
        plot_recording(times, xyz, magnitude, selected, threshold, gps,
                       detail, f"{source.parent.name} / {source.name}", half_width=args.window / 2,
                       chosen_index=index)
        print(f"Saved: {detail}  ({times[index]:.2f}s; {magnitude[index]:.2f} m/s²)")

    summary = pd.DataFrame({"time_s": times[selected], "magnitude_m_s2": magnitude[selected],
                            "x_m_s2": xyz[selected, 0], "y_m_s2": xyz[selected, 1],
                            "z_m_s2": xyz[selected, 2]})
    summary_path = output_dir / f"{stem}_selected_peaks.csv"
    summary.to_csv(summary_path, index=False)
    print(f"Saved: {summary_path}")
    print(f"Magnitude guide: {threshold:.2f} m/s² (visualization only; not a warning)")

    if args.reference:
        reference = output_dir / f"{stem}_reference.png"
        ref_path = Path(args.reference)
        if not ref_path.exists():
            ref_path = Path(__file__).resolve().parent / args.reference
        plot_reference(ref_path, reference)
        print(f"Saved: {reference}")


if __name__ == "__main__":
    main()
