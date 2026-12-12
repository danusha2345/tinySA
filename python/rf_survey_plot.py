#!/usr/bin/env python3
"""Visualizer and differential baseline analyzer for tinySA Ultra RF Survey CSV files.

Usage:
  python3 rf_survey_plot.py SR_261211_232911.CSV [-o overview.png]
  python3 rf_survey_plot.py SR_new.CSV --baseline SR_bg.CSV [--delta-thr 6] [-o diff.png]
"""

import argparse
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_survey_csv(path):
    meta = []
    p1_f, p1_avg, p1_pk, p1_nf = [], [], [], []
    zones = {}
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                meta.append(line)
                continue
            if line.startswith("Freq_Hz"):
                continue
            parts = line.split(",")
            if len(parts) < 7:
                continue
            freq_mhz = float(parts[0]) / 1e6
            avg = float(parts[1])
            pk = float(parts[2])
            rbw_khz = float(parts[3]) / 1e3
            p = int(parts[4])
            zid = int(parts[5])
            nf = float(parts[6])
            if p == 1:
                p1_f.append(freq_mhz)
                p1_avg.append(avg)
                p1_pk.append(pk)
                p1_nf.append(nf)
            else:
                z = zones.setdefault(zid, {"f": [], "avg": [], "pk": [], "rbw_khz": rbw_khz, "nf": nf})
                z["f"].append(freq_mhz)
                z["avg"].append(avg)
                z["pk"].append(pk)
    return {
        "meta": meta,
        "p1_f": np.array(p1_f),
        "p1_avg": np.array(p1_avg),
        "p1_pk": np.array(p1_pk),
        "p1_nf": np.array(p1_nf),
        "zones": zones,
    }


def classify_signal(peak_dbm, avg_dbm):
    delta = peak_dbm - avg_dbm
    if delta < 3.0:
        return "CW"
    if delta > 8.0:
        return "PLS"
    return "MOD"


def plot_single(data, title, out_png):
    zones = data["zones"]
    zone_stats = []
    for zid, z in zones.items():
        fa = np.array(z["f"])
        aa = np.array(z["avg"])
        pa = np.array(z["pk"])
        idx = int(np.argmax(pa))
        zone_stats.append({
            "zid": zid,
            "f_start": float(fa.min()),
            "f_stop": float(fa.max()),
            "peak_f": float(fa[idx]),
            "peak_dbm": float(pa[idx]),
            "avg_dbm": float(aa[idx]),
            "nf": z["nf"],
            "snr": float(pa[idx] - z["nf"]),
            "rbw_khz": z["rbw_khz"],
            "kind": classify_signal(float(pa[idx]), float(aa[idx])),
            "pts": len(fa),
        })
    zone_stats.sort(key=lambda x: x["peak_dbm"], reverse=True)

    print(f"Pass 1 points: {len(data['p1_f'])}, Pass 2 zones: {len(zone_stats)}")
    if zone_stats:
        print(f"{'ID':>3} {'Start(MHz)':>10} {'Stop(MHz)':>10} {'Peak(MHz)':>10} {'Pk(dBm)':>8} {'Avg(dBm)':>9} {'SNR':>6} {'RBW(k)':>7} {'Type':>5}")
        for zs in zone_stats[:15]:
            print(f"{zs['zid']:>3} {zs['f_start']:>10.3f} {zs['f_stop']:>10.3f} {zs['peak_f']:>10.3f} "
                  f"{zs['peak_dbm']:>8.1f} {zs['avg_dbm']:>9.1f} {zs['snr']:>6.1f} {zs['rbw_khz']:>7.1f} {zs['kind']:>5}")

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(16, 11), dpi=130)
    gs = fig.add_gridspec(3, 3, height_ratios=[1.4, 1.0, 1.0], hspace=0.35, wspace=0.25)

    ax0 = fig.add_subplot(gs[0, :])
    ax0.plot(data["p1_f"], data["p1_pk"], color="#ff8c42", alpha=0.35, linewidth=0.45, label="Pass 1 Peak")
    ax0.plot(data["p1_f"], data["p1_avg"], color="#38bdf8", linewidth=0.6, label="Pass 1 Averaged")
    ax0.plot(data["p1_f"], data["p1_nf"], color="#94a3b8", linestyle="--", linewidth=0.7, label="Noise Floor")
    for zs in zone_stats:
        ax0.axvspan(zs["f_start"], zs["f_stop"], color="#22c55e", alpha=0.14)
    for zs in zone_stats[:10]:
        ax0.annotate(f"{zs['peak_f']:.1f}M\n({zs['peak_dbm']:.0f})",
                     xy=(zs["peak_f"], zs["peak_dbm"]),
                     xytext=(0, 8), textcoords="offset points",
                     ha="center", fontsize=7.5, color="#facc15")
    ax0.set_title(title, fontsize=12, pad=10)
    ax0.set_xlabel("Frequency (MHz)")
    ax0.set_ylabel("Level (dBm)")
    if len(data["p1_f"]):
        ax0.set_xlim(data["p1_f"].min(), data["p1_f"].max())
    ax0.grid(True, alpha=0.2)
    ax0.legend(loc="upper right", fontsize=8.5)

    for idx, zs in enumerate(zone_stats[:6]):
        ax = fig.add_subplot(gs[1 + idx // 3, idx % 3])
        z = zones[zs["zid"]]
        ax.plot(z["f"], z["pk"], color="#ff8c42", alpha=0.35, linewidth=0.45, label="Peak")
        ax.plot(z["f"], z["avg"], color="#22c55e", linewidth=0.6, label="Avg")
        ax.axhline(z["nf"], color="#94a3b8", linestyle="--", linewidth=0.7)
        ax.set_title(f"Z#{zs['zid']} {zs['peak_f']:.3f}MHz | {zs['peak_dbm']:.1f}dBm | RBW {zs['rbw_khz']:.1f}k [{zs['kind']}]",
                     fontsize=8.5)
        ax.set_xlabel("MHz", fontsize=8)
        ax.set_ylabel("dBm", fontsize=8)
        ax.tick_params(labelsize=7.5)
        ax.grid(True, alpha=0.2)
        if idx == 0:
            ax.legend(fontsize=7.5, loc="upper right")

    fig.savefig(out_png, bbox_inches="tight")
    print(f"Saved: {out_png}")


def plot_diff(new_data, bg_data, delta_thr, title, out_png):
    f_new = new_data["p1_f"]
    f_bg = bg_data["p1_f"]
    f_lo = max(float(f_new.min()), float(f_bg.min()))
    f_hi = min(float(f_new.max()), float(f_bg.max()))
    mask = (f_new >= f_lo) & (f_new <= f_hi)
    f = f_new[mask]
    new_avg = new_data["p1_avg"][mask]
    new_pk = new_data["p1_pk"][mask]

    bg_avg_interp = np.interp(f, f_bg, bg_data["p1_avg"])
    bg_pk_interp = np.interp(f, f_bg, bg_data["p1_pk"])
    delta_avg = new_avg - bg_avg_interp
    delta_pk = new_pk - bg_pk_interp

    hits = np.where(np.maximum(delta_avg, delta_pk) >= delta_thr)[0]
    bands = []
    for i in hits:
        d = max(float(delta_avg[i]), float(delta_pk[i]))
        if not bands or f[i] - bands[-1][1] > 5.0:
            bands.append([float(f[i]), float(f[i]), float(f[i]), d, float(new_pk[i]), float(new_avg[i])])
        else:
            bands[-1][1] = float(f[i])
            if d > bands[-1][3]:
                bands[-1][2] = float(f[i])
                bands[-1][3] = d
                bands[-1][4] = float(new_pk[i])
                bands[-1][5] = float(new_avg[i])

    bands.sort(key=lambda b: b[3], reverse=True)
    print(f"Differential signals (Delta >= +{delta_thr:.1f} dB): {len(bands)} bands")
    for b in bands[:15]:
        print(f"  {b[0]:8.3f} - {b[1]:8.3f} MHz | Peak {b[2]:8.3f} MHz | +{b[3]:5.1f} dB (Pk {b[4]:.1f} / Avg {b[5]:.1f} dBm)")

    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 1, figsize=(15, 8.5), dpi=130, sharex=True)

    axes[0].plot(f, bg_avg_interp, color="#94a3b8", linewidth=0.6, alpha=0.8, label="Baseline Avg")
    axes[0].plot(f, new_avg, color="#38bdf8", linewidth=0.65, label="Current Avg")
    axes[0].plot(f, new_pk, color="#ff8c42", linewidth=0.45, alpha=0.45, label="Current Peak")
    for b in bands:
        axes[0].axvspan(b[0], b[1], color="#ef4444", alpha=0.18)
    axes[0].set_title(title, fontsize=12)
    axes[0].set_ylabel("Level (dBm)")
    axes[0].grid(True, alpha=0.2)
    axes[0].legend(fontsize=8.5, loc="upper right")

    axes[1].plot(f, delta_pk, color="#ff8c42", linewidth=0.5, alpha=0.5, label="Delta Peak (New - Baseline)")
    axes[1].plot(f, delta_avg, color="#22c55e", linewidth=0.7, label="Delta Avg (New - Baseline)")
    axes[1].axhline(delta_thr, color="#ef4444", linestyle="--", linewidth=0.8, label=f"Threshold (+{delta_thr:.0f} dB)")
    axes[1].axhline(0.0, color="#64748b", linewidth=0.6)
    for b in bands[:10]:
        axes[1].annotate(f"{b[2]:.1f}M\n(+{b[3]:.0f}dB)",
                         xy=(b[2], b[3]), xytext=(0, 6), textcoords="offset points",
                         ha="center", fontsize=7.5, color="#facc15")
    axes[1].set_xlabel("Frequency (MHz)")
    axes[1].set_ylabel("Delta (dB)")
    axes[1].set_xlim(f_lo, f_hi)
    axes[1].grid(True, alpha=0.2)
    axes[1].legend(fontsize=8.5, loc="upper right")

    plt.tight_layout()
    fig.savefig(out_png)
    print(f"Saved: {out_png}")


def main():
    ap = argparse.ArgumentParser(description="Plot tinySA Ultra RF Survey CSV (single or baseline diff)")
    ap.add_argument("csv", help="Primary RF Survey CSV file")
    ap.add_argument("--baseline", "-b", help="Optional baseline CSV file for differential comparison")
    ap.add_argument("--delta-thr", type=float, default=6.0, help="Delta threshold in dB for diff mode (default: 6.0)")
    ap.add_argument("--out", "-o", help="Output PNG path")
    args = ap.parse_args()

    data = load_survey_csv(args.csv)
    if len(data["p1_f"]) == 0:
        print("Error: no Pass 1 rows found in", args.csv, file=sys.stderr)
        sys.exit(1)

    if args.baseline:
        bg = load_survey_csv(args.baseline)
        out_png = args.out or (os.path.splitext(args.csv)[0] + "_diff.png")
        title = f"RF Survey Diff: {os.path.basename(args.csv)} vs {os.path.basename(args.baseline)}"
        plot_diff(data, bg, args.delta_thr, title, out_png)
    else:
        out_png = args.out or (os.path.splitext(args.csv)[0] + "_plot.png")
        title = f"tinySA Ultra RF Survey: {os.path.basename(args.csv)}"
        plot_single(data, title, out_png)


if __name__ == "__main__":
    main()
