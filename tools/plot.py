#!/usr/bin/env python3
"""Render the README figures from focsim CSV output.

Every figure is written twice, for GitHub's light and dark themes:
    <out>/<motor>_<figure>_light.png and <out>/<motor>_<figure>_dark.png

usage:
    python tools/plot.py <csv_dir> <out_dir> [--motor gimbal]
"""
import argparse
import csv
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Colours: one measured series (slot 1) against a neutral setpoint, so no
# panel depends on telling two hues apart. Checked with a colour-vision
# validator in both modes; slot 2 is only used for the near-zero d-axis
# current, which is also labelled directly on the plot.
THEMES = {
    "light": {
        "surface": "#ffffff", "ink": "#191919", "ink2": "#666666",
        "grid": "#e7e7e7", "axis": "#c2c2c2",
        "measured": "#257de0", "second": "#f47230", "setpoint": "#666666",
    },
    "dark": {
        "surface": "#191919", "ink": "#efefef", "ink2": "#9c9c9c",
        "grid": "#303030", "axis": "#474747",
        "measured": "#338ced", "second": "#e76624", "setpoint": "#9c9c9c",
    },
}

LINE = 1.5       # data lines [pt]
REF_LINE = 1.1   # setpoint lines [pt]
HAIR = 0.75      # grid / axis [pt]
DPI = 200

CAL_STATES = {1: "align", 2: "R", 3: "L", 4: "sweep +", 5: "settle", 6: "sweep −", 7: "settle"}


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def style(theme):
    t = THEMES[theme]
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Inter", "Helvetica", "Arial", "Liberation Sans", "DejaVu Sans"],
        "font.size": 9,
        "figure.facecolor": t["surface"],
        "axes.facecolor": t["surface"],
        "savefig.facecolor": t["surface"],
        "axes.edgecolor": t["axis"],
        "axes.linewidth": HAIR,
        "axes.labelcolor": t["ink2"],
        "axes.titlecolor": t["ink"],
        "axes.titlesize": 10,
        "axes.titleweight": "semibold",
        "axes.titlelocation": "left",
        "axes.titlepad": 8,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": t["grid"],
        "grid.linewidth": HAIR,
        "grid.linestyle": "-",
        "xtick.color": t["ink2"],
        "ytick.color": t["ink2"],
        "xtick.major.size": 0,
        "ytick.major.size": 0,
        "legend.frameon": False,
        "legend.labelcolor": t["ink2"],
        "lines.solid_capstyle": "round",
        "lines.solid_joinstyle": "round",
    })
    return t


def tidy(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def band(ax, t0, t1, t, label=None, y=0.3):
    """Shade a time window (e.g. load torque applied) with a light neutral wash.
    The label sits inside the plot (y in axes fraction), clear of the title."""
    ax.axvspan(t0, t1, color=t["ink"], alpha=0.06, lw=0)
    if label:
        ax.text((t0 + t1) / 2, y, label, transform=ax.get_xaxis_transform(),
                ha="center", va="center", fontsize=8, color=t["ink2"])


def windows(x, mask):
    """Contiguous [start, end) intervals where mask is true."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = x[i]
        if not m and start is not None:
            out.append((start, x[i]))
            start = None
    if start is not None:
        out.append((start, x[-1]))
    return out


def rise_overshoot(t, y, t0, t1, y0, y1):
    sel = (t >= t0) & (t < t1)
    ts, ys = t[sel], y[sel]
    span = y1 - y0
    prog = (ys - y0) / span
    t10 = ts[np.argmax(prog >= 0.1)]
    t90 = ts[np.argmax(prog >= 0.9)]
    over = max(0.0, float(np.max((ys - y1) * np.sign(span)))) / abs(span) * 100
    return t90 - t10, over


def save(fig, out, motor, name, theme):
    path = os.path.join(out, f"{motor}_{name}_{theme}.png")
    fig.savefig(path, dpi=DPI, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    return path


# ---------------------------------------------------------------- figures ---

def fig_overview(d, theme):
    t = style(theme)
    cur, vel, pos = d["current"], d["velocity"], d["position"]
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.1))

    ms = cur["t"] * 1e3
    rise, _ = rise_overshoot(cur["t"], cur["iq"], 0.005, 0.025, 0.0, cur["ref"].max())
    ax = axes[0]
    ax.plot(ms, cur["ref"], color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post")
    ax.plot(ms, cur["iq"], color=t["measured"], lw=LINE)
    ax.set_title(f"Current loop: {rise * 1e6:.0f} µs rise")
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("q-axis current [A]")

    ax = axes[1]
    band(ax, *windows(vel["t"], vel["t_load"] != 0)[0], t, "load")
    ax.plot(vel["t"], vel["ref"], color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post")
    ax.plot(vel["t"], vel["vel"], color=t["measured"], lw=LINE)
    ax.set_title("Speed loop: steps, load, reversal")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("speed [rad/s]")

    ax = axes[2]
    deg = 180 / math.pi
    err = abs(pos["ref"][-1] - pos["pos"][-1]) * deg
    band(ax, *windows(pos["t"], pos["t_load"] != 0)[0], t, "load")
    ax.plot(pos["t"], pos["ref"] * deg, color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post")
    ax.plot(pos["t"], pos["pos"] * deg, color=t["measured"], lw=LINE)
    ax.set_title(f"Position loop: {err:.3f}° final error")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("shaft angle [deg]")

    for ax in axes:
        tidy(ax)
    handles = [plt.Line2D([], [], color=t["setpoint"], lw=REF_LINE),
               plt.Line2D([], [], color=t["measured"], lw=LINE)]
    fig.legend(handles, ["setpoint", "measured (simulated motor)"], loc="upper right",
               ncol=2, bbox_to_anchor=(1.0, 1.08))
    fig.tight_layout(w_pad=2.5)
    return fig


def fig_current(d, theme):
    t = style(theme)
    cur = d["current"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.2), gridspec_kw={"width_ratios": [1.6, 1]})
    iq_step = cur["ref"].max()
    rise, over = rise_overshoot(cur["t"], cur["iq"], 0.005, 0.025, 0.0, iq_step)

    for ax, (lo, hi) in zip(axes, [(0, 50), (4.8, 6.0)]):
        ms = cur["t"] * 1e3
        sel = (ms >= lo) & (ms <= hi)
        ax.axhline(0, color=t["axis"], lw=HAIR)
        ax.plot(ms[sel], cur["ref"][sel], color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post",
                label="i_q setpoint")
        ax.plot(ms[sel], cur["iq"][sel], color=t["measured"], lw=LINE, label="i_q measured")
        ax.plot(ms[sel], cur["id"][sel], color=t["second"], lw=LINE, label="i_d measured")
        ax.set_xlim(lo, hi)
        ax.set_xlabel("time [ms]")
        tidy(ax)

    axes[0].set_title("Torque-producing current i_q follows its setpoint; i_d stays at zero")
    axes[0].set_ylabel("current [A]")
    axes[0].text(15, 0.04 * iq_step + 0.02, "i_d ≈ 0", color=t["ink2"], fontsize=8)
    axes[0].text(15, iq_step + 0.04, "i_q", color=t["ink2"], fontsize=8)
    axes[1].set_title(f"Zoom: {rise * 1e6:.0f} µs rise, {over:.1f} % overshoot")
    fig.tight_layout(w_pad=2.5)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 0.0))
    return fig


def fig_velocity(d, theme, i_max):
    t = style(theme)
    vel = d["velocity"]
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True,
                             gridspec_kw={"height_ratios": [1.6, 1]})
    load = windows(vel["t"], vel["t_load"] != 0)[0]

    ax = axes[0]
    band(ax, *load, t, "load torque on")
    ax.axhline(0, color=t["axis"], lw=HAIR)
    ax.plot(vel["t"], vel["ref"], color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post",
            label="setpoint")
    ax.plot(vel["t"], vel["vel"], color=t["measured"], lw=LINE, label="measured")
    ax.set_title("Speed: acceleration-limited steps, load-torque rejection, reversal")
    ax.set_ylabel("speed [rad/s]")
    ax.legend(loc="lower left", ncol=2)

    ax = axes[1]
    band(ax, *load, t)
    for s in (-1, 1):
        ax.axhline(s * i_max, color=t["axis"], lw=HAIR)
    ax.text(vel["t"][-1], i_max, "current limit", ha="right", va="bottom", fontsize=8,
            color=t["ink2"])
    ax.plot(vel["t"], vel["iq"], color=t["measured"], lw=LINE)
    ax.set_title("q-axis current (torque command)")
    ax.set_ylabel("current [A]")
    ax.set_xlabel("time [s]")
    for ax in axes:
        tidy(ax)
    fig.tight_layout(h_pad=1.5)
    return fig


def fig_position(d, theme, i_max):
    t = style(theme)
    pos = d["position"]
    deg = 180 / math.pi
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True,
                             gridspec_kw={"height_ratios": [1.6, 1]})
    load = windows(pos["t"], pos["t_load"] != 0)[0]

    ax = axes[0]
    band(ax, *load, t, "load torque on")
    ax.plot(pos["t"], pos["ref"] * deg, color=t["setpoint"], lw=REF_LINE, drawstyle="steps-post",
            label="setpoint")
    ax.plot(pos["t"], pos["pos"] * deg, color=t["measured"], lw=LINE, label="measured")
    ax.set_title("Position: 90°, −180° and +720° moves, then a load-torque step")
    ax.set_ylabel("shaft angle [deg]")
    ax.set_yticks([-180, 0, 180, 360, 540, 720])
    ax.legend(loc="upper left", ncol=2)

    ax = axes[1]
    band(ax, *load, t)
    for s in (-1, 1):
        ax.axhline(s * i_max, color=t["axis"], lw=HAIR)
    ax.text(pos["t"][-1], i_max, "current limit", ha="right", va="bottom", fontsize=8,
            color=t["ink2"])
    ax.plot(pos["t"], pos["iq"], color=t["measured"], lw=LINE)
    ax.set_title("q-axis current (torque command)")
    ax.set_ylabel("current [A]")
    ax.set_xlabel("time [s]")
    for ax in axes:
        tidy(ax)
    fig.tight_layout(h_pad=1.5)
    return fig


def fig_calibration(d, theme):
    t = style(theme)
    cal = d["calibration"]
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.0), sharex=True)
    state = cal["ref"].astype(int)

    # current along the commanded axis, from the phase currents
    th = cal["aux"]
    alpha = (2 * cal["ia"] - cal["ib"] - cal["ic"]) / 3
    beta = (cal["ib"] - cal["ic"]) / math.sqrt(3)
    i_cmd = alpha * np.cos(th) + beta * np.sin(th)

    # rotor electrical angle, referenced so it reads 0 once aligned
    end_align = np.argmax(state >= 2)
    rotor = cal["pos"] - 2 * math.pi * round(cal["pos"][end_align] / (2 * math.pi))

    for ax in axes:
        for k, (s, name) in enumerate(CAL_STATES.items()):
            iv = windows(cal["t"], state == s)
            if not iv:
                continue
            t0, t1 = iv[0]
            if k % 2 == 0:
                ax.axvspan(t0, t1, color=t["ink"], alpha=0.05, lw=0)
            if ax is axes[0]:
                ax.text((t0 + t1) / 2, 1.0, name, transform=ax.get_xaxis_transform(),
                        ha="center", va="bottom", fontsize=8, color=t["ink2"])
        tidy(ax)

    ax = axes[0]
    ax.plot(cal["t"], i_cmd, color=t["measured"], lw=LINE * 0.8)
    ax.set_title("Current on the commanded axis", pad=18)
    ax.set_ylabel("current [A]")

    ax = axes[1]
    ax.plot(cal["t"], th / (2 * math.pi), color=t["setpoint"], lw=REF_LINE, label="commanded field")
    ax.plot(cal["t"], rotor / (2 * math.pi), color=t["measured"], lw=LINE, label="rotor")
    ax.set_title("Electrical angle: the rotor follows the rotating field")
    ax.set_ylabel("electrical turns")
    ax.set_xlabel("time [s]")
    ax.legend(loc="upper left", ncol=2)
    fig.tight_layout(h_pad=1.5)
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("csv_dir")
    ap.add_argument("out_dir")
    ap.add_argument("--motor", default="gimbal")
    ap.add_argument("--i-max", type=float, default=None,
                    help="current limit drawn on the plots (default: 1.0 gimbal, 5.0 drone)")
    args = ap.parse_args()
    i_max = args.i_max or {"gimbal": 1.0, "drone": 5.0}.get(args.motor, 1.0)

    os.makedirs(args.out_dir, exist_ok=True)
    d = {s: load(os.path.join(args.csv_dir, f"{args.motor}_{s}.csv"))
         for s in ("calibration", "current", "velocity", "position")}

    figures = {
        "overview": lambda th: fig_overview(d, th),
        "calibration": lambda th: fig_calibration(d, th),
        "current": lambda th: fig_current(d, th),
        "velocity": lambda th: fig_velocity(d, th, i_max),
        "position": lambda th: fig_position(d, th, i_max),
    }
    for name, make in figures.items():
        for theme in THEMES:
            print(save(make(theme), args.out_dir, args.motor, name, theme))


if __name__ == "__main__":
    main()
