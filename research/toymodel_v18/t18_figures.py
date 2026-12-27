#!/usr/bin/env python3
"""
toymodel_v18: figures for quantgrav_reduction.tex, drawn from the results_*.json files of the stages.

No number is computed here; every point is read from a results file written by its module.

    figure                 file                      source
    the lean               figures/arrow_lean.png    results_arrow.json (S5), results_rulef.json (S18)
    matter that falls      figures/matter_fall.png   results_planar.json (S14)
    the strip mode         figures/strip_mode.png    results_strip.json (S15), results_friction.json (S17)
    a choice of two        figures/frames.png        results_frames.json (S20)
    a field that is late   figures/late_field.png    results_retard.json (S22), results_stripd.json (S23)

Run:  python3 t18_figures.py        (writes the five PNG files into figures/)
"""
from __future__ import annotations

import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FixedLocator, NullLocator  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
INK, BLUE, ORANGE, GREY = "#222222", "#1F5FA8", "#C4581A", "#6B6B6B"
PAGE, COLUMN = 7.2, 3.5


def style():
    plt.rcParams.update({
        "font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
        "axes.spines.top": False, "axes.spines.right": False, "xtick.direction": "out", "ytick.direction": "out",
        "legend.frameon": False, "axes.titleweight": "regular", "axes.titlelocation": "left",
        "savefig.dpi": 400, "savefig.bbox": "tight", "lines.linewidth": 1.2, "lines.markersize": 4.5, "axes.linewidth": 0.8,
    })


def load(name):
    with open(os.path.join(HERE, "results_%s.json" % name)) as f:
        return json.load(f)


def letter(ax, s):
    ax.text(-0.2, 1.04, s, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="left")


def plain_log(ax, axis, ticks):
    a = ax.xaxis if axis == "x" else ax.yaxis
    a.set_major_locator(FixedLocator(ticks))
    a.set_minor_locator(NullLocator())
    a.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, p: ("%g" % v)))


# ---------------------------------------------------------------------------------------------
def fig_arrow():
    """The lean of the film: against the strength of the rule (Rule D), and against friction (Rule F)."""
    arrow, rulef = load("arrow"), load("rulef")
    d = sorted((f for f in arrow["films"] if f["rule"] == "D" and f["kappa"] > 0), key=lambda f: f["kappa"])
    j = sorted((f for f in arrow["films"] if f["rule"] == "J"), key=lambda f: f["kappa"])
    ff = sorted((f for f in rulef["films"] if f["a"] >= 0), key=lambda f: f["a"])
    fig, axs = plt.subplots(1, 3, figsize=(PAGE - 0.12, 2.35), layout="constrained")
    ax = axs[0]
    k = [f["kappa"] for f in d]
    ax.plot(k, [f["lean_identity"] for f in d], "-", color=GREY, lw=1.0, zorder=1)
    ax.plot(k, [f["lean_identity"] for f in d], "s", mfc="white", mec=GREY, ms=6.5, zorder=2, label=r"$(\kappa/\Gamma)\,E[y^4]$")
    ax.plot(k, [f["lean"] for f in d], "o", color=INK, zorder=3, label="film, Rule D")
    ax.plot([f["kappa"] for f in j], [f["lean"] for f in j], "^", color=ORANGE, zorder=3, label="film, jump rule")
    ax.set_xscale("log")
    plain_log(ax, "x", [0.5, 1, 2, 4, 8])
    ax.set_xlim(0.4, 10)
    ax.set_ylim(0, 0.25)
    ax.set_xlabel(r"strength of the rule, $\kappa/\Gamma$")
    ax.set_ylabel(r"lean, $E[z\,y]$")
    ax.legend(loc="lower center", handletextpad=0.3, borderaxespad=0.2)
    letter(ax, "a")
    ax = axs[1]
    a = [f["a"] for f in ff]
    ax.plot(a, [f["lean"] for f in ff], "-o", color=INK)
    ax.set_xlim(-0.04, 1.04)
    ax.set_ylim(-0.008, 0.25)
    ax.set_xlabel(r"friction, $a=2\Gamma\tau$")
    ax.set_ylabel(r"lean, $E[z\,y]$")
    letter(ax, "b")
    ax = axs[2]
    aa = [i / 100 for i in range(101)]
    ax.plot(aa, [2 * t / (1 + t * t) for t in aa], "-", color=BLUE, lw=1.0, zorder=1)
    ax.plot(a, [f["x_mean"] for f in ff], "D", color=BLUE, zorder=3)
    ax.plot(a, [f["z2"] for f in ff], "-o", color=INK, zorder=3)
    ax.text(0.99, 0.80, r"cooled, $E[x]$", color=BLUE, ha="right", va="top", fontsize=8)
    ax.text(0.52, 0.50, r"reduced, $E[z^2]$", color=INK, ha="left", va="top", fontsize=8)
    ax.set_xlim(-0.04, 1.04)
    ax.set_ylim(-0.03, 1.05)
    ax.set_xlabel(r"friction, $a=2\Gamma\tau$")
    ax.set_ylabel("mean over the film")
    letter(ax, "c")
    return fig


def fig_matter():
    """Matter whose rest energy is made of hops: the fall at rest, and the two valleys when it moves."""
    r = load("planar")
    fig, axs = plt.subplots(1, 2, figsize=(PAGE - 0.12, 2.5), layout="constrained", gridspec_kw={"width_ratios": [1, 1.25]})
    ax = axs[0]
    ax.axhline(1.0, color=GREY, lw=0.8, zorder=1)
    ax.plot([f["gap"] for f in r["fall"]], [f["ratio"] for f in r["fall"]], "o", color=INK, zorder=3)
    place = {0.2: (2, 6, "right", "bottom"), 0.3: (-4, -6, "right", "top"), 0.4: (0, -7, "center", "top"), 0.5131: (6, 5, "left", "bottom")}
    for f in r["fall"]:
        dx, dy, ha, va = place[f["s"]]
        ax.annotate("s/t = %g" % f["s"], (f["gap"], f["ratio"]), xytext=(dx, dy), textcoords="offset points", ha=ha, va=va, fontsize=7, color=GREY)
    ax.set_xscale("log")
    plain_log(ax, "x", [0.05, 0.1, 0.2, 0.5, 1])
    ax.set_xlim(0.03, 1.6)
    ax.set_ylim(0.995, 1.005)
    ax.set_yticks([0.996, 0.998, 1.0, 1.002, 1.004])
    ax.set_xlabel("gap (rest energy)")
    ax.set_ylabel(r"acceleration at rest $/\ (-v^2 N\nabla N)$")
    letter(ax, "a")
    ax = axs[1]
    series = [(0.3, 0.0, INK, "o", "-"), (0.3, math.pi / 6, INK, "s", "--"), (0.5131, 0.0, BLUE, "o", "-"), (0.5131, math.pi / 6, BLUE, "s", "--")]
    for s, th, col, mk, ls in series:
        rows = sorted((v for v in r["valleys"] if v["s"] == s and abs(v["theta"] - th) < 1e-6), key=lambda v: v["speed"])
        ax.plot([v["speed"] for v in rows], [v["valley_difference"] for v in rows], ls, marker=mk, color=col,
                mfc=col if th == 0 else "white", label=("along a lattice direction" if th == 0 else r"at 30$^\circ$ to it") if s == 0.3 else None)
    ax.text(0.047, 0.115, "s/t = 0.3", color=INK, fontsize=8, ha="left", va="bottom")
    ax.text(0.047, 0.0125, "s/t = 0.5131", color=BLUE, fontsize=8, ha="left", va="bottom")
    ax.set_xscale("log")
    ax.set_yscale("log")
    plain_log(ax, "x", [0.05, 0.1, 0.2])
    plain_log(ax, "y", [0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5])
    ax.set_xlim(0.042, 0.24)
    ax.set_ylim(0.0012, 0.6)
    ax.set_xlabel("speed / limiting speed")
    ax.set_ylabel("difference of the fall\nbetween the valleys")
    ax.legend(loc="lower right", handlelength=2.6, borderaxespad=0.2)
    letter(ax, "b")
    return fig


def fig_strip():
    """The mode of the strip at the massless point: frequency over width, Rule D and Rule F."""
    fr, st = load("friction"), load("strip")
    fig, ax = plt.subplots(figsize=(COLUMN - 0.12, 2.7), layout="constrained")
    d_strong = [x for x in st["mode"] if x["kappa"] == 1.0][0]
    d_weak = [x for x in st["mode_weak"] if x["kappa"] == 1.0][0]
    for G, col, mk, dref, lab in ((0.1, BLUE, "s", d_weak, r"$G=\kappa/10$"), (0.5, INK, "o", d_strong, r"$G=\kappa/2$")):
        rows = sorted((x for x in fr["mode"] if x["G"] == G and x["kappa"] == 1.0 and x["tau"] >= 0.1), key=lambda x: x["tau"])
        ax.plot([x["tau"] for x in rows], [x["omega"] / x["gamma"] for x in rows], "-", marker=mk, color=col)
        ax.plot([0.0], [dref["omega"] / dref["gamma"]], marker=mk, mfc="white", mec=col, ms=6.5, ls="none")
        ax.text(rows[-1]["tau"] + 0.012, rows[-1]["omega"] / rows[-1]["gamma"], lab, color=col, fontsize=8, va="center", ha="left")
    ax.text(0.022, 2.9, "Rule D", color=GREY, fontsize=8, ha="left", va="center")
    ax.text(0.20, 110, "Rule F", color=GREY, fontsize=8, ha="center", va="bottom")
    ax.set_yscale("log")
    plain_log(ax, "y", [1, 2, 5, 10, 20, 50, 100])
    ax.set_xlim(-0.025, 0.47)
    ax.set_ylim(0.8, 200)
    ax.set_xticks([0, 0.1, 0.2, 0.35])
    ax.set_xticklabels(["0", "0.1", "0.2", "0.35"])
    ax.set_xlabel(r"friction time, $\tau$ (units of $1/g$)")
    ax.set_ylabel("frequency / width of the mode")
    return fig


def fig_frames():
    """One body on a ring: Rule D is the same at every speed and heats; Rule F cools and drags."""
    r = load("frames")
    fig, axs = plt.subplots(1, 2, figsize=(PAGE - 0.12, 2.5), layout="constrained")
    ax = axs[0]
    ax.axhline(0.0, color=GREY, lw=0.6, zorder=1)
    for o, col, mk in zip(r["one_body"], (INK, BLUE), ("o", "s")):
        h0 = o["heating_formula_D"]
        for rule, ls, filled in (("D", "--", False), ("F", "-", True)):
            rows = [x for x in o["rows"] if x["rule"] == rule]
            ax.plot([x["v"] for x in rows], [x["heating"] / h0 for x in rows], ls, marker=mk, color=col, mfc=col if filled else "white",
                    label="Rule %s, m = %g" % (rule, o["m"]))
    ax.set_xlim(-0.15, 3.2)
    ax.set_ylim(-7, 2.2)
    ax.set_xlabel("speed of the body")
    ax.set_ylabel("heating rate / Rule D's")
    ax.legend(loc="lower left", borderaxespad=0.2, handlelength=2.6)
    letter(ax, "a")
    ax = axs[1]
    ax.axhline(0.0, color=GREY, lw=0.6, zorder=1)
    for o, col, mk in zip(r["one_body"], (INK, BLUE), ("o", "s")):
        for rule, ls, filled in (("D", "--", False), ("F", "-", True)):
            rows = [x for x in o["rows"] if x["rule"] == rule]
            ax.plot([x["v"] for x in rows], [1e3 * x["force"] / o["m"] for x in rows], ls, marker=mk, color=col, mfc=col if filled else "white")
    ax.text(3.05, -3.2, "m = 1", color=INK, fontsize=8, ha="right", va="top")
    ax.text(1.5, -3.25, "m = 2", color=BLUE, fontsize=8, ha="left", va="top")
    ax.text(3.0, 0.12, "Rule D, both masses", color=GREY, fontsize=8, ha="right", va="bottom")
    ax.set_xlim(-0.15, 3.2)
    ax.set_ylim(-4.2, 0.9)
    ax.set_xlabel("speed of the body")
    ax.set_ylabel(r"acceleration from the rule ($10^{-3}$)")
    letter(ax, "b")
    return fig


def fig_late():
    """A field that arrives late: one pair, and the strip at its massless point, against the delay."""
    rt, sd = load("retard"), load("stripd")
    fig, axs = plt.subplots(1, 3, figsize=(PAGE - 0.12, 2.35), layout="constrained")
    ax = axs[0]
    rows = sorted((x for x in rt["cases"] + rt["long_delays"] if x["g"] == -1.0 and x["Gamma"] == 1.0), key=lambda x: x["delay"])
    d = [x["delay"] for x in rows]
    dd = [i / 200 for i in range(0, 61)]
    ax.plot(dd, [2 * t / (1 + t * t) for t in dd], "--", color=GREY, lw=1.0, zorder=1)          # first order: a = d (Gamma = 1, eta = 1)
    ax.plot(d, [x["x_simulated"] for x in rows], "-o", color=INK, zorder=3)
    rep = [x for x in rt["cases"] if x["g"] == 1.0][0]
    ax.plot([rep["delay"]], [rep["x_simulated"]], "s", mfc="white", mec=ORANGE, ms=6.5, zorder=3)
    ax.axhline(0.0, color=GREY, lw=0.6, zorder=0)
    ax.text(0.33, 0.50, "first order", color=GREY, fontsize=8, ha="left", va="center")
    ax.text(0.62, 0.31, "attractive", color=INK, fontsize=8, ha="left", va="bottom")
    ax.text(0.17, -0.16, "repulsive", color=ORANGE, fontsize=8, ha="left", va="center")
    ax.set_xlim(-0.06, 1.6)
    ax.set_ylim(-0.25, 0.62)
    ax.set_xlabel(r"delay of the field, $d$")
    ax.set_ylabel(r"one pair: polarisation $E[x]$")
    letter(ax, "a")
    rows = sorted(sd["late_field"], key=lambda x: x["delay"])
    d = [x["delay"] for x in rows]
    ax = axs[1]
    hot = [x for x in sd["rule_f"] if x["tau"] == 0.0][0]["energy_above_ground_per_site"]
    ax.axhline(hot, color=GREY, lw=0.8, ls=":", zorder=1)
    ax.text(1.62, hot - 0.04, "fully mixed", color=GREY, fontsize=7, ha="right", va="top")
    ax.plot(d, [x["energy_above_ground_per_site"] for x in rows], "-o", color=INK, zorder=3)
    ax.set_xlim(-0.08, 1.7)
    ax.set_ylim(0, 1.4)
    ax.set_xticks([0, 0.4, 0.8, 1.2, 1.6])
    ax.set_xlabel(r"delay of the field, $d$")
    ax.set_ylabel("strip: energy above ground\nper diamond")
    letter(ax, "b")
    ax = axs[2]
    ax.plot(d, [x["chi_max"] for x in rows], "-o", color=INK, zorder=3)
    ax.set_xlim(-0.08, 1.7)
    ax.set_ylim(0, 0.62)
    ax.set_xticks([0, 0.4, 0.8, 1.2, 1.6])
    ax.set_xlabel(r"delay of the field, $d$")
    ax.set_ylabel(r"strip: largest response $|\chi|$")
    letter(ax, "c")
    return fig


FIGURES = {"arrow_lean.png": fig_arrow, "matter_fall.png": fig_matter, "strip_mode.png": fig_strip, "frames.png": fig_frames, "late_field.png": fig_late}


def main():
    style()
    out = os.path.join(HERE, "figures")
    os.makedirs(out, exist_ok=True)
    for name, f in FIGURES.items():
        fig = f()
        fig.savefig(os.path.join(out, name))
        plt.close(fig)
        print("wrote figures/" + name)


if __name__ == "__main__":
    main()
