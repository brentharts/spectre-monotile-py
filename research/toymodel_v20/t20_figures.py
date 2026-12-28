#!/usr/bin/env python3
"""
toymodel_v20: figures for quantgrav_initial_state.tex and quantgrav_lapse.tex, drawn from the results_*.json files.

No number is computed here; every point is read from a results file written by its module (the rows figure
adds the stored shares in fours).  The two straight lines
of the area figure use the slope and intercept stored in results_area.json and the bound S = (pairs cut) / 2.

    figure                       file                       source
    events and their kinds       figures/event_rates.png    results_events.json (S1)
    conditions that do not show  figures/unseen.png         results_unseen.json (S14), results_choices.json (S15)
    the area law and forming     figures/area_law.png       results_area.json (S6)
    how far the first law reaches figures/first_law.png     results_critical.json, results_relative.json (S7)
    attraction and fall          figures/fall.png           results_fall.json (S7)
    a supply is not a lapse      figures/supply.png         results_supply.json, results_exchange.json (S7)

    the tiling and its free bits figures/tiling.png         spectre_patch.py (the drawing), results_tiling.json (S10)
    back-reaction                figures/backreaction.png   results_backreaction.json (S7)
    a lapse from events          figures/lapse_events.png   results_rate.json (S7)
    two dimensions               figures/plane.png          results_plane.json (S7)
    where the gain is            figures/rows.png           results_rows.json (S7)
    energy crossing the cut      figures/cross.png          results_cross.json (S7)

The line of the tracer panel uses the velocity -J / (1 - a) stored in results_exchange.json.  The drawing of the
tiling is a patch of two substitutions from ../../spectre_patch.py with the pairs of tiles that share an edge.

Run:  python3 t20_figures.py        (writes the twelve PNG files into figures/)
"""
from __future__ import annotations

import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
INK, BLUE, ORANGE, GREY = "#222222", "#1F5FA8", "#C4581A", "#6B6B6B"
TEXT = 6.2            # the text width of both papers, in inches (A4 with margins of 26 mm)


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


def letter(ax, s, dx=-0.2):
    ax.text(dx, 1.04, s, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="left")


def plain_log(ax, axis, ticks):
    a = ax.xaxis if axis == "x" else ax.yaxis
    a.set_major_locator(FixedLocator(ticks))
    a.set_minor_locator(NullLocator())
    a.set_major_formatter(FuncFormatter(lambda v, p: ("%g" % v)))


def two_panels(height=2.45):
    return plt.subplots(1, 2, figsize=(TEXT - 0.12, height), layout="constrained")


# ---------------------------------------------------------------------------------------------
def fig_rates():
    """S1: the bits still free at the end of a run, and the kinds of the events, against the rate of events."""
    rows = load("events")["rates"]
    p = [r["p"] for r in rows]
    fig, (ax, bx) = two_panels()
    ax.plot(p, [r["free"] for r in rows], "-o", color=INK)
    ax.set_xscale("log")
    plain_log(ax, "x", p)
    ax.set_ylim(-1.5, 31)
    ax.set_xlabel("rate of events, per site and layer")
    ax.set_ylabel("bits still free at the end (of 48)")
    letter(ax, "a")
    for key, mark, col, name, dy in (("replace", "o", INK, "replace", -0.085), ("known", "^", BLUE, "known", 0.05), ("fix", "s", ORANGE, "fix", 0.05)):
        y = [r[key] for r in rows]
        bx.plot(p, y, "-" + mark, color=col, mfc="white" if key != "replace" else col)
        bx.text(p[-1], y[-1] + dy, name, color=col, ha="right", va="bottom", fontsize=8)
    bx.set_xscale("log")
    plain_log(bx, "x", p)
    bx.set_ylim(-0.03, 1.0)
    bx.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    bx.set_xlabel("rate of events, per site and layer")
    bx.set_ylabel("share of the events")
    letter(bx, "b")
    return fig


def fig_unseen():
    """S14: where a condition on fifteen events shows.  S15: fixed bits coming into local reach under the inverse gates."""
    dep = [abs(x) for x in load("unseen")["hidden"]["departures"]]
    rows = load("choices")["unscramble"]["rows"]
    fig, (ax, bx) = two_panels()
    n = list(range(1, len(dep) + 1))
    ax.vlines(n, 0, dep, color=GREY, lw=0.9, zorder=1)
    ax.plot(n, dep, "o", color=INK, zorder=2)
    ax.set_xlim(0.3, len(dep) + 0.7)
    ax.set_ylim(-0.06, 1.15)
    ax.set_xticks([1, 3, 5, 7, 9, 11, 13, 15])
    ax.set_yticks([0, 0.5, 1])
    ax.set_xlabel("event, in order")
    ax.set_ylabel("departure from\nBorn's rule (bits)")
    letter(ax, "a")
    t = [r["layers_run"] for r in rows]
    for key, mark, col, ls, name in (("1", "o", INK, "-", "1 site"), ("4", "s", BLUE, "--", "4 sites"), ("8", "^", ORANGE, ":", "8 sites")):
        bx.plot(t, [r["block"][key] for r in rows], ls, marker=mark, color=col, mfc="white" if key != "1" else col, label="blocks of " + name)
    bx.set_xlim(-1.5, 49.5)
    bx.set_ylim(-0.04, 1.06)
    bx.set_xticks([0, 12, 24, 36, 48])
    bx.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    bx.set_xlabel("inverse layers run (of 48)")
    bx.set_ylabel("free bits per site of a block")
    bx.legend(loc="lower left", handlelength=2.6)
    letter(bx, "b")
    return fig


def fig_area():
    """S6: the free bits of discs of the Spectre graph state against the pairs cut; forming as volume law to area law."""
    a = load("area")
    d = a["spectre"]["discs"]
    fig, (ax, bx) = two_panels()
    x = [r["pairs_cut"] for r in d]
    ends = [0, 180]
    ax.plot(ends, [e / 2 for e in ends], "--", color=GREY, lw=1.0, zorder=1)
    ax.plot([4, 180], [a["spectre"]["slope"] * e + a["spectre"]["intercept"] for e in (4, 180)], "-", color=BLUE, lw=1.0, zorder=2)
    ax.plot(x, [r["S"] for r in d], "o", color=INK, zorder=3)
    ax.text(72, 47, "bound: half\nthe pairs cut", color=GREY, ha="right", va="bottom", fontsize=8)
    ax.text(98, 40, "fit:\n0.50 (pairs cut) $-$ 1.9", color=BLUE, ha="left", va="top", fontsize=8)
    ax.set_xlim(0, 185)
    ax.set_ylim(0, 95)
    ax.set_xticks([0, 40, 80, 120, 160])
    ax.set_xlabel("meeting pairs cut by the disc")
    ax.set_ylabel("free bits of the disc, $S$")
    letter(ax, "a")
    rows = a["volume_to_area"]
    t = [r["layers_run"] for r in rows]
    for i, (mark, col, ls, name) in enumerate((("o", INK, "-", "4 links"), ("s", BLUE, "--", "12 links"), ("^", ORANGE, ":", "24 links"))):
        y = [r["S"][i] for r in rows]
        bx.plot(t, y, ls, marker=mark, color=col, mfc="white" if i else col)
        bx.text(0.4, y[0] + 0.9, "block of " + name, color=col, ha="left", va="bottom", fontsize=8)
    bx.set_xlim(-0.8, 24.8)
    bx.set_ylim(0, 28.5)
    bx.set_xticks([0, 6, 12, 18, 24])
    bx.set_yticks([0, 4, 8, 12, 16, 20, 24])
    bx.set_xlabel("inverse layers run (of 24)")
    bx.set_ylabel("free bits of the block, $S$")
    letter(bx, "b")
    return fig


def fig_first_law():
    """S7: the share of the first-law value that the free bits reach, and what the relative entropy misses of it."""
    c, r = load("critical"), load("relative")
    fig, (ax, bx) = two_panels()
    series = (("critical_wide", "1e-08", "o", INK, "-", True, "critical, wide, $\\epsilon=10^{-8}$", (128, 1.0, "right", "bottom")),
              ("critical_wide", "1e-06", "o", INK, "--", False, "critical, wide, $\\epsilon=10^{-6}$", (128, 0.875, "right", "top")),
              ("gapped_wide", "1e-06", "s", BLUE, "-", False, "gapped, wide", (22, 0.5, "left", "bottom")),
              ("critical_narrow", "1e-06", "^", ORANGE, ":", False, "critical, narrow", (4.2, 0.27, "left", "bottom")))
    for key, eps, mark, col, ls, filled, name, (tx, ty, ha, va) in series:
        D = [x["D"] for x in c[key]]
        y = [x["share"][eps] for x in c[key]]
        ax.plot(D, y, ls, marker=mark, color=col, mfc=col if filled else "white")
        ax.text(tx, ty, name, color=col, ha=ha, va=va, fontsize=8)
    ax.set_xscale("log")
    plain_log(ax, "x", [4, 8, 16, 32, 64, 128])
    ax.set_xlim(3.4, 150)
    ax.set_ylim(-0.06, 1.1)
    ax.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    ax.set_xlabel("distance from the cut (sites)")
    ax.set_ylabel("$dS$ / first-law value")
    letter(ax, "a")
    for key, mark, col, ls, filled, name, dx, dy in (("N56", "s", BLUE, "--", False, "56 sites", -0.5, 2.2), ("N72", "o", INK, "-", True, "72 sites", 0.5, 0.012)):
        d = [x["d"] for x in r[key]["rows"]]
        y = [x["share_missing"] for x in r[key]["rows"]]
        bx.plot(d, y, ls, marker=mark, color=col, mfc=col if filled else "white")
        bx.text(d[3] + dx, y[3] * (30 if key == "N56" else 1 / 30), name, color=col, ha="right" if key == "N56" else "left", va="center", fontsize=8)
    bx.set_yscale("log")
    bx.set_ylim(1e-17, 1e-1)
    bx.yaxis.set_major_locator(FixedLocator([1e-16, 1e-12, 1e-8, 1e-4]))
    bx.yaxis.set_minor_locator(NullLocator())
    bx.set_xlim(1.3, 12.7)
    bx.set_xticks([2, 4, 6, 8, 10, 12])
    bx.set_xlabel("distance from the cut (sites)")
    bx.set_ylabel("share of the first-law value\nmissing from $S_{\\mathrm{rel}}$")
    letter(bx, "b", dx=-0.27)
    return fig


def fig_fall():
    """S7: the force between two excitations against their distance, and the fall of a packet in a lapse."""
    f = load("fall")
    fig, (ax, bx) = two_panels()
    rows = f["attraction"]["rows"]
    s = [r["s"] for r in rows]
    ax.plot(s, [1e3 * r["formula"] for r in rows], "-s", color=GREY, mfc="white", ms=7.5, lw=1.0, zorder=1, label=r"$\frac{g}{2}E_1E_2\,(1-s/118)$")
    ax.plot(s, [1e3 * r["force"] for r in rows], "o", color=INK, zorder=2, label="measured")
    ax.set_xlim(4, 66)
    ax.set_ylim(0, 26)
    ax.set_xticks([10, 20, 30, 40, 60])
    ax.set_yticks([0, 5, 10, 15, 20, 25])
    ax.set_xlabel("distance of the two excitations, $s$ (bonds)")
    ax.set_ylabel(r"force ($10^{-3}$)")
    ax.legend(loc="lower left")
    letter(ax, "a")
    hs = [2.0, 1.25, 1.05]
    wide = {r["h"]: r for r in f["fall"] if r["width"] > 10}
    narrow = {r["h"]: r for r in f["fall"] if r["width"] == 10}
    for i, h in enumerate(hs):
        bx.plot([i - 0.33, i + 0.33], [-4 * h, -4 * h], "-", color=GREY, lw=1.6, zorder=1, label="at rest, $-4h$" if i == 0 else None)
        for dx, grp, mark, col, name in ((-0.14, wide, "o", INK, "wide"), (0.14, narrow, "^", ORANGE, "width 10")):
            bx.plot([i + dx], [grp[h]["from_dispersion"]], "_", color=col, ms=13, mew=1.4, zorder=2, label=(name + ": from its momenta") if i == 0 else None)
            bx.plot([i + dx], [grp[h]["acceleration_over_a"]], mark, color=col, mfc=col if mark == "o" else "white", zorder=3, label=(name + ": measured") if i == 0 else None)
    bx.set_xlim(-0.6, 2.6)
    bx.set_ylim(-9, 0)
    bx.set_xticks([0, 1, 2])
    bx.set_xticklabels(["$h=2$", "$h=1.25$", "$h=1.05$"])
    bx.set_yticks([-8, -6, -4, -2, 0])
    bx.set_ylabel("acceleration, in units of\nthe gradient of the lapse")
    h_, l_ = bx.get_legend_handles_labels()
    order = [0, 2, 1, 4, 3]
    bx.legend([h_[k] for k in order], [l_[k] for k in order], loc="lower right", fontsize=7, handlelength=1.4, borderaxespad=0.2)
    letter(bx, "b")
    return fig


def fig_supply():
    """S7: the availability of free bits around matter, the rates it sets, and the drift of fixed bits away from the matter."""
    s, e = load("supply"), load("exchange")
    fig, (ax, bx, cx) = plt.subplots(1, 3, figsize=(TEXT - 0.12, 2.3), layout="constrained")
    x = list(range(0, 33, 2))
    ax.plot(x, s["exact_swap"]["a"], "-", color=GREY, lw=1.0, zorder=1, label="swaps, exact")
    ax.plot(x, s["swap"]["strong"]["a"], "o", color=INK, ms=3.6, zorder=2, label="swaps")
    ax.plot(x, s["scramble"]["strong"]["a"], "^", color=ORANGE, mfc="white", ms=4.2, zorder=3, label="scrambling")
    ax.set_xlim(-1.5, 33.5)
    ax.set_ylim(-0.04, 1.06)
    ax.set_xticks([0, 8, 16, 24, 32])
    ax.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    ax.set_xlabel("site (supply at 0, matter at 32)")
    ax.set_ylabel("availability, $a$")
    ax.text(17.5, 0.66, "scrambling", color=ORANGE, ha="left", va="bottom", fontsize=8)
    ax.text(0.5, 0.2, "swaps\n(line: exact)", color=INK, ha="left", va="bottom", fontsize=8)
    letter(ax, "a", dx=-0.3)
    rows = e["rows"]
    a = [r["a"] for r in rows]
    for key, mark, col, name, filled in (("clock_rate", "o", INK, "clock", True), ("colour_rate", "s", BLUE, "colour", False)):
        y = [r[key] for r in rows]
        bx.plot(a, y, "-" + mark, color=col, mfc=col if filled else "white")
        bx.text(a[0], y[0] + 0.03, name, color=col, ha="right", va="bottom", fontsize=8)
    bx.set_xlim(0, 0.95)
    bx.set_ylim(0, 0.52)
    bx.set_xticks([0, 0.25, 0.5, 0.75])
    bx.set_yticks([0, 0.1, 0.2, 0.3, 0.4, 0.5])
    bx.set_xlabel("availability, $a$")
    bx.set_ylabel("changes per step")
    letter(bx, "b", dx=-0.3)
    t = [50, 100, 200]
    cx.plot([0, 210], [0, 210 * e["predicted_velocity"]], "-", color=GREY, lw=1.0, zorder=1)
    cx.errorbar(t, [e["tracers"][str(k)]["mean_displacement"] for k in t], yerr=[e["tracers"][str(k)]["sem"] for k in t],
                fmt="o", color=INK, capsize=2, lw=0.9, zorder=2)
    cx.text(206, 210 * e["predicted_velocity"] - 0.35, "$-J/(1-a)$", color=GREY, ha="right", va="top", fontsize=8)
    cx.set_xlim(0, 215)
    cx.set_ylim(-7.6, 0.3)
    cx.set_xticks([0, 50, 100, 200])
    cx.set_yticks([-6, -4, -2, 0])
    cx.set_xlabel("steps")
    cx.set_ylabel("mean displacement (sites)")
    letter(cx, "c", dx=-0.3)
    return fig


def fig_tiling():
    """S10: a patch of the Spectre tiling with its meeting graph, and the free bits of a perfect tiling."""
    sys.path.insert(0, os.path.join(HERE, "..", ".."))
    from spectre_patch import SpectrePatch
    patch = SpectrePatch(levels=2)
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(TEXT - 0.12, 3.3), layout="constrained", width_ratios=[1, 1])
    cen = []
    for i in range(patch.n_tiles):
        poly = patch.straight_polygon(i)
        cen.append(poly.mean(axis=0))
        ax.fill(poly[:, 0], poly[:, 1], facecolor="#E3E3E3" if patch.shape[i] else "#F6F6F6", edgecolor=GREY, lw=0.5, zorder=1)
    pairs = sorted({(int(r[0]), int(r[2])) for r in patch.edge_pairs()})
    for i, j in pairs:
        ax.plot([cen[i][0], cen[j][0]], [cen[i][1], cen[j][1]], "-", color=BLUE, lw=0.7, zorder=2)
    ax.plot([c[0] for c in cen], [c[1] for c in cen], "o", color=INK, ms=2.2, zorder=3)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.text(0.0, 1.0, "a", transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="left")
    lev = load("tiling")["levels"]
    k = [r["k"] for r in lev]
    bx.plot(k, [r["bits"] for r in lev], "-o", color=INK)
    bx.plot(k, [r["log2_tiles"] for r in lev], "--s", color=BLUE, mfc="white")
    bx.text(3.9, lev[3]["bits"] + 0.5, "bits of the address", color=INK, ha="right", va="bottom", fontsize=8)
    bx.text(4.2, lev[3]["log2_tiles"] - 0.6, "$\\log_2$ (tiles fixed)", color=BLUE, ha="left", va="top", fontsize=8)
    bx.set_xlim(0.6, 6.4)
    bx.set_ylim(0, 22)
    bx.set_xticks(k)
    bx.set_yticks([0, 5, 10, 15, 20])
    bx.set_xlabel("steps of the address, $k$")
    bx.set_ylabel("bits")
    letter(bx, "b")
    return fig


def fig_backreaction():
    """S7: the classical link against the first-law value, for the lapse coupling and for the agreement coupling."""
    b = load("backreaction")
    dist = [5, 10, 20, 40, 70]          # the distances of t20_backreaction.py (DIST)
    fig, (ax, bx) = two_panels()
    for lam, mark, col, ls, filled in (("0.1", "o", INK, "-", True), ("0.3", "s", BLUE, "--", False), ("1.0", "^", ORANGE, ":", False)):
        y = [1 - v for v in b["lapse"]["ratio"][lam]]
        ax.plot(dist, y, ls, marker=mark, color=col, mfc=col if filled else "white")
        ax.text(72, y[-1] * 1.9, "$\\lambda=%s$" % lam.replace("1.0", "1"), color=col, ha="right", va="bottom", fontsize=8)
    ax.set_yscale("log")
    ax.set_ylim(1e-8, 1e-4)
    ax.yaxis.set_major_locator(FixedLocator([1e-8, 1e-7, 1e-6, 1e-5, 1e-4]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_xlim(0, 75)
    ax.set_xticks(dist)
    ax.set_xlabel("distance from the excitation (bonds)")
    ax.set_ylabel("1 $-$ link / predicted value")
    letter(ax, "a")
    bx.axhline(0, color=GREY, lw=0.6, zorder=0)
    for lam, mark, col, name in (("0.1", "o", INK, "$\\lambda=0.1$"), ("0.3", "^", ORANGE, "$\\lambda=0.3$")):
        bx.plot(dist, b["agreement"]["sinc"][lam], "-s", color=GREY, mfc="white", ms=7.5, lw=1.0, zorder=1, label="$\\sin(qd)/(qd)$" if lam == "0.1" else None)
        bx.plot(dist, b["agreement"]["ratio"][lam], mark, color=col, mfc=col if mark == "o" else "white", zorder=2, label="measured, " + name)
    bx.set_xlim(0, 75)
    bx.set_ylim(-0.25, 1.08)
    bx.set_xticks(dist)
    bx.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    bx.set_xlabel("distance from the excitation (bonds)")
    bx.set_ylabel("link / predicted value")
    bx.legend(loc="upper right", fontsize=7)
    letter(bx, "b")
    return fig


def fig_lapse_events():
    """S7: events by chance heat, and a slow place slows every place."""
    r = load("rate")
    ch = r["fall"]["chance"]
    dur = [2 * c["dt"] for c in ch]     # duration of an event, dt / q with q = 1/2
    fig, (ax, bx, cx) = plt.subplots(1, 3, figsize=(TEXT - 0.12, 2.3), layout="constrained")
    ax.axhline(r["fall"]["hamiltonian"], color=GREY, lw=1.0, zorder=1)
    ax.errorbar(dur, [c["acceleration"] for c in ch], yerr=[c["sem"] for c in ch], fmt="-o", color=INK, capsize=2, lw=1.0, zorder=2)
    ax.text(0.11, r["fall"]["hamiltonian"] + 0.35, "with the lapse", color=GREY, ha="right", va="bottom", fontsize=8)
    ax.set_xscale("log")
    plain_log(ax, "x", [0.001, 0.01, 0.1])
    ax.set_xlim(0.001, 0.15)
    ax.set_ylim(-8.2, 2.6)
    ax.set_yticks([-8, -6, -4, -2, 0, 2])
    ax.set_xlabel("duration of an event")
    ax.set_ylabel("acceleration / gradient")
    letter(ax, "a", dx=-0.3)
    bx.plot(dur, [-100 * c["energy_gain"] for c in ch], "-o", color=INK)
    bx.set_xscale("log")
    plain_log(bx, "x", [0.001, 0.01, 0.1])
    bx.set_xlim(0.001, 0.15)
    bx.set_ylim(0, 100)
    bx.set_yticks([0, 25, 50, 75, 100])
    bx.set_xlabel("duration of an event")
    bx.set_ylabel("energy lost (%)")
    letter(bx, "b", dx=-0.3)
    sp = sorted(r["slow_place"], key=lambda v: v["p_slow"])
    p = [v["p_slow"] for v in sp]
    cx.plot(p + [0.5], [v["rate_far"] for v in sp] + [r["uniform"]["rate"]], "-", color=GREY, lw=1.0, zorder=1)
    cx.plot(p, [v["rate_far"] for v in sp], "s", color=BLUE, mfc="white", ms=7.5, zorder=2, label="200 bonds away")
    cx.plot(p, [v["rate_slow"] for v in sp], "o", color=INK, zorder=3, label="slow bonds")
    cx.plot([0.5], [r["uniform"]["rate"]], "D", color=GREY, zorder=3, label="uniform")
    cx.set_xlim(0.05, 0.55)
    cx.set_ylim(0, 0.16)
    cx.set_xticks([0.1, 0.2, 0.3, 0.4, 0.5])
    cx.set_yticks([0, 0.05, 0.1, 0.15])
    cx.set_xlabel("chance $p$ on the slow bonds")
    cx.set_ylabel("gates per step")
    cx.legend(loc="lower right", fontsize=7, borderaxespad=0.1)
    letter(cx, "c", dx=-0.3)
    return fig


def fig_plane():
    """S7: two dimensions.  The area law of half a cylinder, and the reach of the first law."""
    r = load("plane")
    fig, (ax, bx) = two_panels()
    for key, mark, col, ls, filled, name, dy in (("area_critical", "o", INK, "-", True, "critical", 1.6), ("area_gapped", "s", BLUE, "--", False, "gapped", -5.2)):
        a = r[key]
        ends = [3, 52]
        ax.plot(ends, [a["slope"] * e + a["intercept"] for e in ends], ls, color=col, lw=1.0, zorder=1)
        ax.plot(a["rows"], a["S"], mark, color=col, mfc=col if filled else "white", zorder=2)
        ax.text(40, a["S"][4] + dy, name, color=col, ha="right", va="bottom", fontsize=8)
    ax.set_xlim(0, 53)
    ax.set_ylim(0, 23)
    ax.set_xticks([0, 8, 16, 24, 32, 40, 48])
    ax.set_yticks([0, 5, 10, 15, 20])
    ax.set_xlabel("rows cut")
    ax.set_ylabel("free bits of half the cylinder, $S$")
    letter(ax, "a")
    series = (("critical_wide", "o", INK, "-", True, "critical, wide", (16, 0.9, "right", "bottom")),
              ("gapped_wide", "s", BLUE, "--", False, "gapped, wide", (15, 0.55, "right", "bottom")),
              ("critical_narrow", "^", ORANGE, ":", False, "critical, narrow", (2.1, 0.3, "left", "bottom")))
    for key, mark, col, ls, filled, name, (tx, ty, ha, va) in series:
        D = [x["D"] for x in r[key]]
        y = [x["share"]["1e-06"] for x in r[key]]
        bx.plot(D, y, ls, marker=mark, color=col, mfc=col if filled else "white", label=name)
    bx.legend(loc="lower left", handlelength=2.6)
    bx.set_xscale("log")
    plain_log(bx, "x", [2, 4, 8, 16])
    bx.set_xlim(1.75, 18.5)
    bx.set_ylim(-0.06, 1.1)
    bx.set_yticks([0, 0.25, 0.5, 0.75, 1.0])
    bx.set_xlabel("distance from the cut (sites)")
    bx.set_ylabel("$dS$ / first-law value")
    letter(bx, "b")
    return fig


def fig_rows():
    """S7: where the free bits gained by half a cylinder are, along the cut and in depth (sums over 4 rows or columns)."""
    r = load("rows")["critical_16"]

    def bins(v):                        # sums over 4, the period of the factor that puts the packet at the cones
        return [sum(v[j:j + 4]) for j in range(0, len(v), 4)]
    fig, (ax, bx) = two_panels()
    n = len(r["rows"]["gain"])
    y = [j + 1.5 - n // 2 for j in range(0, n, 4)]
    ax.plot(y, bins(r["rows"]["spread"]), ":D", color=GREY, ms=3.0, lw=1.2, zorder=1, label="energy, spread over\nthe distance")
    ax.plot(y, bins(r["rows"]["weighted_energy"]), "--s", color=BLUE, mfc="white", zorder=2, label="weighted energy")
    ax.plot(y, bins(r["rows"]["gain"]), "-o", color=INK, ms=3.6, zorder=3, label="gain of free bits")
    ax.set_xlim(-33, 33)
    ax.set_ylim(0, 0.38)
    ax.set_xticks([-32, -16, 0, 16, 32])
    ax.set_yticks([0, 0.1, 0.2, 0.3])
    ax.set_xlabel("row, from the row of the packet")
    ax.set_ylabel("share in four rows")
    ax.legend(loc="upper left", fontsize=7, handlelength=2.2, borderaxespad=0.0)
    letter(ax, "a")
    m = len(r["columns"]["gain"])
    x = [j + 2.0 for j in range(0, m, 4)]
    bx.plot(x, bins(r["columns"]["energy"]), "--s", color=BLUE, mfc="white", label="energy")
    bx.plot(x, bins(r["columns"]["gain"]), "-o", color=INK, ms=3.6, label="gain of free bits")
    bx.set_xlim(0, 32.5)
    bx.set_ylim(0, 0.32)
    bx.set_xticks([0, 8, 16, 24, 32])
    bx.set_yticks([0, 0.1, 0.2, 0.3])
    bx.set_xlabel("column, from the cut")
    bx.set_ylabel("share in four columns")
    bx.legend(loc="upper left", fontsize=7, borderaxespad=0.0)
    letter(bx, "b")
    return fig


def fig_cross():
    """S7: a packet moving through the cut.  What the two sides share (pure), and the gain of each side (mixed)."""
    r = load("cross")
    rows = r["rows"]
    x = [v["particle_from_cut"] for v in rows]
    fig, (ax, bx) = two_panels()
    ax.axvline(0, color=GREY, lw=0.6, zorder=0)
    ax.plot(x, [v["pure_dS_over_theta2"] for v in rows], "-o", color=INK)
    ax.set_xlim(16, -17)
    ax.set_ylim(0, 2.4)
    ax.set_xticks([15, 10, 5, 0, -5, -10, -15])
    ax.set_yticks([0, 0.5, 1.0, 1.5, 2.0])
    ax.set_xlabel("packet, columns from the cut")
    ax.set_ylabel(r"shared, $dS/\theta^2$ (nats)")
    ax.text(15.5, 2.3, "in $A$", ha="left", va="top", fontsize=8, color=GREY)
    ax.text(-16.5, 2.3, "in $B$", ha="right", va="top", fontsize=8, color=GREY)
    letter(ax, "a")
    bx.axvline(0, color=GREY, lw=0.6, zorder=0)
    cap = [16, -17]
    bx.plot(cap, [math.log(1 / r["eps"]) + 1] * 2, ":", color=GREY, lw=1.0, zorder=1)
    for key, col in (("mixed_dK_A", INK), ("mixed_dK_B", BLUE)):          # drawn up to 27, below the legend
        keep = [(a, v[key]) for a, v in zip(x, rows) if v[key] <= 27]
        bx.plot([k[0] for k in keep], [k[1] for k in keep], "--", color=col, lw=1.0, zorder=2)
    bx.plot(x, [v["mixed_dSA_over_eps"] for v in rows], "-o", color=INK, zorder=3, label="gain of $A$")
    bx.plot(x, [v["mixed_dSB_over_eps"] for v in rows], "-s", color=BLUE, mfc="white", zorder=3, label="gain of $B$")
    bx.plot([], [], "--", color=GREY, lw=1.0, label="first-law values")
    bx.plot([], [], ":", color=GREY, lw=1.0, label="one level filled to $\\epsilon$")
    bx.set_xlim(16, -17)
    bx.set_ylim(0, 37)
    bx.set_xticks([15, 10, 5, 0, -5, -10, -15])
    bx.set_yticks([0, 10, 20, 30])
    bx.set_xlabel("packet, columns from the cut")
    bx.set_ylabel(r"gain $/\epsilon$ (nats)")
    bx.legend(loc="upper center", fontsize=7, ncols=2, borderaxespad=0.0, columnspacing=1.0, handlelength=1.8)
    letter(bx, "b")
    return fig


FIGURES = {"event_rates.png": fig_rates, "unseen.png": fig_unseen, "area_law.png": fig_area, "first_law.png": fig_first_law,
           "fall.png": fig_fall, "supply.png": fig_supply, "tiling.png": fig_tiling, "backreaction.png": fig_backreaction,
           "lapse_events.png": fig_lapse_events, "plane.png": fig_plane, "rows.png": fig_rows, "cross.png": fig_cross}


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
