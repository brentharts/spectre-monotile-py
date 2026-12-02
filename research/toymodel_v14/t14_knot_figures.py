#!/usr/bin/env python3
"""toymodel_v14: figures for TRACE_KNOTS.md (S8 and S16).

    python3 t14_knot_figures.py     # writes fig_knot_diagram.png, fig_knot_census.png, fig_knot_reverse.png

Needs snappy (through t14_census.py) and results_census.json (run t14_census.py first).
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_trace as T  # noqa: E402
import t14_census as C  # noqa: E402

BLUE, ORANGE, GREEN, PURPLE, GREY, DARK = "#2f6f9f", "#d9822b", "#3a9a5c", "#7b4ea3", "#b8b8b8", "#333333"
plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 300, "savefig.bbox": "tight",
                     "axes.titlelocation": "left", "axes.titleweight": "regular"})


def letter(ax, s):
    ax.text(-0.02, 1.03, s, transform=ax.transAxes, fontsize=10, fontweight="bold", ha="right", va="bottom")


def bare(ax):
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)


def crossing_points(Pc, cr):
    return np.array([Pc[i] + t * (Pc[i + 1] - Pc[i]) for i, j, t, u, s in cr]) if cr else np.zeros((0, 2))


def draw(ax, Pc, cr, seq, upper, gap=2.2, lw=0.9, color=DARK, only=None):
    """the closed curve as a knot diagram: at every crossing the lower strand is interrupted.  only: set of crossings to treat (others drawn plain)"""
    ax.add_collection(LineCollection(np.stack([Pc[:-1], Pc[1:]], axis=1), colors=color, linewidths=lw, capstyle="round"))
    X = crossing_points(Pc, cr)
    over = {}
    for m, (c, seg, par) in enumerate(seq):
        if upper[m]:
            over[c] = seg
    for c, seg in over.items():
        if only is not None and c not in only:
            continue
        d = Pc[seg + 1] - Pc[seg]
        d = d / np.linalg.norm(d)
        a, b = X[c] - gap * d, X[c] + gap * d
        ax.plot([a[0], b[0]], [a[1], b[1]], color="white", lw=lw * 4.2, solid_capstyle="butt", zorder=3)
        a, b = X[c] - 1.6 * gap * d, X[c] + 1.6 * gap * d
        ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=lw, solid_capstyle="round", zorder=4)
    ax.autoscale()
    bare(ax)
    return X


def fig_diagram():
    tr = T.trace(2)
    P = C.points(2)
    res, located, (Pc, cr, seq) = C.census(P)
    z = np.append(T.lift(tr), T.lift(tr)[0])
    up_rule = []
    for m, (c, seg, par) in enumerate(seq):
        i, j, t, u, s = cr[c]
        zi, zj = z[i] + t * (z[i + 1] - z[i]), z[j] + u * (z[j + 1] - z[j])
        up_rule.append((zi > zj) if seg == i and abs(par - t) < 1e-12 else (zj > zi))
    up_alt = [m % 2 == 0 for m in range(len(seq))]
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.9))
    X = draw(axs[0], Pc, cr, seq, up_rule)
    axs[0].set_title("Height rule of the Blender code: unknot")
    letter(axs[0], "a")
    X = draw(axs[1], Pc, cr, seq, up_alt)
    inside = set()
    for name, sign, cs, ms in located:
        inside |= set(cs)
        axs[1].plot(X[cs, 0], X[cs, 1], "o", ms=9, mfc="none", mec=ORANGE if sign > 0 else BLUE, mew=1.2, zorder=5)
    rest = [c for c in range(len(cr)) if c not in inside]
    axs[1].plot(X[rest, 0], X[rest, 1], "o", ms=9, mfc="none", mec=GREY, mew=1.0, zorder=5)
    axs[1].plot([], [], "o", ms=7, mfc="none", mec=ORANGE, mew=1.2, label="crossings of the 4 trefoils (3 each)")
    axs[1].plot([], [], "o", ms=7, mfc="none", mec=GREY, mew=1.0, label="crossings that untwist")
    axs[1].legend(loc="upper center", bbox_to_anchor=(0.5, 0.02), ncol=1)
    axs[1].set_title("Crossings alternately over and under: 4 trefoils")
    letter(axs[1], "b")
    fig.text(0.3, 0.07, "level 2, 71 tiles; the straight segment closes the curve", ha="center", fontsize=7, color="#555555")
    fig.savefig(os.path.join(HERE, "fig_knot_diagram.png"))
    plt.close(fig)


def fig_census():
    res = json.load(open(os.path.join(HERE, "results_census.json")))
    P = C.points(3)
    r3, located, (Pc, cr, seq) = C.census(P)
    X = crossing_points(Pc, cr)
    fig = plt.figure(figsize=(7.2, 4.0))
    gs = fig.add_gridspec(1, 2, width_ratios=[1, 1.05], wspace=0.42)
    ax = fig.add_subplot(gs[0])
    ax.add_collection(LineCollection(np.stack([Pc[:-1], Pc[1:]], axis=1), colors="#c9c9c9", linewidths=0.5))
    styles = {"3_1": ("o", None), "5_1": ("s", GREEN), "8_15": ("^", PURPLE), "9_18": ("D", DARK)}
    seen = set()
    for name, sign, cs, ms in located:
        mk, col = styles.get(name, ("x", DARK))
        col = col or (ORANGE if sign > 0 else BLUE)
        lab = {"3_1": "trefoil, positive" if sign > 0 else "trefoil, negative"}.get(name, name)
        ax.plot(X[cs, 0], X[cs, 1], mk, ms=3.2, color=col, label=None if lab in seen else lab, zorder=3)
        seen.add(lab)
    ax.autoscale()
    bare(ax)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.02), ncol=3, columnspacing=1.0, handletextpad=0.2)
    ax.set_title("Crossings by prime summand, level 3")
    letter(ax, "a")

    ax = fig.add_subplot(gs[1])
    levels = sorted(res["levels"], key=int)
    names = {}
    for k in levels:
        for n, v in res["levels"][k]["table"].items():
            names[n] = v["crossings"]
    order = sorted(names, key=lambda n: (names[n], n))
    for y, n in enumerate(order):
        for x, k in enumerate(levels):
            v = res["levels"][k]["table"].get(n)
            if not v:
                ax.text(x, y, "-", ha="center", va="center", color="#bbbbbb", fontsize=7)
                continue
            col = ORANGE if v["invertible"] is False else (DARK if v["invertible"] else GREY)
            ax.text(x, y, str(v["count"]), ha="center", va="center", color=col, fontsize=8, fontweight="bold" if v["invertible"] is False else "normal")
    short = lambda n: n.replace("alternating, ", "").replace(" crossings, volume ", " cr., vol ").replace("3_1", "trefoil 3_1")
    ax.set_yticks(range(len(order)), [short(n) for n in order])
    ax.set_xticks(range(len(levels)), [f"level {k}" for k in levels])
    ax.set_xlim(-0.5, len(levels) - 0.5)
    ax.set_ylim(len(order) - 0.5, -0.5)
    ax.tick_params(length=0)
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.xaxis.tick_top()
    ax.set_title("Number of each prime summand", pad=18)
    ax.text(0.0, -0.04, "orange, bold: differs from its reverse;  grey: not decided", transform=ax.transAxes, fontsize=7, color=ORANGE, va="top")
    letter(ax, "b")
    fig.savefig(os.path.join(HERE, "fig_knot_census.png"))
    plt.close(fig)


def fig_reverse():
    P = C.points(4)
    res, located, (Pc, cr, seq) = C.census(P)
    upper = [m % 2 == 0 for m in range(len(seq))]
    big = [l for l in located if res["table"][l[0]]["invertible"] is False]
    fig = plt.figure(figsize=(7.2, 4.1))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.1, 1], wspace=0.2)
    ax = fig.add_subplot(gs[0])
    ax.add_collection(LineCollection(np.stack([Pc[:-1], Pc[1:]], axis=1), colors="#d5d5d5", linewidths=0.3))
    X = crossing_points(Pc, cr)
    cols = [ORANGE, BLUE, GREEN, PURPLE, "#b03a48", "#8a6d1b", DARK, "#1f8f8f"]
    for (name, sign, cs, ms), col in zip(sorted(big, key=lambda l: len(l[2])), cols):
        ax.plot(X[cs, 0], X[cs, 1], "o", ms=2.2, color=col, label=f"{len(cs)}", zorder=3)
    ax.autoscale()
    bare(ax)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.02), ncol=4, columnspacing=0.6, handletextpad=0.0, title="summands that differ from their reverse (crossings)")
    ax.set_title("Level 4 (4401 tiles): where they sit")
    letter(ax, "a")

    ax = fig.add_subplot(gs[1])
    name, sign, cs, ms = sorted([l for l in big if len(l[2]) == 16], key=lambda l: l[3][0])[0]
    m1, m2 = min(ms), max(ms)
    s1, s2 = seq[m1][1], seq[m2][1]
    pts = np.vstack([X[seq[m1][0]], Pc[s1 + 1:s2 + 1], X[seq[m2][0]]])
    ax.plot(pts[:, 0], pts[:, 1], color=DARK, lw=0.9, solid_capstyle="round")
    inner = set(cs)
    allc = {seq[m][0] for m in range(m1, m2 + 1)}
    for c in allc:
        m_over = [m for m in range(m1, m2 + 1) if seq[m][0] == c and upper[m]]
        if not m_over:
            continue
        seg = seq[m_over[0]][1]
        d = Pc[seg + 1] - Pc[seg]
        d = d / np.linalg.norm(d)
        a, b = X[c] - 2.2 * d, X[c] + 2.2 * d
        ax.plot([a[0], b[0]], [a[1], b[1]], color="white", lw=3.8, solid_capstyle="butt", zorder=3)
        a, b = X[c] - 3.5 * d, X[c] + 3.5 * d
        ax.plot([a[0], b[0]], [a[1], b[1]], color=DARK, lw=0.9, zorder=4)
    ax.plot(X[cs, 0], X[cs, 1], "o", ms=8, mfc="none", mec=ORANGE, mew=1.1, zorder=5)
    ax.annotate("", pts[3], pts[1], arrowprops={"arrowstyle": "-|>", "color": BLUE, "lw": 1.2, "mutation_scale": 9}, zorder=6)
    ax.plot(*pts[0], "o", ms=4, color=BLUE, zorder=6)
    ax.plot(*pts[-1], "s", ms=4, color=BLUE, zorder=6)
    bare(ax)
    lo, hi = X[cs].min(0), X[cs].max(0)
    pad = 0.18 * max(hi - lo)
    ax.set_xlim(lo[0] - pad, hi[0] + pad)
    ax.set_ylim(lo[1] - pad, hi[1] + pad)
    ax.set_title("One of the two 16-crossing summands")
    ax.text(0.5, -0.02, "circles: its 16 crossings (the others on this stretch belong\nto smaller summands); dot to square: direction of the trace", transform=ax.transAxes, ha="center", va="top", fontsize=7, color="#555555")
    letter(ax, "b")
    fig.savefig(os.path.join(HERE, "fig_knot_reverse.png"))
    plt.close(fig)


if __name__ == "__main__":
    for f in (fig_diagram, fig_census, fig_reverse):
        f()
        print("wrote", f.__name__.replace("fig_", "fig_knot_") + ".png")
