#!/usr/bin/env python3
"""
toymodel_v21: the figure of quantgrav_lapse.tex, Section "Bonds that are relations", drawn from results_torus.json.  No number is computed here except by
the functions of t21_torus.py that read that file (shares, split) and the straight fits of panel (b), which are those of
t21_torus.limit.  Layout as in ../toymodel_v20/t20_figures.py.

    figure                                      file                source
    what energy does, and what chooses          figures/faces.png   results_torus.json (S4, the part with a sign)

Run:  python3 t21_figures.py
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t21_torus as X  # noqa: E402

INK, BLUE, ORANGE, PURPLE, GREY = "#222222", "#1F5FA8", "#C4581A", "#8A3FA0", "#6B6B6B"


def style():
    plt.rcParams.update({
        "font.size": 9, "axes.labelsize": 9, "legend.fontsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
        "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
        "savefig.dpi": 400, "savefig.bbox": "tight", "lines.linewidth": 1.2, "lines.markersize": 4.5, "axes.linewidth": 0.8,
    })


def letter(ax, s):
    ax.text(-0.17, 1.03, s, transform=ax.transAxes, fontsize=10, fontweight="bold", va="bottom", ha="left")


def faces(trap=3):
    r = X.rep()
    fig, (a, b) = plt.subplots(1, 2, figsize=(6.08, 2.9), layout="constrained")
    for q, dash, full in (("particle", "-", True), ("hole", "--", False)):
        s = X.shares(r["42"], q, trap)
        for name, col, mark, sides in (("s5", BLUE, "o", "five"), ("s7", ORANGE, "s", "seven")):
            a.plot(s["x"], 100 * np.array(s[name]), dash, color=col, marker=mark, mfc=col if full else "white", label="%s sides, %s" % (sides, q))
    a.axhline(0, color=GREY, lw=0.6, zorder=0)
    a.set(xlabel="distance of the centre from the odd face (faces)", ylabel="level lower than at a flat face (%)", ylim=(-0.6, 13.2), xticks=(0, 4, 8, 12, 16))
    a.legend(loc="upper right", handlelength=2.6, borderaxespad=0)
    grid = np.array([0.0, 0.4])
    for which, col, name in ((1, INK, "shared by both"), (2, PURPLE, "by charge")):
        for k, mark in (("30", "^"), ("32", "D"), ("42", "o")):
            p = np.array(r["split"][k]["centre"])
            u = p[:, 0] / int(k)
            fit = np.polyfit(u, p[:, which], 1)
            b.plot(u, 100 * p[:, which], mark, color=col, mfc="white" if k == "32" else col, label="%s, $k=%s$" % (name, k))
            b.plot(grid, 100 * np.polyval(fit, grid), "-", color=col, lw=0.7, alpha=0.6, zorder=0)
    b.axhline(0, color=GREY, lw=0.6, zorder=0)
    b.set(xlabel="width of the trap / $k$", ylabel="five less seven, at the face (%)", xlim=(-0.01, 0.4), ylim=(-17, 29), xticks=(0, 0.1, 0.2, 0.3, 0.4))
    b.legend(loc="upper left", handletextpad=0.3, borderaxespad=0.2, labelspacing=0.25)
    letter(a, "a")
    letter(b, "b")
    os.makedirs(os.path.join(HERE, "figures"), exist_ok=True)
    fig.savefig(os.path.join(HERE, "figures", "faces.png"))
    return fig


if __name__ == "__main__":
    style()
    faces()
    print("figures/faces.png")
