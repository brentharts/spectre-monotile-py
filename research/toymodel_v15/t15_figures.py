#!/usr/bin/env python3
"""toymodel_v15: figure for S1.     python3 t15_figures.py     (writes fig_measure.png; run t15_measure.py first)"""
from __future__ import annotations

import json
import os
import random
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t15_measure as M  # noqa: E402

BLUE, ORANGE, GREY, DARK = "#2f6f9f", "#d9822b", "#b8b8b8", "#333333"
plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 300, "savefig.bbox": "tight",
                     "axes.titlelocation": "left", "axes.titleweight": "regular"})


def letter(ax, s):
    ax.text(-0.02, 1.03, s, transform=ax.transAxes, fontsize=10, fontweight="bold", ha="right", va="bottom")


def fig_measure():
    res = json.load(open(os.path.join(HERE, "results_measure.json")))
    pt, N, F, B = M.setup(3)
    n = len(pt["cen"])
    rng = random.Random(2)
    share, distinct, states = M.forgetting(N, F, 12, 40, rng)
    S = np.array(states)
    same = np.all(S == S[0], axis=0)
    p = S[0]
    fig = plt.figure(figsize=(7.2, 3.6))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.2, 1, 1], wspace=0.6)
    ax = fig.add_subplot(gs[0])
    ax.add_collection(PolyCollection(pt["pts"], facecolors="#f4f4f4", edgecolors="#d8d8d8", linewidths=0.25))
    segs = [(pt["cen"][i], pt["cen"][p[i]]) for i in range(n) if same[i] and p[i] < n and i < p[i]]
    ax.add_collection(LineCollection(segs, colors=BLUE, linewidths=0.7))
    free = [i for i in range(n) if not same[i]]
    ax.plot(pt["cen"][free, 0], pt["cen"][free, 1], "o", ms=2.6, color=ORANGE, zorder=3)
    ax.plot([], [], "-", color=BLUE, lw=1, label="pair, the same for every start")
    ax.plot([], [], "o", ms=3, color=ORANGE, label="partner depends on the start")
    ax.autoscale()
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.02))
    ax.set_title("Level 3, after 12 sweeps")
    letter(ax, "a")

    ax = fig.add_subplot(gs[1])
    for k, col in zip(("2", "3", "4"), plt.cm.viridis([0.1, 0.5, 0.85])):
        y = res[k]["F"]["forgotten_share_by_sweep"]
        ax.plot(range(1, len(y) + 1), y, "-o", ms=3, lw=1, color=col, label=f"{res[k]['modes']} modes")
        ax.plot(range(1, len(y) + 1), res[k]["B"]["forgotten_share_by_sweep"], "x", ms=4, color=col)
    ax.set_xlabel("sweeps")
    ax.set_ylabel("share of modes whose partner\nno longer depends on the start")
    ax.set_ylim(0.6, 1.0)
    ax.legend(loc="lower right", bbox_to_anchor=(1.02, 0.02))
    ax.text(0.98, 0.42, "line: forward\ncross: backward", transform=ax.transAxes, ha="right", fontsize=7, color="#555555")
    ax.set_title("Forgetting")
    letter(ax, "b")

    ax = fig.add_subplot(gs[2])
    r = res["4"]
    e = r["F"]["attractor_disc_entropy"]
    ax.plot(e[1], e[0], "-o", ms=3, lw=1, color=BLUE, label="after forward sweeps")
    ax.plot(e[1], r["B"]["attractor_disc_entropy"][0], "-s", ms=3, lw=1, color=ORANGE, label="after backward sweeps")
    ax.plot(e[1], r["F"]["random_pairing_disc_entropy"], "-^", ms=3, lw=1, color=GREY, label="random pairing")
    ax.plot([0, max(e[1])], [0, max(e[1])], "--", color=DARK, lw=0.7, label="1 bit per edge cut")
    ax.set_xlabel("edges of the tile graph cut by the disc")
    ax.set_ylabel("entanglement of the disc (bits)")
    ax.set_ylim(0, 360)
    ax.legend(loc="upper left")
    ax.set_title("Level 4 (4401 tiles)")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_measure.png"))
    plt.close(fig)


if __name__ == "__main__":
    fig_measure()
    print("wrote fig_measure.png")
