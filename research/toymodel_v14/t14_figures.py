#!/usr/bin/env python3
"""toymodel_v14: figures for S5 to S8, drawn from the results files and the patch itself.

    python3 t14_figures.py          # writes fig_trace.png, fig_collar.png, fig_gates.png, fig_knot.png

Run t14_trace.py, t14_collar.py, t14_gates.py and t14_knot.py first (they write the results_*.json read here).
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t14_trace as T  # noqa: E402
import t14_collar as C  # noqa: E402
import t14_gates as G  # noqa: E402

BLUE, ORANGE, GREY, DARK = "#2f6f9f", "#d9822b", "#b8b8b8", "#333333"
plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 300, "savefig.bbox": "tight",
                     "axes.titlelocation": "left", "axes.titleweight": "regular", "xtick.direction": "out", "ytick.direction": "out"})


def letter(ax, s):
    ax.text(-0.02, 1.04, s, transform=ax.transAxes, fontsize=10, fontweight="bold", ha="right", va="bottom")


def bare(ax):
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)


def load(name):
    return json.load(open(os.path.join(HERE, name)))


# ---------------------------------------------------------------------------------------------
def fig_trace():
    p = C.patch(3)
    n = len(p["cen"])
    tr = T.trace(3)
    P = np.array([[M[0, 2], M[1, 2]] for _, M in tr])
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.9), gridspec_kw={"width_ratios": [1.15, 1], "wspace": 0.3})
    ax = axs[0]
    ax.add_collection(PolyCollection(p["pts"], facecolors="#f3f3f3", edgecolors="#cfcfcf", linewidths=0.3))
    seg = np.stack([P[:-1], P[1:]], axis=1)
    lc = LineCollection(seg, array=np.arange(n - 1), cmap="viridis", linewidths=0.8)
    ax.add_collection(lc)
    ax.plot(*P[0], "o", ms=4, color=DARK)
    ax.plot(*P[-1], "s", ms=4, color=DARK)
    ax.annotate("first tile", P[0], xytext=(-6, 22), textcoords="offset points", fontsize=7, arrowprops={"arrowstyle": "-", "lw": 0.5})
    ax.annotate("last tile", P[-1], xytext=(-46, -4), textcoords="offset points", fontsize=7, arrowprops={"arrowstyle": "-", "lw": 0.5})
    ax.autoscale()
    bare(ax)
    cb = fig.colorbar(lc, ax=ax, orientation="horizontal", fraction=0.04, pad=0.02)
    cb.set_label("position in the trace (tile number)")
    cb.outline.set_visible(False)
    ax.set_title("Trace of the substitution, level 3 (559 tiles)")
    letter(ax, "a")

    ax = axs[1]
    F = np.array([s[4:6] for s in T.steps(tr)], float)
    B = np.array([s[4:6] for s in T.backward(tr)], float)
    keep = lambda X: np.unique(np.round(X[np.hypot(X[:, 0], X[:, 1]) < 60], 2), axis=0)
    for X, col, name, mk in ((keep(F), BLUE, "forward steps", "o"), (keep(B), ORANGE, "backward steps", "s")):
        for x, y in X:
            ax.annotate("", (x, y), (0, 0), arrowprops={"arrowstyle": "-", "color": col, "lw": 0.8, "alpha": 0.6})
        ax.plot(X[:, 0], X[:, 1], mk, ms=4, color=col, label=name)
    ax.plot(0, 0, "o", ms=3, color=DARK)
    ax.set_aspect("equal")
    ax.set_xlabel("displacement along the tile's first axis (edge length = 10)")
    ax.set_ylabel("along its second axis")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 1.0))
    ax.set_title("Next tile seen from the current tile\n(steps shorter than 60)")
    letter(ax, "b")
    fig.savefig(os.path.join(HERE, "fig_trace.png"))
    plt.close(fig)


def fig_collar():
    res = load("results_collar.json")
    p = C.patch(4)
    k = 4
    r = 320.0
    tree = cKDTree(p["cen"])
    dist_b = cKDTree(p["cen"][p["boundary"]]).query(p["cen"])[0]
    c = int(np.argmin(np.where(dist_b > r + 30, np.linalg.norm(p["cen"] - p["cen"][dist_b.argmax()], axis=1), np.inf)))
    idx = np.array(tree.query_ball_point(p["cen"][c], r))
    survive = np.zeros(len(idx), int)                              # number of compositions the tile survives
    for h in range(k):
        ids, counts = np.unique(p["anc"][:, h], return_counts=True)
        size = dict(zip(ids.tolist(), counts.tolist()))
        inside = dict(zip(*np.unique(p["anc"][idx, h], return_counts=True)))
        ok = np.array([inside[a] == size[a] for a in p["anc"][idx, h]])
        survive[ok] = h + 1
    cols = ["#e9e9e9", "#9ecae1", "#2f6f9f", "#123a5a"]
    fig = plt.figure(figsize=(7.2, 3.3))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1, 1], wspace=0.5)
    ax = fig.add_subplot(gs[0])
    near = np.array(tree.query_ball_point(p["cen"][c], r * 1.25))
    ax.add_collection(PolyCollection(p["pts"][near], facecolors="white", edgecolors="#dddddd", linewidths=0.25))
    ax.add_collection(PolyCollection(p["pts"][idx], facecolors=[cols[min(s, 3)] for s in survive], edgecolors="white", linewidths=0.25))
    th = np.linspace(0, 2 * math.pi, 200)
    ax.plot(p["cen"][c, 0] + r * np.cos(th), p["cen"][c, 1] + r * np.sin(th), color=DARK, lw=0.7)
    ax.autoscale()
    bare(ax)
    for s, name in ((0, "dropped at the first composition"), (1, "kept once, dropped at the second"), (2, "kept twice")):
        ax.plot([], [], "s", ms=6, color=cols[s], mec="#999999", mew=0.3, label=name)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), handletextpad=0.3)
    ax.set_title(f"Disc of radius {r:.0f}, {len(idx)} tiles")
    letter(ax, "a")

    ax1, ax2 = fig.add_subplot(gs[1]), fig.add_subplot(gs[2])
    shades = plt.cm.viridis(np.linspace(0.05, 0.85, len(res["discs"])))
    for d, col in zip(res["discs"], shades):
        j = [0] + [l["j"] for l in d["levels"]][:4]
        ax1.plot(j, [0] + [l["share_of_tiles_lost"] for l in d["levels"]][:4], "-o", ms=3, lw=1, color=col, label=f"{d['radius']:.0f}")
        ax2.plot(j, [0] + [l["bits_lost"] for l in d["levels"]][:4], "-o", ms=3, lw=1, color=col)
    ax1.set_xlabel("number of compositions")
    ax1.set_ylabel("share of the disc's tiles dropped")
    ax1.set_xticks(range(5))
    ax1.set_ylim(0, 1.05)
    ax1.legend(title="disc radius", loc="lower right")
    ax1.set_title("Tiles lost")
    letter(ax1, "b")
    ax2.set_xlabel("number of compositions")
    ax2.set_ylabel("bits lost, H(patch | composed patch)")
    ax2.set_xticks(range(5))
    ax2.set_ylim(0, 12)
    ax2.set_title("Information lost")
    ax2.text(0.02, 0.97, "substitution: 0 bits at every step", transform=ax2.transAxes, fontsize=7, va="top", color="#666666")
    letter(ax2, "c")
    fig.savefig(os.path.join(HERE, "fig_collar.png"))
    plt.close(fig)


def fig_gates():
    res = load("results_gates.json")
    p = C.patch(3)
    n = len(p["cen"])
    nb = G.neighbours(n, p["edges"])
    theta = 0.5
    U = G.circuit(n, G.gate_sequence(list(range(n)), nb), theta)
    dist_b = cKDTree(p["cen"][p["boundary"]]).query(p["cen"])[0]
    start = int(dist_b.argmax())
    fig = plt.figure(figsize=(7.2, 3.4))
    gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 0.8], wspace=0.5)
    near = np.where(np.linalg.norm(p["cen"] - p["cen"][start], axis=1) < 190)[0]
    vmax = None
    for col, (W, name) in enumerate(((U[:, start] ** 2, "One period forward"), (U[start, :] ** 2, "One period backward"))):
        ax = fig.add_subplot(gs[col])
        w = W[near].copy()
        w[near == start] = np.nan
        vmax = vmax or np.nanmax(W[near][near != start])
        pc = PolyCollection(p["pts"][near], array=np.ma.masked_invalid(w), cmap="Blues", edgecolors="#cccccc", linewidths=0.3)
        pc.set_clim(0, vmax)
        ax.add_collection(pc)
        ax.add_collection(PolyCollection(p["pts"][[start]], facecolors=ORANGE, edgecolors="none"))
        order = [t for t in range(max(0, start - 12), min(n, start + 13))]
        ax.plot(p["cen"][order, 0], p["cen"][order, 1], color=DARK, lw=0.6)
        a, b = p["cen"][start + 11], p["cen"][start + 12]
        ax.annotate("", b, a, arrowprops={"arrowstyle": "-|>", "color": DARK, "lw": 0.6, "mutation_scale": 7})
        ax.autoscale()
        bare(ax)
        ax.set_title(name)
        letter(ax, "ab"[col])
        cb = fig.colorbar(pc, ax=ax, orientation="horizontal", fraction=0.05, pad=0.04)
        cb.set_label("share of the mode on the tile")
        cb.outline.set_visible(False)
    fig.text(0.36, -0.03, "orange: start tile (%.2f of the mode stays); line: the trace, 12 tiles each way" % U[start, start] ** 2, ha="center", fontsize=7, color="#555555")
    ax = fig.add_subplot(gs[2])
    q = "drift_difference_over_rms"
    xs, labels = [], []
    for i, k in enumerate(("2", "3")):
        ctrl = res[k]["controls_theta_0.5"]
        for off, (name, col) in zip((-0.18, 0.18), (("sibling", BLUE), ("shuffled", GREY))):
            lo, med, hi = ctrl[name][q]
            ax.plot([i + off] * 2, [lo, hi], color=col, lw=2.5, solid_capstyle="butt", alpha=0.6)
            ax.plot(i + off, med, "_", ms=9, color=col, mew=1.5)
        ax.plot(i, res[k]["theta"]["0.500"][q], "D", ms=5, color=ORANGE)
    ax.plot(2, res["4"]["theta"]["0.500"][q], "D", ms=5, color=ORANGE)
    ax.set_xticks([0, 1, 2], ["71", "559", "4401"])
    ax.set_xlabel("tiles in the patch")
    ax.set_ylabel("drift difference, forward - backward (rms steps)")
    ax.set_ylim(0, 0.16)
    ax.plot([], [], "D", ms=5, color=ORANGE, label="trace")
    ax.plot([], [], "-", lw=2.5, color=BLUE, alpha=0.6, label="other child orders")
    ax.plot([], [], "-", lw=2.5, color=GREY, alpha=0.6, label="shuffled tiles")
    ax.legend(loc="upper center", bbox_to_anchor=(0.4, -0.2), title="bars: 5-95%, tick: median")
    ax.set_xlim(-0.5, 2.4)
    ax.set_title("Drift in the tile's frame")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_gates.png"))
    plt.close(fig)


def fig_knot():
    res = load("results_knot.json")
    tr = T.trace(3)
    z = T.lift(tr)
    tr2 = T.trace(2)
    P = np.array([[M[0, 2], M[1, 2]] for _, M in tr2])
    z2 = T.lift(tr2)
    fig = plt.figure(figsize=(7.2, 3.0))
    gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 1.05], wspace=0.5)
    ax = fig.add_subplot(gs[0])
    Pc = np.vstack([P, P[:1]])
    seg = np.stack([Pc[:-1], Pc[1:]], axis=1)
    lc = LineCollection(seg[:-1], array=0.5 * (z2[:-1] + z2[1:]), cmap="viridis", linewidths=1.1)
    ax.add_collection(lc)
    ax.plot(Pc[-2:, 0], Pc[-2:, 1], "--", color=DARK, lw=0.7)
    ax.autoscale()
    bare(ax)
    cb = fig.colorbar(lc, ax=ax, orientation="horizontal", fraction=0.05, pad=0.03)
    cb.set_label("height (dashed: closing segment)")
    cb.outline.set_visible(False)
    ax.set_title("Lifted trace, level 2")
    letter(ax, "a")

    ax = fig.add_subplot(gs[1])
    ax.plot(np.arange(len(z)), z, color=BLUE, lw=0.8)
    ax.set_xlabel("position in the trace (level 3)")
    ax.set_ylabel("height from the rule")
    ax.set_title("The height falls: unknot")
    letter(ax, "b")

    ax = fig.add_subplot(gs[2])
    alt = res["3"]["alternating_lift"]["summands"]
    names = sorted(alt, key=lambda x: (-alt[x]["count"], x))
    y = np.arange(len(names))[::-1]
    ax.barh(y, [alt[m]["negative_writhe"] for m in names], color=BLUE, height=0.6, label="negative crossings")
    ax.barh(y, [alt[m]["positive_writhe"] for m in names], left=[alt[m]["negative_writhe"] for m in names], color=ORANGE, height=0.6, label="positive crossings")
    for yy, m in zip(y, names):
        ax.text(alt[m]["count"] + 0.6, yy, str(alt[m]["count"]), va="center", fontsize=7)
    ax.set_yticks(y, [m.replace("trefoil 3_1", "trefoil") for m in names])
    ax.set_xlabel("number of prime summands")
    ax.set_xlim(0, 36)
    ax.legend(loc="lower right")
    ax.set_title("Alternating lift, level 3:\nevery summand equals its reverse")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_knot.png"))
    plt.close(fig)


if __name__ == "__main__":
    for f in (fig_trace, fig_collar, fig_gates, fig_knot):
        f()
        print("wrote", f.__name__ + ".png")
