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


def fig_address():
    res = json.load(open(os.path.join(HERE, "results_address.json")))
    r = res["levels"]["5"]
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.9), gridspec_kw={"wspace": 0.5})
    for ax, key, title in ((axs[0], "rotation, top-down", "Rotation of the step"), (axs[1], "step, top-down", "Full step (rotation and shift)")):
        x = range(1, len(r[key]["forward"]) + 1)
        ax.plot(x, r[key]["forward"], "-o", ms=4, lw=1, color=BLUE, label="next tile (forward)")
        ax.plot(x, r[key]["backward"], "--s", ms=4, lw=1, color=ORANGE, label="previous tile (backward)")
        ax.set_xlabel("digit of the address, from the top")
        ax.set_ylabel("states needed at this digit")
        ax.set_xticks(list(x))
        ax.set_ylim(0, max(r[key]["forward"]) * 1.25)
        ax.set_title(title)
    axs[0].legend(loc="upper left", bbox_to_anchor=(0.0, 1.0))
    axs[0].set_ylim(0, 12)
    letter(axs[0], "a")
    letter(axs[1], "b")
    ax = axs[2]
    rows = res["orders_level_4"]["rows"]
    f = np.array([x["total_top_down"][0] for x in rows])
    b = np.array([x["total_top_down"][1] for x in rows])
    ax.plot(f, b, "o", ms=3.5, color=GREY, label="40 other orders of the children")
    t = res["levels"]["4"]["rotation, top-down"]
    ax.plot(sum(t["forward"]), sum(t["backward"]), "D", ms=6, color=ORANGE, label="order of the construction")
    lo, hi = min(f.min(), b.min()) - 2, max(f.max(), b.max()) + 2
    ax.plot([lo, hi], [lo, hi], "--", color=DARK, lw=0.6)
    ax.text(hi - 1, hi - 6, "equal", ha="left", fontsize=7, color="#555555")
    ax.set_xlabel("states, forward word")
    ax.set_ylabel("states, backward word")
    ax.set_aspect("equal")
    ax.legend(loc="upper left", bbox_to_anchor=(-0.05, -0.28))
    ax.set_title("Level 4, rotation")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_address.png"))
    plt.close(fig)


def fig_gauging():
    import math
    res = json.load(open(os.path.join(HERE, "results_gauging.json")))
    GREEN = "#3a9a5c"
    pos = {}
    for v, ang in zip((0, 1, 2), (90, 210, 330)):
        pos[v] = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        pos[5 - v] = 0.36 * np.array([math.cos(math.radians(ang + 180)), math.sin(math.radians(ang + 180))])
    E = [(a, b) for a in range(6) for b in range(a + 1, 6) if a + b != 5]
    fig = plt.figure(figsize=(7.2, 3.5))
    gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 0.75], wspace=0.75)

    def base(ax, hole=None):
        for a, b in E:
            ax.plot(*zip(pos[a], pos[b]), color="#c4c4c4", lw=1.0, zorder=1)
        for v in range(6):
            if v == hole:
                ax.plot(*pos[v], "o", ms=9, mfc="white", mec=DARK, mew=1.2, zorder=4)
            else:
                ax.plot(*pos[v], "o", ms=6, color=DARK, zorder=4)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_xlim(-1.15, 1.15)
        ax.set_ylim(-0.95, 1.2)
        for sp in ax.spines.values():
            sp.set_visible(False)

    def links(ax, es, col, ls="-", lw=2.6):
        for a, b in es:
            ax.plot(*zip(pos[a], pos[b]), color=col, lw=lw, ls=ls, zorder=2, solid_capstyle="round")

    ax = fig.add_subplot(gs[0])
    base(ax)
    links(ax, [e for e in E if 4 in e], BLUE)
    links(ax, [(0, 1)], ORANGE)
    ax.annotate("p", pos[4], xytext=(6, 5), textcoords="offset points", fontsize=8)
    ax.annotate("q", pos[0], xytext=(5, 2), textcoords="offset points", fontsize=8)
    ax.annotate("r", pos[1], xytext=(-11, -3), textcoords="offset points", fontsize=8)
    ax.plot([], [], "-", color=BLUE, lw=2.6, label="bit p flipped -> links at p")
    ax.plot([], [], "-", color=ORANGE, lw=2.6, label="bits q, r compared -> link qr")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.04), handlelength=1.6)
    ax.text(0.5, -0.36, "one bit read alone  ->  0\nflip of all bits  ->  1", transform=ax.transAxes, ha="center", va="top", fontsize=7, color="#555555")
    ax.set_title("Closed: local,\nnot invertible")
    letter(ax, "a")

    ax = fig.add_subplot(gs[1])
    base(ax, hole=2)
    links(ax, [(1, 2)], ORANGE)
    links(ax, [e for e in E if 2 in e and e != (1, 2)], GREEN, ls=(0, (2, 1.6)), lw=2.0)
    links(ax, [(1, 2)], GREEN, ls=(0, (2, 1.6)), lw=1.0)
    ax.annotate("r", pos[1], xytext=(-11, -3), textcoords="offset points", fontsize=8)
    ax.annotate("hole", pos[2], xytext=(-4, -14), textcoords="offset points", fontsize=8)
    ax.plot([], [], "-", color=ORANGE, lw=2.6, label="bit r alone -> string to hole")
    ax.plot([], [], color=GREEN, lw=2.0, ls=(0, (2, 1.6)), label="all bits flipped -> links at hole")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.04), handlelength=1.6)
    ax.set_title("One bit removed:\ninvertible, not local")
    letter(ax, "b")

    ax = fig.add_subplot(gs[2])
    loc = res["icosahedron_Z_p_Z_q_onto_links_at_p_and_q"]
    d = [1, 2, 3]
    share = [loc[str(x)]["local"] / loc[str(x)]["pairs"] for x in d]
    ax.bar(d, share, width=0.55, color=BLUE)
    for x, sh in zip(d, share):
        ax.text(x, sh + 0.03, f"{loc[str(x)]['local']}/{loc[str(x)]['pairs']}", ha="center", fontsize=7)
    ax.set_xticks(d)
    ax.set_ylim(0, 1.25)
    ax.set_yticks([0, 0.5, 1])
    ax.set_xlabel("distance between the two bits")
    ax.set_ylabel("share of pairs whose image stays\non the links at the two bits")
    ax.set_title("Icosahedron,\nclosed")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_gauging.png"))
    plt.close(fig)


def fig_open():
    res = json.load(open(os.path.join(HERE, "results_open.json")))
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.9), gridspec_kw={"wspace": 0.62})
    ax = axs[0]
    rows = [r for r in res["flat_weight"] if r["graph"] == "octahedron" and r["g"] == 0.5 and r["kappa"] == 0.3]
    for J, col, mk in ((0.0, GREY, "^"), (0.3, BLUE, "o"), (1.0, ORANGE, "s")):
        sel = sorted([(r["K"], r["weight"]) for r in rows if r["J"] == J])
        ax.plot([a for a, _ in sel], [b for _, b in sel], "-" + mk, ms=4, lw=1, color=col, label=f"J = {J:g}")
    ax.set_xscale("log")
    ax.set_xlabel("triangle term K (Gamma = 1)")
    ax.set_ylabel("weight of the ground state\non the flat sector")
    ax.set_ylim(0.75, 1.01)
    ax.legend(loc="lower right")
    ax.set_title("Octahedron, matter terms on")
    letter(ax, "a")

    ax = axs[1]
    for name, col in (("K4", GREY), ("octahedron", BLUE), ("icosahedron", ORANGE)):
        r = res["ising"][name]
        ax.plot(r["h"][3:], r["curvature"][3:], lw=1.1, color=col, label=f"{name} (degree {r['degree']})")
    ax.axvline(0.25, color=DARK, lw=0.7, ls="--")
    ax.text(0.4, 0.03, "g = 0.5 Gamma", transform=ax.get_xaxis_transform(), fontsize=7, color=DARK, rotation=90, va="bottom")
    ax.set_xlabel("transverse field h = g / 2 (Gamma = 1)")
    ax.set_ylabel("- d2 E0 / dh2 per vertex")
    ax.set_xlim(0, 8)
    ax.set_ylim(0, None)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24))
    ax.set_ylim(0, 0.6)
    ax.set_title("Ising model of the register")
    letter(ax, "b")

    ax = axs[2]
    m = res["motion"]
    ax.plot(m["times"], [p[0] for p in m["exact"]], "-", lw=1.2, color=BLUE, label="exact, at the start vertex")
    ax.plot(m["times"], [p[0] for p in m["tight_binding"]], ":", lw=1.4, color=DARK, label="hop = t x overlap")
    ax.plot(m["times"], [p[1] for p in m["exact"]], "-", lw=1.2, color=ORANGE, label="exact, at the opposite vertex")
    ax.set_xlabel("time (1 / Gamma)")
    ax.set_ylabel("probability of the hole's position")
    ax.set_ylim(0, 1.05)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24))
    ax.set_title("A hole that hops, t = 0.05")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_open.png"))
    plt.close(fig)


def fig_more():
    res = json.load(open(os.path.join(HERE, "results_more.json")))
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.9), gridspec_kw={"wspace": 0.6})
    ax = axs[0]
    fam = {"tetrahedron": (GREY, "^"), "octahedron": (BLUE, "o"), "icosahedron": (ORANGE, "s")}
    seen = set()
    for r in res["ising"]:
        name = r["surface"].split()[0]
        col, mk = fam[name]
        ax.plot(r["bits"], r["g_over_Gamma"], mk, ms=5, color=col, label=None if name in seen else f"from the {name}")
        seen.add(name)
    ax.axhline(0.5, color=DARK, lw=0.7, ls="--")
    ax.text(20, 0.62, "g = 0.5 Gamma", fontsize=7, color=DARK, ha="right")
    ax.set_xlabel("bits of the register")
    ax.set_ylabel("g / Gamma at the Ising crossover")
    ax.set_ylim(0, 8)
    ax.set_xticks([4, 8, 12, 16, 20])
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24))
    ax.set_title("Crossover against size")
    letter(ax, "a")

    r = res["hole_majorana"]["icosahedron"]
    p = r["probability"]
    ax = axs[1]
    ax.plot(p["times"], p["start_free"], "-", lw=1.1, color=GREY, label="no mode: at the start")
    ax.plot(p["times"], p["beyond_free"], "--", lw=1.1, color=GREY, label="no mode: beyond the neighbours")
    ax.plot(p["times"], p["start_bound"], "-", lw=1.3, color=BLUE, label="with the mode: at the start")
    ax.plot(p["times"], p["beyond_bound"], "--", lw=1.3, color=ORANGE, label="with the mode: beyond the neighbours")
    ax.set_xlabel("time (1 / t)")
    ax.set_ylabel("probability of the hole's position")
    ax.set_ylim(-0.03, 1.05)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24))
    ax.set_title("The mode cages the hole")
    letter(ax, "b")

    ax = axs[2]
    c = r["circulation"]
    ax.plot(c["times"], c["flux_plus"], "-", lw=1.2, color=BLUE, label="flux of one sign")
    ax.plot(c["times"], c["flux_minus"], "-", lw=1.2, color=ORANGE, label="flux of the other sign")
    ax.axhline(0, color=DARK, lw=0.5)
    ax.set_xlabel("time (1 / t)")
    ax.set_ylabel("current round the neighbours\nof the start (units of t)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.24))
    ax.set_title("The current has a hand")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_more.png"))
    plt.close(fig)


def fig_rules():
    res = json.load(open(os.path.join(HERE, "results_rules.json")))
    qmc = json.load(open(os.path.join(HERE, "results_qmc.json")))
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 3.0), gridspec_kw={"wspace": 0.55})
    ax = axs[0]
    c5 = res["competition"]["5"]
    rows = {r["q"]: r for r in c5["rows"] + res["competition_fine_level_5"]["rows"]}
    qs = [0.0, 0.2, 0.4, 0.6, 0.64, 0.68, 0.8]
    for q, col in zip(qs, plt.cm.viridis(np.linspace(0.0, 0.92, len(qs)))):
        ax.plot(c5["radii"], rows[q]["bits_per_edge_cut"], "-o", ms=3, lw=1, color=col, label=f"{q:g}")
    ax.set_xscale("log")
    ax.set_xlabel("radius of the disc (edge = 10)")
    ax.set_ylabel("entanglement per edge cut (bits)")
    ax.set_ylim(0, 0.8)
    ax.legend(title="share of on-tile measurements", loc="upper center", bbox_to_anchor=(0.45, -0.22), ncol=4, columnspacing=0.7, handlelength=1.0, handletextpad=0.3)
    ax.set_title("Competing measurements")
    letter(ax, "a")

    ax = axs[1]
    allrows = sorted(rows.values(), key=lambda r: r["q"])
    ax.plot([r["q"] for r in allrows], [r["mean_pair_length"] for r in allrows], "-o", ms=3, lw=1, color=BLUE)
    ax.axvspan(0.64, 0.68, color=GREY, alpha=0.35, lw=0)
    ax.set_yscale("log")
    ax.set_xlabel("share of on-tile measurements")
    ax.set_ylabel("mean distance between paired modes")
    ax.text(0.66, 0.9, "growth with\nthe radius stops", transform=ax.get_xaxis_transform(), ha="center", va="top", fontsize=7, color="#555555")
    ax.set_title("34649 tiles")
    letter(ax, "b")

    ax = axs[2]
    by = {(r["bits"], r["method"]): r for r in qmc["sizes"]}
    for (n, method), col in zip(((12, "exact"), (42, "monte carlo"), (92, "monte carlo"), (162, "monte carlo")), plt.cm.viridis([0.05, 0.4, 0.65, 0.9])):
        r = by[(n, method)]
        ax.plot(qmc["h"], r["U"], "-o", ms=2.5, lw=1, color=col, label=f"{n} bits" + (" (exact)" if method == "exact" else ""))
    for c in qmc["crossings"]:
        if c["h"]:
            ax.axvline(c["h"], color=DARK, lw=0.4, ls=":")
    ax.set_xlabel("transverse field h = g / 2 (Gamma = 1)")
    ax.set_ylabel("Binder ratio of the magnetisation")
    ax.set_ylim(0, 0.7)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=2, columnspacing=0.8)
    ax.set_title("Ising model of the register")
    letter(ax, "c")
    fig.savefig(os.path.join(HERE, "fig_rules.png"))
    plt.close(fig)


def fig_s6_s9():
    res = json.load(open(os.path.join(HERE, "results_s6_s9.json")))
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.0), gridspec_kw={"wspace": 0.4})
    ax = axs[0]
    for key, col, mk in (("S7", BLUE, "o"), ("S7_g8", ORANGE, "s")):
        r = res[key]
        pts = sorted((x["mu"], x["circulation"]) for x in r["face_drive"] if abs(x["lambda"] - 0.1) < 1e-9)
        ax.plot([p[0] for p in pts], [1e4 * p[1] for p in pts], "-" + mk, ms=4, lw=1, color=col, label=f"phase on faces, g = {r['g']:g}")
        pts = sorted((x["mu"], x["circulation"]) for x in r["link_drive"] if abs(x["lambda"] - 0.1) < 1e-9)
        ax.plot([p[0] for p in pts], [1e4 * p[1] for p in pts], ":" + mk, ms=3, lw=1, color=GREY, label=f"phase on links, g = {r['g']:g}")
    ax.axhline(0, color=DARK, lw=0.5)
    ax.set_xlabel("field on the hand, mu (drive 0.1)")
    ax.set_ylabel("circulation (units of 1e-4)")
    ax.legend(loc="upper right")
    ax.set_title("The hand turns a drive into a circulation")
    letter(ax, "a")

    ax = axs[1]
    r = res["S9"]["majorana"][-1]
    d = sorted(int(k) for k in r["by_distance"])
    b = [-r["by_distance"][str(k)]["binding_mean"] for k in d]
    sp_ = [r["by_distance"][str(k)]["splitting_mean"] for k in d]
    keep = [i for i in range(len(d)) if b[i] > 1e-6]
    ax.plot([d[i] for i in keep], [b[i] for i in keep], "-o", ms=4, lw=1, color=BLUE, label="energy gained by two holes")
    ax.plot([d[i] for i in keep], [sp_[i] for i in keep], "-s", ms=4, lw=1, color=ORANGE, label="splitting of their two modes")
    ax.set_yscale("log")
    ax.set_xlabel("distance between the holes (links)")
    ax.set_ylabel("energy (level-2 units)")
    ax.legend(loc="upper right")
    ax.set_title(f"Two holes, {r['bits']} bits")
    letter(ax, "b")
    fig.savefig(os.path.join(HERE, "fig_s6_s9.png"))
    plt.close(fig)


def fig_left():
    res = json.load(open(os.path.join(HERE, "results_left.json")))
    fig, axs = plt.subplots(2, 2, figsize=(7.2, 5.6), gridspec_kw={"wspace": 0.42, "hspace": 0.55})
    ax = axs[0, 0]
    r = res["L1"]["exact"][0]["mean_bits_lost"]
    names = ["all tiles at once", "tile after tile, along the trace", "tile after tile, against the trace", "tile after tile, random order"]
    vals = [r["all_at_once"], r["along"], r["against"], r["random_orders"]]
    ax.barh(range(4), vals, color=[GREY, BLUE, ORANGE, GREY], height=0.6)
    for i, v in enumerate(vals):
        ax.text(v + 0.06, i, f"{v:.2f}", va="center", fontsize=7)
    ax.set_yticks(range(4))
    ax.set_yticklabels(names)
    ax.invert_yaxis()
    ax.set_xlim(0, 5.4)
    ax.set_xlabel("bits lost in one step, of 18 (mean of 224 rules)")
    ax.set_title("Life-like rules: what one step forgets")
    letter(ax, "a")

    ax = axs[0, 1]
    w = [x["mean_of_along_minus_against"] for x in res["L1_windows"]["windows"]]
    ax.hist(w, bins=np.arange(-0.0625, 0.0751, 0.005), color=BLUE)
    ax.axvline(0, color=DARK, lw=0.6)
    ax.set_xlabel("bits lost along the trace minus against it")
    ax.set_ylabel("windows of 16 tiles (of 68)")
    ax.set_title("Along the trace loses a little less")
    letter(ax, "b")

    ax = axs[1, 0]
    for key, cmap, lab in (("tiles", plt.cm.Blues, "tiles, level"), ("triangular", plt.cm.Oranges, "triangular, L =")):
        sizes = sorted(res["L2"][key], key=int)
        for sz, c in zip(sizes, cmap([0.45, 0.7, 0.95])):
            rows = [x for x in res["L2"][key][sz]["rows"] if 0.58 <= x["q"] <= 0.74]
            ax.plot([x["q"] for x in rows], [x["pairs_between_far_strips"] for x in rows], "-o" if key == "tiles" else "--s", ms=3, lw=1, color=c, label=f"{lab} {sz}")
    ax.set_xlabel("share q of on-tile measurements")
    ax.set_ylabel("pairs joining two far strips")
    ax.set_ylim(-0.5, 19.5)
    ax.legend(loc="upper right", ncol=2, columnspacing=1.0, handlelength=2.2)
    ax.set_title("Same threshold on tiles and on a lattice")
    letter(ax, "c")

    ax = axs[1, 1]
    r = res["L4"]["majorana"][-1]
    s_ = r["s"]
    ax.plot(s_, r["one_hole_gap_along_the_path"], "-", lw=1.2, color=GREY, label="one bit cut off")
    for x, col, ls in zip(r["pairs"], (BLUE, ORANGE), ("-", "--")):
        ax.plot(s_, x["gap_along_the_path"], ls, lw=1.2, color=col, label=f"two linked bits, degrees {x['degrees_of_the_two_bits'][0]} and {x['degrees_of_the_two_bits'][1]}")
    ax.set_ylim(0, 2.6)
    ax.set_xlabel("share s of the links turned off")
    ax.set_ylabel("gap (level-2 units)")
    ax.legend(loc="upper left")
    ax.set_title(f"Cutting bits off, {r['bits']} bits (link of the pair kept)")
    letter(ax, "d")
    fig.savefig(os.path.join(HERE, "fig_left.png"))
    plt.close(fig)


if __name__ == "__main__":
    fig_left()
    print("wrote fig_left.png")
    fig_gauging()
    print("wrote fig_gauging.png")
    fig_open()
    print("wrote fig_open.png")
    fig_more()
    print("wrote fig_more.png")
    fig_rules()
    print("wrote fig_rules.png")
    fig_s6_s9()
    print("wrote fig_s6_s9.png")
    fig_measure()
    print("wrote fig_measure.png")
    fig_address()
    print("wrote fig_address.png")
