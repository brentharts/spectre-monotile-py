"""figures_v17.py - the figures of toymodel_v17/README.md, drawn from beyond_chair44.py.

CLI: python3 figures_v17.py      (writes figures/*.png; about 30 s)
"""
import collections
import itertools
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon

import beyond_chair44 as B

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figures")
plt.rcParams.update({"font.size": 11, "axes.titlesize": 11, "axes.labelsize": 11, "legend.fontsize": 10,
                     "xtick.labelsize": 9, "ytick.labelsize": 9, "axes.titleweight": "regular",
                     "axes.titlelocation": "left", "legend.frameon": False, "savefig.dpi": 200,
                     "savefig.bbox": "tight", "axes.spines.top": False, "axes.spines.right": False})
GREY, DARK = "#B8B8B8", "#333333"
BLUE, ORANGE = "#0072B2", "#E69F00"


def save(fig, name):
    path = os.path.join(OUT, name)
    fig.savefig(path)
    plt.close(fig)
    return path

# ---------------------------------------------------------------- 1: the rule

def outline(cellset):
    """Boundary segments of a set of unit squares."""
    segs = []
    for (x, y) in cellset:
        for (dx, dy), seg in (((1, 0), ((x + 1, y), (x + 1, y + 1))), ((-1, 0), ((x, y), (x, y + 1))),
                              ((0, 1), ((x, y + 1), (x + 1, y + 1))), ((0, -1), ((x, y), (x + 1, y)))):
            if (x + dx, y + dy) not in cellset:
                segs.append(seg)
    return segs


def fig_rule():
    fig, axes = plt.subplots(1, 3, figsize=(7.6, 3.0), layout="constrained")
    for ax, n in zip(axes, (1, 2, 3)):
        T = B.patch(2, n)
        L = 2 ** n
        for k, (c, nv) in enumerate(T):
            cs = set(B.cells(c, nv))
            middle = k >= len(T) - 4 ** (n - 1)        # patch() appends the middle copy last
            for (x, y) in cs:
                ax.add_patch(Polygon([(x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)],
                                     fc=ORANGE if middle else "#E4E4E4", ec="none"))
            for a, b in outline(cs):
                ax.plot(*zip(a, b), color=DARK, lw=0.8 if n < 3 else 0.6, solid_capstyle="round")
        ax.set_aspect("equal")
        ax.set_xlim(-0.3, 2 * L + 0.3)
        ax.set_ylim(-0.3, 2 * L + 0.3)
        ax.axis("off")
        ax.set_title(f"level {n}: {4 ** n} tiles")
    fig.legend(handles=[Patch(fc=ORANGE, label="copy of the previous level placed in the middle"),
                        Patch(fc="#E4E4E4", label="copies in the corner blocks, notch to the middle")],
               loc="outside lower center", ncols=1)
    fig.suptitle("The chair substitution in two dimensions (L-tromino); the same rule gives Chair44 in three",
                 x=0.01, ha="left", fontsize=11)
    return save(fig, "rule_2d.png")

# ---------------------------------------------------------------- 2: layers

def fig_layers():
    fig, axes = plt.subplots(2, 1, figsize=(7.0, 4.6), sharex=True, layout="constrained")
    for ax, d, names in ((axes[0], 3, ("L-trominoes", "2x2 squares")), (axes[1], 4, ("chairs", "2x2x2 cubes"))):
        lay = B.layers(d, 3)
        w = np.array(sorted(lay))
        ch = np.array([lay[k][0] for k in w], float)
        cu = np.array([lay[k][1] for k in w], float)
        tot = ch + cu
        ax.bar(w, ch / tot, color=BLUE, width=0.8, label=names[0])
        ax.bar(w, cu / tot, bottom=ch / tot, color="white", edgecolor=DARK, hatch="///", lw=0.6, width=0.8,
               label=names[1])
        ax.set_ylim(0, 1)
        ax.set_yticks([0, 0.25, 0.5, 0.75, 1])
        ax.set_ylabel("share of tiles")
        ax.set_title(f"layers of the {d}D chair hierarchy, level 3: {names[0]} and {names[1]}")
        ax.legend(loc="center left", bbox_to_anchor=(1.0, 0.5))
        ax.hlines(2 ** (d - 1) / (2 ** (d - 1) + 1), -0.6, 15.6, color=DARK, lw=0.6, ls=":")
        ax.text(15.8, 2 ** (d - 1) / (2 ** (d - 1) + 1), f"{2 ** (d - 1)}:1", va="center", fontsize=10)
        ax.set_xlim(-0.8, 16.9)
    axes[1].set_xticks(range(16))
    axes[1].set_xlabel("layer along the last axis")
    return save(fig, "layers.png")

# ---------------------------------------------------------------- 3: chair as a corner of a staircase

def proj(p):
    x, y, z = p
    return ((x - y) * math.sqrt(3) / 2, z - (x + y) / 2)


def draw_solid(ax, cellset, mark=None):
    """Painter's algorithm, view from (1,1,1): the +x, +y, +z faces of every cell, far ones first."""
    shade = {0: "#8C8C8C", 1: "#BDBDBD", 2: "#E8E8E8"}
    faces = []
    for c in cellset:
        for ax_i in range(3):
            o = list(c)
            o[ax_i] += 1
            u, v = [k for k in range(3) if k != ax_i]
            quad = []
            for du, dv in ((0, 0), (1, 0), (1, 1), (0, 1)):
                q = list(o)
                q[u] += du
                q[v] += dv
                quad.append(tuple(q))
            hot = mark is not None and mark(c, ax_i)
            faces.append((sum(c), quad, ORANGE if hot else shade[ax_i]))
    for _, quad, col in sorted(faces, key=lambda f: f[0]):
        ax.add_patch(Polygon([proj(q) for q in quad], fc=col, ec=DARK, lw=0.8, joinstyle="round"))
    ax.set_aspect("equal")
    ax.axis("off")
    ax.autoscale_view()


def fig_corner():
    cube = set(itertools.product((0, 1), repeat=3))
    chair = cube - {(1, 1, 1)}
    stairs = {c for c in itertools.product(range(-4, 5), repeat=3) if sum(c) <= 0 and max(map(abs, c)) <= 4
              and sum(c) >= -2}
    fig, axes = plt.subplots(1, 3, figsize=(7.6, 3.1), layout="constrained", width_ratios=(1, 1, 1.5))
    draw_solid(axes[0], cube, mark=lambda c, a: c == (1, 1, 1))
    axes[0].set_title("2x2x2 cube")
    notch = {((0, 1, 1), 0), ((1, 0, 1), 1), ((1, 1, 0), 2)}
    draw_solid(axes[1], chair, mark=lambda c, a: (c, a) in notch)
    axes[1].set_title("chair (7 cubes)")
    draw_solid(axes[2], stairs)
    axes[2].set_title("flat staircase of cubes")
    # mark the three kinds of surface vertex on the staircase
    # a vertex at coordinate sum 3, 2, 1 has 1, 4, 7 of its 8 cubes in the solid {sum of lower corner <= 0}
    kinds = {3: ("^", "convex corner: 1 of 8 cubes solid"), 2: ("o", "saddle: 4 of 8"),
             1: ("v", "concave corner: 7 of 8 (a chair)")}
    for h, (m, lab) in kinds.items():
        pts = [proj(p) for p in itertools.product(range(-3, 5), repeat=3) if sum(p) == h
               and max(map(abs, p)) <= 3]
        pts = [p for p in pts if abs(p[0]) < 2.2 and abs(p[1]) < 2.2]
        axes[2].scatter(*zip(*pts), marker=m, s=34, fc={3: "white", 2: DARK, 1: BLUE}[h], ec=DARK, lw=0.8,
                        zorder=5, label=lab)
    axes[2].set_xlim(-2.9, 2.9)
    axes[2].set_ylim(-2.9, 2.9)
    fig.legend(loc="outside lower right", ncols=1)
    fig.legend(handles=[Patch(fc=ORANGE, ec=DARK, label="the three faces that differ: one lozenge flip")],
               loc="outside lower left")
    fig.suptitle("Seen along the diagonal, a chair is a cube with one lozenge flip, and a concave corner of a staircase",
                 x=0.01, ha="left", fontsize=11)
    return save(fig, "chair_corner.png")

# ---------------------------------------------------------------- 4: the Spectre on two staircases

def fig_spectre(levels=3):
    import lift4d
    tiles, lifted, _ = lift4d.lift_patch(levels)
    H = {tiles[0][0]: (0, 0)}
    adj = collections.defaultdict(list)
    for t in tiles:
        for j in range(len(t)):
            a, b = t[j], t[(j + 1) % len(t)]
            col, s = B.cube_step(a, b)
            dh = (sum(s), 0) if col == "red" else (0, sum(s))
            adj[a].append((b, dh))
            adj[b].append((a, (-dh[0], -dh[1])))
    todo = collections.deque([tiles[0][0]])
    while todo:
        u = todo.popleft()
        for v, dh in adj[u]:
            if v not in H:
                H[v] = (H[u][0] + dh[0], H[u][1] + dh[1])
                todo.append(v)
    xy = lambda v: (lambda z: (z.real, z.imag))(complex(lift4d.project(np.array(v))))
    charge = lambda t: (sum(H[v][0] for v in t), sum(H[v][1] for v in t))
    tint = {(-2, 1): "#F3F3F3", (2, -1): "#DCDCDC", (1, 2): "#F6D9A8", (-1, -2): "#E8B96A"}
    fig, ax = plt.subplots(figsize=(7.4, 6.2), layout="constrained")
    polys = [[xy(v) for v in t] for t in tiles]
    ax.add_collection(PolyCollection(polys, facecolors=[tint[charge(t)] for t in tiles], edgecolors=DARK,
                                     linewidths=0.6))
    cx, cy = np.mean([p for poly in polys for p in poly], axis=0)
    R = 8.5
    style = {(0, 0): ("o", DARK, DARK, 9, "saddle of both staircases"),
             (1, 0): ("^", BLUE, BLUE, 30, "red lattice (filled): convex corner, a single cube"),
             (-1, 0): ("v", BLUE, BLUE, 30, "red lattice (filled): concave corner, a chair"),
             (0, 1): ("^", "white", BLUE, 30, "green lattice (open): convex corner"),
             (0, -1): ("v", "white", BLUE, 30, "green lattice (open): concave corner")}
    for h, (m, fc, ec, s, lab) in style.items():
        pts = [xy(v) for v in H if H[v] == h]
        pts = [p for p in pts if abs(p[0] - cx) < R + 0.5 and abs(p[1] - cy) < R + 0.5]
        ax.scatter(*zip(*pts), marker=m, s=s, fc=fc, ec=ec, lw=0.9, zorder=3, label=lab)
    ax.set_xlim(cx - R, cx + R)
    ax.set_ylim(cy - R, cy + R)
    ax.set_aspect("equal")
    ax.axis("off")
    h1 = ax.get_legend_handles_labels()
    extra = [Patch(fc=tint[(-2, 1)], ec=DARK, label="tile: corners (red, green) = (−2, +1)"),
             Patch(fc=tint[(2, -1)], ec=DARK, label="tile: (+2, −1)"),
             Patch(fc=tint[(1, 2)], ec=DARK, label="tile turned by 30°: (+1, +2)"),
             Patch(fc=tint[(-1, -2)], ec=DARK, label="tile turned by 30°: (−1, −2)")]
    fig.legend(handles=h1[0] + extra, loc="outside right center", ncols=1)
    ax.set_title("Spectre vertices as corners of two cube staircases (part of the level-3 patch)")
    return save(fig, "spectre_staircases.png")

# ---------------------------------------------------------------- 5: the straight vertex

def fig_flat(levels=2):
    # Shows: one Spectre tile with its straight vertex; the six lattice points around that vertex alternate
    #        convex and concave, and the outline passes straight from one kind to the other.
    import lift4d
    tiles, H = B.spectre_heights(levels)
    xy = lambda v: (lambda z: np.array([z.real, z.imag]))(complex(lift4d.project(np.array(v))))
    t = next(t for t in tiles if sum(H[v][0] != 0 for v in t) == 4 and sum(H[v][0] for v in t) == -2)
    st = [B.cube_step(t[j], t[(j + 1) % 14]) for j in range(14)]
    j = next(j for j in range(14) if st[j - 1] == st[j])
    P, a, b = t[j], t[j - 1], t[(j + 1) % 14]
    d = tuple(y - x for x, y in zip(P, b))
    k0 = next(k for k in range(12) if lift4d.step(k) == d)
    ring = [tuple(x + y for x, y in zip(P, lift4d.step(k0 + 2 * i))) for i in range(6)]
    hP = H[b][0]                                             # +1 or -1: the ring alternates from here
    fig, ax = plt.subplots(figsize=(6.6, 4.6), layout="constrained")
    ax.add_patch(Polygon([xy(v) for v in t], fc="#EFEFEF", ec=DARK, lw=1.2, joinstyle="round"))
    for q in ring:                                          # the six staircase edges at the saddle
        ax.plot(*zip(xy(P), xy(q)), color=ORANGE, lw=1.4, zorder=2)
    ax.add_patch(Polygon([xy(q) for q in ring], fc="none", ec=ORANGE, lw=1.0, ls=(0, (4, 3)), zorder=2))
    mk = {1: ("^", "white"), -1: ("v", BLUE)}
    for i, q in enumerate(ring):
        h = hP if i % 2 == 0 else -hP
        ax.scatter(*xy(q), marker=mk[h][0], s=110, fc=mk[h][1], ec=DARK, lw=1.0, zorder=4)
    sty = {(0, 0): ("o", DARK, 26), (1, 0): ("^", "white", 46), (-1, 0): ("v", BLUE, 46),
           (0, 1): ("^", "#BBBBBB", 46), (0, -1): ("v", "#BBBBBB", 46)}
    for v in t:
        if v in (a, b):
            continue
        m, fc, s = sty[H[v]]
        ax.scatter(*xy(v), marker=m, s=s, fc=fc, ec=DARK, lw=0.8, zorder=3)
    ax.scatter(*xy(P), marker="o", s=90, fc=ORANGE, ec=DARK, lw=1.0, zorder=5)
    ax.annotate("straight vertex:\na saddle of both staircases", xy(P), xy(P) + np.array([1.5, 0.9]), fontsize=10,
                arrowprops=dict(arrowstyle="-", color=DARK, lw=0.7), va="center")
    ax.set_aspect("equal")
    ax.margins(0.12)
    ax.axis("off")
    ax.legend(handles=[
        Line2D([], [], marker="^", ls="", mfc="white", mec=DARK, ms=9, label="convex corner (single cube), red lattice"),
        Line2D([], [], marker="v", ls="", mfc=BLUE, mec=DARK, ms=9, label="concave corner (chair), red lattice"),
        Line2D([], [], marker="^", ls="", mfc="#BBBBBB", mec=DARK, ms=7, label="corner of the green lattice (up: convex)"),
        Line2D([], [], marker="o", ls="", mfc=DARK, mec=DARK, ms=5, label="saddle"),
        Line2D([], [], color=ORANGE, lw=1.4, label="the six staircase edges at the straight vertex")],
        loc="center left", bbox_to_anchor=(1.0, 0.5))
    ax.set_title("The straight vertex of a Spectre and the six lattice points around it")
    return save(fig, "flat_vertex.png")

# ---------------------------------------------------------------- 6: move types in the v16 engine

def fig_moves():
    # Shows: share of bubble moves by type at three values of k2s (log scale), and one slice profile for each.
    # Methods:
    # 1. t17_moves.py runs the v16 engine (thin layers, 40 slices, 1000 four-cubes, delta = -1.5, mu0 = 4, po = 5)
    #    with the number of moves of each type printed for every step at every measurement.
    # 2. k2s = 1: two seeds, 60 measurements each; k2s = 0.5 and 0: one seed, 30 measurements each (exploratory).
    # 3. Types m and 8 - m are added (a closed time circle has as many of one as of the other).
    # 4. A type with no move at all is drawn as an open marker on the line marked 0.
    # 5. Right: the last measured profile of one run for each k2s, turned so that its largest slice is in the middle.
    import json
    R = json.load(open(os.path.join(HERE, "results_moves.json")))["k2s"]
    ks = sorted(R, key=float, reverse=True)
    sty = {0: ("o", DARK), 1: ("s", BLUE), 2: ("D", ORANGE)}
    fig, (a, b) = plt.subplots(1, 2, figsize=(8.6, 3.7), layout="constrained", width_ratios=(1, 1.25))
    floor = 1e-5
    cats = ["1 and 7", "2 and 6", "3 and 5", "4"]
    for i, k in enumerate(ks):
        al = R[k]["all"]
        tot = sum(al)
        sh = [(al[0] + al[6]) / tot, (al[1] + al[5]) / tot, (al[2] + al[4]) / tot, al[3] / tot]
        x = np.arange(4) + (i - 1) * 0.16
        m, c = sty[i]
        for xx, v in zip(x, sh):
            a.scatter(xx, v if v > 0 else floor, marker=m, s=46, fc=c if v > 0 else "white", ec=c, lw=1.2, zorder=3)
    a.set_yscale("log")
    a.set_ylim(floor / 2.2, 2)
    a.set_yticks([floor, 1e-4, 1e-3, 1e-2, 1e-1, 1])
    a.set_yticklabels(["0", "0.01%", "0.1%", "1%", "10%", "100%"])
    a.axhline(floor, color=GREY, lw=0.8, zorder=1)
    a.set_xticks(range(4))
    a.set_xticklabels(cats)
    a.set_xlim(-0.5, 3.5)
    a.set_xlabel("move type (cubes before : after = m : 8 − m)")
    a.set_ylabel("share of all moves")
    a.grid(axis="y", color="#E6E6E6", lw=0.6, zorder=0)
    a.set_title("moves by type")
    for i, k in enumerate(ks):
        p = np.array(R[k]["last_profile"])
        p = np.roll(p, len(p) // 2 - int(np.argmax(p)))
        m, c = sty[i]
        b.step(np.arange(len(p)), p, where="mid", color=c, lw=1.4, ls=["-", "--", ":"][i])
        b.plot(np.arange(len(p))[::3], p[::3], marker=m, ms=4, ls="", mfc=c, mec=c)
        b.plot([], [], marker=m, ms=5, color=c, ls=["-", "--", ":"][i],
               label=f"k2s = {float(k):g} ({sum(R[k]['all'])} moves)")
    b.axhline(8, color=GREY, lw=0.8)
    b.set_xlabel("slice (time), largest slice turned to the middle")
    b.set_ylabel("cubes in the slice")
    b.set_ylim(0, None)
    b.set_yticks([8, 50, 100, 150, 200])
    b.set_yticklabels(["8 (smallest)", "50", "100", "150", "200"])
    b.set_title("one slice profile for each k2s")
    fig.legend(loc="outside lower center", ncols=3)
    return save(fig, "moves.png")

# ---------------------------------------------------------------- 7: where proposals of each type end

def fig_reject():
    # Shows: for each move type, the share of pair-insertion proposals that end at each check, at k2s = 1 and 0.
    # Methods:
    # 1. t17_reject.py runs the v16 engine with counters in po_insert (thin layers, 40 slices, 1000 four-cubes,
    #    delta = -1.5, mu0 = 4, po = 5; 19 000 sweeps, one run for each k2s; about 530 000 proposals per type).
    # 2. Each proposal is counted once, at the first check it fails, or as accepted.
    # 3. The number accepted is printed at the end of each bar; it is too small to see as a bar segment.
    import json
    R = json.load(open(os.path.join(HERE, "results_reject.json")))["k2s"]
    ks = sorted(R, key=float, reverse=True)
    parts = [("no match: the cubes for this type are not there", 1, "#DDDDDD", ""),
             ("not regular: a new cube would meet a neighbour twice", 3, BLUE, ""),
             ("order: not independent of the other moves of the step", 4, "white", "///"),
             ("rejected by the action (Metropolis)", None, ORANGE, "")]
    fig, axes = plt.subplots(1, len(ks), figsize=(8.8, 3.6), layout="constrained", sharey=True)
    for ax, k in zip(axes, ks):
        for m in range(1, 8):
            c = R[k]["types"][str(m)]["counts"]
            n = c[0]
            left = 0.0
            for lab, i, col, hatch in parts:
                v = (c[5] - c[6]) / n if i is None else c[i] / n
                ax.barh(m, v, left=left, color=col, edgecolor=DARK, lw=0.5, hatch=hatch, height=0.7)
                left += v
            ax.text(1.02, m, f"{c[6]}", va="center", fontsize=9)
        ax.text(1.02, 0.25, "accepted", va="center", fontsize=9, color="#6B6B6B")
        ax.set_xlim(0, 1.2)
        ax.set_xticks([0, 0.25, 0.5, 0.75, 1])
        ax.set_xticklabels(["0", "25%", "50%", "75%", "100%"])
        ax.set_ylim(7.6, -0.2)
        ax.set_yticks(range(1, 8))
        ax.set_xlabel("share of proposals of that type")
        ax.set_title(f"k2s = {float(k):g}")
    axes[0].set_ylabel("move type m")
    fig.legend(handles=[Patch(fc=col, ec=DARK, hatch=h, label=lab) for lab, i, col, h in parts],
               loc="outside lower center", ncols=2)
    return save(fig, "reject.png")

# ---------------------------------------------------------------- 8: three starts

def fig_start():
    # Shows: mean distance between cubes of a slice against slice size, for three starts of the same engine,
    #        with the round reference of v16 S36; and the share of standing moves by type for the three starts.
    # Methods:
    # 1. t17_start.py runs the v16 engine (thin layers, 8 slices, k2s = 1, k2t = 0.5, delta = -1.5, mu0 = 4, po = 5)
    #    from three starts: every slice the staircase sphere (256 cubes), the boundary of a 3^4 block (216 cubes),
    #    or the engine's own 8-cube sphere.  One seed each; 2000 sweeps of thermalisation, 8000 measured.
    # 2. Left: the engine's own slice measure (CAUSAL_SLICEDIM): mean dual-graph distance r from a random cube,
    #    averaged over the slices of each size bin over the measured sweeps; bins with fewer than 10 slices left out.
    # 3. The dashed line is the 'round sphere' row of the table in ../toymodel_v16/README.md S36
    #    (boundary of an L^4 block), copied from there.
    # 4. Right: moves standing in the steps at the 40 measurements, types m and 8 - m added.
    import json
    R = json.load(open(os.path.join(HERE, "results_start.json")))["runs"]
    names = [("min", "8-cube start (the engine's own)", "o", DARK, "-"),
             ("stair3", "staircase start (256 cubes)", "s", BLUE, "-"),
             ("block3", "block start (216 cubes)", "D", ORANGE, "-")]
    fig, (a, b) = plt.subplots(1, 2, figsize=(8.8, 3.8), layout="constrained", width_ratios=(1.25, 1))
    a.plot([98, 196, 281, 397], [3.52, 4.58, 5.22, 5.90], color="#6B6B6B", ls="--", lw=1.2, marker="x", ms=6,
           label="round sphere (v16 S36)")
    for key, lab, m, c, ls in names:
        Z = [z for z in R[key]["Z"] if z["count"] >= 10]
        a.plot([z["N"] for z in Z], [z["r"] for z in Z], marker=m, color=c, ls=ls, lw=1.3, ms=6, label=lab)
    a.set_xlim(100, 300)
    a.set_ylim(3.4, 6.6)
    a.set_xlabel("cubes in the slice")
    a.set_ylabel("mean distance between cubes")
    a.grid(color="#E6E6E6", lw=0.6)
    a.set_title("slices after 10 000 sweeps")
    cats = ["1 and 7", "2 and 6", "3 and 5", "4"]
    floor = 1e-5
    for i, (key, lab, m, c, ls) in enumerate(names):
        al = R[key]["moves"]
        tot = sum(al)
        sh = [(al[0] + al[6]) / tot, (al[1] + al[5]) / tot, (al[2] + al[4]) / tot, al[3] / tot]
        for x, v in zip(np.arange(4) + (i - 1) * 0.17, sh):
            b.scatter(x, v if v > 0 else floor, marker=m, s=44, fc=c if v > 0 else "white", ec=c, lw=1.2, zorder=3)
    b.set_yscale("log")
    b.set_ylim(floor / 2.2, 2)
    b.set_yticks([floor, 1e-4, 1e-3, 1e-2, 1e-1, 1])
    b.set_yticklabels(["0", "0.01%", "0.1%", "1%", "10%", "100%"])
    b.axhline(floor, color=GREY, lw=0.8, zorder=1)
    b.set_xticks(range(4))
    b.set_xticklabels(cats)
    b.set_xlim(-0.5, 3.5)
    b.set_xlabel("move type")
    b.set_ylabel("share of standing moves")
    b.grid(axis="y", color="#E6E6E6", lw=0.6, zorder=0)
    b.set_title("moves standing in the steps")
    fig.legend(loc="outside lower center", ncols=2)
    return save(fig, "starts.png")


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for f in (fig_rule, fig_layers, fig_corner, fig_spectre, fig_flat, fig_moves, fig_reject, fig_start):
        print(f())
