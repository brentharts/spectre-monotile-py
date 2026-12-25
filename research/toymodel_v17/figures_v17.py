"""figures_v17.py - the four figures of toymodel_v17/README.md, drawn from beyond_chair44.py.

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


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for f in (fig_rule, fig_layers, fig_corner, fig_spectre):
        print(f())
