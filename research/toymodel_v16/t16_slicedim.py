"""S36: are the spatial slices three-dimensional?  Hausdorff and spectral dimension of single slices.

`causal.c` with CAUSAL_SLICEDIM=1 measures, on the dual graph of every slice (cubes joined across squares, 6-regular):
  Z lines   mean distance from a random cube to all cubes, binned by slice size  ->  r(N) ~ N^(1/d_H)
  W lines   return probability of a lazy random walk, by octave of slice size   ->  d_s = -2 dlnP / dln(sigma)
The same two measures are computed here for a reference: the boundary of an L^4 block of 4-cubes, a cubulated three-sphere
of 8 L^3 cubes that is as round as cubes allow.  Known cases for orientation: a smooth three-sphere has d_H = d_s = 3;
branched polymers (trees) have d_H = 2, d_s = 4/3.

  python3 t16_slicedim.py reference                      the reference table
  python3 t16_slicedim.py analyse FILE [FILE ...] [--out results_slicedim.json]
"""
import argparse, collections, itertools, json, math, random, sys


def reference_graph(L):
    cubes = {}
    for ax in range(4):
        for side in (0, L):
            for c in itertools.product(range(L), repeat=3): cubes[(ax, side) + c] = len(cubes)
    sq = collections.defaultdict(list)
    for key, i in cubes.items():
        ax, side = key[0], key[1]; c = key[2:]; others = [a for a in range(4) if a != ax]
        for k in range(3):
            for off in (0, 1):
                verts = []
                for bits in itertools.product((0, 1), repeat=2):
                    v = [0] * 4; v[ax] = side; bb = list(bits)
                    for kk in range(3): v[others[kk]] = c[kk] + (off if kk == k else bb.pop(0))
                    verts.append(tuple(v))
                sq[frozenset(verts)].append(i)
    adj = [[] for _ in cubes]
    for v in sq.values():
        assert len(v) == 2; adj[v[0]].append(v[1]); adj[v[1]].append(v[0])
    assert all(len(a) == 6 for a in adj)
    return adj


def mean_distance(adj, nsrc=200, seed=1):
    n = len(adj); rng = random.Random(seed); srcs = range(n) if n <= nsrc else rng.sample(range(n), nsrc); tot = 0.0
    for s in srcs:
        d = [-1] * n; d[s] = 0; q = [s]; h = 0
        while h < len(q):
            x = q[h]; h += 1
            for y in adj[x]:
                if d[y] < 0: d[y] = d[x] + 1; q.append(y)
        tot += sum(d) / n
    return tot / len(srcs)


def return_probability(adj, smax=80, nsrc=20, seed=1):
    n = len(adj); rng = random.Random(seed); P = [0.0] * (smax + 1)
    for s in rng.sample(range(n), min(nsrc, n)):
        pa = [0.0] * n; pa[s] = 1.0
        for sg in range(1, smax + 1):
            pb = [0.5 * x for x in pa]
            for i, x in enumerate(pa):
                if x:
                    x /= 12.0
                    for y in adj[i]: pb[y] += x
            pa = pb; P[sg] += pa[s] / min(nsrc, n)
    return P


def ds_window(P, a, b):
    """spectral dimension from the slope of ln P against ln sigma between sigma = a and b"""
    return -2 * (math.log(P[b]) - math.log(P[a])) / (math.log(b) - math.log(a))


def reference(Lmax=7):
    out = []
    for L in range(1, Lmax + 1):
        adj = reference_graph(L); r = mean_distance(adj); P = return_probability(adj) if 3 <= L <= 6 else None
        out.append(dict(L=L, N=len(adj), r=r, ds_5_15=ds_window(P, 5, 15) if P else None, ds_10_30=ds_window(P, 10, 30) if P else None))
    return out


def loglog_fit(pts):
    xs = [math.log(n) for n, r in pts]; ys = [math.log(r) for n, r in pts]; mx = sum(xs) / len(xs); my = sum(ys) / len(ys)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    return 1 / b


def analyse(files, out):
    ref = reference(); res = dict(reference=ref, runs={})
    print("reference three-sphere:", "  ".join("N %d r %.2f" % (x["N"], x["r"]) for x in ref))
    print("   its local d_H between sizes:", "  ".join("%.2f" % (math.log(b["N"] / a["N"]) / math.log(b["r"] / a["r"])) for a, b in zip(ref[1:], ref[2:])),
          "; its d_s at sigma 5-15 / 10-30:", "  ".join("N %d: %.2f / %.2f" % (x["N"], x["ds_5_15"], x["ds_10_30"]) for x in ref if x["ds_5_15"]))
    def ref_r(N):   # log-log interpolation of the reference
        for a, b in zip(ref, ref[1:]):
            if a["N"] <= N <= b["N"]:
                t = (math.log(N) - math.log(a["N"])) / (math.log(b["N"]) - math.log(a["N"])); return math.exp(math.log(a["r"]) + t * (math.log(b["r"]) - math.log(a["r"])))
        return None
    groups = collections.defaultdict(list)
    for f in files: groups[f.rsplit("_N", 1)[0] if "t2_" in f else f].append(f)
    for g, fs in groups.items():
        Z = collections.defaultdict(lambda: [0, 0.0, 0.0, 0.0]); W = collections.defaultdict(lambda: [0, collections.defaultdict(float)])
        for f in fs:
            for l in open(f):
                a = l.split()
                if a[0] == "Z":
                    b = int(a[1]); c = int(a[2]); z = Z[b]; z[0] += c; z[1] += c * float(a[3]); z[2] += c * float(a[4]); z[3] += c * float(a[5])
                elif a[0] == "W":
                    o = int(a[1]); c = int(a[2]); W[o][1][int(a[3])] += c * float(a[4])
                    if int(a[3]) == 1: W[o][0] += c
        pts = [(z[1] / z[0], z[2] / z[0], z[3] / z[0], z[0]) for b, z in sorted(Z.items()) if z[0] >= 100]
        name = g.split("/")[-1]; print("\n%s" % name)
        print("   N        : " + " ".join("%7.0f" % p[0] for p in pts[::2]))
        print("   r        : " + " ".join("%7.2f" % p[1] for p in pts[::2]))
        print("   r sphere : " + " ".join("%7.2f" % (ref_r(p[0]) or float("nan")) for p in pts[::2]))
        fits = {}
        for lo, hi in ((20, 80), (60, 250), (200, 800), (600, 3000)):
            sel = [(p[0], p[1]) for p in pts if lo <= p[0] <= hi]
            if len(sel) >= 3 and sel[-1][0] / sel[0][0] > 1.8:
                rs = [(n, ref_r(n)) for n, _ in sel if ref_r(n)]
                fits["%d-%d" % (lo, hi)] = dict(d_H=loglog_fit(sel), d_H_sphere=loglog_fit(rs) if len(rs) >= 3 else None, sizes=[sel[0][0], sel[-1][0]])
        print("   d_H from r ~ N^(1/d_H):  " + "   ".join("N %s: %.2f (sphere %s)" % (k, v["d_H"], "%.2f" % v["d_H_sphere"] if v["d_H_sphere"] else "-") for k, v in fits.items()))
        spec = {}
        for o, (c, P) in sorted(W.items()):
            if c < 50: continue
            Pn = {sg: v / c for sg, v in P.items()}
            spec[str(2 ** o)] = dict(count=c, ds_5_15=ds_window(Pn, 5, 15), ds_10_30=ds_window(Pn, 10, 30), ds_20_60=ds_window(Pn, 20, 60))
        print("   d_s (sigma 5-15 / 10-30 / 20-60):  " + "   ".join("N >= %s: %.2f / %.2f / %.2f" % (k, v["ds_5_15"], v["ds_10_30"], v["ds_20_60"]) for k, v in spec.items()))
        res["runs"][name] = dict(points=[dict(N=p[0], r=p[1], rmax=p[2], count=p[3]) for p in pts], hausdorff=fits, spectral=spec)
    if out: json.dump(res, open(out, "w"), indent=1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("cmd", choices=["reference", "analyse"]); ap.add_argument("files", nargs="*"); ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.cmd == "reference":
        for x in reference(): print(x)
    else: analyse(a.files, a.out)
