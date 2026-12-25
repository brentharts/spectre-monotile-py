"""t17_moves.py - which bubble moves make up a thin 3+1 history? (README S7, BEYOND_CHAIR44 H4)

Does not change ../toymodel_v16/causal.c.  It writes an instrumented copy that prints, at every
measurement, the number of moves of each type m = 1..7 in every step, compiles it, runs it and tabulates.
A move of type m is one 4-cube whose boundary is split m : 8 - m between the slice before and after.

  python3 t17_moves.py run   [seeds ...]   two runs by default (seeds 7, 11), about 7 minutes each
  python3 t17_moves.py scan                one shorter run each at k2s = 0.5 and 0 (exploratory), about 3 minutes
  python3 t17_moves.py table               reads the runs, prints the tables, writes results_moves.json
"""
import collections
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
V16 = os.path.join(HERE, "..", "toymodel_v16")
WORK = os.path.join(HERE, "work")
ARGS = "40 1000 1 0.5 - 0.004 20000 18000 300 0 0 {seed} 0 5"     # T N4 k2s k2t k4 eps therm meas every nsrc smax seed check po
SCAN = "40 1000 {k2s} 0.5 - 0.004 10000 9000 300 0 0 7 0 5"
ENV = dict(CAUSAL_THIN="1", CAUSAL_DELTA="-1.5", CAUSAL_MU="4")
KEY = 'printf("P"); for (int t = 0; t < T; t++) printf(" %d", K[t].n); printf("\\n");'
ADD = (' printf("MT"); for (int t = 0; t < T; t++) { int c[8] = {0}; for (int k = 0; k < ST[t].n; k++) c[ST[t].mv[k].m]++;'
       ' printf(" %d:%d,%d,%d,%d,%d,%d,%d", K[t].n, c[1], c[2], c[3], c[4], c[5], c[6], c[7]); } printf("\\n");')
SNEW = [0, 18, 13, 9, 6, 3, 1, 0]                                 # causal.c: squares inside the new side of a move


def build():
    os.makedirs(WORK, exist_ok=True)
    src = open(os.path.join(V16, "causal.c")).read()
    assert src.count(KEY) >= 1, "the profile print of causal.c has changed"
    open(os.path.join(WORK, "causal_moves.c"), "w").write(src.replace(KEY, KEY + ADD))
    subprocess.check_call(["gcc", "-O3", "-march=native", "-I" + V16, "-o", os.path.join(WORK, "causal_moves"),
                           os.path.join(WORK, "causal_moves.c"), "-lm"])


def run(seeds):
    build()
    procs = []
    for s in seeds:
        out = open(os.path.join(WORK, f"moves_{s}.txt"), "w")
        procs.append(subprocess.Popen([os.path.join(WORK, "causal_moves")] + ARGS.format(seed=s).split(),
                                      stdout=out, stderr=subprocess.DEVNULL, env=dict(os.environ, **ENV)))
    for p in procs:
        p.wait()


def scan(values=("0.5", "0.0")):
    build()
    procs = []
    for k in values:
        out = open(os.path.join(WORK, f"k2s_{k}_moves_7.txt"), "w")
        procs.append(subprocess.Popen([os.path.join(WORK, "causal_moves")] + SCAN.format(k2s=k).split(),
                                      stdout=out, stderr=subprocess.DEVNULL, env=dict(os.environ, **ENV)))
    for p in procs:
        p.wait()


def parse(path):
    """-> list of measurements, each a list of (slice size, [c1..c7]) per step."""
    out = []
    for line in open(path):
        if line.startswith("MT "):
            out.append([(int(a.split(":")[0]), [int(x) for x in a.split(":")[1].split(",")]) for a in line.split()[1:]])
    return out


def tabulate(paths, stalk=8):
    """Moves by type, split by where the step sits: 'stalk' if the slices on both sides are minimal."""
    tot = {"lump": [0] * 7, "stalk": [0] * 7}
    nmeas, steps, occ, big, last = 0, collections.Counter(), [], [], None
    for p in paths:
        for meas in parse(p):
            nmeas += 1
            T = len(meas)
            sizes = [n for n, c in meas]
            occ.append(sum(n > stalk for n in sizes))
            big.append(max(sizes))
            last = sizes
            for t, (n, c) in enumerate(meas):
                where = "stalk" if n <= stalk and meas[(t + 1) % T][0] <= stalk else "lump"
                steps[where] += 1
                for i in range(7):
                    tot[where][i] += c[i]
    all_ = [a + b for a, b in zip(tot["lump"], tot["stalk"])]
    k4 = [float(l.split()[1]) for p in paths for l in open(p) if l.startswith("K ")]
    return dict(runs=[os.path.basename(p) for p in paths], measurements=nmeas, steps=dict(steps), moves=tot,
                all=all_, share=[x / max(sum(all_), 1) for x in all_], k4=k4,
                occupied_slices_mean=sum(occ) / max(len(occ), 1), occupied_slices_range=[min(occ), max(occ)],
                largest_slice_mean=sum(big) / max(len(big), 1), last_profile=last)


def show(name, r):
    print(f"{name}: measurements {r['measurements']}, steps {r['steps']}, k4 {r['k4']}")
    print("  type m      " + "".join(f"{m:>9d}" for m in range(1, 8)))
    for w in ("lump", "stalk"):
        print(f"  {w:<12s}" + "".join(f"{x:>9d}" for x in r["moves"][w]))
    print("  share       " + "".join(f"{x:>9.4f}" for x in r["share"]))
    print(f"  occupied slices: mean {r['occupied_slices_mean']:.2f}, range {r['occupied_slices_range']};"
          f" largest slice: mean {r['largest_slice_mean']:.1f}")


def table():
    files = sorted(os.listdir(WORK))
    out = {"args": ARGS, "scan_args": SCAN, "env": ENV, "k2s": {}}
    main = [os.path.join(WORK, f) for f in files if f.startswith("moves_") and f.endswith(".txt")]
    if main:
        out["k2s"]["1"] = tabulate(main)
    for f in files:
        if f.startswith("k2s_") and f.endswith(".txt"):
            out["k2s"][f.split("_")[1]] = tabulate([os.path.join(WORK, f)])
    for k in sorted(out["k2s"], key=float, reverse=True):
        show("k2s = " + k, out["k2s"][k])
    json.dump(out, open(os.path.join(HERE, "results_moves.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "table"
    if cmd == "run":
        run([int(s) for s in sys.argv[2:]] or [7, 11])
    if cmd == "scan":
        scan()
    table()
