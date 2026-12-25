"""t17_start.py - start the v16 engine from given slices, and test H4'' (README S11).

Does not change ../toymodel_v16/causal.c.  It writes a copy with
  * a loader: CAUSAL_START=file puts the cubes of the file into every slice (same cubes, same vertex
    labels in every slice, empty steps: the engine's own start with another complex in place of the
    8-cube sphere);
  * the move-type print of t17_moves.py and the rejection counters of t17_reject.py.

Starts:
  stair R   the boundary of the cross-polytope pile of tesseracts (t17_staircase.py): staircase everywhere
  block L   the boundary of an L^4 block of tesseracts: 8 L^3 cubes, flat faces (v16 S36's round reference)
  min       the engine's own start, 8 cubes

  python3 t17_start.py run      three runs (stair 3, block 3, min), 8 slices, about 256 cubes per slice
  python3 t17_start.py table    reads the runs, prints the tables, writes results_start.json
"""
import itertools
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_moves as TM
import t17_reject as TR
import t17_staircase as TS

HERE = os.path.dirname(os.path.abspath(__file__))
V16 = os.path.join(HERE, "..", "toymodel_v16")
WORK = os.path.join(HERE, "work")
ENV = dict(CAUSAL_THIN="1", CAUSAL_DELTA="-1.5", CAUSAL_MU="4", CAUSAL_SLICEDIM="1")
ARGS = "{T} {N4} 1 0.5 ~6.7 0.004 {therm} {meas} {every} 0 0 {seed} 0 5"   # T N4 k2s k2t k4 eps therm meas every nsrc smax seed check po

LOAD_OLD = "    for (int t = 0; t < T; t++) { sl_init(&K[t]); for (int f = 0; f < 8; f++) sl_add(&K[t], f, FV[f]); }"
LOAD_NEW = ('    { const char *sf = getenv("CAUSAL_START"); int ns = 0; int (*sc)[8] = 0;\n'
            '      if (sf) { FILE *fp = fopen(sf, "r"); if (!fp || fscanf(fp, "%d", &ns) != 1) die("CAUSAL_START"); sc = malloc(ns * sizeof(*sc)); int mx = 0;\n'
            '        for (int i = 0; i < ns; i++) for (int l = 0; l < 8; l++) { if (fscanf(fp, "%d", &sc[i][l]) != 1) die("CAUSAL_START file"); if (sc[i][l] > mx) mx = sc[i][l]; }\n'
            '        fclose(fp); NEXT_CUBE = ns; NEXT_VERTEX = mx + 1; }\n'
            '      for (int t = 0; t < T; t++) { sl_init(&K[t]); if (sf) for (int i = 0; i < ns; i++) sl_add(&K[t], i, sc[i]); else for (int f = 0; f < 8; f++) sl_add(&K[t], f, FV[f]); } }')


def block(L):
    return set(itertools.product(range(L), repeat=4))


def start_cubes(P):
    """Cubes of the boundary of the pile P with integer vertex labels; label l = a + 2 b + 4 c along the cube's axes."""
    B = sorted(TS.boundary(P))
    lab, out = {}, []
    for pos, i in B:
        ax = [j for j in range(4) if j != i]
        row = []
        for l in range(8):
            v = list(pos)
            for k in range(3):
                v[ax[k]] += (l >> k) & 1
            row.append(lab.setdefault(tuple(v), len(lab)))
        out.append(row)
    return out


def write_start(name, P):
    cubes = start_cubes(P)
    path = os.path.join(WORK, f"start_{name}.txt")
    with open(path, "w") as f:
        f.write(f"{len(cubes)}\n")
        for row in cubes:
            f.write(" ".join(map(str, row)) + "\n")
    return path, len(cubes)


def build():
    os.makedirs(WORK, exist_ok=True)
    src = open(os.path.join(V16, "causal.c")).read()
    assert src.count(LOAD_OLD) == 1, "the start of causal.c has changed"
    src = src.replace(LOAD_OLD, LOAD_NEW)
    for old, new in TR.PATCHES:
        assert src.count(old) == 1
        src = src.replace(old, new)
    assert src.count(TM.KEY) >= 1
    src = src.replace(TM.KEY, TM.KEY + TM.ADD)
    open(os.path.join(WORK, "causal_start.c"), "w").write(src)
    subprocess.check_call(["gcc", "-O3", "-march=native", "-I" + V16, "-o", os.path.join(WORK, "causal_start"),
                           os.path.join(WORK, "causal_start.c"), "-lm"])


def launch(name, start, T, N4, therm, meas, every, seed=7):
    env = dict(os.environ, **ENV)
    if start:
        env["CAUSAL_START"] = start
    out = open(os.path.join(WORK, f"start_run_{name}.txt"), "w")
    err = open(os.path.join(WORK, f"start_run_{name}.err"), "w")
    args = ARGS.format(T=T, N4=N4, therm=therm, meas=meas, every=every, seed=seed).split()
    return subprocess.Popen([os.path.join(WORK, "causal_start")] + args, stdout=out, stderr=err, env=env)


def run(T=8, therm=2000, meas=8000, every=200):
    build()
    s3, n3 = write_start("stair3", TS.pile(3))
    b3, nb = write_start("block3", block(3))
    jobs = [("stair3", s3, T * n3), ("block3", b3, T * nb), ("min", None, T * n3)]
    procs = []
    for name, start, N4 in jobs:
        procs.append(launch(name, start, T, N4, therm, meas, every))
        if len(procs) == 2:
            for p in procs:
                p.wait()
            procs = []
    for p in procs:
        p.wait()


def parse(path):
    P, Z, W = [], [], []
    for line in open(path):
        f = line.split()
        if not f:
            continue
        if f[0] == "P":
            P.append([int(x) for x in f[1:]])
        elif f[0] == "Z":
            Z.append(dict(count=int(f[2]), N=float(f[3]), r=float(f[4]), rmax=float(f[5])))
        elif f[0] == "W":
            W.append((int(f[1]), int(f[2]), int(f[3]), float(f[4])))
    r = TM.tabulate([path])
    rj = TR.parse(path)
    return dict(profiles_first=P[0] if P else None, profiles_last=P[-1] if P else None, n_meas=len(P),
                moves=r["all"], share=r["share"], k4=rj["k4"], reject=rj["types"], Z=Z, W=W,
                moves_first=TM.parse(path)[0] if P else None, moves_last=TM.parse(path)[-1] if P else None)


def table():
    out = {"args": ARGS, "env": ENV, "runs": {}}
    for f in sorted(os.listdir(WORK)):
        if f.startswith("start_run_") and f.endswith(".txt"):
            out["runs"][f[len("start_run_"):-4]] = parse(os.path.join(WORK, f))
    for name, r in out["runs"].items():
        print(f"{name}: {r['n_meas']} measurements, k4 {r['k4']}")
        print("   first profile", r["profiles_first"])
        print("   last profile ", r["profiles_last"])
        print("   moves by type 1..7 (all measurements):", r["moves"], " share:", [round(x, 4) for x in r["share"]])
        print("   mean dual distance by slice size (N, r, slices):", [(round(z["N"]), round(z["r"], 2), z["count"]) for z in r["Z"]])
        print("   insertions accepted by type:", [r["reject"][m]["counts"][6] for m in sorted(r["reject"])],
              " refused as not regular:", [r["reject"][m]["counts"][3] for m in sorted(r["reject"])])
    json.dump(out, open(os.path.join(HERE, "results_start.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "run":
        run()
    table()
