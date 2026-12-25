"""t17_reject.py - why are only moves of type 1 and 7 in the histories? (README S9, H4')

Does not change ../toymodel_v16/causal.c.  It writes an instrumented copy of the engine in which the
pair insertion (po_insert) counts, for each move type m = 1..7, how far a proposal gets:

  proposed        m is drawn uniformly from 1..7, a cube, one of its m roles and one of 48 frames at random
  no match        the m cubes around that cube do not form m cubes of a tesseract's boundary (or the
                  degrees of the vertices and edges that would become interior are wrong)
  cannot apply    a cube to create exists already or a square would lie on three cubes
  not regular     the new slice fails regular_at (the manifold conditions of v16 S13)
  order           the move cannot be appended to its step (thin layers: it is not independent of the others)
  Metropolis      it reaches the accept/reject step; the mean action change there is recorded in parts
  accepted

  python3 t17_reject.py run      k2s = 1 and k2s = 0, one run each, about 4 minutes
  python3 t17_reject.py table    prints the tables, writes results_reject.json
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
V16 = os.path.join(HERE, "..", "toymodel_v16")
WORK = os.path.join(HERE, "work")
ARGS = "40 1000 {k2s} 0.5 - 0.004 10000 9000 300 0 0 7 0 5"      # T N4 k2s k2t k4 eps therm meas every nsrc smax seed check po
ENV = dict(CAUSAL_THIN="1", CAUSAL_DELTA="-1.5", CAUSAL_MU="4")
STAGES = ["proposed", "no match", "cannot apply", "not regular", "order", "Metropolis", "accepted"]

PATCHES = [
    ("static int propose_on(const Slice *s, Move *mv) {\n    int m = 1 + rint_(7), cid = s->ids[rint_(s->n)];",
     "static long RJ[8][8]; static double RJD[8][4]; static int INSF = 0;\n"
     "static int propose_on(const Slice *s, Move *mv) {\n    int m = 1 + rint_(7), cid = s->ids[rint_(s->n)]; if (INSF) RJ[m][0]++;"),
    ("    if (!match(s, m, cid, f0, g)) return 0;\n    int phi2[16];",
     "    if (!match(s, m, cid, f0, g)) { if (INSF) RJ[m][1]++; return 0; }\n    int phi2[16];"),
    ("    if (t == u || !propose_on(s, &mv)) return 0;\n    inverse_of(&mv, &inv);\n"
     "    int NK = s->n; double before = slice_action(s); long n4 = N4();\n"
     "    if (!try_apply(s, &mv, 0)) return 0;\n"
     "    if (!regular_at(s, mv.cid, mv.nc) || !ok_append(&ST[t], &mv) || !ok_prepend(&ST[u], &inv)) { apply(s, &mv, 1); return 0; }",
     "    INSF = 1; int okp = t != u && propose_on(s, &mv); INSF = 0; if (!okp) return 0;\n    inverse_of(&mv, &inv);\n"
     "    int NK = s->n; double before = slice_action(s); long n4 = N4();\n"
     "    if (!try_apply(s, &mv, 0)) { RJ[mv.m][2]++; return 0; }\n"
     "    if (!regular_at(s, mv.cid, mv.nc)) { RJ[mv.m][3]++; apply(s, &mv, 1); return 0; }\n"
     "    if (!ok_append(&ST[t], &mv) || !ok_prepend(&ST[u], &inv)) { RJ[mv.m][4]++; apply(s, &mv, 1); return 0; }"),
    ("    double logA = log(7.0 * 48.0 * NK / AUT[mv.m]) - log((double)nmax_after_append(&ST[t], &mv)) - dS;\n",
     "    double logA = log(7.0 * 48.0 * NK / AUT[mv.m]) - log((double)nmax_after_append(&ST[t], &mv)) - dS;\n"
     "    RJ[mv.m][5]++; RJD[mv.m][0] += slice_action(s) - before; RJD[mv.m][1] += move_cost(mv.m) + move_cost(8 - mv.m);"
     " RJD[mv.m][2] += logA + dS; RJD[mv.m][3] += logA < 0 ? exp(logA) : 1.0;\n"),
    ("step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[u], 0, &inv); NMOVES += 2; ACC[0]++; S2 = s2n; return 1; }",
     "RJ[mv.m][6]++; step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[u], 0, &inv); NMOVES += 2; ACC[0]++; S2 = s2n; return 1; }"),
    ('    printf("X %.0f %ld %ld %ld\\n", A, NS, SM, N4());',
     '    printf("X %.0f %ld %ld %ld\\n", A, NS, SM, N4());\n'
     '    for (int m = 1; m < 8; m++) { printf("RJ %d", m); for (int i = 0; i < 7; i++) printf(" %ld", RJ[m][i]);'
     ' for (int i = 0; i < 4; i++) printf(" %.6g", RJ[m][5] ? RJD[m][i] / RJ[m][5] : 0.0); printf("\\n"); }'),
]


def build():
    os.makedirs(WORK, exist_ok=True)
    src = open(os.path.join(V16, "causal.c")).read()
    for old, new in PATCHES:
        assert src.count(old) == 1, "causal.c has changed here:\n" + old
        src = src.replace(old, new)
    open(os.path.join(WORK, "causal_reject.c"), "w").write(src)
    subprocess.check_call(["gcc", "-O3", "-march=native", "-I" + V16, "-o", os.path.join(WORK, "causal_reject"),
                           os.path.join(WORK, "causal_reject.c"), "-lm"])


def run(values=("1", "0.0")):
    build()
    procs = []
    for k in values:
        out = open(os.path.join(WORK, f"reject_k2s_{k}.txt"), "w")
        procs.append(subprocess.Popen([os.path.join(WORK, "causal_reject")] + ARGS.format(k2s=k).split(),
                                      stdout=out, stderr=subprocess.DEVNULL, env=dict(os.environ, **ENV)))
    for p in procs:
        p.wait()


def parse(path):
    rows = {}
    k4 = None
    for line in open(path):
        f = line.split()
        if f and f[0] == "RJ":                       # cumulative: the last block is the total
            rows[int(f[1])] = dict(counts=[int(x) for x in f[2:9]], d_slice=float(f[9]), d_move=float(f[10]),
                                   log_proposal=float(f[11]), mean_accept=float(f[12]))
        if f and f[0] == "K":
            k4 = float(f[1])
    return dict(k4=k4, types=rows)


def table():
    out = {"args": ARGS, "env": ENV, "stages": STAGES, "k2s": {}}
    for f in sorted(os.listdir(WORK)):
        if f.startswith("reject_k2s_") and f.endswith(".txt"):
            out["k2s"][f[len("reject_k2s_"):-4]] = parse(os.path.join(WORK, f))
    for k, r in sorted(out["k2s"].items(), key=lambda kv: -float(kv[0])):
        print(f"k2s = {k}, k4 = {r['k4']}")
        print("  m " + "".join(f"{s:>13s}" for s in STAGES) + "   dS slice   dS moves  ln proposal  mean accept")
        for m in range(1, 8):
            t = r["types"][m]
            print(f"  {m} " + "".join(f"{c:>13d}" for c in t["counts"])
                  + f"{t['d_slice']:>11.2f}{t['d_move']:>11.2f}{t['log_proposal']:>13.2f}{t['mean_accept']:>13.2e}")
    json.dump(out, open(os.path.join(HERE, "results_reject.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "run":
        run()
    table()
