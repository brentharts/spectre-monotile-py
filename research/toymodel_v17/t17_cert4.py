"""t17_cert4.py - the whole certificate (C1, C2, C3 of D. Kamenetsky, arXiv:2610.00916) for N = 4 frame assignments, in C (README S17).

  C1  coarsening-closed: the closure stops, no offset supertile, Sigma(P*) = 2 P*              (t17_frames.c)
  C2  tight: the touching poses whose facet triples are all facet triples of P* are exactly P*  (t17_c3.c)
  C3  for every enclosure of a tile that is not dead: exactly one compatible supertile (U), and every
      enclosure of its central child brings all its children (Pr)                               (t17_c3.c)

t17_c3.c is a port of cert6.py of https://github.com/dimkadimon/Monotile-RN; t17_kamenetsky_check.py compares the two.

  python3 t17_cert4.py classes         the 36 classes of S16 (about 15 minutes on two cores)
  python3 t17_cert4.py sample [n]      n (default 60) closed assignments drawn from the product of S16, almost all
                                       without any symmetry
  python3 t17_cert4.py --tests         N = 3: the certified assignment gives cert6.py's numbers; one N = 4 class (25 s)

Results in results_cert4.json.
"""
import json
import os
import random
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_frames_c as C
import t17_closed4 as K

HERE = C.HERE
BIN = os.path.join(C.WORK, "t17_c3")
OUT = os.path.join(HERE, "results_cert4.json")


def build():
    os.makedirs(C.WORK, exist_ok=True)
    srcs = [os.path.join(HERE, f) for f in ("t17_c3.c", "t17_frames.c")]
    if not os.path.exists(BIN) or os.path.getmtime(BIN) < max(map(os.path.getmtime, srcs)):
        subprocess.check_call(["cc", "-O2", "-o", BIN, srcs[0]], cwd=HERE)


def parse(out):
    """The '# C1 ...' and '# summary ...' lines of t17_c3 -> dict."""
    r = {}
    for l in out.splitlines():
        if l.startswith("# C1"):
            f = l.replace("=", " ").replace(",", " ").replace(":", " ").replace(".", " ").split()
            r["P_star"] = int(f[f.index("|P*|") + 1]); r["F_star"] = int(f[f.index("|F*|") + 1])
            r["touching"] = int(f[f.index("poses") + 1]); r["tight"] = l.rstrip().endswith(": tight")
        elif l.startswith("# summary"):
            f = l.split()
            for k in ("enclosures", "dead", "typeA", "typeB", "U_fail", "Pr_fail", "joint_live", "joint_dead", "limit"):
                r[k] = int(f[f.index(k) + 1])
    r["closed"] = "P_star" in r
    r["certified"] = bool(r.get("closed") and r.get("tight") and "U_fail" in r and not r["U_fail"] and not r["Pr_fail"] and not r["limit"])
    return r


def certify(lines, n=4, jobs=2):
    build()
    res = [None] * len(lines)
    live = []
    todo = list(enumerate(lines))
    while todo or live:
        while todo and len(live) < jobs:
            i, l = todo.pop(0)
            p = subprocess.Popen([BIN, str(n), "0", "100000000"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            p.stdin.write(l + "\n"); p.stdin.close()
            live.append((i, p))
        i, p = live.pop(0)
        out = "\n".join(x for x in p.stdout.read().splitlines() if x.startswith("#"))
        err = p.stderr.read().strip()
        p.wait()
        res[i] = parse(out) if not err else dict(closed=False, certified=False, error=err)
        res[i]["line"] = lines[i]
    return res


def load():
    return json.load(open(OUT)) if os.path.exists(OUT) else {}


def report(tag, res):
    ok = sum(r["certified"] for r in res)
    enc = sum(r.get("enclosures", 0) for r in res)
    print(f"{tag}: {len(res)} assignments, C1 {sum(r['closed'] for r in res)}, C2 {sum(bool(r.get('tight')) for r in res)}, "
          f"C1 and C2 and C3 {ok}; enclosures {enc}, U failures {sum(r.get('U_fail', 0) for r in res)}, "
          f"Pr failures {sum(r.get('Pr_fail', 0) for r in res)}, searches cut off {sum(r.get('limit', 0) for r in res)}")


def classes():
    res = certify(K.classes())
    report("the 36 classes of the transposition family", res)
    d = load(); d["classes"] = res
    json.dump(d, open(OUT, "w"), indent=1)


def sample(n=60, seed=7):
    opts = json.load(open(K.OUT))["one_child_varied"]["options"]
    rng = random.Random(seed)
    cand = ["0123 " + " ".join(rng.choice(opts[K.name(v)]) for v in C.U[1:]) for _ in range(6 * n)]
    got = C.closure(cand, maxP=200000, maxit=8)
    closed = [l for l, r in zip(cand, got) if r[0] == "closed"][:n]
    sym = sum(K.well_formed(l)[1] for l in closed)
    res = certify(closed)
    report(f"{len(closed)} closed assignments from the product of S16 ({sym} of them invariant under the transposition)", res)
    d = load(); d["product_sample"] = dict(seed=seed, drawn=len(cand), closed_among_drawn=sum(r[0] == "closed" for r in got), invariant=sym, results=res)
    json.dump(d, open(OUT, "w"), indent=1)


def tests():
    r = certify(["012 021 210 120 102 012 201"], n=3)[0]
    assert (r["P_star"], r["F_star"], r["touching"], r["tight"], r["enclosures"], r["typeA"], r["joint_live"]) == (44, 135, 2388, True, 33, 1, 14), r
    assert r["certified"]
    r = certify(["012 012 012 012 012 012 012"], n=3)[0]              # not coarsening-closed: the program refuses
    assert not r["closed"] and not r["certified"]
    r = certify([K.classes()[0]])[0]
    assert (r["P_star"], r["F_star"], r["touching"], r["tight"]) == (228, 1484, 80496, True), r     # cert6.py's numbers for this class
    assert r["enclosures"] == 156131 and r["certified"], r
    print("t17_cert4 tests passed: N = 3 as cert6.py; the first N = 4 class: C1, C2, C3 hold over", r["enclosures"], "enclosures")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests":
        tests()
    elif a and a[0] == "classes":
        classes()
    elif a and a[0] == "sample":
        sample(int(a[1]) if len(a) > 1 else 60)
    else:
        print(__doc__)
