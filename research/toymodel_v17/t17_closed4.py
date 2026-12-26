"""t17_closed4.py - the coarsening-closed N = 4 frame assignments found in the transposition family (README S16).

The scan of the family invariant under the transposition (01) (t17_frames_c.py scan T) ends with 36 classes, 72
assignments, whose closure stops with no offset pose and Sigma(P*) = 2 P*: condition (C1) of D. Kamenetsky,
arXiv:2610.00916, the first question of its Problem 9.1.  This script checks them again in three independent ways and
maps the set they belong to.

  python3 t17_closed4.py check      (a) two classes with the Python closure of t17_frames.py (7 s)
                                    (b) every class with t17_frames.c and T17_BRUTE=1: Sigma(P*) by exhaustion over all
                                        signed permutations and translations (about 50 s a class, 15 minutes on two cores)
  python3 t17_closed4.py map        (c) one child at a time through its 12 permutations, around the first class
                                    (d) 3000 random members of the product of the options found in (c)
  python3 t17_closed4.py --tests    quick: (a) for one class and the homochirality and invariance of all 36

Results in results_closed4.json.  Not checked here or anywhere in this repo: conditions (C2) (tightness) and (C3)
(enclosures) of the paper, which its Theorem A needs besides (C1); and the paper's own code was not run.
"""
import collections
import itertools
import json
import math
import os
import random
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_frames as F
import t17_frames_c as C

HERE = C.HERE
U = C.U
OUT = os.path.join(HERE, "results_closed4.json")
# the 36 classes: 9 children fixed, 6 free (found by the scan; kept here so that the checks do not need the scan's output)
FIXED = {"0000": "0123", "0001": "0132", "0010": "1023", "0100": "3201", "0110": "0231", "1000": "2310", "1010": "2130", "1101": "1023", "1110": "0132"}
FREE = {"0011": ["0123", "1032"], "1100": ["0123", "1032"], ("0101", "1001"): [("0312", "3102"), ("1203", "2013"), ("3021", "1320")],
        ("0111", "1011"): [("2031", "1230"), ("2103", "0213"), ("2310", "3201")]}


def name(v):
    return "".join(map(str, v))


def classes():
    """The 36 class representatives as lines (the transposition (01) maps child 0101 to 1001 and 0111 to 1011)."""
    out = []
    for a, b, c, d in itertools.product(FREE["0011"], FREE["1100"], FREE[("0101", "1001")], FREE[("0111", "1011")]):
        fr = dict(FIXED)
        fr.update({"0011": a, "1100": b, "0101": c[0], "1001": c[1], "0111": d[0], "1011": d[1]})
        out.append(" ".join(fr[name(v)] for v in U))
    return out


def as_frames(line):
    return dict(zip(U, [tuple(int(ch) for ch in w) for w in line.split()]))


def well_formed(line):
    fr = as_frames(line)
    homo = all(F.perm_sign(fr[v]) == (1 if sum(v) % 2 == 0 else -1) for v in U)
    inv = all(fr[F.act_v((1, 0, 2, 3), v)] == F.conj((1, 0, 2, 3), fr[v]) for v in U)
    return homo, inv


def load():
    return json.load(open(OUT)) if os.path.exists(OUT) else {}


def save(res):
    json.dump(res, open(OUT, "w"), indent=1)


def check(brute=True):
    res = load()
    cl = classes()
    assert len(set(cl)) == 36 and all(well_formed(l) == (True, True) for l in cl)
    got = C.closure(cl, maxP=4000, maxit=8)
    assert all(r[0] == "closed" for r in got)
    res["classes"] = [dict(line=l, P=r[5], sigma=r[6]) for l, r in zip(cl, got)]
    py = []
    for k in (0, 6):
        st, sizes, sig, _ = F.Chair(4, as_frames(cl[k])).closure(cap=1000)
        py.append(dict(line=cl[k], status=st, P=sizes, sigma=sig))
        assert st == "closed" and sizes == got[k][5] and sig == got[k][6], (st, sizes, sig, got[k])
    res["python_closure"] = py
    print("the Python closure agrees on two classes:", [(p["P"], p["sigma"]) for p in py])
    if brute:
        C.build()
        parts = [cl[j::2] for j in range(2)]
        procs = [subprocess.Popen([C.BIN, "4", "4000", "8"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  env=dict(os.environ, T17_BRUTE="1")) for _ in parts]
        for p, part in zip(procs, parts):
            p.stdin.write("\n".join(part) + "\n")
            p.stdin.close()
        lines = [l for p in procs for l in p.stdout.read().splitlines() if l.startswith("brute:")]
        ok = sum("confirmed" in l for l in lines)
        res["brute"] = dict(classes=len(cl), confirmed=ok, mismatch=sum("MISMATCH" in l for l in lines))
        print("exhaustive Sigma(P*):", res["brute"])
        assert ok == len(cl)
    save(res)


def explore(n=3000, seed=5):
    res = load()
    base = classes()[0].split()
    S4 = list(itertools.permutations(range(4)))
    lines, tag = [], []
    for k, v in enumerate(U):
        if not any(v):
            continue
        for p in S4:
            if F.perm_sign(p) == (1 if sum(v) % 2 == 0 else -1):
                l = list(base)
                l[k] = "".join(map(str, p))
                lines.append(" ".join(l))
                tag.append((name(v), l[k]))
    got = C.closure(lines, maxP=200000, maxit=8)
    assert all(r[0] in ("closed", "offset") for r in got)
    opts = collections.defaultdict(list)
    for t, r in zip(tag, got):
        if r[0] == "closed":
            opts[t[0]].append(t[1])
    res["one_child_varied"] = dict(base=" ".join(base), tried=len(lines), closed=sum(r[0] == "closed" for r in got), options=dict(opts))
    print("one child varied:", res["one_child_varied"]["closed"], "of", len(lines), "close;", {v: len(o) for v, o in sorted(opts.items())})
    size = math.prod(len(o) for o in opts.values())
    rng = random.Random(seed)
    sample = ["0123 " + " ".join(rng.choice(opts[name(v)]) for v in U[1:]) for _ in range(n)]
    got = C.closure(sample, maxP=200000, maxit=8)
    assert all(r[0] in ("closed", "offset") for r in got)
    closed = [r for r in got if r[0] == "closed"]
    res["product_sample"] = dict(product_size=size, sampled=n, seed=seed, closed=len(closed),
                                 P_star_range=[min(r[5][-1] for r in closed), max(r[5][-1] for r in closed)],
                                 examples=[l for l, r in zip(sample, got) if r[0] == "closed"][:5])
    print(f"product of the options: {size} assignments; of {n} drawn at random {len(closed)} close; |P*| from "
          f"{res['product_sample']['P_star_range'][0]} to {res['product_sample']['P_star_range'][1]}")
    save(res)


def tests():
    cl = classes()
    assert len(set(cl)) == 36 and all(well_formed(l) == (True, True) for l in cl)
    got = C.closure(cl, maxP=4000, maxit=8)
    assert all(r[0] == "closed" for r in got), [r[0] for r in got]
    st, sizes, sig, _ = F.Chair(4, as_frames(cl[6])).closure(cap=1000)
    assert st == "closed" and sizes == got[6][5]
    scan = os.path.join(C.WORK, "framesc_T.txt")
    if os.path.exists(scan):                              # the scan's own list, if it is there, is these 36
        found = sorted(l.split("|")[3].strip() for l in open(scan) if l.split()[2] == "closed")
        assert found == sorted(cl), "the classes written here are not the ones the scan found"
    print("t17_closed4 tests passed: 36 classes, homochiral, invariant under (01), closed in C; one of them closed in Python")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests":
        tests()
    elif a and a[0] == "check":
        check(brute="nobrute" not in a)
    elif a and a[0] == "map":
        explore()
    else:
        print(__doc__)
