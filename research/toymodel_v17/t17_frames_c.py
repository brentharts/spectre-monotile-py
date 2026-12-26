"""t17_frames_c.py - family scans of frame assignments with the compiled closure t17_frames.c (README S14).

t17_frames.py evaluates the first step of the closure of one N = 4 assignment in about a second.  The first step does
not decide anything: the certified N = 3 assignment also has new poses at its first step (30 -> 44) and then closes.
What decides is the whole closure: an admissible supertile at an odd offset (failure, rigorous at any step, because
Sigma(P) grows with P), or a fixed point with Sigma(P) = 2 P (the certificate).  t17_frames.c runs the whole closure.

  python3 t17_frames_c.py --tests              C against t17_frames.py: N = 3 (three assignments), N = 4 canonical, V4 samples
  python3 t17_frames_c.py scan NAME [lo hi]    the whole closure of every class of the family NAME (classes lo..hi-1),
                                               appended to work/framesc_NAME.txt;  NAME: V4, T (a transposition), D4, Z4, K2
  python3 t17_frames_c.py sample NAME n seed   the same for n classes drawn at random (work/framesc_NAME_sample.txt)
  python3 t17_frames_c.py random NAME n seed   n members of the family drawn at random, without listing it (for D2, the
                                               double transposition); writes results_frames_random_NAME.json
  python3 t17_frames_c.py table                reads work/framesc_*.txt, prints the table, writes results_frames_c.json

A family is the set of homochiral assignments invariant under a group Gamma of axis permutations,
pi_{g v} = g pi_v g^-1 (t17_frames.invariant_family).  Conjugating by an element of the normaliser of Gamma in S_4 maps
the family to itself and keeps the closure behaviour, so one member of each class is evaluated.
"""
import functools
import itertools
import json
import os
import random
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import t17_frames as F

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(HERE, "work")
BIN = os.path.join(WORK, "t17_frames")
N = 4
U = [u for u in itertools.product((0, 1), repeat=N) if not all(u)]
FAMILIES = {                                           # generators as permutations of the four axes
    "V4": [(1, 0, 3, 2), (2, 3, 0, 1)],                # the normal Klein group
    "T": [(1, 0, 2, 3)],                               # a transposition: the symmetry type of the N = 3 solution
    "D4": [(1, 2, 3, 0), (2, 1, 0, 3)],
    "Z4": [(1, 2, 3, 0)],
    "K2": [(1, 0, 2, 3), (0, 1, 3, 2)],                # the Klein group that is not normal
    "D2": [(1, 0, 3, 2)],                              # a double transposition (47 775 744 assignments: not enumerated here)
}

conj = functools.lru_cache(maxsize=None)(F.conj)


def build():
    os.makedirs(WORK, exist_ok=True)
    src = os.path.join(HERE, "t17_frames.c")
    if not os.path.exists(BIN) or os.path.getmtime(BIN) < os.path.getmtime(src):
        subprocess.check_call(["cc", "-O2", "-o", BIN, src])


def line(fr, n=N):
    us = [u for u in itertools.product((0, 1), repeat=n) if not all(u)]
    return " ".join("".join(map(str, fr[v])) for v in us)


def parse_line(l):
    """One output line of t17_frames -> (status, P0, S0, off0, new0, P sizes, Sigma sizes).
    A failure by a witness is reported with the step in place of the P sizes: [P0] + [0] * (step - 1), Sigma sizes []."""
    head, ps, sg = l.split("|")
    h = head.split()
    if ps.split()[:1] == ["witness"]:
        step = int(ps.split()[4])
        return (h[0], int(h[1]), 0, 0, 0, [int(h[1])] + [0] * (step - 1), [])
    return (h[0], int(h[1]), int(h[2]), int(h[3]), int(h[4]), [int(x) for x in ps.split()], [int(x) for x in sg.split()])


def closure(lines, n=N, maxP=4000, maxit=12, full=False, witness=None):
    """-> [(status, P0, S0, off0, new0, P sizes, Sigma sizes)] for assignment lines.
    witness: a file of offset poses that failed earlier assignments, tried first and appended to (see t17_frames.c)."""
    build()
    args = [BIN, str(n), str(maxP), str(maxit), "full" if full else "-"] + ([witness] if witness else [])
    out = subprocess.run(args, input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout
    return [parse_line(l) for l in out.splitlines()]


def family_lines(name):
    """One representative line for each class of the family under the normaliser of its group, with the class size."""
    gens = FAMILIES[name]
    Gam = F.group(gens, N)
    S4 = list(itertools.permutations(range(N)))
    mul = lambda a, b: tuple(a[b[i]] for i in range(N))
    inv = lambda a: tuple(sorted(range(N), key=lambda i: a[i]))
    norm = [g for g in S4 if {mul(mul(g, h), inv(g)) for h in Gam} == set(Gam)]
    orbits, seen = [], set()
    for v in U:
        if v not in seen:
            orb = sorted({F.act_v(g, v) for g in Gam})
            seen |= set(orb)
            orbits.append(orb)
    opts = []
    for orb in orbits:
        v = orb[0]
        stab = [g for g in Gam if F.act_v(g, v) == v]
        par = 1 if sum(v) % 2 == 0 else -1
        ok = [p for p in S4 if F.perm_sign(p) == par and all(conj(g, p) == p for g in stab)]
        opts.append(ok if any(v) else [tuple(range(N))])
    place = [[(F.act_v(g, orb[0]), g) for g in Gam] for orb in orbits]
    vmap = {g: {v: F.act_v(g, v) for v in U} for g in norm}
    out, total = [], 0
    for choice in itertools.product(*opts):
        fr = {}
        for pl, p in zip(place, choice):
            for v, g in pl:
                fr[v] = conj(g, p)
        key = tuple(fr[v] for v in U)
        images = set()
        for g in norm:
            im = [None] * len(U)
            m = vmap[g]
            for v in U:
                im[U.index(m[v])] = conj(g, fr[v])
            images.add(tuple(im))
        total += 1
        if key == min(images):
            out.append((" ".join("".join(map(str, p)) for p in key), len(images)))
    assert sum(c for _, c in out) == total, "the classes do not add up to the family"
    return out, total, len(Gam), len(norm)


MAXP = 200000      # an assignment whose P passes this is reported as undecided ("cap")


WITNESS = os.path.join(WORK, "witness_N4.txt")


def scan(name, lo=None, hi=None, sample=None, seed=0, chunk=50, witness=True, jobs=2):
    cls, total, _, _ = family_lines(name)
    idx = list(range(len(cls)))
    if sample:
        random.Random(seed).shuffle(idx)
        idx = sorted(idx[:sample])
        path = os.path.join(WORK, f"framesc_{name}_sample.txt")
    else:
        idx = idx[lo or 0:hi or len(cls)]
        path = os.path.join(WORK, f"framesc_{name}.txt")
    os.makedirs(WORK, exist_ok=True)
    t0 = time.time()
    build()
    if witness and not os.path.exists(WITNESS):                    # one full search to seed the witness list
        closure([cls[idx[0]][0]], maxP=MAXP, maxit=6, witness=WITNESS)
    parts = [idx[j::jobs] for j in range(jobs)]
    procs = []
    for j, part in enumerate(parts):
        fin = os.path.join(WORK, f"framesc_in_{name}_{j}.txt")
        open(fin, "w").write("\n".join(cls[i][0] for i in part) + "\n")
        args = [BIN, str(N), str(MAXP), "6", "-"] + ([WITNESS] if witness else [])
        procs.append(subprocess.Popen(args, stdin=open(fin), stdout=open(fin.replace("_in_", "_out_"), "w")))
    for p in procs:
        assert p.wait() == 0
    with open(path, "a") as f:
        for j, part in enumerate(parts):
            fo = os.path.join(WORK, f"framesc_out_{name}_{j}.txt")
            res = [parse_line(l) for l in open(fo)]
            assert len(res) == len(part)
            for i, r in zip(part, res):
                f.write(f"{i} {cls[i][1]} {r[0]} {r[1]} {r[2]} {r[3]} {r[4]} | {' '.join(map(str, r[5]))} | {' '.join(map(str, r[6]))} | {cls[i][0] if len(idx) <= 5000 or r[0] != 'offset' else ''}\n")
            os.remove(fo)
            os.remove(os.path.join(WORK, f"framesc_in_{name}_{j}.txt"))
    print(f"{name}: {len(idx)} of {len(cls)} classes ({total} assignments) in {time.time() - t0:.0f} s -> {path}")


def random_members(name, n, seed=0):
    """n members of the family NAME drawn uniformly at random (pi_0000 = id), without listing the family."""
    gens = FAMILIES[name]
    Gam = F.group(gens, N)
    S4 = list(itertools.permutations(range(N)))
    orbits, seen = [], set()
    for v in U:
        if v not in seen:
            orb = sorted({F.act_v(g, v) for g in Gam})
            seen |= set(orb)
            orbits.append(orb)
    opts, place = [], []
    for orb in orbits:
        v = orb[0]
        stab = [g for g in Gam if F.act_v(g, v) == v]
        par = 1 if sum(v) % 2 == 0 else -1
        ok = [p for p in S4 if F.perm_sign(p) == par and all(conj(g, p) == p for g in stab)]
        opts.append(ok if any(v) else [tuple(range(N))])
        place.append([(F.act_v(g, v), g) for g in Gam])
    size = 1
    for o in opts:
        size *= len(o)
    rng = random.Random(seed)
    out = []
    for _ in range(n):
        fr = {}
        for pl, o in zip(place, opts):
            p = rng.choice(o)
            for v, g in pl:
                fr[v] = conj(g, p)
        out.append(" ".join("".join(map(str, fr[v])) for v in U))
    return out, size


def random_scan(name, n, seed=0):
    lines, size = random_members(name, n, seed)
    build()
    if not os.path.exists(WITNESS):
        closure(lines[:1], maxP=MAXP, maxit=6, witness=WITNESS)
    t0 = time.time()
    res = closure(lines, maxP=MAXP, maxit=6, witness=WITNESS)
    stat = {}
    for r in res:
        stat[r[0]] = stat.get(r[0], 0) + 1
    closed = sorted({l for l, r in zip(lines, res) if r[0] == "closed"})
    out = dict(family=name, family_size=size, drawn=n, seed=seed, status=stat, distinct_closed=len(closed), closed=closed[:200])
    json.dump(out, open(os.path.join(HERE, f"results_frames_random_{name}.json"), "w"), indent=1)
    print(f"{name}: {size} assignments in the family; {n} drawn at random in {time.time() - t0:.0f} s: {stat}; distinct closed {len(closed)}")
    return out


def table():
    out = {}
    for fn in sorted(os.listdir(WORK)) if os.path.isdir(WORK) else []:
        if not (fn.startswith("framesc_") and fn.endswith(".txt")) or fn.startswith(("framesc_in_", "framesc_out_")):
            continue
        name = fn[len("framesc_"):-4]
        rows = {}
        for l in open(os.path.join(WORK, fn)):
            parts = l.split("|")
            h = parts[0].split()
            rows[int(h[0])] = dict(size=int(h[1]), status=h[2], P0=int(h[3]), S0=int(h[4]), off0=int(h[5]), new0=int(h[6]),
                                   P=[int(x) for x in parts[1].split()], line=parts[3].strip())
        stat, steps, p0 = {}, {}, {}
        for r in rows.values():
            s = stat.setdefault(r["status"], [0, 0])
            s[0] += 1
            s[1] += r["size"]
            if r["status"] == "offset":
                steps[len(r["P"])] = steps.get(len(r["P"]), 0) + r["size"]
            p0[r["P0"]] = p0.get(r["P0"], 0) + r["size"]
        und = [r for r in rows.values() if r["status"] not in ("offset",)]
        out[name] = dict(classes=len(rows), assignments=sum(r["size"] for r in rows.values()),
                         status={k: dict(classes=v[0], assignments=v[1]) for k, v in sorted(stat.items())},
                         offset_found_at_step={str(k): v for k, v in sorted(steps.items())},
                         P0_sizes={str(k): v for k, v in sorted(p0.items())},
                         not_failed=[dict(status=r["status"], P=r["P"], line=r["line"], class_size=r["size"]) for r in und][:50])
        print(f"{name}: {out[name]['classes']} classes, {out[name]['assignments']} assignments; status (classes, assignments): "
              + ", ".join(f"{k} {v['classes']}, {v['assignments']}" for k, v in out[name]["status"].items())
              + f"; the offset pose appears at step: {out[name]['offset_found_at_step']}; |P0|: {out[name]['P0_sizes']}")
    json.dump(out, open(os.path.join(HERE, "results_frames_c.json"), "w"), indent=1)
    return out


def tests():
    build()
    # N = 3: the certified assignment and its two conjugates close, 30 -> 44, Sigma = 44 twice
    frs = [F.CERTIFIED3] + [fr for fr, _ in F.trit_action().values()]
    for r in closure([line(fr, 3) for fr in frs], n=3, full=True):
        assert r[0] == "closed" and r[5] == [30, 44] and r[6] == [44, 44], r
    # N = 3: every homochiral assignment; exactly three close (the paper's Theorem B, here with the whole closure)
    us3 = [u for u in itertools.product((0, 1), repeat=3) if not all(u)]
    P3 = list(itertools.permutations(range(3)))
    opts = [[(0, 1, 2)]] + [[p for p in P3 if F.perm_sign(p) == (1 if sum(v) % 2 == 0 else -1)] for v in us3[1:]]
    all3 = [" ".join("".join(map(str, p)) for p in ch) for ch in itertools.product(*opts)]
    assert len(all3) == 729
    res3 = closure(all3, n=3, maxP=2000)
    st = {}
    for r in res3:
        st[r[0]] = st.get(r[0], 0) + 1
    closed = sorted(l for l, r in zip(all3, res3) if r[0] == "closed")
    assert closed == sorted(line(fr, 3) for fr in frs), (st, closed)
    print("N = 3, the 729 homochiral assignments with pi_0 = id:", st)
    wf = os.path.join(WORK, "witness_test_N3.txt")                 # the same with the witness shortcut: the same three close
    if os.path.exists(wf):
        os.remove(wf)
    resw = closure(all3, n=3, maxP=2000, witness=wf)
    assert [r[0] for r in resw] == [r[0] for r in res3] and sum(1 for l in open(wf)) >= 1
    assert all(len(a[5]) == len(b[5]) for a, b in zip(resw, res3) if a[0] == "offset"), "a witness fails an assignment at another step than the full search"
    print("N = 3 with witnesses:", sum(1 for l in open(wf)), "witness poses fail the 726")
    # N = 4 canonical: as t17_frames.py (46, 158, 3354; Sigma 158, 3354, 43326; offset)
    r = closure([line(F.canonical(4))], maxP=5000, maxit=3, full=True)[0]
    assert r[0] == "offset" and r[5] == [46, 158, 3354] and r[6] == [158, 3354, 43326], r
    # the first step against t17_frames.proxy on V4 classes, including the smallest
    cls, total, ng, nn = family_lines("V4")
    assert total == 9216 and ng == 4 and nn == 24
    first = closure([l for l, _ in cls[:400]], maxit=1, full=True)
    pick = [0, 1, 2, 3] + [i for i, r in enumerate(first) if r[2] == 158][:1]
    for i in pick:
        fr = dict(zip(U, [tuple(int(ch) for ch in w) for w in cls[i][0].split()]))
        s, off, new, p0 = F.proxy(4, fr)
        c = closure([cls[i][0]], full=True, maxit=1)[0]
        assert (c[2], c[3], c[4], c[1]) == (s, off, new, p0), (i, c, (s, off, new, p0))
    print("t17_frames_c tests passed")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests":
        tests()
    elif a and a[0] == "scan":
        scan(a[1], int(a[2]) if len(a) > 2 else None, int(a[3]) if len(a) > 3 else None)
        table()
    elif a and a[0] == "random":
        random_scan(a[1], int(a[2]), int(a[3]) if len(a) > 3 else 0)
    elif a and a[0] == "sample":
        scan(a[1], sample=int(a[2]), seed=int(a[3]) if len(a) > 3 else 0)
        table()
    else:
        table()
