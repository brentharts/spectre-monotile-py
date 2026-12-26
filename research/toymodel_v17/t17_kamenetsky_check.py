"""t17_kamenetsky_check.py - the N = 4 candidates against D. Kamenetsky's own code (README S17).

Needs a clone of https://github.com/dimkadimon/Monotile-RN (MIT licence; commit b174f72 was used).  Nothing is
downloaded here: give the path of the clone.  Only chairN.py, cert3.py and cert6.py of the clone are imported.

  python3 t17_kamenetsky_check.py CLONE c1c2 [first last]   cert6.closure and cert6.tightness_H on the 36 classes of S16
                                                            (C1 and C2 by the author's functions; 75 s a class)
  python3 t17_kamenetsky_check.py CLONE c3 [n]              C3 on the same enclosures by both programs: n (default 40)
                                                            enclosures of the first class, the first 10 and n - 10 drawn
                                                            from those that violate (U) or (Pr) as they stand and so have
                                                            to be dead; evaluated by cert6.HCert with use_prop=False in
                                                            cert6.claim1's order and by t17_c3 with "strict" (node limit
                                                            50 000 in both)
  python3 t17_kamenetsky_check.py CLONE dead [k]            every enclosure of class k (default 0) that violates (U) or (Pr) as it
                                                            stands, by cert6.HCert.live: all have to be dead (about 20 minutes)
  python3 t17_kamenetsky_check.py CLONE pass [n [k]]        n (default 200; a large n means all) enclosures of class k (default 0) that pass without a
                                                            liveness test: (U) and (Pr) again with cert6.HCert's own functions
  python3 t17_kamenetsky_check.py CLONE list [k]            cert6.HCert.enclosures_given run to the end for class k, against t17_c3's
                                                            list of enclosures (about 10 minutes)
  python3 t17_kamenetsky_check.py CLONE n3                  cert6.claim1 itself for the certified N = 3 assignment, against
                                                            t17_c3 on all 33 enclosures

The loop of the c3 check restates cert6.claim1 for one enclosure; the enclosures of the central child come from
cert6.HCert.enclosures_given.  A live enclosure takes the Python 2 to 20 s in four dimensions, and a hard one much
longer, which is why the whole of C3 (7.9 million enclosures for the 36 classes) is done in C.
"""
import itertools
import os
import random
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def frames_of(line, n):
    us = [u for u in itertools.product((0, 1), repeat=n) if not all(u)]
    fr = {'0': tuple(range(n))}
    fr.update({v: tuple(int(c) for c in w) for v, w in zip(us, line.split())})
    return fr


def load_clone(path):
    sys.path.insert(0, path)
    import cert3
    import cert6
    cert6.log = cert3.log = lambda *a: None
    return cert6, cert3


def c1c2(clone, lo=0, hi=36):
    import t17_closed4 as K
    cert6, cert3 = load_clone(clone)
    from chairN import Chair, vscale
    ok = 0
    for k, line in list(enumerate(K.classes()))[lo:hi]:
        t0 = time.time()
        ch = Chair(4, frames_of(line, 4)); H = cert6.subgroup(4, 'trivial')
        Pstar, hist, status, cand = cert6.closure(ch, H)
        if Pstar is None:
            print(k, status, hist, flush=True); continue
        exact = cand == set((g, vscale(2, t)) for g, t in Pstar)
        F = cert3.facet_rules(ch, Pstar); ntouch, PF = cert6.tightness_H(ch, Pstar, F)
        good = status == 'closed' and exact and PF == Pstar
        ok += good
        print(k, status, hist[1:], "Sigma = 2P*:", exact, "|P*|", len(Pstar), "|F*|", len(F), "touching", ntouch, "|P_F*|", len(PF),
              "tight:", PF == Pstar, f"({time.time() - t0:.0f} s)", flush=True)
    print(f"C1 and C2 by cert6.py: {ok} of {hi - lo} classes")


def pose(w):
    p, s, t = w.split("/")
    return ((tuple(int(c) for c in p), tuple(1 if c == '+' else -1 for c in s)), tuple(int(x) for x in t.split(",")))


def c3(clone, n=40, seed=11, node_limit=50000):
    import t17_cert4 as T
    import t17_closed4 as K
    T.build()
    cert6, cert3 = load_clone(clone)
    from chairN import Chair
    line = K.classes()[0]
    ch = Chair(4, frames_of(line, 4)); H = cert6.subgroup(4, 'trivial')
    Pstar, hist, status, cand = cert6.closure(ch, H); assert status == 'closed'
    C = cert6.HCert(ch, H, Pstar, node_limit=node_limit, use_prop=False); origin = C.origin      # 'noprop', as for the paper's Theorem A
    run = lambda *a: subprocess.run([T.BIN, "4"] + [str(x) for x in a], input=line + "\n", capture_output=True, text=True).stdout
    total = int(run(0, 0).split("enclosures of the origin tile")[1].split(",")[0])
    lazy = {int(l.split()[0]): l.split()[1] for l in run(0, total).splitlines() if not l.startswith("#")}
    viol = [i for i, v in lazy.items() if v == "dead"]       # the enclosures that violate (U) or (Pr) as they stand: the ones that must be dead
    idx = list(range(min(10, n))) + sorted(random.Random(seed).sample(viol, min(max(n - 10, 0), len(viol))))
    agree = 0
    for i in idx:
        E = [pose(w) for w in [l for l in run(i, i + 1, node_limit, "dump").splitlines() if l.startswith("E ")][0].split(":")[1].split()]
        c_line = [l for l in run(i, i + 1, node_limit, "strict").splitlines() if not l.startswith("#")][0].split(None, 1)[1].strip()
        t0 = time.time(); lim0 = C.stats['limit']; patch = [origin] + E
        if not C.live(patch):
            res = "dead"
        else:
            cs = C.compat(origin, patch)
            if len(cs) != 1:
                res = f"U_fail {len(cs)}"
            else:
                c, S, K_all = cs[0]; missing = [k for k in K_all if k not in patch]
                if not missing:
                    res = "typeA"
                elif K_all[0] not in patch:
                    res = "Pr_fail_noU"
                else:
                    jl = jd = 0; res = None
                    for EU in C.enclosures_given(K_all[0], patch):
                        joint = list(dict.fromkeys(patch + list(EU)))
                        if all(k in joint for k in missing):
                            jl += 1; continue
                        if C.live(joint):
                            res = "Pr_fail"; break
                        jd += 1
                    res = res or f"typeB {jl} {jd}"
        if C.stats['limit'] > lim0:
            res += " limit"
        agree += res == c_line
        print(i, "cert6.py:", res, "| t17_c3:", c_line, "" if res == c_line else "  <-- DIFFER", f"({time.time() - t0:.1f} s)", flush=True)
    print(f"C3 on {len(idx)} enclosures: the two programs agree on {agree}")


def dead(clone, k=0, node_limit=50000):
    """Every enclosure of class k that violates (U) or (Pr) as it stands, by cert6.HCert.live with use_prop=False."""
    import t17_cert4 as T
    import t17_closed4 as K
    T.build()
    cert6, cert3 = load_clone(clone)
    from chairN import Chair
    line = K.classes()[k]
    ch = Chair(4, frames_of(line, 4)); H = cert6.subgroup(4, 'trivial')
    Pstar, hist, status, cand = cert6.closure(ch, H); assert status == 'closed'
    C = cert6.HCert(ch, H, Pstar, node_limit=node_limit, use_prop=False); origin = C.origin
    run = lambda *a: subprocess.run([T.BIN, "4"] + [str(x) for x in a], input=line + "\n", capture_output=True, text=True).stdout
    viol = {int(l.split()[0]) for l in run(0, 10 ** 9).splitlines() if not l.startswith("#") and l.split()[1] == "dead"}
    n = live = cut = 0; t0 = time.time()
    for l in run(0, 10 ** 9, 2000000, "dump").splitlines():
        if not l.startswith("E "):
            continue
        i = int(l.split(":")[0][2:])
        if i not in viol:
            continue
        lim0 = C.stats['limit']
        r = C.live([origin] + [pose(w) for w in l.split(":")[1].split()])
        n += 1; live += bool(r) and C.stats['limit'] == lim0; cut += C.stats['limit'] > lim0
        if n % 500 == 0:
            print(f"  {n} of {len(viol)}: live {live}, cut off {cut} ({time.time() - t0:.0f} s)", flush=True)
    print(f"class {k}: {n} enclosures violate (U) or (Pr) as they stand; by cert6.HCert.live (noprop): dead {n - live - cut}, live {live}, cut off {cut}")


def passing(clone, n=200, k=0, seed=5):
    """n enclosures of class k that t17_c3 passes without a liveness test: (U) by cert6.HCert.compat, and (Pr) with the
    enclosures of the central child from cert6.HCert.enclosures_given."""
    import t17_cert4 as T
    import t17_closed4 as K
    T.build()
    cert6, cert3 = load_clone(clone)
    from chairN import Chair
    line = K.classes()[k]
    ch = Chair(4, frames_of(line, 4)); H = cert6.subgroup(4, 'trivial')
    Pstar, hist, status, cand = cert6.closure(ch, H); assert status == 'closed'
    C = cert6.HCert(ch, H, Pstar, use_prop=False); origin = C.origin
    run = lambda *a: subprocess.run([T.BIN, "4"] + [str(x) for x in a], input=line + "\n", capture_output=True, text=True).stdout
    verdict = {int(l.split()[0]): l.split(None, 1)[1].strip() for l in run(0, 10 ** 9).splitlines() if not l.startswith("#")}
    ok = [i for i, v in verdict.items() if v != "dead"]
    n = min(n, len(ok))
    pick = set(random.Random(seed).sample(ok, n))
    agree = done = 0; t0 = time.time()
    for l in run(0, 10 ** 9, 2000000, "dump").splitlines():
        if not l.startswith("E ") or int(l.split(":")[0][2:]) not in pick:
            continue
        i = int(l.split(":")[0][2:]); patch = [origin] + [pose(w) for w in l.split(":")[1].split()]
        cs = C.compat(origin, patch)
        if len(cs) != 1:
            res = f"U_fail {len(cs)}"
        else:
            c, S, K_all = cs[0]; missing = [x for x in K_all if x not in patch]
            if not missing:
                res = "typeA"
            elif K_all[0] not in patch:
                res = "Pr_fail_noU"
            else:
                EUs = C.enclosures_given(K_all[0], patch)
                full = sum(all(x in list(patch) + list(EU) for x in missing) for EU in EUs)
                res = f"typeB {full} 0" if full == len(EUs) else "incomplete joint"
        done += 1; agree += res == verdict[i]
        if res != verdict[i]:
            print(i, "cert6.py functions:", res, "| t17_c3:", verdict[i], " <-- DIFFER", flush=True)
        if done % 50 == 0:
            print(f"  {done} of {n}: agree {agree} ({time.time() - t0:.0f} s)", flush=True)
    print(f"class {k}: {done} enclosures that pass without a liveness test: cert6.py's functions give the same line for {agree}")


def enclosure_list(clone, k=0):
    """cert6.HCert.enclosures_given(origin, []) run to the end (about 78 million nodes for the first class), against t17_c3's list."""
    import t17_cert4 as T
    import t17_closed4 as K
    T.build()
    cert6, cert3 = load_clone(clone)
    from chairN import Chair
    line = K.classes()[k]
    ch = Chair(4, frames_of(line, 4)); H = cert6.subgroup(4, 'trivial')
    Pstar, hist, status, cand = cert6.closure(ch, H); assert status == 'closed'
    C = cert6.HCert(ch, H, Pstar, use_prop=False)
    t0 = time.time()
    theirs = {frozenset(E) for E in C.enclosures_given(C.origin, [])}
    out = subprocess.run([T.BIN, "4", "0", str(10 ** 9), "2000000", "dump"], input=line + "\n", capture_output=True, text=True).stdout
    mine = {frozenset(pose(w) for w in l.split(":")[1].split()) for l in out.splitlines() if l.startswith("E ")}
    print(f"class {k}: cert6.HCert.enclosures_given finds {len(theirs)} enclosures ({time.time() - t0:.0f} s); t17_c3 lists {len(mine)}; the same set: {theirs == mine}")


def n3(clone):
    import t17_cert4 as T
    T.build()
    cert6, cert3 = load_clone(clone)
    from chairN import Chair
    line = "012 021 210 120 102 012 201"
    ch = Chair(3, frames_of(line, 3)); H = cert6.subgroup(3, 'trivial')
    Pstar, hist, status, cand = cert6.closure(ch, H)
    st, fails = cert6.claim1(cert6.HCert(ch, H, Pstar, use_prop=False))
    out = subprocess.run([T.BIN, "3", "0", "100", "2000000", "strict"], input=line + "\n", capture_output=True, text=True).stdout
    s = out.splitlines()[-1].split()
    mine = {k: int(s[s.index(k) + 1]) for k in ("enclosures", "dead", "typeA", "typeB", "U_fail", "Pr_fail", "joint_live", "joint_dead")}
    theirs = dict(enclosures=st['enclosures'], dead=st['dead'], typeA=st['typeA'], typeB=st['typeB'], U_fail=st['U_fail'], Pr_fail=st['Pr_fail'],
                  joint_live=st['Pr_joint_live'], joint_dead=st['Pr_joint_dead'])
    print("cert6.claim1:", theirs); print("t17_c3      :", mine)
    assert mine == theirs
    print("N = 3: identical")


if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) < 2:
        print(__doc__)
    elif a[1] == "c1c2":
        c1c2(a[0], *(map(int, a[2:4]) if len(a) > 3 else ()))
    elif a[1] == "c3":
        c3(a[0], int(a[2]) if len(a) > 2 else 40)
    elif a[1] == "n3":
        n3(a[0])
    elif a[1] == "dead":
        dead(a[0], int(a[2]) if len(a) > 2 else 0)
    elif a[1] == "list":
        enclosure_list(a[0], int(a[2]) if len(a) > 2 else 0)
    elif a[1] == "pass":
        passing(a[0], int(a[2]) if len(a) > 2 else 200, int(a[3]) if len(a) > 3 else 0)
