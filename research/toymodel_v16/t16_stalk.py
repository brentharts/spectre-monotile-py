#!/usr/bin/env python3
"""S41: what the stalk is made of, and whether lumps move (after SAMPLING_IDEAS.md, Section 1).

    python3 t16_stalk.py analyse FILE [--blocks 6] [--json OUT]
    python3 t16_stalk.py --tests

FILE is the output of ./causal run with CAUSAL_STEPS=1: per measurement a line "P n_0 .. n_{T-1}" (slice volumes), a line
"N k_0 .. k_{T-1}" (moves in the step from slice t to t+1) and a line "O t:m.m.m ..." (the types of the moves in each step of three
moves or fewer; "t:-" is an empty step).

A lump is a maximal run of consecutive slices above the minimal volume 8 (on the time circle).  Lumps of consecutive measurements
are matched when their slice ranges overlap."""
import sys, json, math, statistics as st
from collections import Counter

MIN = 8

def read(path):
    P, N, O = [], [], []
    for l in open(path):
        if l.startswith("P "): P.append(list(map(int, l.split()[1:])))
        elif l.startswith("N "): N.append(list(map(int, l.split()[1:])))
        elif l.startswith("O"):
            d = {}
            for w in l.split()[1:]:
                t, m = w.split(":"); d[int(t)] = () if m == "-" else tuple(sorted(map(int, m.split("."))))
            O.append(d)
    assert len(P) == len(N) == len(O) and P, "need P, N and O lines (CAUSAL_STEPS=1)"
    return P, N, O

def lumps(p):
    """[(first slice, length, volume above the stalk)], first slice in 0..T-1, runs taken around the circle."""
    T = len(p); up = [n > MIN for n in p]
    if all(up): return [(0, T, sum(p) - MIN * T)]
    out = []
    for t in range(T):
        if up[t] and not up[t - 1]:
            L = 0
            while up[(t + L) % T]: L += 1
            out.append((t, L, sum(p[(t + i) % T] - MIN for i in range(L))))
    return out

def occupied(p):
    b = [n - MIN for n in p]; s2 = sum(x * x for x in b)
    return sum(b) ** 2 / s2 if s2 else 0.0

def centre(p, lump):
    """Centre of volume of a lump, as an offset from its first slice."""
    t0, L, v = lump; T = len(p)
    return t0 + sum(i * (p[(t0 + i) % T] - MIN) for i in range(L)) / v

def analyse(path, blocks=6):
    P, N, O = read(path); T = len(P[0]); M = len(P)
    stalk = Counter(); short = Counter(); edge = Counter()
    for p, n, o in zip(P, N, O):
        for t in range(T):
            a, b = p[t] == MIN, p[(t + 1) % T] == MIN
            if t in o: short[o[t]] += 1
            if a and b: stalk[o[t] if t in o else "more than three moves"] += 1
            elif (a or b) and t in o: edge[o[t]] += 1
    fmt = lambda c: {(".".join(map(str, k)) if isinstance(k, tuple) else k) or "empty": v for k, v in c.most_common()}
    # the main lump: its range in every measurement, and how far its centre of volume travels
    main = [max(lumps(p), key=lambda l: l[2]) if max(p) > MIN else None for p in P]
    ranges = Counter((m[0], (m[0] + m[1] - 1) % T) for m in main if m)
    cen = []
    for p, m in zip(P, main):
        if not m: continue
        c = centre(p, m)
        if cen: c += T * round((cen[-1] - c) / T)      # unwrap on the circle
        cen.append(c)
    # births, deaths, merges and slides of lumps between consecutive measurements
    ev = Counter(); nl = []; sat = []
    for i in range(M):
        cur = lumps(P[i]); nl.append(len(cur)); sat.append(sum(l[2] for l in cur) - (main[i][2] if main[i] else 0))
        if i == 0: continue
        prev = lumps(P[i - 1])
        cover = lambda l: {(l[0] + k) % T for k in range(l[1])}
        pc, cc = [cover(l) for l in prev], [cover(l) for l in cur]
        for a in cc:
            hit = [b for b in pc if a & b]
            if not hit: ev["born"] += 1
            elif len(hit) > 1: ev["merged"] += 1
            elif a == hit[0]: ev["same slices"] += 1
            elif a < hit[0] or a > hit[0]: ev["grew or shrank at an end"] += 1
            else: ev["shifted (lost a slice at one end, gained one at the other)"] += 1
        for b in pc:
            hit = [a for a in cc if a & b]
            if not hit: ev["died"] += 1
            elif len(hit) > 1: ev["split"] += 1
    nb = M // blocks
    blk = [dict(measurements=[i * nb, (i + 1) * nb], occupied=round(st.mean(occupied(p) for p in P[i * nb:(i + 1) * nb]), 2),
                lumps=round(st.mean(nl[i * nb:(i + 1) * nb]), 2), satellite_volume=round(st.mean(sat[i * nb:(i + 1) * nb]), 1),
                stalk_slices=round(st.mean(sum(n == MIN for n in p) for p in P[i * nb:(i + 1) * nb]), 1),
                main_lump_slices=round(st.mean(m[1] for m in main[i * nb:(i + 1) * nb] if m), 2),
                peak=round(st.mean(max(p) for p in P[i * nb:(i + 1) * nb]), 0),
                main_volume=round(st.mean(m[2] for m in main[i * nb:(i + 1) * nb] if m), 0),
                main_occupied=round(st.mean(occupied([p[(m[0] + k) % T] for k in range(m[1])]) for p, m in zip(P[i * nb:(i + 1) * nb], main[i * nb:(i + 1) * nb]) if m), 2),
                empty_steps=round(st.mean(sum(1 for v in o.values() if v == ()) for o in O[i * nb:(i + 1) * nb]), 2)) for i in range(blocks)]
    return dict(file=path, T=T, measurements=M, stalk_steps=fmt(stalk), stalk_steps_total=sum(stalk.values()),
                steps_at_a_lump_edge=fmt(edge), short_steps=fmt(short),
                main_lump_ranges={f"{a}-{b}": v for (a, b), v in ranges.most_common(8)}, distinct_main_ranges=len(ranges),
                main_centre_travel=dict(first=round(cen[0], 2), last=round(cen[-1], 2), min=round(min(cen), 2), max=round(max(cen), 2),
                                        rms_step=round(math.sqrt(st.mean((a - b) ** 2 for a, b in zip(cen, cen[1:]))), 3)),
                lump_events=dict(ev), blocks=blk)

def tests():
    p = [8] * 10; p[2:5] = [20, 50, 14]; p[9] = 14; p[0] = 26
    L = lumps(p); assert sorted(L) == [(2, 3, 60), (9, 2, 24)], L
    assert abs(centre(p, (2, 3, 60)) - (2 + (42 + 12) / 60)) < 1e-12
    assert lumps([9] * 5) == [(0, 5, 5)] and lumps([8] * 5) == []
    assert abs(occupied([8, 18, 18, 8]) - 2) < 1e-12
    import tempfile, os
    f = tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False)
    f.write("P 8 8 8 20 8\nN 2 2 3 5 0\nO 0:1.7 1:7.1 2:1.1.1 4:-\n" "P 8 8 8 8 26\nN 2 2 2 4 4\nO 0:1.7 1:1.7 2:1.7\n"); f.close()
    r = analyse(f.name, blocks=1); os.unlink(f.name)
    assert r["stalk_steps"] == {"1.7": 5, "empty": 1}, r["stalk_steps"]      # steps 0, 1 and 4 (empty) of the first; 0, 1, 2 of the second
    assert r["steps_at_a_lump_edge"] == {"1.1.1": 1} and r["lump_events"] == {"born": 1, "died": 1}, r
    print("t16_stalk tests passed")

if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "--tests": tests()
    elif a and a[0] == "analyse":
        blocks = int(a[a.index("--blocks") + 1]) if "--blocks" in a else 6
        out = [analyse(f, blocks) for f in a[1:] if not f.startswith("--") and (a[a.index(f) - 1] not in ("--blocks", "--json"))]
        if "--json" in a: json.dump(out, open(a[a.index("--json") + 1], "w"), indent=1)
        for r in out:
            print(json.dumps({k: v for k, v in r.items() if k != "blocks"}, indent=1))
            for b in r["blocks"]: print("  ", b)
    else: print(__doc__)
