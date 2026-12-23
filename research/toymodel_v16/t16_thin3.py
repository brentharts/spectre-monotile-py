"""S26: thin layers in 3+1 (PLAN_3PLUS1 Phase 2b).

Thin mode of causal.c (env CAUSAL_THIN=1): every step holds pairwise independent moves (no move
consumes a cube another creates, no two consume a common cube), so every 4-cube of a step acts on the
slice below it and spans one time unit.  This script runs the scan and summarises it.

Run:
  python3 t16_thin3.py run DIR [--points "0:0,0.5:0,..."] [--T 10] [--N4 2000]   (k2t:delta pairs; k2s = 1)
  python3 t16_thin3.py analyse DIR [DIR ...] [--out results_thin3.json]

The analysis adds, to the indicators of t16_phase1.py, the slice fraction N_slices / N4 at each
measurement (from the "X" lines) with its normalised fourth cumulant g4 = k4 / k2^2 (S23: g4 near -1
or below marks two coexisting phases).
"""
import argparse, json, os, statistics as st, subprocess, sys

import cmath, math

import t16_phase1 as p1


def profile(path, last=1.0):
    """Slice-volume profile of one run, centred on the circular centre of mass of each configuration
    (not on its largest slice, which would bias the peak upward).
    width: r.m.s. circular distance from the centre (a flat profile gives T / sqrt(12));
    f1: |first Fourier mode| / total, 0 for a flat profile;
    corr: the volume-volume correlator C(D) = T <sum_t N_t N_{t+D}> / <(sum_t N_t)^2>, 1 for a flat profile."""
    P = path if isinstance(path, list) else [list(map(int, l.split()[1:])) for l in open(path).read().splitlines() if l.startswith("P ")]
    P = P[len(P) - int(len(P) * last):]            # last: use only the final fraction of the measurements
    T = len(P[0]); cen = [0.0] * T; W = []; F1 = []; C = [0.0] * T; tot2 = 0.0
    for p in P:
        tot = sum(p); z = sum(n * cmath.exp(2j * math.pi * t / T) for t, n in enumerate(p))
        c = (cmath.phase(z) % (2 * math.pi)) * T / (2 * math.pi); F1.append(abs(z) / tot)
        d = [((t - c + T / 2) % T) - T / 2 for t in range(T)]
        W.append(math.sqrt(sum(n * x * x for n, x in zip(p, d)) / tot))
        sh = int(round(c))
        for t in range(T): cen[t] += p[(t + sh - T // 2) % T] / len(P)
        for D in range(T): C[D] += sum(p[t] * p[(t + D) % T] for t in range(T))
        tot2 += tot * tot
    def ov(p, q):
        mp = st.mean(p); mq = st.mean(q); num = sum((x - mp) * (y - mq) for x, y in zip(p, q))
        den = math.sqrt(sum((x - mp) ** 2 for x in p) * sum((y - mq) ** 2 for y in q)); return num / den if den else 0.0
    # memory of the profile: correlation of the slice volumes (same slice labels, no re-centring) between measurements a lag apart
    memory = {str(lag): round(st.mean(ov(P[i], P[i + lag]) for i in range(len(P) - lag)), 3) for lag in (1, 10, 50, 100, len(P) - 1) if lag < len(P)}
    # the blob without its stalk: b_t = N_t - 8 (8 cubes is the smallest slice)
    BW = []; RUN = []; FRAC = []; STALK = []
    for p in P:
        b = [n - 8 for n in p]; tot = sum(b); STALK.append(sum(1 for x in b if x == 0))
        if tot == 0: continue
        z = sum(n * cmath.exp(2j * math.pi * t / T) for t, n in enumerate(b)); c = (cmath.phase(z) % (2 * math.pi)) * T / (2 * math.pi)
        BW.append(math.sqrt(sum(n * ((((t - c + T / 2) % T) - T / 2) ** 2) for t, n in enumerate(b)) / tot))
        best = (0, 0)                                  # longest circular run of slices above the minimum, and its volume
        if all(x > 0 for x in b): best = (T, tot)
        else:
            z0 = next(i for i, x in enumerate(b) if x == 0); run = vol = 0
            for k in range(1, T + 1):
                x = b[(z0 + k) % T]
                if x > 0: run += 1; vol += x
                else: best = max(best, (run, vol)); run = vol = 0
        RUN.append(best[0]); FRAC.append(best[1] / tot)
    blob = dict(blob_width=st.mean(BW), blob_width_halves=[st.mean(BW[:len(BW) // 2]), st.mean(BW[len(BW) // 2:])], main_run=st.mean(RUN), main_fraction=st.mean(FRAC), stalk_slices=st.mean(STALK))
    h = len(P) // 2
    return dict(T=T, memory=memory, **blob, N3=st.mean(sum(p) for p in P), width=st.mean(W), width_halves=[st.mean(W[:h]), st.mean(W[h:])], flat_width=T / math.sqrt(12),
                f1=st.mean(F1), f1_halves=[st.mean(F1[:h]), st.mean(F1[h:])], centred=[round(x, 1) for x in cen], corr=[round(T * c / tot2, 4) for c in C],
                min_slice=st.mean(min(p) for p in P), max_slice=st.mean(max(p) for p in P), measurements=len(P),
                neighbour_correlation=st.mean(ov(p, p[1:] + p[:1]) for p in P))


def fraction_cumulants(path):
    X = [l.split() for l in open(path).read().splitlines() if l.startswith("X ")]
    fr = [float(x[2]) / float(x[4]) for x in X]
    m = st.mean(fr); k2 = st.pvariance(fr)
    k4 = st.mean([(f - m) ** 4 for f in fr]) - 3 * k2 * k2
    return dict(slice_fraction=m, slice_fraction_sd=k2 ** 0.5, g4=k4 / k2 ** 2 if k2 else None, n=len(fr))


def run_tests(binary="./causal"):
    """checked thin runs with and without the re-layering update (po = 7, 5), and agreement of the two mixes at a fixed k4"""
    env = dict(os.environ, CAUSAL_THIN="1")
    for po in (5, 7):
        for d in ("0", "-3"):
            r = subprocess.run([binary, "10", "2000", "1.0", "0.5", "-", "0.002", "300", "20", "5", "0", "0", "3", "1", str(po)], env=dict(env, CAUSAL_DELTA=d), capture_output=True, text=True)
            assert r.returncode == 0 and "causal:" not in r.stderr, r.stderr[-300:]
            acc = {l.split()[1]: (int(l.split()[2]), int(l.split()[3])) for l in r.stdout.splitlines() if l.startswith("A ")}
            print("checked thin run, po %d, delta %s: consistent at every measurement; accepted %s" % (po, d, {k: v[1] for k, v in acc.items() if v[0]}))
    obs = {}
    for po in (5, 7):
        rows = []
        for seed in range(1, 9):
            r = subprocess.run([binary, "6", "600", "1.0", "0.5", "5.7774", "0.002", "2000", "4000", "20", "0", "0", str(seed), "0", str(po)], env=dict(env, CAUSAL_DELTA="0"), capture_output=True, text=True, check=True)
            M = [l.split() for l in r.stdout.splitlines() if l.startswith("M ")]; P = [list(map(int, l.split()[1:])) for l in r.stdout.splitlines() if l.startswith("P ")]
            rows.append((st.mean(float(m[1]) for m in M), st.mean(float(m[2]) for m in M), st.mean(max(p) / sum(p) for p in P)))
        obs[po] = [(st.mean(c), st.stdev(c) / len(c) ** 0.5) for c in zip(*rows)]
    z = [abs(a[0] - b[0]) / math.hypot(a[1], b[1]) for a, b in zip(obs[5], obs[7])]
    print("mixes 5 and 7 at T 6, N 600, k4 5.7774 (8 seeds each): N4 %.1f+-%.1f vs %.1f+-%.1f, moves %.1f+-%.1f vs %.1f+-%.1f, largest share %.3f+-%.3f vs %.3f+-%.3f; max |z| %.1f" % (
        *obs[5][0], *obs[7][0], *obs[5][1], *obs[7][1], *obs[5][2], *obs[7][2], max(z)))
    assert max(z) < 3.5
    print("all tests passed")


def blob_shape(path, last=0.4, blocks=4):
    """The blob of one run, stalk subtracted (b_t = N_t - 8), centred configuration by configuration on the phase of its first
    Fourier mode.  Returns the mean centred profile, the r.m.s. width, and least-squares fits b(i) = A cos^p((i - i0) / B) on
    |i - i0| < pi B / 2 (0 outside): p = 3 (a four-sphere: the de Sitter profile of CDT), p = 2, p = 1, p free, and a Gaussian.
    Errors: spread over `blocks` consecutive blocks of the measurements used."""
    P = [list(map(int, l.split()[1:])) for l in open(path).read().splitlines() if l.startswith("P ")]
    P = P[len(P) - int(len(P) * last):]; T = len(P[0])
    def centred(Ps):
        cen = [0.0] * T; W = []
        for p in Ps:
            b = [n - 8 for n in p]; tot = sum(b)
            z = sum(n * cmath.exp(2j * math.pi * t / T) for t, n in enumerate(b)); c = (cmath.phase(z) % (2 * math.pi)) * T / (2 * math.pi)
            W.append(math.sqrt(sum(n * ((((t - c + T / 2) % T) - T / 2) ** 2) for t, n in enumerate(b)) / tot)); sh = int(round(c))
            for t in range(T): cen[t] += b[(t + sh - T // 2) % T] / len(Ps)
        return cen, st.mean(W)
    def fit(cen, power=None, gauss=False):
        xs = [t - T // 2 for t in range(T)]; best = None
        for pw in ([power] if power else [1 + 0.1 * k for k in range(0, 61)]):
            for kB in range(10, 400):
                B = 0.1 * kB
                for i0 in (-0.5, -0.25, 0.0, 0.25, 0.5):
                    if gauss: f = [math.exp(-0.5 * ((x - i0) / B) ** 2) for x in xs]
                    else: f = [math.cos((x - i0) / B) ** pw if abs((x - i0) / B) < math.pi / 2 else 0.0 for x in xs]
                    ff = sum(v * v for v in f)
                    if ff == 0: continue
                    A = sum(v * c for v, c in zip(f, cen)) / ff; r = sum((c - A * v) ** 2 for v, c in zip(f, cen))
                    if best is None or r < best[0]: best = (r, pw, B, A, i0)
            if gauss: break
        r, pw, B, A, i0 = best
        return dict(power=None if gauss else pw, B=B, A=A, residual=math.sqrt(r / sum(c * c for c in cen)))
    def occ(Ps):       # slices effectively occupied, (sum b)^2 / sum b^2 (1.81 B for a cos^3 profile), and the largest slice's share of the volume
        return st.mean(sum(n - 8 for n in p) ** 2 / sum((n - 8) ** 2 for n in p) for p in Ps), st.mean(max(p) / sum(p) for p in Ps)
    def lumps(Ps):     # runs of consecutive slices above the minimum
        L = []
        for p in Ps:
            b = [n > 8 for n in p]
            L.append(sum(1 for t in range(T) if b[t] and not b[t - 1]) if not all(b) else 1)
        return st.mean(L)
    cen, w = centred(P); nb = len(P) // blocks; parts = [centred(P[i * nb:(i + 1) * nb]) for i in range(blocks)]
    out = dict(T=T, measurements=len(P), volume_above_stalk=sum(cen), centred=[round(c, 1) for c in cen], width=w, width_blocks=[round(x[1], 3) for x in parts],
               width_err=st.stdev(x[1] for x in parts) / blocks ** 0.5, peak=max(cen))
    ob = [occ(P[i * nb:(i + 1) * nb]) for i in range(blocks)]
    out.update(occupied=occ(P)[0], occupied_blocks=[round(x[0], 2) for x in ob], occupied_err=st.stdev(x[0] for x in ob) / blocks ** 0.5,
               largest_share=occ(P)[1], largest_share_blocks=[round(x[1], 3) for x in ob], lumps=lumps(P), stalk=st.mean(sum(1 for n in p if n == 8) for p in P))
    for name, kw in (("cos3", dict(power=3)), ("cos2", dict(power=2)), ("cos1", dict(power=1)), ("free", dict()), ("gauss", dict(gauss=True))):
        out[name] = fit(cen, **kw)
    out["free_power_blocks"] = [fit(x[0])["power"] for x in parts]; out["cos3_B_blocks"] = [fit(x[0], power=3)["B"] for x in parts]
    return out


def critical_k4(path, N4bar, skip=0.2, blocks=10):
    """k4c = d ln Z_N / dN of the state a run sits in, from its tuned k4 and mean volume: with the volume term eps (N4 - N4bar)^2,
    stationarity gives k4c = k4 + 2 eps (<N4> - N4bar) (eps = 4 / N4bar in the runs of t16_phase1.py).  Two long-lived states at the
    same couplings can be compared by it: the one with the larger k4c gains weight when the volume grows."""
    L = open(path).read().splitlines(); k4 = [float(l.split()[1]) for l in L if l.startswith("K ")][-1]
    M = [float(l.split()[1]) for l in L if l.startswith("M ")]; M = M[int(len(M) * skip):]; eps = 4.0 / N4bar
    B = [st.mean(M[i * len(M) // blocks:(i + 1) * len(M) // blocks]) for i in range(blocks)]
    return k4 + 2 * eps * (st.mean(B) - N4bar), 2 * eps * st.stdev(B) / blocks ** 0.5


def T_half(r): return r["T"] // 2 + 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "analyse", "profile", "tests", "scaling"]); ap.add_argument("dirs", nargs="*")
    ap.add_argument("--points", default="0:0,0.5:0,1:0,2:0,0:-3,0.5:-3,1:-3,2:-3,0.5:-5,0.5:-6,0.5:-7,0.5:-8")
    ap.add_argument("--T", type=int, default=10); ap.add_argument("--N4", type=int, default=2000)
    ap.add_argument("--out", default="results_thin3.json"); ap.add_argument("--last", type=float, default=1.0)
    a = ap.parse_args()
    if a.cmd == "tests": return run_tests()
    if a.cmd == "run":
        env = dict(os.environ, CAUSAL_THIN="1")
        subprocess.run([sys.executable, "t16_phase1.py", "run", a.dirs[0], str(a.T), str(a.N4), "1", a.points], env=env, check=True)
        return
    if a.cmd == "scaling":
        res = {}
        for d in a.dirs:
            for f in sorted(os.listdir(d)):
                if not f.endswith(".txt"): continue
                r = blob_shape(os.path.join(d, f), a.last); N4 = int(__import__("re").search(r"_N(\d+)_", f).group(1)); r["N4"] = N4; res[f] = r
                print("%-34s occupied %.2f +- %.2f %s  largest share %.3f %s  lumps %.1f  stalk %.1f" % (f[:-4], r["occupied"], r["occupied_err"], r["occupied_blocks"], r["largest_share"], r["largest_share_blocks"], r["lumps"], r["stalk"]))
                print("%-34s Nb %6.0f width %.2f +- %.2f %s  width/N4^(1/4) %.3f  peak %.0f  cos3: B %.1f res %.3f | cos2: B %.1f res %.3f | cos1 res %.3f | gauss res %.3f | free: p %.1f B %.1f res %.3f (p by block %s)" % (
                    f[:-4], r["volume_above_stalk"], r["width"], r["width_err"], r["width_blocks"], r["width"] / N4 ** 0.25, r["peak"], r["cos3"]["B"], r["cos3"]["residual"], r["cos2"]["B"], r["cos2"]["residual"],
                    r["cos1"]["residual"], r["gauss"]["residual"], r["free"]["power"], r["free"]["B"], r["free"]["residual"], r["free_power_blocks"]))
        json.dump(res, open(a.out, "w"), indent=1); return
    if a.cmd == "profile":
        res = {}
        for d in a.dirs:
            for f in sorted(os.listdir(d)):
                if not f.endswith(".txt"): continue
                r = profile(os.path.join(d, f), a.last); r.update(fraction_cumulants(os.path.join(d, f))); r["d_s"] = p1.indicators(os.path.join(d, f))["d_s"]; res[f] = r
                print("%-36s N3 %6.0f width %.2f (%.2f/%.2f; flat %.2f) f1 %.3f (%.3f/%.3f) min %.0f max %.0f nbr %+.2f" % (
                    f[:-4], r["N3"], r["width"], *r["width_halves"], r["flat_width"], r["f1"], *r["f1_halves"], r["min_slice"], r["max_slice"], r["neighbour_correlation"]))
                m_ = __import__("re").search(r"_N(\d+)_", f)
                if m_: r["k4c"], r["k4c_err"] = critical_k4(os.path.join(d, f), int(m_.group(1))); print("   k4c %.4f +- %.4f" % (r["k4c"], r["k4c_err"]))
                print("   blob: width %.2f (%.2f/%.2f), main run %.1f slices holding %.2f of the volume above the stalk, %.1f slices at the minimum" % (r["blob_width"], *r["blob_width_halves"], r["main_run"], r["main_fraction"], r["stalk_slices"]))
                print("   memory (lag in measurements)", r["memory"]); print("   centred", [round(x) for x in r["centred"]]); print("   corr", [round(x, 2) for x in r["corr"][:T_half(r)]])
        json.dump(res, open(a.out, "w"), indent=1); return
    res = {}
    for d in a.dirs:
        for f in sorted(os.listdir(d)):
            if not f.endswith(".txt"): continue
            path = os.path.join(d, f)
            r = p1.indicators(path); r.update(fraction_cumulants(path)); res[f] = r
            print("%-40s share %.3f corr %+.2f moves %.3f fraction %.3f g4 %+.2f d_s %s" % (
                f[:-4], r["largest_share"], r["neighbour_correlation"], r["moves_fraction"],
                r["slice_fraction"], r["g4"], r.get("d_s")))
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
