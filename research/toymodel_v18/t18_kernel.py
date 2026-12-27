#!/usr/bin/env python3
"""
toymodel_v18, stage S28: a field with a spread of delays.  Can it be cold across a band?

S27: for a slow rule a field late by one sharp delay d is a bath with tanh(w / 2kT) = sin(w d) for a transition of
frequency w: cold at a quarter period, hot at half a period, inverting beyond.  A body of some size does not send
its field back to itself after one delay but after a spread of them.  Here the record acts back through a kernel,
      H_fb = g O  int_0^inf K(s) I(t - s) ds ,      K >= 0 ,  int K = 1 ,  mean delay dbar .

Argument (a slow rule).  With phi(w) = int K(s) exp(i w s) ds, the operator fed back has <b|B|a> = phi(w) <b|O|a>,
and for |g| = sqrt(k) the rate a -> b is  (1/2) S_ba (1 + |phi(w)|^2 - 2 Im phi(w)),  so
      p(w) = tanh( w / 2kT(w) ) = 2 Im phi(w) / (1 + |phi(w)|^2) .
A sharp delay has phi = exp(i w d) and gives S27.  Two exact statements follow, for any kernel.
  (a) p(w) = 1 only if phi(w) = i, that is only if every delay in the kernel is a quarter period of w plus whole
      periods.  A kernel with any spread is nowhere at zero temperature, and no kernel is on an interval of w.
  (b) Over a band from w1 to r w1 the mean of Im phi with weight dw / w is at most Si(pi) / ln r = 1.852 / ln r,
      because int_x^{rx} sin(u) du / u <= Si(pi) for every x.  So no kernel is cold across a band without limit.

Kernels (all of mean delay dbar): sharp; gamma4 (four equal relaxation times in a row); ball (the retarded
self-field of a uniform ball: its pair distances weighted by 1/r, at the speed c); gauss (the same for the Gaussian
body of S13: K ~ s exp(-s^2 / 2 sigma^2)); box (uniform from 0 to 2 dbar); exp (one relaxation time).

Results
  1. (Numeric) The formula holds on trajectories.  One pair, w = 2, kappa = g^2 = 0.05 (1000 trajectories):
            kernel, dbar       exp 0.25   exp 0.707   exp 2    box 0.5   box 1.2   gamma4 0.6   gamma4 2
            <X> simulated      0.432      0.682       0.436    0.798     0.335     0.864        0.019
            p(2)               0.444      0.707       0.444    0.829     0.352     0.906        0.000
     The strip at G = kappa/2 with an exponential kernel, energy after S23's burn-in: 0.333 and 0.450 on
     trajectories at dbar = 0.4 and 1.2, against 0.319 and 0.445 from the rates run for the same time.
  2. (Numeric) One frequency.  A spread lowers the best polarisation and removes the inversion:
            kernel             sharp    gamma4   ball     gauss    box      exp
            largest p          1        0.958    0.961    0.949    0.928    0.707
            at w dbar          pi/2     1.54     1.48     1.49     1.39     1.41
            least p beyond     -1       -0.138   0.000    0.000    0.000    > 0
     The kernels of a body (ball, gauss) reach 0.95 to 0.96 and never invert: a field late by half a period of the
     motion, or more, no longer heats it.
  3. (Numeric) A band.  The least p over a band of ratio r, at the best mean delay:
            r        sharp    gamma4   ball     gauss    box      exp      Si(pi) / ln r
            2        0.861    0.842    0.828    0.828    0.785    0.666    2.67
            4        0.582    0.592    0.564    0.577    0.520    0.563    1.34
            10       0.281    0.307    0.277    0.297    0.249    0.407    0.80
            30       0.100    0.119    0.105    0.118    0.091    0.249    0.54
     Up to a ratio of about 4 a sharp delay is as good as any; for a wider band one relaxation time is better and
     nothing tried is cold (0.41 at a decade is kT = 1.2 w).
  4. (Negative) The strip (g = kappa = 1; steady state from the rates; its transitions run from 0.26 to about 8):
            kernel                         sharp    gamma4   ball     gauss    box      exp
            least energy per site          0.153    0.194    0.204    0.211    0.256    0.435
            at dbar                        0.39     0.41     0.39     0.40     0.37     0.47
            filling of the mode there      0.063    0.131    0.117    0.130    0.118    0.106
            largest filling difference     0.272    0.251    0.246    0.240    0.214    0.116
            at dbar                        0.52     0.55     0.52     0.53     0.48     0.60
            energy at dbar = 1.6           1.277    0.938    0.917    0.902    0.867    0.690
     ("filling" is p0 - p1 for the two levels of Lockwood's mode.)  A spread of delays does not make the strip
     colder: the sharp delay gives the least energy and the largest filling of the mode.  What the spread buys is
     the far side of the window: at four times the best delay the sharp field leaves the strip fully hot (1.28)
     and the field of a body leaves it at 0.90 to 0.92.
  5. (Numeric; qualifies S27 item 5) The weight of the mode depends on the delay more than S27 said.  From the
     steady state of S26's generator at G = kappa/2, the largest |chi| is 0.170 at d = 0.40 (the least energy)
     and 0.337 at d = 0.52 (energy 0.255), against 1.176 from the ground state: a sixth, or more than a quarter at a
     third more delay.  At d = 0.52 the top of the band is past its quarter period and the levels above the mode
     drain into the ground state instead of into the mode's upper level.
  6. (Reading) The retarded field of a body of finite size is a thermostat that cannot be cold across a band: it is
     coldest for motion whose quarter period is the mean crossing time, warm at kT = 1/(2 dbar) for slower motion,
     and, unlike a sharp delay, harmless for faster motion.  S24's window has a hard far edge only for a sharp
     delay.  Lockwood's mode under such a field is sharp and partly filled, never cold, on a ring of 6.

Not done: the best kernel for a given band (item 3 compares six); kernels that are not positive (a field that also
arrives early would undo S22's sign); the response chi from a generator with a kernel; trajectories with the ball
and gauss kernels (item 1 checks exp, box and gamma4); rings longer than 6.

Run:  python3 t18_kernel.py    (`--tests-only` for the checks only; about 3 minutes; about 2 GB of memory)
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
from scipy.linalg import expm
from scipy.special import sici, wofz

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import t18_rates as R       # noqa: E402
import t18_strip as ST      # noqa: E402

N, M = R.N, R.M
KINDS = ("sharp", "gamma4", "ball", "gauss", "box", "exp")
_trapz = getattr(np, "trapezoid", None) or np.trapz
_BALL = {}


def _ball_table():
    """phi of the ball kernel on a grid of x = w dbar.  K(s) ~ s (1 - 3s/4 + s^3/16) on 0 <= s <= 2, in units of R/c."""
    if not _BALL:
        s = np.linspace(0, 2, 2001)
        k = s * (1 - 0.75 * s + s ** 3 / 16)
        k = k / _trapz(k, s)
        mean = _trapz(k * s, s)
        x = np.linspace(0, 200, 20001)
        ph = np.empty(len(x), dtype=complex)
        for i in range(0, len(x), 500):
            ph[i:i + 500] = _trapz(k[None, :] * np.exp(1j * x[i:i + 500, None] * s[None, :] / mean), s, axis=1)
        _BALL.update(x=x, phi=ph)
    return _BALL["x"], _BALL["phi"]


def phi(kind, w, dbar):
    """int K(s) exp(i w s) ds for a kernel of mean delay dbar."""
    x = np.asarray(w, dtype=float) * dbar
    if kind == "sharp":
        return np.exp(1j * x)
    if kind == "exp":
        return 1 / (1 - 1j * x)
    if kind.startswith("gamma"):
        n = int(kind[5:])
        return (1 - 1j * x / n) ** (-n)
    if kind == "box":
        safe = np.where(x == 0, 1.0, x)
        return np.where(x == 0, 1.0 + 0j, (np.exp(2j * safe) - 1) / (2j * safe))
    if kind == "gauss":                                            # Rayleigh, sigma = sqrt(2/pi) for mean 1
        y = np.abs(x) * math.sqrt(2 / math.pi)
        f = 1 + 1j * y * math.sqrt(math.pi / 2) * wofz(y / math.sqrt(2))
        return np.where(x >= 0, f, np.conj(f))
    if kind == "ball":
        xs, ph = _ball_table()
        ax = np.abs(x)
        assert ax.max() <= xs[-1]
        f = np.interp(ax, xs, ph.real) + 1j * np.interp(ax, xs, ph.imag)
        return np.where(x >= 0, f, np.conj(f))
    raise ValueError(kind)


def pol(kind, w, dbar):
    f = phi(kind, w, dbar)
    return 2 * f.imag / (1 + np.abs(f) ** 2)


# ---------------------------------------------------------------- one pair on trajectories
def simulate_pair(kind, dbar, Gam=1.0, kappa=0.05, ntraj=1000, T=250.0, burn=150.0, dt=2e-3, seed=2):
    rng = np.random.default_rng(seed)
    g, sk = -math.sqrt(kappa), math.sqrt(kappa)
    psi = np.zeros((ntraj, 2), dtype=complex)
    psi[:, 0] = 1.0
    if kind == "box":
        nb = int(round(2 * dbar / dt))
        buf, run = np.zeros((nb, ntraj)), np.zeros(ntraj)
    else:
        nst = 1 if kind == "exp" else int(kind[5:])
        lam, st = dt / (dbar / nst), np.zeros((nst, ntraj))
    acc, cnt = 0.0, 0
    for k in range(int(T / dt)):
        z = np.abs(psi[:, 0]) ** 2 - np.abs(psi[:, 1]) ** 2
        dW = rng.normal(0.0, math.sqrt(dt), ntraj)
        dI = 2 * sk * z * dt + dW
        dz = np.stack([1 - z, -1 - z], axis=1)
        psi = psi + 1j * Gam * dt * psi[:, ::-1] + (-0.5 * kappa * dz ** 2 * dt + sk * dz * dW[:, None]) * psi
        if kind == "box":
            run += dI - buf[k % nb]
            buf[k % nb] = dI
            rec = run / nb
        else:
            rec = dI                                               # a row of first-order filters: rec = int K(s) dI(t - s)
            for j in range(nst):
                st[j] += lam * (rec - st[j])
                rec = st[j]
        psi[:, 0] *= np.exp(-1j * g * rec)
        psi[:, 1] *= np.exp(1j * g * rec)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k * dt >= burn and k % 20 == 0:
            acc += 2 * (psi[:, 0].conj() * psi[:, 1]).real.mean()
            cnt += 1
    return float(acc / cnt)


# ---------------------------------------------------------------- the strip
def rate_matrix(E, S, kind, dbar):
    w = E[:, None] - E[None, :]
    f = phi(kind, w, dbar)
    Rm = S * 0.5 * (1 + np.abs(f) ** 2 - 2 * f.imag)
    np.fill_diagonal(Rm, 0.0)
    return Rm - np.diag(Rm.sum(axis=0))


def steady_pop(E, S, kind, dbar):
    A = rate_matrix(E, S, kind, dbar)
    A[-1, :] = 1.0
    b = np.zeros(len(E))
    b[-1] = 1.0
    return np.linalg.solve(A, b)


def protocol_energy(G, kind, dbar, burn):
    """The rates run from the ground state; the energy averaged over the second half of the burn-in."""
    E, V, S = R.weights(1.0, 1.0, G)
    Hf = ST.hamiltonian(N, 1.0, 1.0, G, M)
    wf, Vf = np.linalg.eigh(Hf)
    p = np.abs(V.conj().T @ Vf[:, 0]) ** 2
    ef = np.real(np.einsum("ia,ij,ja->a", V.conj(), Hf, V))
    A = rate_matrix(E, S, kind, dbar)
    p = expm(A * burn / 2) @ p
    step, es = expm(A * burn / 80), []
    for _ in range(41):
        es.append(p @ ef)
        p = step @ p
    return float((np.mean(es) - wf[0]) / N)


def strip_trajectories(G, kind, dbar, ntraj=400, burn=40.0, dt=0.005, seed=7):
    """t18_stripd.late_field with the delay replaced by a row of first-order filters; the energy only."""
    rng = np.random.default_rng(seed)
    z = ST.zvals(N)
    H = ST.hamiltonian(N, 1.0, 1.0, 0.0, M)
    Hfull = ST.hamiltonian(N, 1.0, 1.0, G, M)
    wf, Vf = np.linalg.eigh(Hfull)
    U = expm(-1j * H * dt).T
    c, v = np.linalg.eigh((G / 4) * ST.ring_gram(N, M))
    keep = c > 1e-12
    c, v = c[keep], v[:, keep]
    O, km, gfb, nm = v.T @ z, c / 2, -np.sqrt(c / 2), len(c)
    psi = np.tile(Vf[:, 0], (ntraj, 1)).astype(complex)
    nst = 1 if kind == "exp" else int(kind[5:])
    lam, st = dt / (dbar / nst), np.zeros((nst, ntraj, nm))
    nb, es = int(burn / dt), []
    for k in range(nb):
        om = (np.abs(psi) ** 2) @ O.T
        dW = rng.normal(0.0, math.sqrt(dt), (ntraj, nm))
        dI = 2 * np.sqrt(km)[None, :] * om * dt + dW
        fac = np.ones_like(psi)
        for m in range(nm):
            dev = O[m][None, :] - om[:, m][:, None]
            fac = fac + (-0.5 * km[m] * dev ** 2 * dt + math.sqrt(km[m]) * dev * dW[:, m][:, None])
        psi = (psi * fac) @ U
        rec = dI
        for j in range(nst):
            st[j] += lam * (rec - st[j])
            rec = st[j]
        psi = psi * np.exp(-1j * (rec * gfb[None, :]) @ O)
        psi /= np.linalg.norm(psi, axis=1, keepdims=True)
        if k >= nb // 2 and k % 40 == 0:
            es.append(float(np.real(np.sum(psi.conj() * (psi @ Hfull.T), axis=1)).mean()))
    return float((np.mean(es) - wf[0]) / N)


def strip_table():
    E, V, S = R.weights(1.0, 1.0)
    Hf = ST.hamiltonian(N, 1.0, 1.0, 0.1, M)
    ef = np.real(np.einsum("ia,ij,ja->a", V.conj(), Hf, V))
    e0 = np.linalg.eigvalsh(Hf)[0]
    ds = np.arange(0.05, 2.0001, 0.01)
    out = []
    for kd in KINDS:
        rows = []
        for d in list(ds) + [1.6]:
            p = steady_pop(E, S, kd, d)
            rows.append(((p @ ef - e0) / N, p[0] - p[1]))
        rows = np.array(rows)
        far, rows = rows[-1], rows[:-1]
        i, j = int(rows[:, 0].argmin()), int(rows[:, 1].argmax())
        out.append({"kernel": kd, "least_energy": float(rows[i, 0]), "at": float(ds[i]), "filling_there": float(rows[i, 1]),
                    "largest_filling": float(rows[j, 1]), "filling_at": float(ds[j]), "energy_at_largest_filling": float(rows[j, 0]),
                    "energy_at_1.6": float(far[0])})
    return out, float(E[1] - E[0]), float(np.max(E) - E[0])


def one_frequency():
    xs = np.linspace(0.01, 40, 8000)
    out = []
    for kd in KINDS:
        p = pol(kd, xs, 1.0)
        i = int(p.argmax()) if kd != "sharp" else int(np.argmin(np.abs(xs - math.pi / 2)))
        out.append({"kernel": kd, "largest_p": float(p[i]), "at": float(xs[i]), "least_p_beyond": float(p[i:].min())})
    return out


def band_table(ratios=(2, 4, 10, 30)):
    out = []
    for r in ratios:
        ws = np.geomspace(1, r, 200)
        row = {"ratio": r, "bound": float(sici(math.pi)[0] / math.log(r))}
        for kd in KINDS:
            row[kd] = float(max(pol(kd, ws, db).min() for db in np.geomspace(0.01, 5, 400)))
        out.append(row)
    return out


def log_mean_im_phi(kind, dbar, w1, r, n=4000):
    u = np.linspace(math.log(w1), math.log(w1 * r), n)
    return float(_trapz(phi(kind, np.exp(u), dbar).imag, u) / math.log(r))


def report():
    out = {"pair": [], "strip_exp": []}
    for kind, dbar in (("exp", 0.25), ("exp", 1 / math.sqrt(2)), ("exp", 2.0), ("box", 0.5), ("box", 1.2), ("gamma4", 0.6), ("gamma4", 2.0)):
        out["pair"].append({"kernel": kind, "dbar": dbar, "x_simulated": simulate_pair(kind, dbar), "p": float(pol(kind, 2.0, dbar))})
        print("pair", out["pair"][-1], flush=True)
    for dbar in (0.4, 1.2):
        out["strip_exp"].append({"dbar": dbar, "trajectories": strip_trajectories(0.5, "exp", dbar), "rates": protocol_energy(0.5, "exp", dbar, 40.0)})
        print("strip", out["strip_exp"][-1], flush=True)
    out["one_frequency"] = one_frequency()
    out["band"] = band_table()
    out["strip"], out["gap"], out["span"] = strip_table()
    for key in ("one_frequency", "band", "strip"):
        for x in out[key]:
            print(key, {k: (float("%.4g" % v) if isinstance(v, float) else v) for k, v in x.items()}, flush=True)
    out["mode_weight"] = []
    rho, Heff, Ls = R.burned(0.5, 0.4, 0.0)
    out["ground_chi_max"] = R.response(rho, Heff, Ls)["chi_max"]
    for d in (0.4, 0.52):
        rho, Heff, Ls, e, _ = R.steady(0.5, d)
        out["mode_weight"].append({"delay": d, "energy": e, "chi_max": R.response(rho, Heff, Ls)["chi_max"]})
        print("mode", out["mode_weight"][-1], "ground", out["ground_chi_max"], flush=True)
    return out


_R = {}


def rep():
    if not _R:
        _R.update(report())
    return _R


def test_kernels_have_mean_one_and_sharp_is_s27():
    for kd in KINDS:
        f = phi(kd, np.array([1e-4, -1e-4]), 1.0)
        assert abs(f[0].imag / 1e-4 - 1) < 1e-3 and abs(f[0] - np.conj(f[1])) < 1e-12, kd      # phi = 1 + i w dbar + ...
        assert abs(phi(kd, np.array([0.7]), 2.0)[0] - phi(kd, np.array([1.4]), 1.0)[0]) < 1e-9
    w = np.linspace(0.1, 9, 50)
    assert np.abs(pol("sharp", w, 0.4) - np.sin(0.4 * w)).max() < 1e-12
    x = np.linspace(0, 30, 301)                                    # the ball kernel against its own quadrature
    s = np.linspace(0, 2, 20001)
    k = s * (1 - 0.75 * s + s ** 3 / 16)
    k /= _trapz(k, s)
    mean = _trapz(k * s, s)
    direct = _trapz(k[None, :] * np.exp(1j * x[:, None] * s[None, :] / mean), s, axis=1)
    assert np.abs(direct - phi("ball", x, 1.0)).max() < 2e-4


def test_formula_on_trajectories():
    for x in rep()["pair"]:
        assert abs(x["x_simulated"] - x["p"]) < 0.05, x
    for x in rep()["strip_exp"]:
        assert abs(x["trajectories"] - x["rates"]) < 0.03, x


def test_no_kernel_with_a_spread_is_at_zero_temperature():
    xs = np.linspace(0.01, 60, 6000)
    for kd in KINDS[1:]:
        assert pol(kd, xs, 1.0).max() < 0.97, kd
    assert abs(pol("sharp", np.array([math.pi / 2]), 1.0)[0] - 1) < 1e-12
    one = {x["kernel"]: x for x in rep()["one_frequency"]}
    assert one["sharp"]["least_p_beyond"] < -0.999 and one["gamma4"]["least_p_beyond"] < -0.1
    for kd in ("ball", "gauss", "box", "exp"):
        assert one[kd]["least_p_beyond"] > -1e-3, kd


def test_bound_on_a_band():
    """The mean of Im phi with weight dw/w over a band of ratio r is at most Si(pi) / ln r."""
    rng = np.random.default_rng(5)
    for r in (3, 10, 100):
        b = sici(math.pi)[0] / math.log(r)
        for kd in KINDS:
            for dbar in rng.uniform(0.02, min(3.0, 190.0 / r), 12):          # the ball's table ends at w dbar = 200
                assert log_mean_im_phi(kd, dbar, 1.0, r) <= b + 1e-3, (kd, dbar, r)
    for row in rep()["band"]:
        if row["ratio"] >= 10:
            assert max(row[k] for k in KINDS) < row["bound"]
    b = {row["ratio"]: row for row in rep()["band"]}
    assert b[2]["sharp"] == max(b[2][k] for k in KINDS) and b[30]["exp"] == max(b[30][k] for k in KINDS)


def test_spread_does_not_cool_the_strip_but_softens_the_far_edge():
    s = {x["kernel"]: x for x in rep()["strip"]}
    assert s["sharp"]["least_energy"] == min(x["least_energy"] for x in rep()["strip"])
    assert s["sharp"]["largest_filling"] == max(x["largest_filling"] for x in rep()["strip"])
    assert s["sharp"]["energy_at_1.6"] > 1.2
    for kd in ("ball", "gauss"):
        assert 0.19 < s[kd]["least_energy"] < 0.22 and s[kd]["energy_at_1.6"] < 0.95


def test_mode_weight_depends_on_the_delay():
    m = {x["delay"]: x for x in rep()["mode_weight"]}
    g0 = rep()["ground_chi_max"]
    assert m[0.4]["chi_max"] < 0.2 * g0 and m[0.52]["chi_max"] > 0.25 * g0 and m[0.52]["energy"] > m[0.4]["energy"]


def run_tests():
    tests = [test_kernels_have_mean_one_and_sharp_is_s27, test_formula_on_trajectories, test_no_kernel_with_a_spread_is_at_zero_temperature,
             test_bound_on_a_band, test_spread_does_not_cool_the_strip_but_softens_the_far_edge, test_mode_weight_depends_on_the_delay]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print("%d of %d tests passed" % (len(tests), len(tests)))


def main(argv):
    r = rep()
    run_tests()
    if "--tests-only" not in argv:
        with open(os.path.join(HERE, "results_kernel.json"), "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main(sys.argv[1:])
