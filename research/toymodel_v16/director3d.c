/*
 * toymodel_v16 S24 (PLAN_3PLUS1 Phase 6): is the register's matter isotropic at large scales?
 *
 * Directors t(x) in {0, 1, 2} (the axes x, y, z) on an L^3 periodic cubic lattice, one per superchair.  The law of README S5: a bond along
 * axis a costs 1 when its two directors are equal and different from a, so the weight is exp(-beta sum_a sum_<ij>_a [t_i = t_j != a]).
 * Reference (mode 1): the ordinary three-state Potts model with the same mean cost, exp(-beta (2/3) sum_<ij> [t_i = t_j]).
 * Both are invariant under the cubic group acting on space and directors together, so second-rank tensors are isotropic (the cube's six
 * face directions are a 3-design) and the first allowed anisotropy is quartic (they are not a 4-design; after J. Lockwood's notes).
 *
 * Measured: G(k) = (1/N) sum_s |sum_x phi_s(x) e^{i k.x}|^2 with phi_s = [t = s] - 1/3, for k = 2 pi n / L, n over a fixed list of
 * representatives, each averaged over the permutations of its components (the cubic orbit up to signs); also G(0) and the energy.
 * shift = 1 measures around the staggered momentum Q = (pi, pi, pi) instead (k = Q + 2 pi n / L; L even): equal neighbours cost energy,
 * so the model is antiferromagnetic and orders into a broken-sublattice state whose critical fluctuations sit near Q as well as near 0.
 * Usage: director3d mode L beta therm meas every seed [shift] ; prints "G g_0 g_1 ... e" per measurement, after a header "N n-vectors".
 *   cc -O3 -march=native -o director3d director3d.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

static uint64_t s4[4];
static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) { uint64_t r = rotl(s4[1] * 5, 7) * 9, t = s4[1] << 17; s4[2] ^= s4[0]; s4[3] ^= s4[1]; s4[1] ^= s4[2]; s4[0] ^= s4[3]; s4[2] ^= t; s4[3] = rotl(s4[3], 45); return r; }
static double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }

static const int REP[][3] = {{0,0,0},{1,0,0},{1,1,0},{1,1,1},{2,0,0},{2,1,0},{2,1,1},{2,2,0},{2,2,1},{3,0,0},{3,1,0},{3,1,1},{2,2,2},{3,2,0},
                             {3,2,1},{4,0,0},{4,1,0},{3,2,2},{4,1,1},{3,3,0},{4,2,0},{5,0,0},{4,3,0}};
#define NREP ((int)(sizeof REP / sizeof REP[0]))

int main(int argc, char **argv) {
    if (argc < 8) { fprintf(stderr, "usage: director3d mode L beta therm meas every seed\n"); return 1; }
    int mode = atoi(argv[1]), L = atoi(argv[2]); double beta = atof(argv[3]); long therm = atol(argv[4]), meas = atol(argv[5]), every = atol(argv[6]);
    uint64_t seed = strtoull(argv[7], 0, 10); int shift = argc > 8 ? atoi(argv[8]) : 0; for (int i = 0; i < 4; i++) s4[i] = seed * 0x9e3779b97f4a7c15ULL + (i + 1) * 0xbf58476d1ce4e5b9ULL;
    int N = L * L * L; unsigned char *t = malloc(N); for (int i = 0; i < N; i++) t[i] = (unsigned char)(runif() * 3);
    /* permutations of each representative (distinct ones), as k-vectors */
    int perm[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    int nk[NREP], kv[NREP][6][3];
    for (int r = 0; r < NREP; r++) {
        nk[r] = 0;
        for (int p = 0; p < 6; p++) {
            int v[3] = {REP[r][perm[p][0]], REP[r][perm[p][1]], REP[r][perm[p][2]]}, dup = 0;
            for (int q = 0; q < nk[r]; q++) dup |= kv[r][q][0] == v[0] && kv[r][q][1] == v[1] && kv[r][q][2] == v[2];
            if (!dup) { kv[r][nk[r]][0] = v[0]; kv[r][nk[r]][1] = v[1]; kv[r][nk[r]][2] = v[2]; nk[r]++; }
        }
    }
    printf("N"); for (int r = 0; r < NREP; r++) printf(" %d%d%d", REP[r][0], REP[r][1], REP[r][2]); printf("\n");
    double *cs = malloc(L * sizeof(double)), *sn = malloc(L * sizeof(double));
    for (long sw = 0; sw < therm + meas; sw++) {
        for (int i = 0; i < N; i++) {
            int x = i % L, y = (i / L) % L, z = i / (L * L);
            int nb[3][2] = {{(x + 1) % L + L * (y + L * z), (x + L - 1) % L + L * (y + L * z)},
                            {x + L * ((y + 1) % L + L * z), x + L * ((y + L - 1) % L + L * z)},
                            {x + L * (y + L * ((z + 1) % L)), x + L * (y + L * ((z + L - 1) % L))}};
            double w[3];
            for (int c = 0; c < 3; c++) {
                double e = 0;
                for (int a = 0; a < 3; a++) for (int d = 0; d < 2; d++) if (t[nb[a][d]] == c) e += mode == 0 ? (c != a) : 2.0 / 3.0;
                w[c] = exp(-beta * e);
            }
            double r = runif() * (w[0] + w[1] + w[2]); t[i] = r < w[0] ? 0 : r < w[0] + w[1] ? 1 : 2;
        }
        if (sw >= therm && (sw - therm) % every == 0) {
            double e = 0;
            for (int i = 0; i < N; i++) {
                int x = i % L, y = (i / L) % L, z = i / (L * L);
                int nx[3] = {(x + 1) % L + L * (y + L * z), x + L * ((y + 1) % L + L * z), x + L * (y + L * ((z + 1) % L))};
                for (int a = 0; a < 3; a++) if (t[nx[a]] == t[i]) e += mode == 0 ? (t[i] != a) : 2.0 / 3.0;
            }
            printf("G");
            for (int r = 0; r < NREP; r++) {
                double g = 0;
                for (int q = 0; q < nk[r]; q++) {
                    double re[3] = {0, 0, 0}, im[3] = {0, 0, 0};
                    for (int i = 0; i < N; i++) {
                        int c[3] = {i % L, (i / L) % L, i / (L * L)};
                        double ph = 2 * M_PI * (kv[r][q][0] * c[0] + kv[r][q][1] * c[1] + kv[r][q][2] * c[2]) / L + (shift ? M_PI * (c[0] + c[1] + c[2]) : 0);
                        double cr = cos(ph), si = sin(ph);
                        for (int st = 0; st < 3; st++) { double f = (t[i] == st) - 1.0 / 3.0; re[st] += f * cr; im[st] += f * si; }
                    }
                    for (int st = 0; st < 3; st++) g += (re[st] * re[st] + im[st] * im[st]) / N;
                }
                printf(" %.6g", g / nk[r]);
            }
            printf(" %.6g\n", e / N);
        }
    }
    (void)cs; (void)sn;
    return 0;
}
