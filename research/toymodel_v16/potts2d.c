/*
 * toymodel_v16 S23: a benchmark for the Fisher / connected-cumulant diagnostic of PLAN_3PLUS1 Phase 1.
 * The q-state Potts model on an L x L periodic square lattice, H = -sum_<ij> [s_i = s_j], at inverse temperature beta, heat-bath sweeps.
 * Its transition at beta_c = ln(1 + sqrt(q)) is continuous for q <= 4 and first order for q > 4 (Baxter), so q = 2 and q = 10 are the
 * textbook cases of the two kinds.
 * Usage: potts2d q L beta therm meas seed ; prints one energy per sweep ("E n_equal_bonds").
 *   cc -O3 -march=native -o potts2d potts2d.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

static uint64_t s[4];
static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) { uint64_t r = rotl(s[1] * 5, 7) * 9, t = s[1] << 17; s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3]; s[2] ^= t; s[3] = rotl(s[3], 45); return r; }
static double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }

int main(int argc, char **argv) {
    if (argc < 7) { fprintf(stderr, "usage: potts2d q L beta therm meas seed\n"); return 1; }
    int q = atoi(argv[1]), L = atoi(argv[2]); double beta = atof(argv[3]); long therm = atol(argv[4]), meas = atol(argv[5]);
    uint64_t seed = strtoull(argv[6], 0, 10); for (int i = 0; i < 4; i++) s[i] = seed * 0x9e3779b97f4a7c15ULL + i * 0xbf58476d1ce4e5b9ULL + 1;
    int N = L * L, *sp = malloc(N * sizeof(int)); for (int i = 0; i < N; i++) sp[i] = (int)(runif() * q);
    double w[5]; for (int k = 0; k <= 4; k++) w[k] = exp(beta * k);
    double p[64];
    for (long sw = 0; sw < therm + meas; sw++) {
        for (int i = 0; i < N; i++) {
            int x = i % L, y = i / L, nb[4] = {(x + 1) % L + y * L, (x + L - 1) % L + y * L, x + ((y + 1) % L) * L, x + ((y + L - 1) % L) * L};
            int c[64] = {0}; for (int k = 0; k < 4; k++) c[sp[nb[k]]]++;
            double z = 0; for (int a = 0; a < q; a++) { p[a] = w[c[a]]; z += p[a]; }
            double r = runif() * z; int a = 0; while (a < q - 1 && r >= p[a]) { r -= p[a]; a++; }
            sp[i] = a;
        }
        if (sw >= therm) {
            long e = 0; for (int i = 0; i < N; i++) { int x = i % L, y = i / L; e += sp[i] == sp[(x + 1) % L + y * L]; e += sp[i] == sp[x + ((y + 1) % L) * L]; }
            printf("E %ld\n", e);
        }
    }
    return 0;
}
