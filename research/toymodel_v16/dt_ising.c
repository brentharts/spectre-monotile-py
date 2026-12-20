/* dt_ising.c - Phase 2 of PLAN_2PLUS1_GRAVITY.md: Ising spins on the vertices of dynamical triangulations of the sphere,
 * with the 2-2 flips of t16_pachner.py as the geometry moves.
 *
 * Ensemble: simplicial triangulations of S^2 with N vertices, vertex degrees in [3, 12] (rings of hats exist for holes of
 * 2 to 12 kites; degree 2 is not simplicial), uniform measure over triangulations, and a spin s_p = 2 sigma_p - 1 per vertex.
 *
 * Weight (log): K sum_<pq> s_p s_q + FIELD * K sum_p (deg_p - 6) s_p
 *   variant A (FIELD = 0): the Ising model on a dynamical lattice (Kazakov 1986; Boulatov-Kazakov 1987);
 *   variant B (FIELD = 1): the register's own weight exp(-beta V(sigma) - g sum (1 - sigma_p)) with K = beta/4 and the
 *                          chemical potential g = -3 beta that removes the mean field: what is left couples every spin to its
 *                          vertex's curvature (deg - 6 = -deficit / 60 degrees);
 *   variant Q (no flips):  a frozen random triangulation, the control (Onsager class expected).
 *
 * Moves: 2-2 flips (Metropolis, symmetric proposal: a random triangle and a random edge of it), a Wolff cluster on the
 * spins (bond probability 1 - exp(-2K); with the field, the cluster flip is accepted with min(1, exp(-2 K sum (deg-6) s))),
 * and a Metropolis sweep of single spins.
 *
 * Build:  gcc -O3 -march=native -o dt_ising dt_ising.c -lm
 * Run:    ./dt_ising N K variant sweeps_therm sweeps_meas seed [flips_per_vertex]   (variant: A, B or Q)
 * Output: one line per sweep after thermalisation:  m  e  d   with m = sum s / N, e = sum_<pq> s s / E, d = mean |deg - 6|.
 * Self-test: ./dt_ising test    (checks the triangulation after many flips, and the degree sum 6N - 12)
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAXDEG 12
#define MINDEG 3
#define NBCAP 16

static int NV, NT;
static int (*TV)[3], (*TN)[3];     /* triangle vertices, and the triangle across the edge opposite vertex i */
static int *deg, *spin;
static int (*nb)[NBCAP];
static int FIELD = 0, FLIPS = 1;
static double K;

static uint64_t rs;
static inline uint64_t rnd64(void) { uint64_t z = (rs += 0x9e3779b97f4a7c15ULL); z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL; z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL; return z ^ (z >> 31); }
static inline double urand(void) { return (rnd64() >> 11) * (1.0 / 9007199254740992.0); }
static inline int irand(int n) { return (int)(urand() * n); }

static int adjacent(int a, int b) { for (int k = 0; k < deg[a]; k++) if (nb[a][k] == b) return 1; return 0; }
static void nb_add(int a, int b) { nb[a][deg[a]++] = b; }
static void nb_del(int a, int b) { for (int k = 0; k < deg[a]; k++) if (nb[a][k] == b) { nb[a][k] = nb[a][--deg[a]]; return; } fprintf(stderr, "nb_del\n"); exit(1); }

/* in triangle t, the index k whose opposite edge is {x, y} */
static int edge_index(int t, int x, int y) {
    for (int k = 0; k < 3; k++) { int p = TV[t][(k + 1) % 3], q = TV[t][(k + 2) % 3]; if ((p == x && q == y) || (p == y && q == x)) return k; }
    fprintf(stderr, "edge_index\n"); exit(1);
}

static void init_tetra(int nmax) {
    int tmax = 2 * nmax - 4;
    TV = malloc(sizeof(int[3]) * tmax); TN = malloc(sizeof(int[3]) * tmax);
    deg = calloc(nmax, sizeof(int)); spin = malloc(sizeof(int) * nmax); nb = malloc(sizeof(int[NBCAP]) * nmax);
    int f[4][3] = {{0, 1, 2}, {0, 3, 1}, {1, 3, 2}, {2, 3, 0}};  /* oriented outward */
    NV = 4; NT = 4;
    for (int t = 0; t < 4; t++) for (int i = 0; i < 3; i++) TV[t][i] = f[t][i];
    for (int t = 0; t < 4; t++) for (int i = 0; i < 3; i++) {
        int x = TV[t][(i + 1) % 3], y = TV[t][(i + 2) % 3];
        for (int u = 0; u < 4; u++) if (u != t) { int c = 0; for (int j = 0; j < 3; j++) c += (TV[u][j] == x || TV[u][j] == y); if (c == 2) TN[t][i] = u; }
    }
    for (int p = 0; p < 4; p++) for (int q = 0; q < 4; q++) if (p != q) nb_add(p, q);
}

/* split triangle t by a new vertex (1-3 move); used only to grow the initial triangulation */
static int insert(int t) {
    int x = TV[t][0], y = TV[t][1], z = TV[t][2];
    if (deg[x] >= MAXDEG || deg[y] >= MAXDEG || deg[z] >= MAXDEG) return 0;
    int v = NV++, t1 = t, t2 = NT++, t3 = NT++;
    int n_yz = TN[t][0], n_zx = TN[t][1], n_xy = TN[t][2];
    TV[t1][0] = x; TV[t1][1] = y; TV[t1][2] = v;
    TV[t2][0] = y; TV[t2][1] = z; TV[t2][2] = v;
    TV[t3][0] = z; TV[t3][1] = x; TV[t3][2] = v;
    TN[t1][0] = t2; TN[t1][1] = t3; TN[t1][2] = n_xy;
    TN[t2][0] = t3; TN[t2][1] = t1; TN[t2][2] = n_yz;
    TN[t3][0] = t1; TN[t3][1] = t2; TN[t3][2] = n_zx;
    TN[n_yz][edge_index(n_yz, y, z)] = t2;
    TN[n_zx][edge_index(n_zx, z, x)] = t3;
    deg[v] = 0; nb_add(v, x); nb_add(v, y); nb_add(v, z); nb_add(x, v); nb_add(y, v); nb_add(z, v);
    return 1;
}

/* the 2-2 flip of the edge opposite vertex i of triangle t; returns 0 if illegal, else performs it when accepted */
static int try_flip(int t, int i) {
    int c = TV[t][i], a = TV[t][(i + 1) % 3], b = TV[t][(i + 2) % 3];
    int u = TN[t][i], j = edge_index(u, a, b), d = TV[u][j];
    if (c == d || deg[a] <= MINDEG || deg[b] <= MINDEG || deg[c] >= MAXDEG || deg[d] >= MAXDEG || adjacent(c, d)) return 0;
    double dl = K * (spin[c] * spin[d] - spin[a] * spin[b]);
    if (FIELD) dl += K * (-spin[a] - spin[b] + spin[c] + spin[d]);
    if (dl < 0 && urand() >= exp(dl)) return 0;
    if (TV[u][(j + 1) % 3] != b || TV[u][(j + 2) % 3] != a) { fprintf(stderr, "orientation\n"); exit(1); }
    int n_ca = TN[t][(i + 2) % 3], n_bc = TN[t][(i + 1) % 3], n_db = TN[u][(j + 2) % 3], n_ad = TN[u][(j + 1) % 3];
    TV[t][0] = c; TV[t][1] = a; TV[t][2] = d; TN[t][0] = n_ad; TN[t][1] = u; TN[t][2] = n_ca;
    TV[u][0] = d; TV[u][1] = b; TV[u][2] = c; TN[u][0] = n_bc; TN[u][1] = t; TN[u][2] = n_db;
    TN[n_ad][edge_index(n_ad, a, d)] = t;
    TN[n_bc][edge_index(n_bc, b, c)] = u;
    TN[n_ca][edge_index(n_ca, c, a)] = t;
    TN[n_db][edge_index(n_db, d, b)] = u;
    nb_del(a, b); nb_del(b, a); nb_add(c, d); nb_add(d, c);
    return 1;
}

static int *stack, *inc;
static void wolff(void) {
    double padd = 1.0 - exp(-2.0 * K);
    int s0 = irand(NV), sg = spin[s0], top = 0, n = 0;
    static int *members; if (!members) members = malloc(sizeof(int) * NV);
    stack[top++] = s0; inc[s0] = 1;
    while (top) {
        int p = stack[--top]; members[n++] = p;
        for (int k = 0; k < deg[p]; k++) { int q = nb[p][k]; if (!inc[q] && spin[q] == sg && urand() < padd) { inc[q] = 1; stack[top++] = q; } }
    }
    int accept = 1;
    if (FIELD) { double h = 0; for (int r = 0; r < n; r++) h += (deg[members[r]] - 6) * spin[members[r]]; double dl = -2.0 * K * h; accept = (dl >= 0 || urand() < exp(dl)); }
    for (int r = 0; r < n; r++) { if (accept) spin[members[r]] = -spin[members[r]]; inc[members[r]] = 0; }
}

static void metropolis(void) {
    for (int r = 0; r < NV; r++) {
        int p = irand(NV), h = 0;
        for (int k = 0; k < deg[p]; k++) h += spin[nb[p][k]];
        double dl = -2.0 * K * spin[p] * (h + (FIELD ? deg[p] - 6 : 0));
        if (dl >= 0 || urand() < exp(dl)) spin[p] = -spin[p];
    }
}

static void check(void) {
    int sum = 0;
    for (int p = 0; p < NV; p++) { sum += deg[p]; if (deg[p] < MINDEG || deg[p] > MAXDEG) { fprintf(stderr, "degree %d at %d\n", deg[p], p); exit(1); } }
    if (sum != 6 * NV - 12) { fprintf(stderr, "degree sum %d != %d\n", sum, 6 * NV - 12); exit(1); }
    for (int t = 0; t < NT; t++) for (int i = 0; i < 3; i++) {
        int u = TN[t][i], x = TV[t][(i + 1) % 3], y = TV[t][(i + 2) % 3], j = edge_index(u, x, y);
        if (TN[u][j] != t) { fprintf(stderr, "neighbour symmetry\n"); exit(1); }
        if (TV[u][(j + 1) % 3] != y || TV[u][(j + 2) % 3] != x) { fprintf(stderr, "orientation of %d,%d\n", t, u); exit(1); }
    }
    for (int p = 0; p < NV; p++) for (int k = 0; k < deg[p]; k++) { int q = nb[p][k]; if (!adjacent(q, p)) { fprintf(stderr, "nb symmetry\n"); exit(1); } for (int l = k + 1; l < deg[p]; l++) if (nb[p][l] == q) { fprintf(stderr, "double edge\n"); exit(1); } }
}

static void build(int n) {
    init_tetra(n);
    while (NV < n) insert(irand(NT));
    stack = malloc(sizeof(int) * n); inc = calloc(n, sizeof(int));
    for (int p = 0; p < NV; p++) spin[p] = (urand() < 0.5) ? 1 : -1;
}

static void sweep(int fpv) {
    if (FLIPS) for (long r = 0; r < (long)fpv * NV; r++) try_flip(irand(NT), irand(3));
    int nw = 1 + NV / 200; for (int r = 0; r < nw; r++) wolff();
    metropolis();
}

int main(int argc, char **argv) {
    if (argc >= 2 && !strcmp(argv[1], "test")) {
        rs = 12345; K = 0.0; build(500); check();
        for (int r = 0; r < 200; r++) sweep(10);
        check();
        K = 0.3; FIELD = 1; for (int r = 0; r < 200; r++) sweep(10);
        check();
        int ok = 1, sum = 0; for (int p = 0; p < NV; p++) sum += deg[p];
        printf("test passed: N=%d T=%d, degree sum %d = 6N-12, all degrees in [%d,%d], neighbours and orientations consistent\n", NV, NT, sum, MINDEG, MAXDEG);
        return ok ? 0 : 1;
    }
    if (argc < 7) { fprintf(stderr, "usage: %s N K variant(A|B|Q) sweeps_therm sweeps_meas seed [flips_per_vertex]\n", argv[0]); return 2; }
    int n = atoi(argv[1]); K = atof(argv[2]); char var = argv[3][0];
    int ntherm = atoi(argv[4]), nmeas = atoi(argv[5]); rs = strtoull(argv[6], 0, 10) * 0x2545F4914F6CDD1DULL + 1;
    int fpv = argc > 7 ? atoi(argv[7]) : 10;
    FIELD = (var == 'B'); FLIPS = (var != 'Q');
    int keep = FLIPS; FLIPS = 1;
    build(n);
    for (int r = 0; r < 100; r++) sweep(fpv);          /* a random triangulation first, for Q too */
    FLIPS = keep;
    for (int r = 0; r < ntherm; r++) sweep(fpv);
    check();
    int E = 3 * NV - 6;
    for (int r = 0; r < nmeas; r++) {
        sweep(fpv);
        long m = 0, e = 0, dd = 0;
        for (int p = 0; p < NV; p++) { m += spin[p]; dd += abs(deg[p] - 6); for (int k = 0; k < deg[p]; k++) e += spin[p] * spin[nb[p][k]]; }
        printf("%.6f %.6f %.5f\n", (double)m / NV, (double)e / (2.0 * E), (double)dd / NV);
    }
    check();
    return 0;
}
