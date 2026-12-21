/*
 * toymodel_v16 S11: the dynamical-cubulation engine of t16_cubical.py in C (same moves, weights, acceptance and checks; tables generated from
 * the Python module into cubical_tables.h).  States: closed cube complexes (cubes as 8-tuples of vertex labels) with a director per cube.
 *
 *   cc -O3 -march=native -o cubical cubical.c -lm
 *   ./cubical N k0 beta eps therm meas every nsrc seed smax [check [k3|- [regular [gamma]]]]  (gamma: + gamma sum_e (4 - deg e)^2)
 *   ./cubical (old form) N k0 beta eps therm meas every nsrc seed smax [check [k3|- [regular]]]   (k3 fixed if given, "-" or absent: tuned;
 *                                                                                     regular = 1: no two cubes share two squares)
 *
 * Output: lines "M N V E ndef meandist maxdist maxvstar" per measurement, "K k3" after thermalization, "A m tries acc" acceptance, and
 * "S sigma P(sigma)" the return probability of a lazy random walk on the dual graph, averaged over the measurements.  With check = 1 the
 * complex is verified as a closed 3-manifold (squares in two cubes, vertex links 2-spheres, V - E + F - N = 0) every measurement, and the
 * tracked N_def against a fresh count.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "cubical_tables.h"

/* ---------------------------------------------------------------- rng */
static uint64_t rs[4];
static inline uint64_t rotl(const uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) {
    const uint64_t r = rotl(rs[1] * 5, 7) * 9, t = rs[1] << 17;
    rs[2] ^= rs[0]; rs[3] ^= rs[1]; rs[1] ^= rs[2]; rs[0] ^= rs[3]; rs[2] ^= t; rs[3] = rotl(rs[3], 45);
    return r;
}
static inline double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }
static inline int rint_(int n) { return (int)(runif() * n); }

/* ---------------------------------------------------------------- hash tables */
typedef struct { uint64_t a, b; int c[2]; int st; } SqE;      /* st: 0 empty, 1 full, 2 tomb */
typedef struct { uint64_t k; int n; int st; } EdE;
static SqE *SQ; static size_t SQcap, SQfull, SQtomb;
static EdE *ED; static size_t EDcap, EDfull, EDtomb;

static inline uint64_t hmix(uint64_t x) { x ^= x >> 33; x *= 0xff51afd7ed558ccdULL; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL; x ^= x >> 33; return x; }
static void sort4(int *v) { for (int i = 1; i < 4; i++) { int x = v[i], j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; } }
static void sqkey(const int *q, uint64_t *a, uint64_t *b) { int v[4] = {q[0], q[1], q[2], q[3]}; sort4(v); *a = ((uint64_t)v[0] << 32) | (uint32_t)v[1]; *b = ((uint64_t)v[2] << 32) | (uint32_t)v[3]; }

static void sq_rehash(size_t cap);
static long sq_find(uint64_t a, uint64_t b) {
    size_t m = SQcap - 1, i = hmix(a ^ hmix(b)) & m;
    for (;;) { SqE *e = &SQ[i]; if (e->st == 0) return -1; if (e->st == 1 && e->a == a && e->b == b) return (long)i; i = (i + 1) & m; }
}
static long sq_insert(uint64_t a, uint64_t b) {    /* find or create */
    if ((SQfull + SQtomb + 1) * 10 > SQcap * 6) sq_rehash(SQfull * 4 > SQcap ? SQcap * 2 : SQcap);
    size_t m = SQcap - 1, i = hmix(a ^ hmix(b)) & m; long tomb = -1;
    for (;;) {
        SqE *e = &SQ[i];
        if (e->st == 0) { size_t j = tomb >= 0 ? (size_t)tomb : i; if (tomb >= 0) SQtomb--; SQ[j].a = a; SQ[j].b = b; SQ[j].c[0] = SQ[j].c[1] = -1; SQ[j].st = 1; SQfull++; return (long)j; }
        if (e->st == 2 && tomb < 0) tomb = (long)i;
        if (e->st == 1 && e->a == a && e->b == b) return (long)i;
        i = (i + 1) & m;
    }
}
static void sq_rehash(size_t cap) {
    SqE *old = SQ; size_t oc = SQcap; SQ = calloc(cap, sizeof(SqE)); SQcap = cap; SQfull = SQtomb = 0;
    for (size_t i = 0; i < oc; i++) if (old[i].st == 1) { long j = sq_insert(old[i].a, old[i].b); SQ[j].c[0] = old[i].c[0]; SQ[j].c[1] = old[i].c[1]; }
    free(old);
}
static void ed_rehash(size_t cap);
static long ed_find(uint64_t k) {
    size_t m = EDcap - 1, i = hmix(k) & m;
    for (;;) { EdE *e = &ED[i]; if (e->st == 0) return -1; if (e->st == 1 && e->k == k) return (long)i; i = (i + 1) & m; }
}
static long ed_insert(uint64_t k) {
    if ((EDfull + EDtomb + 1) * 10 > EDcap * 6) ed_rehash(EDfull * 4 > EDcap ? EDcap * 2 : EDcap);
    size_t m = EDcap - 1, i = hmix(k) & m; long tomb = -1;
    for (;;) {
        EdE *e = &ED[i];
        if (e->st == 0) { size_t j = tomb >= 0 ? (size_t)tomb : i; if (tomb >= 0) EDtomb--; ED[j].k = k; ED[j].n = 0; ED[j].st = 1; EDfull++; return (long)j; }
        if (e->st == 2 && tomb < 0) tomb = (long)i;
        if (e->st == 1 && e->k == k) return (long)i;
        i = (i + 1) & m;
    }
}
static void ed_rehash(size_t cap) {
    EdE *old = ED; size_t oc = EDcap; ED = calloc(cap, sizeof(EdE)); EDcap = cap; EDfull = EDtomb = 0;
    for (size_t i = 0; i < oc; i++) if (old[i].st == 1) { long j = ed_insert(old[i].k); ED[j].n = old[i].n; }
    free(old);
}
static inline uint64_t edkey(int a, int b) { if (a > b) { int t = a; a = b; b = t; } return ((uint64_t)a << 32) | (uint32_t)b; }

/* ---------------------------------------------------------------- the complex */
static int (*LAB)[8]; static int *DIR, *ALIVE, *POS, *IDS; static int Ccap, Ncubes, *CFREE, nCfree, Cnext;
static long QSUM;                 /* sum over edges of (4 - degree)^2: the curvature-squared term */
static int *VDEG, *INFREE; static int Vcap, Vcount, *VFREE, nVfree, Vnext;
static long NDEF;

static int new_vertex(void) {
    /* a free list without duplicates (INFREE) whose entries may have come back to life after a rejected move: skip those */
    while (nVfree) { int v = VFREE[--nVfree]; INFREE[v] = 0; if (VDEG[v] == 0) return v; }
    int v = Vnext++;
    if (v >= Vcap) {
        int nc = Vcap * 2; VDEG = realloc(VDEG, nc * sizeof(int)); VFREE = realloc(VFREE, nc * sizeof(int)); INFREE = realloc(INFREE, nc * sizeof(int));
        memset(VDEG + Vcap, 0, (nc - Vcap) * sizeof(int)); memset(INFREE + Vcap, 0, (nc - Vcap) * sizeof(int)); Vcap = nc;
    }
    return v;
}
static void grow_cubes(void) {
    int nc = Ccap * 2;
    LAB = realloc(LAB, nc * sizeof(*LAB)); DIR = realloc(DIR, nc * sizeof(int)); ALIVE = realloc(ALIVE, nc * sizeof(int)); POS = realloc(POS, nc * sizeof(int));
    IDS = realloc(IDS, nc * sizeof(int)); CFREE = realloc(CFREE, nc * sizeof(int)); memset(ALIVE + Ccap, 0, (nc - Ccap) * sizeof(int)); Ccap = nc;
}
static int add_cube(const int *lab, int d) {
    int c;
    if (nCfree) c = CFREE[--nCfree]; else { if (Cnext >= Ccap) grow_cubes(); c = Cnext++; }
    memcpy(LAB[c], lab, 8 * sizeof(int)); DIR[c] = d; ALIVE[c] = 1; POS[c] = Ncubes; IDS[Ncubes++] = c;
    for (int i = 0; i < 8; i++) { if (VDEG[lab[i]] == 0) Vcount++; VDEG[lab[i]]++; }
    for (int f = 0; f < 6; f++) {
        int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
        long j = sq_insert(a, b); if (SQ[j].c[0] < 0) SQ[j].c[0] = c; else SQ[j].c[1] = c;
    }
    for (int e = 0; e < 12; e++) { long j = ed_insert(edkey(lab[CE[e][0]], lab[CE[e][1]])); int a = ED[j].n; ED[j].n++;
        QSUM += (long)(4 - a - 1) * (4 - a - 1) - (a ? (long)(4 - a) * (4 - a) : 0); }
    return c;
}
static void remove_cube(int c) {
    int *lab = LAB[c];
    for (int i = 0; i < 8; i++) { if (--VDEG[lab[i]] == 0) { Vcount--; if (!INFREE[lab[i]]) { INFREE[lab[i]] = 1; VFREE[nVfree++] = lab[i]; } } }
    for (int f = 0; f < 6; f++) {
        int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
        long j = sq_find(a, b);
        if (SQ[j].c[0] == c) { SQ[j].c[0] = SQ[j].c[1]; SQ[j].c[1] = -1; } else SQ[j].c[1] = -1;
        if (SQ[j].c[0] < 0) { SQ[j].st = 2; SQfull--; SQtomb++; }
    }
    for (int e = 0; e < 12; e++) { long j = ed_find(edkey(lab[CE[e][0]], lab[CE[e][1]])); int a = ED[j].n;
        QSUM += (a - 1 ? (long)(4 - a + 1) * (4 - a + 1) : 0) - (long)(4 - a) * (4 - a);
        if (--ED[j].n == 0) { ED[j].st = 2; EDfull--; EDtomb++; } }
    ALIVE[c] = 0; int p = POS[c], last = IDS[--Ncubes]; IDS[p] = last; POS[last] = p; CFREE[nCfree++] = c;
}

/* the director energy of one square (by table index) */
static int dir_edges(int c, const int *sq4, uint64_t *out) {   /* director edges of cube c inside the square; returns count (0..2) */
    int n = 0, k = DIR[c];
    for (int e = 0; e < 12; e++) if (CE[e][2] == k) {
        int a = LAB[c][CE[e][0]], b = LAB[c][CE[e][1]], ina = 0, inb = 0;
        for (int i = 0; i < 4; i++) { ina |= sq4[i] == a; inb |= sq4[i] == b; }
        if (ina && inb) out[n++] = edkey(a, b);
    }
    if (n == 2 && out[0] > out[1]) { uint64_t t = out[0]; out[0] = out[1]; out[1] = t; }
    return n;
}
static int square_cost_idx(long j) {
    if (j < 0 || SQ[j].st != 1 || SQ[j].c[0] < 0 || SQ[j].c[1] < 0) return 0;
    int sq4[4] = {(int)(SQ[j].a >> 32), (int)(SQ[j].a & 0xffffffff), (int)(SQ[j].b >> 32), (int)(SQ[j].b & 0xffffffff)};
    uint64_t ea[2], eb[2]; int na = dir_edges(SQ[j].c[0], sq4, ea), nb = dir_edges(SQ[j].c[1], sq4, eb);
    if (na == 0 || na != nb) return 0;
    for (int i = 0; i < na; i++) if (ea[i] != eb[i]) return 0;
    return 12;
}
static int cost_of_cubes(const int *cs, int n) {      /* the director energy of every square of these cubes, each square once */
    uint64_t keys[64][2]; int nk = 0, tot = 0;
    for (int t = 0; t < n; t++) for (int f = 0; f < 6; f++) {
        int *lab = LAB[cs[t]]; int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
        int dup = 0; for (int i = 0; i < nk; i++) if (keys[i][0] == a && keys[i][1] == b) { dup = 1; break; }
        if (dup) continue;
        keys[nk][0] = a; keys[nk][1] = b; nk++;
        tot += square_cost_idx(sq_find(a, b));
    }
    return tot;
}
static long total_ndef(void) { long t = 0; for (size_t j = 0; j < SQcap; j++) if (SQ[j].st == 1) t += square_cost_idx((long)j); return t; }

/* ---------------------------------------------------------------- matching */
static int PHI[16], ASSIGN[8];
static int match(int m, int cid, int f0, const int *g) {
    const Tmpl *T = &TM[m];
    int inC[8] = {0}; for (int i = 0; i < T->nc; i++) inC[T->C[i]] = 1;
    int local[8][8], used[8], nused = 0, stack[8], ns = 0;
    for (int i = 0; i < 16; i++) PHI[i] = -1;
    for (int i = 0; i < 8; i++) ASSIGN[i] = -1;
    for (int l = 0; l < 8; l++) { PHI[FV[f0][l]] = LAB[cid][g[l]]; local[f0][l] = LAB[cid][g[l]]; }
    ASSIGN[f0] = cid; used[nused++] = cid; stack[ns++] = f0;
    while (ns) {
        int f = stack[--ns];
        for (int fc = 0; fc < 6; fc++) {
            int f2 = NEIGH[f][fc];
            if (!inC[f2] || ASSIGN[f2] >= 0) continue;
            int q[4], sq4D[4];
            for (int i = 0; i < 4; i++) { q[i] = local[f][CF[fc][i]]; sq4D[i] = FV[f][CF[fc][i]]; }
            uint64_t a, b; sqkey(q, &a, &b); long j = sq_find(a, b);
            if (j < 0 || SQ[j].c[0] < 0 || SQ[j].c[1] < 0) return 0;
            int other = SQ[j].c[0] == ASSIGN[f] ? SQ[j].c[1] : SQ[j].c[0];
            for (int i = 0; i < nused; i++) if (used[i] == other) return 0;
            int *olab = LAB[other], k2 = -1;
            for (int fc2 = 0; fc2 < 6 && k2 < 0; fc2++) {
                int q2[4] = {olab[CF[fc2][0]], olab[CF[fc2][1]], olab[CF[fc2][2]], olab[CF[fc2][3]]}; uint64_t a2, b2; sqkey(q2, &a2, &b2);
                if (a2 == a && b2 == b) k2 = CF_AX[fc2];
            }
            if (k2 < 0) return 0;
            int loc2[8];
            for (int l2 = 0; l2 < 8; l2++) {
                int w = FV[f2][l2], onsq = -1;
                for (int i = 0; i < 4; i++) if (sq4D[i] == w) onsq = i;
                if (onsq >= 0) { loc2[l2] = PHI[w]; continue; }
                int u = -1; for (int i = 0; i < 4; i++) if (__builtin_popcount(sq4D[i] ^ w) == 1) { u = sq4D[i]; break; }
                int jj = -1; for (int i = 0; i < 8; i++) if (olab[i] == PHI[u]) jj = i;
                if (jj < 0) return 0;
                int img = olab[jj ^ (1 << k2)];
                if (PHI[w] >= 0 && PHI[w] != img) return 0;
                loc2[l2] = img;
            }
            /* the facet's labels must be exactly the other cube's */
            for (int l2 = 0; l2 < 8; l2++) { int ok = 0; for (int i = 0; i < 8; i++) ok |= olab[i] == loc2[l2]; if (!ok) return 0; for (int i = 0; i < l2; i++) if (loc2[i] == loc2[l2]) return 0; }
            for (int l2 = 0; l2 < 8; l2++) { int w = FV[f2][l2]; if (PHI[w] >= 0 && PHI[w] != loc2[l2]) return 0; PHI[w] = loc2[l2]; local[f2][l2] = loc2[l2]; }
            ASSIGN[f2] = other; used[nused++] = other; stack[ns++] = f2;
        }
    }
    if (nused != T->nc) return 0;
    for (int i = 0; i < 16; i++) if (PHI[i] >= 0) for (int j = 0; j < i; j++) if (PHI[j] == PHI[i]) return 0;
    for (int i = 0; i < T->niv; i++) if (VDEG[PHI[T->IV[2 * i]]] != T->IV[2 * i + 1]) return 0;
    for (int i = 0; i < T->nie; i++) { long j = ed_find(edkey(PHI[T->IE[3 * i]], PHI[T->IE[3 * i + 1]])); if ((j < 0 ? 0 : ED[j].n) != T->IE[3 * i + 2]) return 0; }
    for (int i = 0; i < T->none; i++) if (ed_find(edkey(PHI[T->ONE[2 * i]], PHI[T->ONE[2 * i + 1]])) >= 0) return 0;
    for (int i = 0; i < T->nons; i++) { int q[4] = {PHI[T->ONS[4 * i]], PHI[T->ONS[4 * i + 1]], PHI[T->ONS[4 * i + 2]], PHI[T->ONS[4 * i + 3]]}; uint64_t a, b; sqkey(q, &a, &b); if (sq_find(a, b) >= 0) return 0; }
    return 1;
}

static double K0, K3, BETA, EPS, GAMMA; static int NBAR, REGULAR;
static int nb_of(int c, int f);
/* a regular cube complex: no two cubes share more than one square.  Pairs with a new cube are the only ones a move can change. */
static int regular_at(const int *cs, int n) {
    for (int t = 0; t < n; t++) {
        int nbs[6];
        for (int f = 0; f < 6; f++) { nbs[f] = nb_of(cs[t], f); if (nbs[f] == cs[t]) return 0; for (int g = 0; g < f; g++) if (nbs[g] == nbs[f]) return 0; }
    }
    return 1;
}
static long TRIES[8], ACC[8];
static int propose(void) {
    int m = 1 + rint_(7), cid = IDS[rint_(Ncubes)];
    const Tmpl *T = &TM[m];
    int f0 = T->C[rint_(m)]; const int *g = SYMS[rint_(48)];
    TRIES[m]++;
    if (!match(m, cid, f0, g)) return 0;
    int old[8], oldlab[8][8], olddir[8], no = 0;
    for (int f = 0; f < 8; f++) if (ASSIGN[f] >= 0) old[no++] = ASSIGN[f];
    int N0 = Ncubes, V0 = Vcount, N1 = N0 - m + (8 - m), V1 = V0 - T->niv + T->nnv;
    long Q0 = QSUM;
    long e0 = cost_of_cubes(old, no);
    for (int i = 0; i < no; i++) { memcpy(oldlab[i], LAB[old[i]], 8 * sizeof(int)); olddir[i] = DIR[old[i]]; }
    for (int i = 0; i < no; i++) remove_cube(old[i]);
    int phi2[16]; memcpy(phi2, PHI, sizeof(phi2));
    for (int i = 0; i < T->nnv; i++) phi2[T->NV[i]] = new_vertex();
    int nw[8];
    for (int i = 0; i < T->ncomp; i++) { int lab[8]; int f = T->COMP[i]; for (int l = 0; l < 8; l++) lab[l] = phi2[FV[f][l]]; nw[i] = add_cube(lab, rint_(3)); }
    if (REGULAR && !regular_at(nw, T->ncomp)) {
        for (int i = 0; i < T->ncomp; i++) remove_cube(nw[i]);
        for (int i = 0; i < no; i++) add_cube(oldlab[i], olddir[i]);
        return 0;
    }
    long e1 = cost_of_cubes(nw, T->ncomp);
    double dS = GAMMA * (QSUM - Q0) - K0 * (V1 - V0) + K3 * (N1 - N0) + BETA * (e1 - e0) + EPS * ((double)(N1 - NBAR) * (N1 - NBAR) - (double)(N0 - NBAR) * (N0 - NBAR));
    double logA = log((double)N0 / N1) + (8 - 2 * m) * log(3.0) - dS;
    if (logA >= 0 || runif() < exp(logA)) { NDEF += e1 - e0; ACC[m]++; return 1; }
    for (int i = 0; i < T->ncomp; i++) remove_cube(nw[i]);
    for (int i = 0; i < no; i++) add_cube(oldlab[i], olddir[i]);
    return 0;
}
static void director_move(void) {
    int c = IDS[rint_(Ncubes)], old = DIR[c], nw = (old + 1 + rint_(2)) % 3;
    long e0 = cost_of_cubes(&c, 1); DIR[c] = nw; long e1 = cost_of_cubes(&c, 1);
    if (e1 <= e0 || runif() < exp(-BETA * (e1 - e0))) NDEF += e1 - e0; else DIR[c] = old;
}

/* ---------------------------------------------------------------- checks and observables */
static void check(void) {
    for (size_t j = 0; j < SQcap; j++) if (SQ[j].st == 1 && (SQ[j].c[0] < 0 || SQ[j].c[1] < 0)) { fprintf(stderr, "square not in two cubes\n"); exit(1); }
    int *ne = calloc(Vnext, sizeof(int)), *nsq = calloc(Vnext, sizeof(int));
    for (size_t j = 0; j < EDcap; j++) if (ED[j].st == 1) { ne[ED[j].k >> 32]++; ne[ED[j].k & 0xffffffff]++; }
    for (size_t j = 0; j < SQcap; j++) if (SQ[j].st == 1) { int v[4] = {(int)(SQ[j].a >> 32), (int)(SQ[j].a & 0xffffffff), (int)(SQ[j].b >> 32), (int)(SQ[j].b & 0xffffffff)}; for (int i = 0; i < 4; i++) nsq[v[i]]++; }
    for (int v = 0; v < Vnext; v++) if (VDEG[v] > 0 && ne[v] - nsq[v] + VDEG[v] != 2) { fprintf(stderr, "vertex link not a sphere at %d\n", v); exit(1); }
    long F = (long)SQfull, E = (long)EDfull;
    if (Vcount - E + F - Ncubes != 0 || F != 3L * Ncubes) { fprintf(stderr, "Euler characteristic\n"); exit(1); }
    { long q = 0; for (size_t j = 0; j < EDcap; j++) if (ED[j].st == 1) q += (long)(4 - ED[j].n) * (4 - ED[j].n);
      if (q != QSUM) { fprintf(stderr, "curvature-squared bookkeeping %ld %ld\n", q, QSUM); exit(1); } }
    if (REGULAR && !regular_at(IDS, Ncubes)) { fprintf(stderr, "not regular\n"); exit(1); }
    if (total_ndef() != NDEF) { fprintf(stderr, "ndef bookkeeping %ld %ld\n", total_ndef(), NDEF); exit(1); }
    free(ne); free(nsq);
}
static int nb_of(int c, int f) {
    int *lab = LAB[c]; int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
    long j = sq_find(a, b); return SQ[j].c[0] == c ? SQ[j].c[1] : SQ[j].c[0];
}
static int *DIST, *QU;
static void bfs(int src, double *mean, int *mx) {
    for (int i = 0; i < Ncubes; i++) DIST[IDS[i]] = -1;
    int h = 0, t = 0; QU[t++] = src; DIST[src] = 0; double s = 0; int m = 0;
    while (h < t) { int x = QU[h++]; s += DIST[x]; if (DIST[x] > m) m = DIST[x]; for (int f = 0; f < 6; f++) { int y = nb_of(x, f); if (DIST[y] < 0) { DIST[y] = DIST[x] + 1; QU[t++] = y; } } }
    *mean = s / t; *mx = m;
}
static double *PW, *PW2, *SPEC; static int SPECN;
static void spectral(int src, int smax) {       /* lazy walk: stay with probability 1/2, else to one of the 6 neighbours */
    for (int i = 0; i < Ncubes; i++) PW[IDS[i]] = 0;
    PW[src] = 1;
    for (int s = 1; s <= smax; s++) {
        for (int i = 0; i < Ncubes; i++) PW2[IDS[i]] = 0.5 * PW[IDS[i]];
        for (int i = 0; i < Ncubes; i++) { int x = IDS[i]; double p = PW[x]; if (p == 0) continue; for (int f = 0; f < 6; f++) PW2[nb_of(x, f)] += p / 12.0; }
        double *t = PW; PW = PW2; PW2 = t;
        SPEC[s] += PW[src];
    }
}

int main(int argc, char **argv) {
    if (argc < 11) { fprintf(stderr, "usage: cubical N k0 beta eps therm meas every nsrc seed smax [check]\n"); return 1; }
    NBAR = atoi(argv[1]); K0 = atof(argv[2]); BETA = atof(argv[3]); EPS = atof(argv[4]);
    int therm = atoi(argv[5]), meas = atoi(argv[6]), every = atoi(argv[7]), nsrc = atoi(argv[8]); uint64_t seed = strtoull(argv[9], 0, 10);
    int smax = atoi(argv[10]), docheck = argc > 11 ? atoi(argv[11]) : 0, tune = 1;
    rs[0] = hmix(seed + 1); rs[1] = hmix(seed + 2); rs[2] = hmix(seed + 3); rs[3] = hmix(seed + 4);
    K3 = 4.0 / 3.0 * K0 + 2.5;
    if (argc > 12 && strcmp(argv[12], "-") != 0) { K3 = atof(argv[12]); tune = 0; }          /* a fixed k3: no tuning ("-": tuned) */
    REGULAR = argc > 13 ? atoi(argv[13]) : 0;
    GAMMA = argc > 14 ? atof(argv[14]) : 0;                    /* gamma: weight of sum_e (4 - deg e)^2 */                  /* 1: keep the complex regular (no two cubes sharing two squares) */
    Ccap = 1024; LAB = malloc(Ccap * sizeof(*LAB)); DIR = malloc(Ccap * sizeof(int)); ALIVE = calloc(Ccap, sizeof(int)); POS = malloc(Ccap * sizeof(int));
    IDS = malloc(Ccap * sizeof(int)); CFREE = malloc(Ccap * sizeof(int));
    Vcap = 1024; VDEG = calloc(Vcap, sizeof(int)); INFREE = calloc(Vcap, sizeof(int)); VFREE = malloc(Vcap * sizeof(int)); Vnext = 16;
    SQcap = 1 << 12; SQ = calloc(SQcap, sizeof(SqE)); EDcap = 1 << 12; ED = calloc(EDcap, sizeof(EdE));
    for (int f = 0; f < 8; f++) add_cube(FV[f], rint_(3));
    NDEF = total_ndef();
    long tune_n = 0; double tune_sum = 0;
    long sweep = NBAR;
    double pdir = 0.3;
    SPEC = calloc(smax + 1, sizeof(double)); SPECN = 0;
    for (long it = 0; it < (long)(therm + meas) * sweep; it++) {
        if (runif() < pdir) director_move(); else propose();
        if (it < (long)therm * sweep) {
            tune_sum += Ncubes; tune_n++;
            if (tune && tune_n == 10 * sweep) { K3 += 0.5 * 2 * EPS * (tune_sum / tune_n - NBAR); tune_sum = 0; tune_n = 0; }
            if (it == (long)therm * sweep - 1) printf("K %.6f\n", K3);
        } else if ((it - (long)therm * sweep) % (sweep * every) == 0) {
            if (docheck) check();
            DIST = realloc(DIST, Ccap * sizeof(int)); QU = realloc(QU, Ccap * sizeof(int)); PW = realloc(PW, Ccap * sizeof(double)); PW2 = realloc(PW2, Ccap * sizeof(double));
            double md = 0; int mx = 0;
            for (int s = 0; s < nsrc; s++) { double m1; int x1; bfs(IDS[rint_(Ncubes)], &m1, &x1); md += m1 / nsrc; if (x1 > mx) mx = x1; }
            if (smax > 0) { spectral(IDS[rint_(Ncubes)], smax); SPECN++; }
            int mv = 0; for (int i = 0; i < Ncubes; i++) for (int l = 0; l < 8; l++) if (VDEG[LAB[IDS[i]][l]] > mv) mv = VDEG[LAB[IDS[i]][l]];
            printf("M %d %d %zu %ld %.4f %d %d %ld\n", Ncubes, Vcount, EDfull, NDEF, md, mx, mv, QSUM);
            fflush(stdout);
        }
    }
    if (docheck) check();
    for (int m = 1; m < 8; m++) printf("A %d %ld %ld\n", m, TRIES[m], ACC[m]);
    if (smax > 0) for (int s = 1; s <= smax; s++) printf("S %d %.8g\n", s, SPEC[s] / SPECN);
    return 0;
}
