/*
 * toymodel_v16 S25, PLAN_3PLUS1 Phase 2b: thin 1+1 histories with moves of their own.
 *
 * A thin layer (README S21) is a set of independent 1D bubble moves on the slice below it, so every cell spans one time unit, as every
 * triangle does in CDT.  In 1+1 a layer is then a cyclic word of blocks, each taking a run of the slice below to a run of the slice above:
 *     P  (1 -> 1)  a prism: the edge persists         B1 (1 -> 3)  split an edge into three
 *     B2 (2 -> 2)  move the vertex between two edges   B3 (3 -> 1)  merge three edges into one
 * Area: every slice edge carries one prism square and every B block is one more square: N2 = sum_t L_t + #B; action (k4 + delta) sum L_t
 * + k4 #B, plus eps (N2 - N2bar)^2.  Slices are cycles of at least 3 edges.  The history is periodic in time (T layers, T slices).
 *
 * The update re-tiles two neighbouring layers in a window.  Choose a layer t uniformly, an edge e of slice t uniformly and a length
 * a in {1..amax} uniformly.  The run of a edges from e must start and end at block boundaries of layer t, its image in slice t+1 must start
 * and end at block boundaries of layer t+1, and slice t+1 must keep at least one edge outside it.  Then slices t and t+2 are fixed and the
 * region between is free: every pair of block words (layer t on the a input edges, layer t+1 from the middle run to the fixed output run of
 * slice t+2), with the middle length b free, is enumerated and one is drawn with probability proportional to exp(-S) (heat bath).  The
 * selection probability does not depend on the region's interior, so the update satisfies detailed balance exactly.
 *
 * THIN_EPS_MEAS = e: after thermalization (with k4 tuned at eps) measure with the volume term eps = e instead.  A weak term lets the
 * slices fluctuate as in the grand-canonical ensemble while keeping the total volume from drifting, which near k4_c is slow.
 *
 * Usage: thin2 T N2bar k4|- delta eps amax therm meas every seed [check]
 *   cc -O3 -march=native -o thin2 thin2.c -lm
 * Output: "K k4"; per measurement "P L_0 .. L_{T-1}" and "M N2 nB"; at the end "A tries regions accepted-changes".
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

static void die(const char *m) { fprintf(stderr, "thin2: %s\n", m); exit(1); }
static uint64_t rs[4];
static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) { uint64_t r = rotl(rs[1] * 5, 7) * 9, t = rs[1] << 17; rs[2] ^= rs[0]; rs[3] ^= rs[1]; rs[1] ^= rs[2]; rs[0] ^= rs[3]; rs[2] ^= t; rs[3] = rotl(rs[3], 45); return r; }
static double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }
static int rint_(int n) { return (int)(runif() * n); }

/* block types */
static const int BIN[4] = {1, 1, 2, 3}, BOUT[4] = {1, 3, 2, 1};   /* P, B1, B2, B3 */

/* ------------------------------------------------------------------ storage */
typedef struct { int next, prev, slice, prod, cons, pos; } Edge;            /* pos: index in the slice's edge list */
typedef struct { int type, layer, in[3], out[3]; } Block;
static Edge *E; static int nE, capE, *freeE, nfreeE;
static Block *B; static int nB, capB, *freeB, nfreeB;
static int T; static int **SE; static int *L, *capSE;                         /* per slice: list of edge ids, length */
static long NBLK;                                                           /* number of B blocks (non-prism) */
static double K4, DELTA, EPS; static long N2BAR;

static int new_edge(int slice) {
    int id;
    if (nfreeE) id = freeE[--nfreeE];
    else { if (nE == capE) { capE = capE ? 2 * capE : 1024; E = realloc(E, capE * sizeof(Edge)); freeE = realloc(freeE, capE * sizeof(int)); } id = nE++; }
    E[id].slice = slice; E[id].prod = E[id].cons = -1;
    if (L[slice] == capSE[slice]) { capSE[slice] *= 2; SE[slice] = realloc(SE[slice], capSE[slice] * sizeof(int)); }
    E[id].pos = L[slice]; SE[slice][L[slice]++] = id;
    return id;
}
static void free_edge(int id) {
    int s = E[id].slice, p = E[id].pos, last = SE[s][--L[s]];
    SE[s][p] = last; E[last].pos = p; E[id].slice = -1; freeE[nfreeE++] = id;
}
static int new_block(int type, int layer) {
    int id;
    if (nfreeB) id = freeB[--nfreeB];
    else { if (nB == capB) { capB = capB ? 2 * capB : 1024; B = realloc(B, capB * sizeof(Block)); freeB = realloc(freeB, capB * sizeof(int)); } id = nB++; }
    B[id].type = type; B[id].layer = layer; if (type) NBLK++;
    return id;
}
static void free_block(int id) { if (B[id].type) NBLK--; B[id].layer = -1; freeB[nfreeB++] = id; }

static long N2(void) { long n = NBLK; for (int t = 0; t < T; t++) n += L[t]; return n; }

/* ------------------------------------------------------------------ block words, enumerated once: words[n] = all words with total input n */
#define NMAX 12
typedef struct { int len, out, nb; unsigned char ty[NMAX]; } Word;
static Word *W[NMAX + 1]; static int nW[NMAX + 1];
static void gen(int n, Word cur) {
    int used = 0; for (int i = 0; i < cur.len; i++) used += BIN[cur.ty[i]];
    if (used == n) { W[n] = realloc(W[n], (nW[n] + 1) * sizeof(Word)); W[n][nW[n]++] = cur; return; }
    for (int ty = 0; ty < 4; ty++) if (used + BIN[ty] <= n) { Word w = cur; w.ty[w.len++] = (unsigned char)ty; w.out += BOUT[ty]; w.nb += ty != 0; gen(n, w); }
}

/* ------------------------------------------------------------------ the update */
static int AMAX; static long TRIES, REGIONS, CHANGES;
static double volterm(long n) { return EPS * (double)(n - N2BAR) * (double)(n - N2BAR); }
static int update(void) {
    TRIES++;
    int t = rint_(T), u = (t + 1) % T, w = (t + 2) % T;
    int a = 1 + rint_(AMAX), e0 = SE[t][rint_(L[t])];
    if (a >= L[t]) return 0;
    /* layer-t blocks covering exactly a input edges from e0 */
    int Ab[NMAX], nA = 0, cur = e0, tot = 0;
    while (tot < a) {
        int bk = E[cur].cons; if (B[bk].in[0] != cur) return 0;
        Ab[nA++] = bk; tot += BIN[B[bk].type];
        cur = E[B[bk].in[BIN[B[bk].type] - 1]].next;
    }
    if (tot != a) return 0;
    /* their output run in slice u, and the layer-u blocks covering it exactly */
    int f0 = B[Ab[0]].out[0], bold = 0; for (int i = 0; i < nA; i++) bold += BOUT[B[Ab[i]].type];
    if (bold > NMAX || L[u] - bold < 1) return 0;
    int Bb[NMAX], nBb = 0; cur = f0; tot = 0;
    while (tot < bold) {
        int bk = E[cur].cons; if (B[bk].in[0] != cur) return 0;
        Bb[nBb++] = bk; tot += BIN[B[bk].type];
        cur = E[B[bk].in[BIN[B[bk].type] - 1]].next;
    }
    if (tot != bold) return 0;
    int c = 0; for (int i = 0; i < nBb; i++) c += BOUT[B[Bb[i]].type];
    if (c > NMAX || c >= L[w]) return 0;
    REGIONS++;
    /* the fixed edges: inputs (slice t) and outputs (slice w), in order */
    int inE[NMAX], outE[NMAX], k = 0;
    for (int i = 0; i < nA; i++) for (int j = 0; j < BIN[B[Ab[i]].type]; j++) inE[k++] = B[Ab[i]].in[j];
    k = 0; for (int i = 0; i < nBb; i++) for (int j = 0; j < BOUT[B[Bb[i]].type]; j++) outE[k++] = B[Bb[i]].out[j];
    int oldnb = 0; for (int i = 0; i < nA; i++) oldnb += B[Ab[i]].type != 0; for (int i = 0; i < nBb; i++) oldnb += B[Bb[i]].type != 0;
    long rest = L[u] - bold; long n2 = N2();
    /* enumerate (word1 on a inputs) x (word2 on b inputs with output c); heat bath */
    static double wt[200000]; static int c1[200000], c2[200000]; int nc = 0; double wsum = 0;
    for (int i = 0; i < nW[a]; i++) {
        int b = W[a][i].out; if (b > NMAX || rest + b < 3) continue;
        for (int j = 0; j < nW[b]; j++) {
            if (W[b][j].out != c) continue;
            int nb = W[a][i].nb + W[b][j].nb;
            long n2b = n2 + (b - bold) + (nb - oldnb);
            double S = (K4 + DELTA) * (b - bold) + K4 * (nb - oldnb) + volterm(n2b) - volterm(n2);
            if (nc == 200000) die("too many region configurations");
            wt[nc] = exp(-S); c1[nc] = i; c2[nc] = j; wsum += wt[nc]; nc++;
        }
    }
    double r = runif() * wsum; int pick = 0; while (pick < nc - 1 && r >= wt[pick]) { r -= wt[pick]; pick++; }
    const Word *w1 = &W[a][c1[pick]], *w2 = &W[w1->out][c2[pick]];
    /* same as now? then nothing to do */
    int same = w1->len == nA && w2->len == nBb;
    for (int i = 0; same && i < nA; i++) same = w1->ty[i] == B[Ab[i]].type;
    for (int i = 0; same && i < nBb; i++) same = w2->ty[i] == B[Bb[i]].type;
    if (same) return 0;
    CHANGES++;
    /* rebuild: remove the middle run of slice u and the blocks; splice in new edges */
    int pre = E[f0].prev, last = f0; for (int i = 1; i < bold; i++) last = E[last].next; int post = E[last].next;
    cur = f0; for (int i = 0; i < bold; i++) { int nx = E[cur].next; free_edge(cur); cur = nx; }
    for (int i = 0; i < nA; i++) free_block(Ab[i]);
    for (int i = 0; i < nBb; i++) free_block(Bb[i]);
    int b = w1->out, mid[NMAX];
    for (int i = 0; i < b; i++) mid[i] = new_edge(u);
    for (int i = 0; i < b; i++) { E[mid[i]].prev = i ? mid[i - 1] : pre; E[mid[i]].next = i < b - 1 ? mid[i + 1] : post; }
    E[pre].next = mid[0]; E[post].prev = mid[b - 1];
    int pi = 0, po = 0;
    for (int i = 0; i < w1->len; i++) {
        int bk = new_block(w1->ty[i], t);
        for (int j = 0; j < BIN[w1->ty[i]]; j++) { B[bk].in[j] = inE[pi]; E[inE[pi]].cons = bk; pi++; }
        for (int j = 0; j < BOUT[w1->ty[i]]; j++) { B[bk].out[j] = mid[po]; E[mid[po]].prod = bk; po++; }
    }
    pi = 0; po = 0;
    for (int i = 0; i < w2->len; i++) {
        int bk = new_block(w2->ty[i], u);
        for (int j = 0; j < BIN[w2->ty[i]]; j++) { B[bk].in[j] = mid[pi]; E[mid[pi]].cons = bk; pi++; }
        for (int j = 0; j < BOUT[w2->ty[i]]; j++) { B[bk].out[j] = outE[po]; E[outE[po]].prod = bk; po++; }
    }
    return 1;
}

/* ------------------------------------------------------------------ checks */
static void check_all(void) {
    long nb = 0;
    for (int t = 0; t < T; t++) {
        if (L[t] < 3) die("slice shorter than 3");
        int e0 = SE[t][0], cur = e0, len = 0;
        do { if (E[cur].slice != t) die("edge in wrong slice"); if (E[E[cur].next].prev != cur) die("cycle links"); cur = E[cur].next; len++; } while (cur != e0 && len <= L[t]);
        if (cur != e0 || len != L[t]) die("slice is not one cycle");
        for (int i = 0; i < L[t]; i++) {
            int id = SE[t][i]; if (E[id].pos != i) die("position map");
            int cb = E[id].cons, pb = E[id].prod;
            if (B[cb].layer != t || B[pb].layer != (t + T - 1) % T) die("edge's blocks in wrong layers");
        }
        /* layer t: blocks partition slice t into consecutive runs, outputs partition slice t+1 into consecutive runs, in the same order */
        int start = SE[t][0]; while (B[E[start].cons].in[0] != start) start = E[start].prev;
        cur = start; int covered = 0, ocur = -1, ostart = -1;
        do {
            int bk = E[cur].cons; if (B[bk].in[0] != cur) die("block does not start here");
            nb += B[bk].type != 0;
            for (int j = 0; j < BIN[B[bk].type]; j++) { if (B[bk].in[j] != cur) die("block inputs not consecutive"); cur = E[cur].next; covered++; }
            for (int j = 0; j < BOUT[B[bk].type]; j++) {
                int o = B[bk].out[j]; if (E[o].prod != bk || E[o].slice != (t + 1) % T) die("block output");
                if (ocur >= 0 && o != ocur) die("outputs not consecutive across blocks");
                if (ostart < 0) ostart = o;
                ocur = E[o].next;
            }
        } while (cur != start);
        if (covered != L[t]) die("layer does not cover its slice");
        if (ocur != ostart) die("layer outputs do not close around the next slice");
    }
    if (nb != NBLK) die("block count");
}

int main(int argc, char **argv) {
    if (argc < 11) { fprintf(stderr, "usage: thin2 T N2bar k4|- delta eps amax therm meas every seed [check]\n"); return 1; }
    T = atoi(argv[1]); N2BAR = atol(argv[2]); int tune = strcmp(argv[3], "-") == 0; K4 = tune ? 2.0 : atof(argv[3]);
    DELTA = atof(argv[4]); EPS = atof(argv[5]); AMAX = atoi(argv[6]); long therm = atol(argv[7]), meas = atol(argv[8]), every = atol(argv[9]);
    uint64_t seed = strtoull(argv[10], 0, 10); int docheck = argc > 11 ? atoi(argv[11]) : 0;
    if (T < 3 || AMAX < 1 || AMAX > 4) die("need T >= 3 and 1 <= amax <= 4");
    for (int i = 0; i < 4; i++) { uint64_t x = seed * 0x9e3779b97f4a7c15ULL + (i + 1) * 0xbf58476d1ce4e5b9ULL; x ^= x >> 31; rs[i] = x * 0x94d049bb133111ebULL + 1; }
    for (int n = 1; n <= NMAX; n++) { Word w0; memset(&w0, 0, sizeof w0); gen(n, w0); }
    SE = calloc(T, sizeof(int *)); L = calloc(T, sizeof(int)); capSE = calloc(T, sizeof(int));
    for (int t = 0; t < T; t++) { capSE[t] = 16; SE[t] = malloc(16 * sizeof(int)); }
    /* start: every slice a triangle, every layer three prisms */
    int ids[256][3];
    for (int t = 0; t < T; t++) { for (int i = 0; i < 3; i++) ids[t % 256][i] = new_edge(t); for (int i = 0; i < 3; i++) { E[ids[t % 256][i]].next = ids[t % 256][(i + 1) % 3]; E[ids[t % 256][i]].prev = ids[t % 256][(i + 2) % 3]; } }
    if (T > 256) die("T > 256");
    for (int t = 0; t < T; t++) for (int i = 0; i < 3; i++) {
        int bk = new_block(0, t); B[bk].in[0] = ids[t][i]; B[bk].out[0] = ids[(t + 1) % T][i]; E[ids[t][i]].cons = bk; E[ids[(t + 1) % T][i]].prod = bk;
    }
    if (docheck) check_all();
    long sweep = N2BAR; double tsum = 0; long tn = 0;
    for (long it = 0; it < (therm + meas) * sweep; it++) {
        update();
        if (it < therm * sweep) {
            if (tune) { tsum += N2(); if (++tn == 10 * sweep) { double dk = 0.5 * 2 * EPS * (tsum / tn - N2BAR); K4 += dk > 1 ? 1 : dk < -1 ? -1 : dk; tsum = 0; tn = 0; } }
            if (it == therm * sweep - 1) { printf("K %.6f\n", K4); if (getenv("THIN_EPS_MEAS")) EPS = atof(getenv("THIN_EPS_MEAS")); }
        } else if ((it - therm * sweep) % (sweep * every) == 0) {
            if (docheck) check_all();
            printf("P"); for (int t = 0; t < T; t++) printf(" %d", L[t]); printf("\nM %ld %ld\n", N2(), NBLK); fflush(stdout);
        }
    }
    if (therm == 0) printf("K %.6f\n", K4);
    if (docheck) check_all();
    printf("A %ld %ld %ld\n", TRIES, REGIONS, CHANGES);
    return 0;
}
