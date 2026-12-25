/*
 * toymodel_v16 S15 to S20: the causal-history engine of t16_causal.py (strict mode) in C, for tens of slices and 10^4 to 10^5 4-cubes.
 *
 * A history: T slices (closed cube complexes of S^3, cube and vertex labels global and persistent), joined by prism layers K_t x I, with a
 * sequence of np-bubble moves (each one 4-cube) turning K_t into K_{t+1}.  Strict conditions: slices regular (no two cubes share two squares),
 * no two 4-cubes of a step share more than one 3-cube, no move followed in its step by its exact inverse.
 *
 * Action (S14):  S = sum_t [ -k2t (V_t + 2 N_t) - 3 k2s N_t + k4 N_t ] + sum_moves [ k4 - k2s s_m ] + eps (N4 - N4bar)^2.
 * Updates as in t16_causal.py: straddle insert / delete of a move and its inverse across a slice, shift of a move across a slice, commute of
 * adjacent moves with disjoint vertex sets; insertion hits a configuration with probability |Aut_m| / (7 48 N).
 *
 * S16: with po = 1 the updates act on each step as a partial order: moves with disjoint vertex sets commute, so a 4D history is a step
 * modulo such commutations, and S15's list updates weighted each history by its number of orderings and could cancel or shift a move only
 * at the end of a list.  The po updates select a uniformly random maximal (minimal) move from flags kept up to date, with the ratio of the
 * numbers of extremal moves in the acceptance; strict rule at class level: no step holds a move with its exact inverse.  The k4 tuning is
 * clamped to at most 1 per window.
 *
 *   cc -O3 -march=native -o causal causal.c -lm
 *   ./causal T N4bar k2s k2t k4|- eps therm meas every nsrc smax seed [check]
 *
 * po = 1 (S16): updates on the step as a partial order (see below), which weight each 4D history once; po = 0: the S15 list updates.
 * k4 = "-": tune from 2; "~x": tune from x.
 *
 * Output: "K k4" after thermalization; per measurement "P N_0 .. N_{T-1}" (slice volumes) and "M N4 moves meandist"; at the end "A kind tries
 * accepted" and "S sigma P(sigma)", the return probability of a lazy walk on the dual graph of the 4D complex, averaged over measurements.
 * With check = 1 every measurement verifies: each step applied to K_t gives K_{t+1}; every slice a closed regular 3-manifold; the strict
 * conditions; the 4D dual graph 8-regular.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "cubical_tables.h"

/* ------------------------------------------------------------------ rng */
static uint64_t rs[4];
static inline uint64_t rotl(const uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) { const uint64_t r = rotl(rs[1] * 5, 7) * 9, t = rs[1] << 17; rs[2] ^= rs[0]; rs[3] ^= rs[1]; rs[1] ^= rs[2]; rs[0] ^= rs[3]; rs[2] ^= t; rs[3] = rotl(rs[3], 45); return r; }
static inline double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }
static inline int rint_(int n) { return (int)(runif() * n); }
static inline uint64_t hmix(uint64_t x) { x ^= x >> 33; x *= 0xff51afd7ed558ccdULL; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL; x ^= x >> 33; return x; }

/* ------------------------------------------------------------------ a hash map with 128-bit keys and 64-bit values */
typedef struct { uint64_t a, b; int64_t v; int st; } HE;
typedef struct { HE *t; size_t cap, full, tomb; } HMap;
static void hm_init(HMap *m, size_t cap) { m->t = calloc(cap, sizeof(HE)); m->cap = cap; m->full = m->tomb = 0; }
static void hm_free(HMap *m) { free(m->t); m->t = 0; }
static long hm_find(const HMap *m, uint64_t a, uint64_t b) {
    size_t mask = m->cap - 1, i = hmix(a ^ hmix(b)) & mask;
    for (;;) { const HE *e = &m->t[i]; if (e->st == 0) return -1; if (e->st == 1 && e->a == a && e->b == b) return (long)i; i = (i + 1) & mask; }
}
static void hm_rehash(HMap *m, size_t cap);
static long hm_slot(HMap *m, uint64_t a, uint64_t b) {          /* find or create (value 0) */
    if ((m->full + m->tomb + 1) * 10 > m->cap * 6) hm_rehash(m, m->full * 4 > m->cap ? m->cap * 2 : m->cap);
    size_t mask = m->cap - 1, i = hmix(a ^ hmix(b)) & mask; long tomb = -1;
    for (;;) {
        HE *e = &m->t[i];
        if (e->st == 0) { size_t j = tomb >= 0 ? (size_t)tomb : i; if (tomb >= 0) m->tomb--; m->t[j].a = a; m->t[j].b = b; m->t[j].v = 0; m->t[j].st = 1; m->full++; return (long)j; }
        if (e->st == 2 && tomb < 0) tomb = (long)i;
        if (e->st == 1 && e->a == a && e->b == b) return (long)i;
        i = (i + 1) & mask;
    }
}
static void hm_rehash(HMap *m, size_t cap) {
    HE *old = m->t; size_t oc = m->cap; m->t = calloc(cap, sizeof(HE)); m->cap = cap; m->full = m->tomb = 0;
    for (size_t i = 0; i < oc; i++) if (old[i].st == 1) { long j = hm_slot(m, old[i].a, old[i].b); m->t[j].v = old[i].v; }
    free(old);
}
static void hm_del_at(HMap *m, long j) { m->t[j].st = 2; m->full--; m->tomb++; }
static void hm_clear(HMap *m) { memset(m->t, 0, m->cap * sizeof(HE)); m->full = m->tomb = 0; }

static void sort4(int *v) { for (int i = 1; i < 4; i++) { int x = v[i], j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; } }
static void sqkey(const int *q, uint64_t *a, uint64_t *b) { int v[4] = {q[0], q[1], q[2], q[3]}; sort4(v); *a = ((uint64_t)(uint32_t)v[0] << 32) | (uint32_t)v[1]; *b = ((uint64_t)(uint32_t)v[2] << 32) | (uint32_t)v[3]; }
static inline uint64_t edkey(int a, int b) { if (a > b) { int t = a; a = b; b = t; } return ((uint64_t)(uint32_t)a << 32) | (uint32_t)b; }

/* ------------------------------------------------------------------ a slice */
typedef struct {
    HMap cub;          /* cube id -> local index */
    HMap sq;           /* square -> two cube ids (packed, id + 1, 0 = none) */
    HMap ed;           /* edge -> number of cubes */
    HMap vd;           /* vertex -> number of cubes */
    int (*lab)[8]; int *ids; int n, cap;
    long h2;           /* S39: sum over edges of (degree - 4)^2, the hinge term of BOOK_INSIGHTS 4B, kept up to date by sl_add and sl_remove */
} Slice;

static void sl_init(Slice *s) { hm_init(&s->cub, 64); hm_init(&s->sq, 256); hm_init(&s->ed, 256); hm_init(&s->vd, 64); s->cap = 64; s->n = 0; s->h2 = 0; s->lab = malloc(s->cap * sizeof(*s->lab)); s->ids = malloc(s->cap * sizeof(int)); }
static inline int sl_N(const Slice *s) { return s->n; }
static inline int sl_V(const Slice *s) { return (int)s->vd.full; }
static int *sl_lab(const Slice *s, int id) { long j = hm_find(&s->cub, (uint64_t)id, 0); return j < 0 ? 0 : s->lab[s->cub.t[j].v]; }
static void sq_pair(const Slice *s, const int *q, int *c0, int *c1) {
    uint64_t a, b; sqkey(q, &a, &b); long j = hm_find(&s->sq, a, b);
    if (j < 0) { *c0 = *c1 = -1; return; }
    int64_t v = s->sq.t[j].v; *c0 = (int)(v >> 32) - 1; *c1 = (int)(v & 0xffffffff) - 1;
}
static void sl_add(Slice *s, int id, const int *lab) {
    if (s->n == s->cap) { s->cap *= 2; s->lab = realloc(s->lab, s->cap * sizeof(*s->lab)); s->ids = realloc(s->ids, s->cap * sizeof(int)); }
    int li = s->n++; memcpy(s->lab[li], lab, 8 * sizeof(int)); s->ids[li] = id;
    long j = hm_slot(&s->cub, (uint64_t)id, 0); s->cub.t[j].v = li;
    for (int i = 0; i < 8; i++) { long k = hm_slot(&s->vd, (uint64_t)(uint32_t)lab[i], 0); s->vd.t[k].v++; }
    for (int f = 0; f < 6; f++) {
        int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
        long k = hm_slot(&s->sq, a, b); int64_t v = s->sq.t[k].v;
        if ((v >> 32) == 0) v |= (int64_t)(id + 1) << 32; else v |= (int64_t)(id + 1);
        s->sq.t[k].v = v;
    }
    for (int e = 0; e < 12; e++) { long k = hm_slot(&s->ed, edkey(lab[CE[e][0]], lab[CE[e][1]]), 0); long c = s->ed.t[k].v; s->h2 += (c + 1 - 4) * (c + 1 - 4) - (c > 0 ? (c - 4) * (c - 4) : 0); s->ed.t[k].v = c + 1; }
}
static void check_all(void);
static long hm_must(const HMap *m, uint64_t a, uint64_t b, const char *what, int id) {
    long k = hm_find(m, a, b); if (k < 0) { fprintf(stderr, "causal: sl_remove of cube %d: %s entry missing\n", id, what); abort(); } return k;
}
static void sl_remove(Slice *s, int id) {
    long j = hm_must(&s->cub, (uint64_t)id, 0, "cube", id); int li = (int)s->cub.t[j].v; hm_del_at(&s->cub, j);
    int lab[8]; memcpy(lab, s->lab[li], sizeof(lab));
    for (int i = 0; i < 8; i++) { long k = hm_must(&s->vd, (uint64_t)(uint32_t)lab[i], 0, "vertex", id); if (--s->vd.t[k].v == 0) hm_del_at(&s->vd, k); }
    for (int f = 0; f < 6; f++) {
        int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}; uint64_t a, b; sqkey(q, &a, &b);
        long k = hm_must(&s->sq, a, b, "square", id); int64_t v = s->sq.t[k].v; int c0 = (int)(v >> 32) - 1, c1 = (int)(v & 0xffffffff) - 1;
        if (c0 == id) { c0 = c1; c1 = -1; } else c1 = -1;
        if (c0 < 0) hm_del_at(&s->sq, k); else s->sq.t[k].v = ((int64_t)(c0 + 1) << 32) | (int64_t)(c1 + 1);
    }
    for (int e = 0; e < 12; e++) { long k = hm_must(&s->ed, edkey(lab[CE[e][0]], lab[CE[e][1]]), 0, "edge", id); long c = s->ed.t[k].v; s->h2 += (c > 1 ? (c - 1 - 4) * (c - 1 - 4) : 0) - (c - 4) * (c - 4); if (--s->ed.t[k].v == 0) hm_del_at(&s->ed, k); }
    int last = --s->n;
    if (li != last) { memcpy(s->lab[li], s->lab[last], 8 * sizeof(int)); s->ids[li] = s->ids[last]; long k = hm_find(&s->cub, (uint64_t)s->ids[li], 0); s->cub.t[k].v = li; }
}
static int vdeg(const Slice *s, int v) { long k = hm_find(&s->vd, (uint64_t)(uint32_t)v, 0); return k < 0 ? 0 : (int)s->vd.t[k].v; }
static int edeg(const Slice *s, int a, int b) { long k = hm_find(&s->ed, edkey(a, b), 0); return k < 0 ? 0 : (int)s->ed.t[k].v; }
static int has_sq(const Slice *s, const int *q) { uint64_t a, b; sqkey(q, &a, &b); return hm_find(&s->sq, a, b) >= 0; }

/* ------------------------------------------------------------------ moves */
typedef struct { int m, nr, nc, nv; int rid[8], cid[8]; int rlab[8][8], clab[8][8]; int vs[32]; char mx, mn; } Move;   /* mx, mn: maximal / minimal in its step (S16) */   /* vs: sorted vertex labels of the 4-cube */
static void move_vs(Move *mv) {
    int n = 0, v[128];
    for (int i = 0; i < mv->nr; i++) for (int l = 0; l < 8; l++) v[n++] = mv->rlab[i][l];
    for (int i = 0; i < mv->nc; i++) for (int l = 0; l < 8; l++) v[n++] = mv->clab[i][l];
    for (int i = 1; i < n; i++) { int x = v[i], j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; }
    int k = 0; for (int i = 0; i < n; i++) if (!k || v[i] != mv->vs[k - 1]) mv->vs[k++] = v[i];
    mv->nv = k;
}
/* S26 thin layers (CAUSAL_THIN = 1): every move of a step acts on the slice before it.  Two moves are independent when neither consumes
 * a cube the other creates and they consume no common cube; independent moves commute (each keeps the boundary squares of its own region,
 * new labels are fresh), so a thin step is a set.  In thin mode "disjoint" (commuting) means independent, and a step admits a move only
 * if it is independent of every move already there. */
static int THIN = 0;
static int independent(const Move *a, const Move *b) {
    for (int i = 0; i < a->nr; i++) { for (int j = 0; j < b->nc; j++) if (a->rid[i] == b->cid[j]) return 0; for (int j = 0; j < b->nr; j++) if (a->rid[i] == b->rid[j]) return 0; }
    for (int i = 0; i < b->nr; i++) for (int j = 0; j < a->nc; j++) if (b->rid[i] == a->cid[j]) return 0;
    return 1;
}
static int disjoint(const Move *a, const Move *b) {
    if (THIN) return independent(a, b);
    int i = 0, j = 0; while (i < a->nv && j < b->nv) { if (a->vs[i] == b->vs[j]) return 0; if (a->vs[i] < b->vs[j]) i++; else j++; } return 1;
}
static int NEXT_CUBE = 8, NEXT_VERTEX = 16;

/* match template m from cube id cid of slice s, anchor facet f0, labelling g; on success fill phi and assign (facet -> cube id) */
static int PHI[16], ASSIGN[8];
static int match(const Slice *s, int m, int cid, int f0, const int *g) {
    const Tmpl *T = &TM[m];
    int inC[8] = {0}; for (int i = 0; i < T->nc; i++) inC[T->C[i]] = 1;
    int local[8][8], used[8], nused = 0, stack[8], ns = 0;
    for (int i = 0; i < 16; i++) PHI[i] = -1;
    for (int i = 0; i < 8; i++) ASSIGN[i] = -1;
    const int *lab0 = sl_lab(s, cid);
    for (int l = 0; l < 8; l++) { PHI[FV[f0][l]] = lab0[g[l]]; local[f0][l] = lab0[g[l]]; }
    ASSIGN[f0] = cid; used[nused++] = cid; stack[ns++] = f0;
    while (ns) {
        int f = stack[--ns];
        for (int fc = 0; fc < 6; fc++) {
            int f2 = NEIGH[f][fc];
            if (!inC[f2] || ASSIGN[f2] >= 0) continue;
            int q[4], sq4D[4];
            for (int i = 0; i < 4; i++) { q[i] = local[f][CF[fc][i]]; sq4D[i] = FV[f][CF[fc][i]]; }
            int c0, c1; sq_pair(s, q, &c0, &c1);
            if (c0 < 0 || c1 < 0) return 0;
            int other = c0 == ASSIGN[f] ? c1 : c0;
            for (int i = 0; i < nused; i++) if (used[i] == other) return 0;
            const int *olab = sl_lab(s, other); int k2 = -1;
            uint64_t a, b; sqkey(q, &a, &b);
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
            for (int l2 = 0; l2 < 8; l2++) { int ok = 0; for (int i = 0; i < 8; i++) ok |= olab[i] == loc2[l2]; if (!ok) return 0; for (int i = 0; i < l2; i++) if (loc2[i] == loc2[l2]) return 0; }
            for (int l2 = 0; l2 < 8; l2++) { int w = FV[f2][l2]; if (PHI[w] >= 0 && PHI[w] != loc2[l2]) return 0; PHI[w] = loc2[l2]; local[f2][l2] = loc2[l2]; }
            ASSIGN[f2] = other; used[nused++] = other; stack[ns++] = f2;
        }
    }
    if (nused != T->nc) return 0;
    for (int i = 0; i < 16; i++) if (PHI[i] >= 0) for (int j = 0; j < i; j++) if (PHI[j] == PHI[i]) return 0;
    for (int i = 0; i < T->niv; i++) if (vdeg(s, PHI[T->IV[2 * i]]) != T->IV[2 * i + 1]) return 0;
    for (int i = 0; i < T->nie; i++) if (edeg(s, PHI[T->IE[3 * i]], PHI[T->IE[3 * i + 1]]) != T->IE[3 * i + 2]) return 0;
    for (int i = 0; i < T->none; i++) if (edeg(s, PHI[T->ONE[2 * i]], PHI[T->ONE[2 * i + 1]]) > 0) return 0;
    for (int i = 0; i < T->nons; i++) { int q[4] = {PHI[T->ONS[4 * i]], PHI[T->ONS[4 * i + 1]], PHI[T->ONS[4 * i + 2]], PHI[T->ONS[4 * i + 3]]}; if (has_sq(s, q)) return 0; }
    return 1;
}
static int propose_on(const Slice *s, Move *mv) {
    int m = 1 + rint_(7), cid = s->ids[rint_(s->n)];
    const Tmpl *T = &TM[m];
    int f0 = T->C[rint_(m)]; const int *g = SYMS[rint_(48)];
    if (!match(s, m, cid, f0, g)) return 0;
    int phi2[16]; memcpy(phi2, PHI, sizeof(phi2));
    for (int i = 0; i < T->nnv; i++) phi2[T->NV[i]] = NEXT_VERTEX++;
    mv->m = m; mv->nr = 0; mv->nc = 0;
    /* removed: sorted by id, as in t16_causal.py */
    int ids[8], k = 0; for (int f = 0; f < 8; f++) if (ASSIGN[f] >= 0) ids[k++] = ASSIGN[f];
    for (int i = 1; i < k; i++) { int x = ids[i], j = i - 1; while (j >= 0 && ids[j] > x) { ids[j + 1] = ids[j]; j--; } ids[j + 1] = x; }
    for (int i = 0; i < k; i++) { mv->rid[i] = ids[i]; memcpy(mv->rlab[i], sl_lab(s, ids[i]), 8 * sizeof(int)); }
    mv->nr = k;
    for (int i = 0; i < T->ncomp; i++) { int f = T->COMP[i]; mv->cid[i] = NEXT_CUBE++; for (int l = 0; l < 8; l++) mv->clab[i][l] = phi2[FV[f][l]]; }
    mv->nc = T->ncomp;
    move_vs(mv);
    return 1;
}
static void inverse_of(const Move *a, Move *b) {
    b->m = 8 - a->m; b->nr = a->nc; b->nc = a->nr;
    memcpy(b->rid, a->cid, sizeof(a->cid)); memcpy(b->rlab, a->clab, sizeof(a->clab));
    memcpy(b->cid, a->rid, sizeof(a->rid)); memcpy(b->clab, a->rlab, sizeof(a->rlab));
    memcpy(b->vs, a->vs, sizeof(a->vs)); b->nv = a->nv;
}
static void apply(Slice *s, const Move *mv, int inverse) {
    if (!inverse) { for (int i = 0; i < mv->nr; i++) sl_remove(s, mv->rid[i]); for (int i = 0; i < mv->nc; i++) sl_add(s, mv->cid[i], mv->clab[i]); }
    else { for (int i = 0; i < mv->nc; i++) sl_remove(s, mv->cid[i]); for (int i = 0; i < mv->nr; i++) sl_add(s, mv->rid[i], mv->rlab[i]); }
}
/* S26: a move may be applied only if the cubes it removes are present, the cubes it creates are new,
   and no square ends up on more than two cubes.  The square map holds two cubes per square, so applying
   a move that breaks this (possible once thin steps let moves be tried on more slices) corrupted it. */
static int can_apply(const Slice *s, const Move *mv, int inverse) {
    int nr = inverse ? mv->nc : mv->nr, nc = inverse ? mv->nr : mv->nc;
    const int *rid = inverse ? mv->cid : mv->rid, *cid = inverse ? mv->rid : mv->cid;
    const int (*clab)[8] = inverse ? mv->rlab : mv->clab;
    for (int i = 0; i < nr; i++) if (hm_find(&s->cub, (uint64_t)rid[i], 0) < 0) return 0;
    for (int i = 0; i < nc; i++) if (hm_find(&s->cub, (uint64_t)cid[i], 0) >= 0) return 0;
    for (int i = 0; i < nc; i++) for (int f = 0; f < 6; f++) {
        int q[4] = {clab[i][CF[f][0]], clab[i][CF[f][1]], clab[i][CF[f][2]], clab[i][CF[f][3]]}, c[2], occ = 0; sq_pair(s, q, &c[0], &c[1]);
        for (int k = 0; k < 2; k++) if (c[k] >= 0) { int gone = 0; for (int r = 0; r < nr; r++) gone |= rid[r] == c[k]; occ += !gone; }
        uint64_t a0, b0; sqkey(q, &a0, &b0);
        for (int j = 0; j < nc; j++) for (int g = 0; g < 6; g++) {
            int w[4] = {clab[j][CF[g][0]], clab[j][CF[g][1]], clab[j][CF[g][2]], clab[j][CF[g][3]]}; uint64_t a1, b1; sqkey(w, &a1, &b1);
            occ += a1 == a0 && b1 == b0;
        }
        if (occ > 2) return 0;
    }
    return 1;
}
static int try_apply(Slice *s, const Move *mv, int inverse) { if (!can_apply(s, mv, inverse)) return 0; apply(s, mv, inverse); return 1; }
static int is_inverse(const Move *a, const Move *b) {
    if (a->nr != b->nc || a->nc != b->nr) return 0;
    for (int i = 0; i < a->nr; i++) { int ok = 0; for (int j = 0; j < b->nc; j++) ok |= a->rid[i] == b->cid[j]; if (!ok) return 0; }
    for (int i = 0; i < a->nc; i++) { int ok = 0; for (int j = 0; j < b->nr; j++) ok |= a->cid[i] == b->rid[j]; if (!ok) return 0; }
    return 1;
}
static int shares_ok(const Move *earlier, const Move *later) {     /* the later consumes at most one cube the earlier created */
    int n = 0; for (int i = 0; i < later->nr; i++) for (int j = 0; j < earlier->nc; j++) n += later->rid[i] == earlier->cid[j];
    return n <= 1;
}
static int regular_at(const Slice *s, const int *ids, int n) {
    for (int t = 0; t < n; t++) {
        const int *lab = sl_lab(s, ids[t]); int nb[6];
        for (int f = 0; f < 6; f++) {
            int q[4] = {lab[CF[f][0]], lab[CF[f][1]], lab[CF[f][2]], lab[CF[f][3]]}, c0, c1; sq_pair(s, q, &c0, &c1);
            if (c0 < 0 || c1 < 0) return 0;
            nb[f] = c0 == ids[t] ? c1 : c0;
            if (nb[f] == ids[t]) return 0;
            for (int g = 0; g < f; g++) if (nb[g] == nb[f]) return 0;
        }
    }
    return 1;
}

/* ------------------------------------------------------------------ the history */
typedef struct { Move *mv; int n, cap, nmax, nmin; } Step;
static int T; static Slice *K; static Step *ST; static long NMOVES;
static double K2S, K2T, K4, EPS; static int N4BAR;
static const int SNEW[8] = {0, 18, 13, 9, 6, 3, 1, 0}, AUT[8] = {0, 48, 16, 12, 24, 12, 16, 48};

static long N4(void) { long n = NMOVES; for (int t = 0; t < T; t++) n += K[t].n; return n; }
static double DELTA = 0;   /* S20: extra coupling per prism 4-cube (slice cube), CAUSAL_DELTA; the counterpart of CDT's asymmetry between simplex types */
static double GH = 0;      /* S39 (BOOK_INSIGHTS 4B): + GH * sum over the edges of the slice of (degree - 4)^2, CAUSAL_G */
static double MU = 0, MU_N0 = 0;   /* S37 (BOOK_INSIGHTS 4A): the minisuperspace potential put in by hand, + MU * (N_t - n0)^(1/3) per slice (CAUSAL_MU; n0 = CAUSAL_MU_N0, default 0; n0 = 8 makes the minimal slice free); a positive control, not a local term */
static double slice_action(const Slice *s) { return -K2T * (sl_V(s) + 2.0 * s->n) - 3.0 * K2S * s->n + (K4 + DELTA) * s->n + (MU != 0 ? MU * cbrt((double)s->n - MU_N0) : 0.0) + (GH != 0 ? GH * (double)s->h2 : 0.0); }
static double move_cost(int m) { return K4 - K2S * SNEW[m]; }
/* S23: the conjugates of the couplings, one line per measurement: "X A NS SM N4" with A = sum_t (V_t + 2 N_t) (conjugate of -k2t),
 * NS = sum_t N_t (of delta; -3 k2s multiplies it too), SM = sum over moves of s_m (the action has -k2s SM), N4 (of k4) */
static void print_conjugates(void);
static long NMAX = 0;   /* S18: optional hard ceiling on N4 (CAUSAL_NMAX), for replicas with a weak volume constraint */
static double volterm(long n) { return (NMAX && n > NMAX) ? 1e30 : EPS * (double)(n - N4BAR) * (double)(n - N4BAR); }
static int disjoint(const Move *a, const Move *b);
static int calc_max(const Step *s, int i) { for (int j = i + 1; j < s->n; j++) if (!disjoint(&s->mv[i], &s->mv[j])) return 0; return 1; }
static int calc_min(const Step *s, int i) { for (int j = 0; j < i; j++) if (!disjoint(&s->mv[i], &s->mv[j])) return 0; return 1; }
static void set_flags(Step *s, int i, int mx, int mn) {
    s->nmax += mx - s->mv[i].mx; s->nmin += mn - s->mv[i].mn; s->mv[i].mx = (char)mx; s->mv[i].mn = (char)mn;
}
/* insert at the end (pos = n) or the start (pos = 0) only: the flags of the others change only where they share vertices with the new move */
static void step_insert(Step *s, int pos, const Move *m) {
    if (s->n == s->cap) { s->cap = s->cap ? 2 * s->cap : 8; s->mv = realloc(s->mv, s->cap * sizeof(Move)); }
    memmove(&s->mv[pos + 1], &s->mv[pos], (s->n - pos) * sizeof(Move)); s->mv[pos] = *m; s->n++;
    s->mv[pos].mx = s->mv[pos].mn = 0;
    set_flags(s, pos, calc_max(s, pos), calc_min(s, pos));
    for (int j = 0; j < s->n; j++) if (j != pos && !disjoint(&s->mv[j], &s->mv[pos])) set_flags(s, j, j > pos ? s->mv[j].mx : 0, j < pos ? s->mv[j].mn : 0);
}
static void step_erase(Step *s, int pos) {
    Move m = s->mv[pos]; set_flags(s, pos, 0, 0);
    memmove(&s->mv[pos], &s->mv[pos + 1], (s->n - pos - 1) * sizeof(Move)); s->n--;
    for (int j = 0; j < s->n; j++) if (!disjoint(&s->mv[j], &m)) set_flags(s, j, calc_max(s, j), calc_min(s, j));
}
/* number of maximal (minimal) moves after appending (prepending) m */
static int nmax_after_append(const Step *s, const Move *m) { int k = 0; for (int j = 0; j < s->n; j++) if (s->mv[j].mx && !disjoint(&s->mv[j], m)) k++; return s->nmax + 1 - k; }
static int nmin_after_prepend(const Step *s, const Move *m) { int k = 0; for (int j = 0; j < s->n; j++) if (s->mv[j].mn && !disjoint(&s->mv[j], m)) k++; return s->nmin + 1 - k; }
static int pick_max(const Step *s) { for (;;) { int i = rint_(s->n); if (s->mv[i].mx) return i; } }
static int pick_min(const Step *s) { for (;;) { int i = rint_(s->n); if (s->mv[i].mn) return i; } }
static void recompute_flags(Step *s) { s->nmax = s->nmin = 0; for (int i = 0; i < s->n; i++) { s->mv[i].mx = (char)calc_max(s, i); s->mv[i].mn = (char)calc_min(s, i); s->nmax += s->mv[i].mx; s->nmin += s->mv[i].mn; } }
static int ok_append(const Step *s, const Move *m) { for (int i = 0; i < s->n; i++) if (THIN ? !independent(&s->mv[i], m) : !shares_ok(&s->mv[i], m)) return 0; return 1; }
static int ok_prepend(const Step *s, const Move *m) { for (int i = 0; i < s->n; i++) if (THIN ? !independent(m, &s->mv[i]) : !shares_ok(m, &s->mv[i])) return 0; return 1; }

static long TRY[10], ACC[10];
static int straddle_insert(void) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv, inv;
    TRY[0]++;
    if (!propose_on(s, &mv)) return 0;
    if (ST[t].n && is_inverse(&ST[t].mv[ST[t].n - 1], &mv)) return 0;
    inverse_of(&mv, &inv);
    if (ST[u].n && is_inverse(&inv, &ST[u].mv[0])) return 0;
    int NK = s->n; double before = slice_action(s); long n4 = N4();
    if (!try_apply(s, &mv, 0)) return 0;
    if (!regular_at(s, mv.cid, mv.nc) || !ok_append(&ST[t], &mv) || !ok_prepend(&ST[u], &inv)) { apply(s, &mv, 1); return 0; }
    long n4b = n4 + (s->n - NK) + 2;
    double dS = slice_action(s) - before + move_cost(mv.m) + move_cost(8 - mv.m) + volterm(n4b) - volterm(n4);
    double logA = log(7.0 * 48.0 * NK / AUT[mv.m]) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[u], 0, &inv); NMOVES += 2; ACC[0]++; return 1; }
    apply(s, &mv, 1); return 0;
}
static int straddle_delete(void) {
    int t = rint_(T), u = (t + 1) % T;
    TRY[1]++;
    if (!ST[t].n || !ST[u].n || t == u) return 0;
    Move a = ST[t].mv[ST[t].n - 1], b = ST[u].mv[0];
    if (!is_inverse(&a, &b)) return 0;
    Slice *s = &K[u]; double before = slice_action(s); long n4 = N4(); int NK1 = s->n;
    if (!try_apply(s, &a, 1)) return 0;
    if (!regular_at(s, a.rid, a.nr)) { apply(s, &a, 0); return 0; }
    int NK = s->n; long n4b = n4 + (NK - NK1) - 2;
    double dS = slice_action(s) - before - move_cost(a.m) - move_cost(8 - a.m) + volterm(n4b) - volterm(n4);
    double logA = -log(7.0 * 48.0 * NK / AUT[a.m]) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_erase(&ST[t], ST[t].n - 1); step_erase(&ST[u], 0); NMOVES -= 2; ACC[1]++; return 1; }
    apply(s, &a, 0); return 0;
}
static int shift(int forward) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv;
    TRY[forward ? 2 : 3]++;
    if (forward) { if (!ST[u].n) return 0; mv = ST[u].mv[0]; if (ST[t].n && is_inverse(&ST[t].mv[ST[t].n - 1], &mv)) return 0; }
    else { if (!ST[t].n) return 0; mv = ST[t].mv[ST[t].n - 1]; if (ST[u].n && is_inverse(&mv, &ST[u].mv[0])) return 0; }
    if (t == u) return 0;
    double before = slice_action(s); long n4 = N4(); int N0 = s->n;
    if (!try_apply(s, &mv, !forward)) return 0;
    int ok = forward ? (regular_at(s, mv.cid, mv.nc) && ok_append(&ST[t], &mv)) : (regular_at(s, mv.rid, mv.nr) && ok_prepend(&ST[u], &mv));
    /* in the source step the move leaves; the remaining moves' pairwise sharing is unchanged */
    if (!ok) { apply(s, &mv, forward); return 0; }
    long n4b = n4 + (s->n - N0);
    double dS = slice_action(s) - before + volterm(n4b) - volterm(n4);
    if (dS <= 0 || runif() < exp(-dS)) {
        if (forward) { step_erase(&ST[u], 0); step_insert(&ST[t], ST[t].n, &mv); }
        else { step_erase(&ST[t], ST[t].n - 1); step_insert(&ST[u], 0, &mv); }
        ACC[forward ? 2 : 3]++; return 1;
    }
    apply(s, &mv, forward); return 0;
}
static int verts_disjoint(const Move *a, const Move *b) {
    int va[128], na = 0;
    for (int i = 0; i < a->nr; i++) for (int l = 0; l < 8; l++) va[na++] = a->rlab[i][l];
    for (int i = 0; i < a->nc; i++) for (int l = 0; l < 8; l++) va[na++] = a->clab[i][l];
    for (int i = 0; i < b->nr; i++) for (int l = 0; l < 8; l++) for (int j = 0; j < na; j++) if (va[j] == b->rlab[i][l]) return 0;
    for (int i = 0; i < b->nc; i++) for (int l = 0; l < 8; l++) for (int j = 0; j < na; j++) if (va[j] == b->clab[i][l]) return 0;
    return 1;
}
static int commute(void) {
    int t = rint_(T); Step *s = &ST[t];
    TRY[4]++;
    if (s->n < 2) return 0;
    int i = rint_(s->n - 1);
    if (!verts_disjoint(&s->mv[i], &s->mv[i + 1])) return 0;
    Move x = s->mv[i]; s->mv[i] = s->mv[i + 1]; s->mv[i + 1] = x;
    if ((i > 0 && is_inverse(&s->mv[i - 1], &s->mv[i])) || (i + 2 < s->n && is_inverse(&s->mv[i + 1], &s->mv[i + 2]))) {
        x = s->mv[i]; s->mv[i] = s->mv[i + 1]; s->mv[i + 1] = x; return 0;
    }
    ACC[4]++; return 1;
}

/* ------------------------------------------------------------------ S16: updates on the step as a partial order
 * Moves with disjoint vertex sets commute, so a step is a partial order (a trace), not a list.  A move is maximal in its step if it is
 * vertex-disjoint from every later move (it can be commuted to the end), minimal if disjoint from every earlier one.  These updates act on
 * any maximal or minimal move, chosen uniformly among the step's moves, and so act on the equivalence classes of histories under commutation;
 * the factors n_t / (n_u + 1) are the ratios of those selection probabilities.  The strict rule on inverse pairs is taken at class level: no
 * step contains a move together with its exact inverse. */
static int has_inverse(const Step *s, const Move *m) { for (int j = 0; j < s->n; j++) if (is_inverse(m, &s->mv[j]) || is_inverse(&s->mv[j], m)) return 1; return 0; }
/* Selection: a uniformly random maximal (minimal) move of the step, from the flags kept by step_insert / step_erase; the acceptance carries the
 * ratio of the numbers of maximal / minimal moves before and after. */
/* S18 multicanonical (Wang-Landau) bias in x = sqrt(sum_t N_t^2) / N4bar: when WLON, every update adds B(x_new) - B(x_old) to its action
 * change; S2 = sum_t N_t^2 is kept up to date by the updates that change slice volumes. */
static int WLON = 0, WLNB = 100; static double *WLB; static long S2;
static int wl_bin(long s2) { int b = (int)(sqrt((double)s2) / N4BAR * WLNB); return b < 0 ? 0 : b >= WLNB ? WLNB - 1 : b; }
static int WLLO = 0, WLHI = 1 << 30;   /* S38: CAUSAL_WL_RANGE = "lo hi": the walk is kept inside these bins (a move leaving them is refused), so that the histogram can become flat */
static double XBK = 0, XB0 = 0, XBA = 0, XBB = 0;   /* S38: CAUSAL_XBIAS = "k xa [xb]": a harmonic bias k (x - x0)^2 / 2 on x = sqrt(sum_t N_t^2) / N4bar (BOOK_INSIGHTS 4C).  With xb, the centre x0 moves from xa to xb over the first half of the measured sweeps and back over the second (thermalization at xa); each measurement prints "B x0 x" */
static double wl_d(long s2new) { if (!WLON) return 0.0; if (WLON == 2) { double xn = sqrt((double)s2new) / N4BAR - XB0, xo = sqrt((double)S2) / N4BAR - XB0; return 0.5 * XBK * (xn * xn - xo * xo); } int b = wl_bin(s2new); if (b < WLLO || b > WLHI) return 1e30; return WLB[b] - WLB[wl_bin(S2)]; }
static long sq_(long x) { return x * x; }
static int po_insert(void) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv, inv;
    TRY[0]++;
    if (t == u || !propose_on(s, &mv)) return 0;
    inverse_of(&mv, &inv);
    int NK = s->n; double before = slice_action(s); long n4 = N4();
    if (!try_apply(s, &mv, 0)) return 0;
    if (!regular_at(s, mv.cid, mv.nc) || !ok_append(&ST[t], &mv) || !ok_prepend(&ST[u], &inv)) { apply(s, &mv, 1); return 0; }
    long n4b = n4 + (s->n - NK) + 2;
    double dS = slice_action(s) - before + move_cost(mv.m) + move_cost(8 - mv.m) + volterm(n4b) - volterm(n4);
    long s2n = S2 + sq_(s->n) - sq_(NK); dS += wl_d(s2n);
    double logA = log(7.0 * 48.0 * NK / AUT[mv.m]) - log((double)nmax_after_append(&ST[t], &mv)) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[u], 0, &inv); NMOVES += 2; ACC[0]++; S2 = s2n; return 1; }
    apply(s, &mv, 1); return 0;
}
static int po_delete(void) {
    int t = rint_(T), u = (t + 1) % T;
    TRY[1]++;
    if (t == u || !ST[t].n || !ST[u].n) return 0;
    int i = pick_max(&ST[t]), j = -1;
    for (int k = 0; k < ST[u].n && j < 0; k++) if (ST[u].mv[k].mn && is_inverse(&ST[t].mv[i], &ST[u].mv[k])) j = k;
    if (j < 0) return 0;
    Move a = ST[t].mv[i]; int nmax = ST[t].nmax;
    Slice *s = &K[u]; double before = slice_action(s); long n4 = N4(); int NK1 = s->n;
    if (!try_apply(s, &a, 1)) return 0;
    if (!regular_at(s, a.rid, a.nr)) { apply(s, &a, 0); return 0; }
    int NK = s->n; long n4b = n4 + (NK - NK1) - 2;
    double dS = slice_action(s) - before - move_cost(a.m) - move_cost(8 - a.m) + volterm(n4b) - volterm(n4);
    long s2n = S2 + sq_(NK) - sq_(NK1); dS += wl_d(s2n);
    double logA = -log(7.0 * 48.0 * NK / AUT[a.m]) + log((double)nmax) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_erase(&ST[t], i); step_erase(&ST[u], j); NMOVES -= 2; ACC[1]++; S2 = s2n; return 1; }
    apply(s, &a, 0); return 0;
}
static long SHN; static double SHDS;   /* S20: shifts reaching the Metropolis step, and their summed |dS| */
static long FAILS[6];   /* shift rejections: empty, (unused), inverse in target step, regularity, sharing, Metropolis */
static int po_shift(int forward) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv; int idx;
    TRY[forward ? 2 : 3]++;
    if (t == u) return 0;
    double lsel;
    if (forward) { if (!ST[u].n) { FAILS[0]++; return 0; } idx = pick_min(&ST[u]); mv = ST[u].mv[idx]; if (has_inverse(&ST[t], &mv)) { FAILS[2]++; return 0; }
                   lsel = log((double)ST[u].nmin) - log((double)nmax_after_append(&ST[t], &mv)); }
    else { if (!ST[t].n) { FAILS[0]++; return 0; } idx = pick_max(&ST[t]); mv = ST[t].mv[idx]; if (has_inverse(&ST[u], &mv)) { FAILS[2]++; return 0; }
           lsel = log((double)ST[t].nmax) - log((double)nmin_after_prepend(&ST[u], &mv)); }
    double before = slice_action(s); long n4 = N4(); int N0 = s->n;
    if (!try_apply(s, &mv, !forward)) { FAILS[3]++; return 0; }
    int reg = forward ? regular_at(s, mv.cid, mv.nc) : regular_at(s, mv.rid, mv.nr);
    int ok = reg && (forward ? ok_append(&ST[t], &mv) : ok_prepend(&ST[u], &mv));
    if (!ok) { FAILS[reg ? 4 : 3]++; apply(s, &mv, forward); return 0; }
    long n4b = n4 + (s->n - N0);
    double dS = slice_action(s) - before + volterm(n4b) - volterm(n4);
    long s2n = S2 + sq_(s->n) - sq_(N0); dS += wl_d(s2n);
    SHN++; SHDS += fabs(dS);
    double logA = lsel - dS;
    if (logA >= 0 || runif() < exp(logA)) {
        S2 = s2n;
        if (forward) { step_erase(&ST[u], idx); step_insert(&ST[t], ST[t].n, &mv); }
        else { step_erase(&ST[t], idx); step_insert(&ST[u], 0, &mv); }
        ACC[forward ? 2 : 3]++; return 1;
    }
    FAILS[5]++; apply(s, &mv, forward); return 0;
}
static int PO = 0;

/* ------------------------------------------------------------------ S17: updates that move a spike
 * hop: delete a cancellable pair straddling slice u (a maximal in step u-1, its inverse b minimal in step u) and insert a fresh pair straddling
 *      slice u+1 or u-1, accepted together; the acceptance is the product of the deletion and insertion ratios (the reverse hop picks the
 *      new pair among the maximal moves of its step, the opposite direction, and proposes on slice u after the deletion).
 * reloc: an empty step repeats a slice unchanged.  Remove one such repeat (uniformly among the E empty steps) and repeat instead the slice at a
 *      uniformly random position of the remaining T - 1, with an empty step after the copy; E is unchanged, so the proposal is symmetric and
 *      the acceptance is exp(-dS).  Repeats of two minimal slices cost nothing, so a spike between them slides along time freely. */
static void sl_copy(Slice *d, const Slice *s) {
    const HMap *src[4] = {&s->cub, &s->sq, &s->ed, &s->vd}; HMap *dst[4] = {&d->cub, &d->sq, &d->ed, &d->vd};
    for (int k = 0; k < 4; k++) { *dst[k] = *src[k]; dst[k]->t = malloc(src[k]->cap * sizeof(HE)); memcpy(dst[k]->t, src[k]->t, src[k]->cap * sizeof(HE)); }
    d->n = s->n; d->cap = s->cap; d->h2 = s->h2; d->lab = malloc(s->cap * sizeof(*s->lab)); d->ids = malloc(s->cap * sizeof(int));
    memcpy(d->lab, s->lab, s->n * sizeof(*s->lab)); memcpy(d->ids, s->ids, s->n * sizeof(int));
}
static void sl_free(Slice *s) { hm_free(&s->cub); hm_free(&s->sq); hm_free(&s->ed); hm_free(&s->vd); free(s->lab); free(s->ids); }
static int po_hop(void) {
    int t = rint_(T), u = (t + 1) % T;
    TRY[5]++;
    if (T < 3 || !ST[t].n || !ST[u].n) return 0;
    int i = pick_max(&ST[t]), j = -1;
    for (int k = 0; k < ST[u].n && j < 0; k++) if (ST[u].mv[k].mn && is_inverse(&ST[t].mv[i], &ST[u].mv[k])) j = k;
    if (j < 0) return 0;
    Move a = ST[t].mv[i], b = ST[u].mv[j], mv, inv;
    int v = runif() < 0.5 ? (u + 1) % T : (u + T - 1) % T, s0 = (v + T - 1) % T;
    Slice *su = &K[u], *sv = &K[v];
    double before = slice_action(su) + slice_action(sv); long n4 = N4(); int nmaxt = ST[t].nmax, Nu0 = su->n, Nv0 = sv->n;
    if (!try_apply(su, &a, 1)) return 0;
    if (!regular_at(su, a.rid, a.nr)) { apply(su, &a, 0); return 0; }
    int Nu1 = su->n;
    step_erase(&ST[t], i); step_erase(&ST[u], j);
    int ok = propose_on(sv, &mv), m2 = 0;
    if (ok) {
        inverse_of(&mv, &inv);
        if (!try_apply(sv, &mv, 0)) ok = 0;
        else if (!regular_at(sv, mv.cid, mv.nc) || !ok_append(&ST[s0], &mv) || !ok_prepend(&ST[v], &inv)) { apply(sv, &mv, 1); ok = 0; }
        else m2 = nmax_after_append(&ST[s0], &mv);
    }
    if (ok) {
        long n4b = n4 + (su->n - Nu0) + (sv->n - Nv0);
        double dS = slice_action(su) + slice_action(sv) - before - move_cost(a.m) - move_cost(8 - a.m) + move_cost(mv.m) + move_cost(8 - mv.m)
                    + volterm(n4b) - volterm(n4);
        long s2n = S2 + sq_(su->n) - sq_(Nu0) + sq_(sv->n) - sq_(Nv0); dS += wl_d(s2n);
        double logA = -log(7.0 * 48.0 * Nu1 / AUT[a.m]) + log((double)nmaxt) + log(7.0 * 48.0 * Nv0 / AUT[mv.m]) - log((double)m2) - dS;
        if (logA >= 0 || runif() < exp(logA)) { step_insert(&ST[s0], ST[s0].n, &mv); step_insert(&ST[v], 0, &inv); ACC[5]++; S2 = s2n; return 1; }
        apply(sv, &mv, 1);
    }
    apply(su, &a, 0); step_insert(&ST[t], ST[t].n, &a); step_insert(&ST[u], 0, &b);
    return 0;
}

/* ------------------------------------------------------------------ S19: sliding a 4D bump to the neighbouring slice
 * A straddle pair -- a move a at the end of step t and its exact inverse b at the start of step t+1 -- is a 4D bump on slice t+1.  Pairs on
 * one slice that overlap (share vertices) form towers: a spike is such a tower, built by nested pairs, and no single pair of it can move.
 * slide(+1) moves a whole cluster -- the connected set (under vertex overlap) of pairs on slice u = t+1 that contains a seed pair -- to slice
 * u+1: the a's go to the end of step u, the b's to the start of step u+1, in their order; slice u loses the cluster, slice u+1 gains it.
 * slide(-1) is the time mirror (to slice t).  Conditions, which make the reverse slide act on the same cluster:
 *   forward:  A (the a's) upward closed in step t (no other move after a member overlaps it), B (the b's) isolated as a set in step u (no other
 *             move of step u overlaps a member), A disjoint from the other moves of step u;
 *   backward: A isolated as a set in step t, B downward closed in step u, B disjoint from the other moves of step t, and A disjoint from
 *             every move of step t-1 (the reverse slide grows its cluster there).
 * Selection: a seed uniformly among the maximal moves of step t; the cluster is picked with probability k / M (k of its moves maximal there),
 * and its reverse with k' / M' in the step that receives A, so the acceptance is (k / M) (M' / k') exp(-dS). */
#define CMAX 512
static void die(const char *msg);
static long SLFAIL[6];   /* cluster slides: seed without partner, closure / isolation fails, too big, regularity, sharing, Metropolis */
static int partner_in(const Step *s, const Move *a) { for (int k = 0; k < s->n; k++) if (is_inverse(a, &s->mv[k])) return k; return -1; }
static int slide(int dir) {
    int t = rint_(T), u = (t + 1) % T;
    TRY[dir > 0 ? 7 : 8]++;
    if (T < 3 || !ST[t].n || !ST[u].n) return 0;
    Step *St = &ST[t], *Su = &ST[u];
    int seed = pick_max(St), sp = partner_in(Su, &St->mv[seed]);
    if (sp < 0) { SLFAIL[0]++; return 0; }
    /* cluster: BFS over pairs (index in step t, index in step u) by vertex overlap of the a's */
    static int ia[CMAX], ib[CMAX]; static char inA[1 << 16], inB[1 << 16];
    if (St->n >= (1 << 16) || Su->n >= (1 << 16)) die("step too long");
    int n = 0; ia[n] = seed; ib[n] = sp; n++; inA[seed] = 1; inB[sp] = 1;
    int ok = 1;
    for (int q = 0; q < n && ok; q++)
        for (int k = 0; k < St->n && ok; k++) if (!inA[k] && !disjoint(&St->mv[k], &St->mv[ia[q]])) {
            int pk = partner_in(Su, &St->mv[k]);
            if (pk < 0) { ok = 0; break; }                       /* overlaps an unpaired move: handled as a closure failure */
            if (n == CMAX) { ok = -1; break; }
            ia[n] = k; ib[n] = pk; n++; inA[k] = 1; inB[pk] = 1;
        }
    /* closure and isolation conditions */
    if (ok == 1) {
        for (int q = 0; q < n && ok == 1; q++) {
            const Move *a = &St->mv[ia[q]], *b = &Su->mv[ib[q]];
            for (int k = 0; k < St->n && ok == 1; k++) if (!inA[k] && !disjoint(&St->mv[k], a)) { if (dir < 0 || k > ia[q]) ok = 0; }
            for (int k = 0; k < Su->n && ok == 1; k++) if (!inB[k] && !disjoint(&Su->mv[k], b)) { if (dir > 0 || k < ib[q]) ok = 0; }
        }
    }
    int kA = 0; for (int q = 0; q < n; q++) kA += St->mv[ia[q]].mx;
    for (int q = 0; q < n; q++) { inA[ia[q]] = 0; inB[ib[q]] = 0; }
    if (ok != 1) { SLFAIL[ok < 0 ? 2 : 1]++; return 0; }
    /* order the cluster by position (insertion sort on the a index; b's by their own index) */
    static Move A[CMAX], B[CMAX]; static int sa_[CMAX], sb_[CMAX];
    for (int q = 0; q < n; q++) { sa_[q] = ia[q]; sb_[q] = ib[q]; }
    for (int x = 1; x < n; x++) { int v = sa_[x], y = x - 1; while (y >= 0 && sa_[y] > v) { sa_[y + 1] = sa_[y]; y--; } sa_[y + 1] = v; }
    for (int x = 1; x < n; x++) { int v = sb_[x], y = x - 1; while (y >= 0 && sb_[y] > v) { sb_[y + 1] = sb_[y]; y--; } sb_[y + 1] = v; }
    for (int q = 0; q < n; q++) { A[q] = St->mv[sa_[q]]; B[q] = Su->mv[sb_[q]]; }
    int Mt = St->nmax;
    Step *sa = dir > 0 ? Su : &ST[(t + T - 1) % T];      /* receives A at its end */
    Step *sb = dir > 0 ? &ST[(u + 1) % T] : St;          /* receives B at its start */
    Slice *ks = &K[u], *kd = &K[dir > 0 ? (u + 1) % T : t];
    /* the disjointness needed for the reverse slide */
    for (int q = 0; q < n; q++) {
        if (dir > 0) { for (int k = 0; k < Su->n; k++) { int mem = 0; for (int r = 0; r < n; r++) mem |= sb_[r] == k; if (!mem && !disjoint(&Su->mv[k], &A[q])) { SLFAIL[1]++; return 0; } } }
        else { for (int k = 0; k < St->n; k++) { int mem = 0; for (int r = 0; r < n; r++) mem |= sa_[r] == k; if (!mem && !disjoint(&St->mv[k], &B[q])) { SLFAIL[1]++; return 0; } } }
        if (dir < 0) { for (int k = 0; k < sa->n; k++) if (!disjoint(&sa->mv[k], &A[q])) { SLFAIL[1]++; return 0; } }   /* the reverse grows its cluster in step t-1 */
    }
    double before = slice_action(ks) + slice_action(kd); long n4 = N4(); int Ns0 = ks->n, Nd0 = kd->n;
    /* slices: ks undoes the cluster (the b's in order), kd gains it (the a's in order) */
    int nb = 0, na = 0, reg = 1;
    for (; nb < n; nb++) { if (!try_apply(ks, &B[nb], 0)) { reg = 0; break; } if (!regular_at(ks, B[nb].cid, B[nb].nc)) { reg = 0; nb++; break; } }
    if (reg) for (; na < n; na++) {
        int have = 1; for (int i = 0; i < A[na].nr; i++) if (!sl_lab(kd, A[na].rid[i])) have = 0;
        if (!have) { reg = 0; break; }
        if (!try_apply(kd, &A[na], 0)) { reg = 0; break; } if (!regular_at(kd, A[na].cid, A[na].nc)) { reg = 0; na++; break; }
    }
    if (!reg) { SLFAIL[3]++; while (na > 0) apply(kd, &A[--na], 1); while (nb > 0) apply(ks, &B[--nb], 1); return 0; }
    /* steps: erase (highest index first), then check sharing and insert */
    for (int q = n - 1; q >= 0; q--) step_erase(St, sa_[q]);
    for (int q = n - 1; q >= 0; q--) step_erase(Su, sb_[q]);
    int sh = 1;
    for (int q = 0; q < n && sh; q++) sh = ok_append(sa, &A[q]) && !has_inverse(sa, &A[q]) && ok_prepend(sb, &B[q]) && !has_inverse(sb, &B[q]);
    if (sh) { for (int q = 0; q < n; q++) step_insert(sa, sa->n, &A[q]); for (int q = n - 1; q >= 0; q--) step_insert(sb, 0, &B[q]); }
    double logA = 0, dS = 0; long s2n = S2;
    if (sh) {
        int kA2 = 0; for (int q = 0; q < n; q++) kA2 += sa->mv[sa->n - n + q].mx;
        long n4b = n4 + (ks->n - Ns0) + (kd->n - Nd0);
        s2n = S2 + sq_(ks->n) - sq_(Ns0) + sq_(kd->n) - sq_(Nd0);
        dS = slice_action(ks) + slice_action(kd) - before + volterm(n4b) - volterm(n4) + wl_d(s2n);
        logA = log((double)kA) - log((double)Mt) - log((double)kA2) + log((double)sa->nmax) - dS;
        if (logA >= 0 || runif() < exp(logA)) { S2 = s2n; ACC[dir > 0 ? 7 : 8]++; return 1; }
        SLFAIL[5]++;
        for (int q = 0; q < n; q++) step_erase(sa, sa->n - 1);
        for (int q = 0; q < n; q++) step_erase(sb, 0);
    } else SLFAIL[4]++;
    /* restore the steps at the original positions (ascending, so the indices are right) and the slices */
    for (int q = 0; q < n; q++) { Move tmp = A[q]; Step *s0 = St; if (s0->n == s0->cap) { s0->cap = s0->cap ? 2 * s0->cap : 8; s0->mv = realloc(s0->mv, s0->cap * sizeof(Move)); }
        memmove(&s0->mv[sa_[q] + 1], &s0->mv[sa_[q]], (s0->n - sa_[q]) * sizeof(Move)); s0->mv[sa_[q]] = tmp; s0->n++; }
    for (int q = 0; q < n; q++) { Move tmp = B[q]; Step *s0 = Su; if (s0->n == s0->cap) { s0->cap = s0->cap ? 2 * s0->cap : 8; s0->mv = realloc(s0->mv, s0->cap * sizeof(Move)); }
        memmove(&s0->mv[sb_[q] + 1], &s0->mv[sb_[q]], (s0->n - sb_[q]) * sizeof(Move)); s0->mv[sb_[q]] = tmp; s0->n++; }
    recompute_flags(St); recompute_flags(Su);
    for (int q = n - 1; q >= 0; q--) apply(kd, &A[q], 1);
    for (int q = n - 1; q >= 0; q--) apply(ks, &B[q], 1);
    return 0;
}
static int reloc(void) {
    TRY[6]++;
    int E = 0, emp[256];
    for (int t = 0; t < T; t++) if (ST[t].n == 0) emp[E++] = t;
    if (!E || T < 3) return 0;
    int j = emp[rint_(E)], k = rint_(T - 1), src = k < j ? k : k + 1;
    long n4 = N4(), n4b = n4 + K[src].n - K[j].n;
    long s2n = S2 + sq_(K[src].n) - sq_(K[j].n);
    double dS = slice_action(&K[src]) - slice_action(&K[j]) + volterm(n4b) - volterm(n4) + wl_d(s2n);
    if (!(dS <= 0 || runif() < exp(-dS))) return 0;
    S2 = s2n;
    Slice cp; sl_copy(&cp, &K[src]);
    sl_free(&K[j]); free(ST[j].mv);
    memmove(&K[j], &K[j + 1], (T - 1 - j) * sizeof(Slice)); memmove(&ST[j], &ST[j + 1], (T - 1 - j) * sizeof(Step));
    memmove(&K[k + 1], &K[k], (T - 1 - k) * sizeof(Slice)); memmove(&ST[k + 1], &ST[k], (T - 1 - k) * sizeof(Step));
    K[k] = cp; memset(&ST[k], 0, sizeof(Step));
    ACC[6]++; return 1;
}

/* S28: the re-layering of two dependent 4-cubes (thin mode).  Move a of step t creates cubes J that move b of step u consumes.
   The same two 4-cubes fill the window between K_t and K_v in the other order of layers: b' first (consuming b's other cubes,
   creating b's cubes and J), then a' (consuming a's cubes and J, creating the rest of a's).  Only the middle slice changes.
   Found by the exhaustive window search of t16_window3.py; single shifts cannot do it, because each of the two moves blocks
   the other's shift.  Requires that b is the only move of step u depending on a (true of the reverse by construction). */
static long SWFAIL[6];   /* no unique dependent, empty side, not a bubble move, sharing, slice irregular, Metropolis */
static int legal_on(const Slice *s, const Move *mv) {
    for (int i = 0; i < mv->nr; i++) if (!sl_lab(s, mv->rid[i])) return 0;
    const Tmpl *Tm = &TM[mv->nr];
    for (int c = 0; c < Tm->nc; c++) for (int gi = 0; gi < 48; gi++) {
        if (!match(s, mv->nr, mv->rid[0], Tm->C[c], SYMS[gi])) continue;
        int ok = 1;
        for (int f = 0; f < 8 && ok; f++) if (ASSIGN[f] >= 0) { int in = 0; for (int i = 0; i < mv->nr; i++) in |= mv->rid[i] == ASSIGN[f]; ok = in; }
        if (!ok) continue;
        if (Tm->ncomp != mv->nc) continue;
        /* the created cubes are the template's complement: each complement facet's known labels lie in a distinct created cube */
        int used[8] = {0};
        for (int i = 0; i < Tm->ncomp && ok; i++) {
            int f = Tm->COMP[i], hit = -1;
            for (int c2 = 0; c2 < mv->nc && hit < 0; c2++) if (!used[c2]) {
                int all = 1;
                for (int l = 0; l < 8 && all; l++) { int w = PHI[FV[f][l]]; if (w < 0) continue; int in = 0; for (int x = 0; x < 8; x++) in |= mv->clab[c2][x] == w; all = in; }
                if (all) hit = c2;
            }
            if (hit < 0) ok = 0; else used[hit] = 1;
        }
        if (!ok) continue;
        /* vertices of the created cubes outside the consumed ones must be new to the slice */
        for (int c2 = 0; c2 < mv->nc && ok; c2++) for (int x = 0; x < 8 && ok; x++) {
            int w = mv->clab[c2][x], in = 0;
            for (int i = 0; i < mv->nr && !in; i++) for (int l = 0; l < 8; l++) if (mv->rlab[i][l] == w) { in = 1; break; }
            if (!in && vdeg(s, w) > 0) ok = 0;
        }
        if (ok) return 1;
    }
    return 0;
}
static void sort_removed(Move *mv) {
    for (int i = 1; i < mv->nr; i++) for (int j = i; j > 0 && mv->rid[j - 1] > mv->rid[j]; j--) {
        int x = mv->rid[j]; mv->rid[j] = mv->rid[j - 1]; mv->rid[j - 1] = x;
        int tmp[8]; memcpy(tmp, mv->rlab[j], sizeof(tmp)); memcpy(mv->rlab[j], mv->rlab[j - 1], sizeof(tmp)); memcpy(mv->rlab[j - 1], tmp, sizeof(tmp));
    }
}
static int relayer(void) {
    int t = rint_(T), u = (t + 1) % T; TRY[9]++;
    if (t == u || !ST[t].n || !ST[u].n) return 0;
    int i = rint_(ST[t].n), j = -1, nd = 0; Move a = ST[t].mv[i];
    for (int k = 0; k < ST[u].n; k++) { const Move *x = &ST[u].mv[k]; int dep = 0; for (int p = 0; p < x->nr && !dep; p++) for (int q = 0; q < a.nc; q++) if (x->rid[p] == a.cid[q]) { dep = 1; break; } if (dep) { nd++; j = k; } }
    if (nd != 1) { SWFAIL[0]++; return 0; }
    Move b = ST[u].mv[j], bp, ap; memset(&bp, 0, sizeof(bp)); memset(&ap, 0, sizeof(ap));
    int inJ[8] = {0};
    for (int q = 0; q < a.nc; q++) for (int p = 0; p < b.nr; p++) if (b.rid[p] == a.cid[q]) inJ[q] = 1;
    for (int p = 0; p < b.nr; p++) { int shared = 0; for (int q = 0; q < a.nc; q++) shared |= b.rid[p] == a.cid[q]; if (!shared) { bp.rid[bp.nr] = b.rid[p]; memcpy(bp.rlab[bp.nr++], b.rlab[p], 8 * sizeof(int)); } }
    for (int p = 0; p < b.nc; p++) { bp.cid[bp.nc] = b.cid[p]; memcpy(bp.clab[bp.nc++], b.clab[p], 8 * sizeof(int)); }
    for (int p = 0; p < a.nr; p++) { ap.rid[ap.nr] = a.rid[p]; memcpy(ap.rlab[ap.nr++], a.rlab[p], 8 * sizeof(int)); }
    for (int q = 0; q < a.nc; q++) {
        if (inJ[q]) { if (bp.nc == 8 || ap.nr == 8) { SWFAIL[1]++; return 0; }
                      bp.cid[bp.nc] = a.cid[q]; memcpy(bp.clab[bp.nc++], a.clab[q], 8 * sizeof(int)); ap.rid[ap.nr] = a.cid[q]; memcpy(ap.rlab[ap.nr++], a.clab[q], 8 * sizeof(int)); }
        else { ap.cid[ap.nc] = a.cid[q]; memcpy(ap.clab[ap.nc++], a.clab[q], 8 * sizeof(int)); }
    }
    if (!bp.nr || !ap.nc || bp.nr + bp.nc != 8 || ap.nr + ap.nc != 8) { SWFAIL[1]++; return 0; }
    bp.m = bp.nr; ap.m = ap.nr; sort_removed(&bp); sort_removed(&ap); move_vs(&bp); move_vs(&ap);
    Slice *kt = &K[t], *ku = &K[u];
    /* the same conditions on both sides of the update, so that it is its own reverse */
    if (!legal_on(kt, &a) || !legal_on(ku, &b) || !legal_on(kt, &bp)) { SWFAIL[2]++; return 0; }
    for (int k = 0; k < ST[t].n; k++) if (k != i && !independent(&ST[t].mv[k], &bp)) { SWFAIL[3]++; return 0; }
    for (int k = 0; k < ST[u].n; k++) if (k != j && !independent(&ap, &ST[u].mv[k])) { SWFAIL[3]++; return 0; }
    double before = slice_action(ku); long n4 = N4(); int Nu0 = ku->n;
    if (!try_apply(ku, &a, 1)) { SWFAIL[4]++; return 0; }
    if (!try_apply(ku, &bp, 0)) { apply(ku, &a, 0); SWFAIL[4]++; return 0; }
    if (!regular_at(ku, bp.cid, bp.nc) || !regular_at(ku, a.rid, a.nr) || !legal_on(ku, &ap)) { apply(ku, &bp, 1); apply(ku, &a, 0); SWFAIL[4]++; return 0; }
    long n4b = n4 + (ku->n - Nu0);
    double dS = slice_action(ku) - before - move_cost(a.m) - move_cost(b.m) + move_cost(ap.m) + move_cost(bp.m) + volterm(n4b) - volterm(n4);
    long s2n = S2 + sq_(ku->n) - sq_(Nu0); dS += wl_d(s2n);
    if (dS <= 0 || runif() < exp(-dS)) {
        step_erase(&ST[t], i); step_insert(&ST[t], ST[t].n, &bp); step_erase(&ST[u], j); step_insert(&ST[u], 0, &ap);
        S2 = s2n; ACC[9]++; return 1;
    }
    apply(ku, &bp, 1); apply(ku, &a, 0); SWFAIL[5]++; return 0;
}
/* S38: towers (thin mode).  A move a in step t and its inverse L steps later, with a applied to the L slices in between: the
   coherent way to change the volume of several consecutive slices at once.  Pairs in adjacent steps (L = 1) are po_insert and
   po_delete; single shifts can lengthen a tower only one step at a time, each at the cost of a shift.  Insertion: propose a on
   the first slice (as po_insert does), require it to be independent of every move of the steps it passes and applicable, with
   regular result, on every slice.  Deletion: pick a move of step t, require its inverse in step t + L and the same conditions.
   L is drawn uniformly from 2 .. TWMAX in both directions. */
static int legal_on(const Slice *s, const Move *mv);
#define TWMAX 10
static long TWT[2], TWA[2], TWF[4];   /* tries and acceptances (insert, delete); failures: geometry, a step in between, inverse not found, Metropolis */
static int tower_len(void) { int lm = T - 1 < TWMAX ? T - 1 : TWMAX; return lm < 2 ? 0 : 2 + rint_(lm - 1); }
static int tower_insert(void) {
    int t = rint_(T), L = tower_len(); TWT[0]++;
    if (!L) return 0;
    int us[TWMAX], N0[TWMAX]; for (int j = 0; j < L; j++) us[j] = (t + 1 + j) % T;
    Move mv, inv; if (!propose_on(&K[us[0]], &mv)) { TWF[0]++; return 0; }
    inverse_of(&mv, &inv);
    if (!ok_append(&ST[t], &mv) || !ok_prepend(&ST[us[L - 1]], &inv)) { TWF[1]++; return 0; }
    for (int j = 0; j < L - 1; j++) for (int k = 0; k < ST[us[j]].n; k++) if (!independent(&mv, &ST[us[j]].mv[k])) { TWF[1]++; return 0; }
    double before = 0; long n4 = N4(), s2n = S2; int done = 0, ok = 1;
    for (int j = 0; j < L; j++) before += slice_action(&K[us[j]]);
    for (int j = 0; j < L && ok; j++) {
        N0[j] = K[us[j]].n;
        if (!try_apply(&K[us[j]], &mv, 0)) { ok = 0; break; }
        done = j + 1;
        if (!regular_at(&K[us[j]], mv.cid, mv.nc)) ok = 0;
    }
    if (!ok) { for (int j = 0; j < done; j++) apply(&K[us[j]], &mv, 1); TWF[0]++; return 0; }
    double after = 0; long dn = 0;
    for (int j = 0; j < L; j++) { after += slice_action(&K[us[j]]); dn += K[us[j]].n - N0[j]; s2n += sq_(K[us[j]].n) - sq_(N0[j]); }
    long n4b = n4 + dn + 2;
    double dS = after - before + move_cost(mv.m) + move_cost(8 - mv.m) + volterm(n4b) - volterm(n4) + wl_d(s2n);
    double logA = log(7.0 * 48.0 * N0[0] / AUT[mv.m]) - log((double)nmax_after_append(&ST[t], &mv)) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[us[L - 1]], 0, &inv); NMOVES += 2; S2 = s2n; TWA[0]++; return 1; }
    for (int j = 0; j < L; j++) apply(&K[us[j]], &mv, 1);
    TWF[3]++; return 0;
}
static int tower_delete(void) {
    int t = rint_(T), L = tower_len(); TWT[1]++;
    if (!L || !ST[t].n) return 0;
    int us[TWMAX], N1[TWMAX]; for (int j = 0; j < L; j++) us[j] = (t + 1 + j) % T;
    if (!ST[us[L - 1]].n) { TWF[2]++; return 0; }
    int i = pick_max(&ST[t]), jj = -1; Step *last = &ST[us[L - 1]];
    for (int k = 0; k < last->n && jj < 0; k++) if (last->mv[k].mn && is_inverse(&ST[t].mv[i], &last->mv[k])) jj = k;
    if (jj < 0) { TWF[2]++; return 0; }
    Move a = ST[t].mv[i]; int nmax = ST[t].nmax;
    for (int j = 0; j < L - 1; j++) for (int k = 0; k < ST[us[j]].n; k++) if (!independent(&a, &ST[us[j]].mv[k])) { TWF[1]++; return 0; }
    double before = 0; long n4 = N4(), s2n = S2; int done = 0, ok = 1;
    for (int j = 0; j < L; j++) before += slice_action(&K[us[j]]);
    for (int j = 0; j < L && ok; j++) {
        N1[j] = K[us[j]].n;
        if (!try_apply(&K[us[j]], &a, 1)) { ok = 0; break; }
        done = j + 1;
        if (!regular_at(&K[us[j]], a.rid, a.nr)) ok = 0;
    }
    if (!ok) { for (int j = 0; j < done; j++) apply(&K[us[j]], &a, 0); TWF[0]++; return 0; }
    if (!legal_on(&K[us[0]], &a)) { for (int j = 0; j < L; j++) apply(&K[us[j]], &a, 0); TWF[0]++; return 0; }   /* only towers that tower_insert could propose */
    double after = 0; long dn = 0;
    for (int j = 0; j < L; j++) { after += slice_action(&K[us[j]]); dn += K[us[j]].n - N1[j]; s2n += sq_(K[us[j]].n) - sq_(N1[j]); }
    long n4b = n4 + dn - 2;
    double dS = after - before - move_cost(a.m) - move_cost(8 - a.m) + volterm(n4b) - volterm(n4) + wl_d(s2n);
    double logA = -log(7.0 * 48.0 * K[us[0]].n / AUT[a.m]) + log((double)nmax) - dS;
    if (logA >= 0 || runif() < exp(logA)) { step_erase(&ST[t], i); step_erase(last, jj); NMOVES -= 2; S2 = s2n; TWA[1]++; return 1; }
    for (int j = 0; j < L; j++) apply(&K[us[j]], &a, 0);
    TWF[3]++; return 0;
}
static void update(void) {
    double r = runif();
    if (PO == 8) { if (r < 0.14) po_insert(); else if (r < 0.28) po_delete(); else if (r < 0.34) tower_insert(); else if (r < 0.40) tower_delete(); else if (r < 0.5) po_shift(1); else if (r < 0.6) po_shift(0); else if (r < 0.7) po_hop(); else if (r < 0.72) reloc(); else if (r < 0.86) slide(1); else slide(-1); return; }
    if (PO == 7) { if (r < 0.2) po_insert(); else if (r < 0.4) po_delete(); else if (r < 0.5) po_shift(1); else if (r < 0.6) po_shift(0); else if (r < 0.68) po_hop(); else if (r < 0.70) reloc(); else if (r < 0.79) slide(1); else if (r < 0.88) slide(-1); else relayer(); return; }
    if (PO == 1) { if (r < 0.3) po_insert(); else if (r < 0.6) po_delete(); else if (r < 0.8) po_shift(1); else po_shift(0); return; }
    if (PO == 3) { if (r < 0.25) po_insert(); else if (r < 0.5) po_delete(); else if (r < 0.63) po_shift(1); else if (r < 0.76) po_shift(0); else if (r < 0.97) po_hop(); else reloc(); return; }
    if (PO == 5) { if (r < 0.2) po_insert(); else if (r < 0.4) po_delete(); else if (r < 0.5) po_shift(1); else if (r < 0.6) po_shift(0); else if (r < 0.7) po_hop(); else if (r < 0.72) reloc(); else if (r < 0.86) slide(1); else slide(-1); return; }
    if (PO == 6) { if (r < 0.1) po_insert(); else if (r < 0.2) po_delete(); else if (r < 0.25) po_shift(1); else if (r < 0.3) po_shift(0); else if (r < 0.35) po_hop(); else if (r < 0.4) reloc(); else if (r < 0.7) slide(1); else slide(-1); return; }   /* another mix */
    if (PO == 4) { if (r < 0.15) po_insert(); else if (r < 0.3) po_delete(); else if (r < 0.4) po_shift(1); else if (r < 0.5) po_shift(0); else if (r < 0.85) po_hop(); else reloc(); return; }
    if (PO == 2) { if (r < 0.1) po_insert(); else if (r < 0.2) po_delete(); else if (r < 0.6) po_shift(1); else po_shift(0); return; }   /* another mix: same equilibrium if each update is balanced */
    if (r < 0.25) straddle_insert(); else if (r < 0.5) straddle_delete(); else if (r < 0.65) shift(1); else if (r < 0.8) shift(0); else commute();
}

/* ------------------------------------------------------------------ checks */
static void die(const char *m) { fprintf(stderr, "check failed: %s\n", m); exit(1); }
static void check_slice(const Slice *s) {
    for (size_t j = 0; j < s->sq.cap; j++) if (s->sq.t[j].st == 1) { int64_t v = s->sq.t[j].v; if ((v >> 32) == 0 || (v & 0xffffffff) == 0) die("square not in two cubes"); }
    long F = (long)s->sq.full, E = (long)s->ed.full;
    if (sl_V(s) - E + F - s->n != 0 || F != 3L * s->n) die("Euler characteristic");
    /* vertex links: edges at v - squares at v + cubes at v = 2 */
    HMap ne, ns; hm_init(&ne, 1024); hm_init(&ns, 1024);
    for (size_t j = 0; j < s->ed.cap; j++) if (s->ed.t[j].st == 1) { uint64_t k = s->ed.t[j].a; hm_slot(&ne, k >> 32, 0); ne.t[hm_find(&ne, k >> 32, 0)].v++; hm_slot(&ne, k & 0xffffffff, 0); ne.t[hm_find(&ne, k & 0xffffffff, 0)].v++; }
    for (size_t j = 0; j < s->sq.cap; j++) if (s->sq.t[j].st == 1) { uint64_t v4[4] = {s->sq.t[j].a >> 32, s->sq.t[j].a & 0xffffffff, s->sq.t[j].b >> 32, s->sq.t[j].b & 0xffffffff}; for (int i = 0; i < 4; i++) { hm_slot(&ns, v4[i], 0); ns.t[hm_find(&ns, v4[i], 0)].v++; } }
    for (size_t j = 0; j < s->vd.cap; j++) if (s->vd.t[j].st == 1) {
        uint64_t v = s->vd.t[j].a; long a = hm_find(&ne, v, 0), b = hm_find(&ns, v, 0);
        if (ne.t[a].v - ns.t[b].v + s->vd.t[j].v != 2) die("vertex link not a sphere");
    }
    hm_free(&ne); hm_free(&ns);
    if (!regular_at(s, s->ids, s->n)) die("slice not regular");
    { long h = 0; for (size_t j = 0; j < s->ed.cap; j++) if (s->ed.t[j].st == 1) { long c = s->ed.t[j].v; h += (c - 4) * (c - 4); } if (h != s->h2) die("hinge sum bookkeeping"); }
}
static void check_all(void) {
    long nm = 0;
    for (int t = 0; t < T; t++) {
        check_slice(&K[t]);
        /* apply step t to a copy of K_t's cube set and compare with K_{t+1} */
        HMap cur; hm_init(&cur, 4096);
        for (int i = 0; i < K[t].n; i++) { long j = hm_slot(&cur, (uint64_t)K[t].ids[i], 0); cur.t[j].v = i; }
        for (int k = 0; k < ST[t].n; k++) {
            const Move *mv = &ST[t].mv[k];
            for (int i = 0; i < mv->nr; i++) { long j = hm_find(&cur, (uint64_t)mv->rid[i], 0); if (j < 0) die("step removes a missing cube"); hm_del_at(&cur, j); }
            for (int i = 0; i < mv->nc; i++) { if (hm_find(&cur, (uint64_t)mv->cid[i], 0) >= 0) die("step creates an existing cube"); hm_slot(&cur, (uint64_t)mv->cid[i], 0); }
            for (int i = 0; i < k; i++) if (!shares_ok(&ST[t].mv[i], mv)) die("two 4-cubes of a step share two 3-cubes");
            if (k > 0 && is_inverse(&ST[t].mv[k - 1], mv)) die("degenerate pair");
            if (PO) for (int i = 0; i < k; i++) if (is_inverse(&ST[t].mv[i], mv) || is_inverse(mv, &ST[t].mv[i])) die("inverse pair in a step");
            if (THIN) for (int i = 0; i < k; i++) if (!independent(&ST[t].mv[i], mv)) die("thin step holds dependent moves");
        }
        { int a = 0, b = 0; for (int k = 0; k < ST[t].n; k++) { if (ST[t].mv[k].mx != calc_max(&ST[t], k) || ST[t].mv[k].mn != calc_min(&ST[t], k)) die("extremal flags"); a += ST[t].mv[k].mx; b += ST[t].mv[k].mn; } if (a != ST[t].nmax || b != ST[t].nmin) die("extremal counts"); }
        const Slice *nx = &K[(t + 1) % T];
        if ((int)cur.full != nx->n) die("step does not reach the next slice (count)");
        for (int i = 0; i < nx->n; i++) if (hm_find(&cur, (uint64_t)nx->ids[i], 0) < 0) die("step does not reach the next slice");
        hm_free(&cur);
        nm += ST[t].n;
    }
    if (nm != NMOVES) die("move count");
}

/* ------------------------------------------------------------------ the 4D dual graph */
static int *ADJ; static long NNODE, ADJCAP;
static void build_dual(void) {
    long base[256], mbase[256], nn = 0;
    for (int t = 0; t < T; t++) { base[t] = nn; nn += K[t].n; }
    for (int t = 0; t < T; t++) { mbase[t] = nn; nn += ST[t].n; }
    NNODE = nn;
    if (nn * 8 > ADJCAP) { ADJCAP = nn * 8 * 2; ADJ = realloc(ADJ, ADJCAP * sizeof(int)); }
    int *deg = calloc(nn, sizeof(int));
#define LINK(x, y) do { long _x = (x), _y = (y); ADJ[_x * 8 + deg[_x]++] = (int)_y; ADJ[_y * 8 + deg[_y]++] = (int)_x; } while (0)
    for (int t = 0; t < T; t++) {
        Slice *s = &K[t];
        for (size_t j = 0; j < s->sq.cap; j++) if (s->sq.t[j].st == 1) {
            int64_t v = s->sq.t[j].v; int a = (int)(v >> 32) - 1, b = (int)(v & 0xffffffff) - 1;
            long la = s->cub.t[hm_find(&s->cub, (uint64_t)a, 0)].v, lb = s->cub.t[hm_find(&s->cub, (uint64_t)b, 0)].v;
            LINK(base[t] + la, base[t] + lb);
        }
    }
    HMap own; hm_init(&own, 4096);
    for (int t = 0; t < T; t++) {
        hm_clear(&own);
        for (int i = 0; i < K[t].n; i++) { long j = hm_slot(&own, (uint64_t)K[t].ids[i], 0); own.t[j].v = base[t] + i; }
        for (int k = 0; k < ST[t].n; k++) {
            const Move *mv = &ST[t].mv[k]; long node = mbase[t] + k;
            for (int i = 0; i < mv->nr; i++) { long j = hm_find(&own, (uint64_t)mv->rid[i], 0); LINK(node, own.t[j].v); hm_del_at(&own, j); }
            for (int i = 0; i < mv->nc; i++) { long j = hm_slot(&own, (uint64_t)mv->cid[i], 0); own.t[j].v = node; }
        }
        int u = (t + 1) % T; Slice *s = &K[u];
        for (int i = 0; i < s->n; i++) { long j = hm_find(&own, (uint64_t)s->ids[i], 0); LINK(own.t[j].v, base[u] + i); }
    }
    hm_free(&own);
    for (long i = 0; i < nn; i++) if (deg[i] != 8) die("4D dual graph not 8-regular");
    free(deg);
}
static double *PW, *PW2, *SPEC; static int SPECN; static long PWCAP;
static void spectral(int smax, int nsrc) {
    if (NNODE > PWCAP) { PWCAP = NNODE * 2; PW = realloc(PW, PWCAP * sizeof(double)); PW2 = realloc(PW2, PWCAP * sizeof(double)); }
    for (int r = 0; r < nsrc; r++) {
        long src = (long)(runif() * NNODE);
        memset(PW, 0, NNODE * sizeof(double)); PW[src] = 1;
        for (int s = 1; s <= smax; s++) {
            for (long i = 0; i < NNODE; i++) PW2[i] = 0.5 * PW[i];
            for (long i = 0; i < NNODE; i++) { double p = PW[i]; if (p == 0) continue; p /= 16.0; for (int k = 0; k < 8; k++) PW2[ADJ[i * 8 + k]] += p; }
            double *x = PW; PW = PW2; PW2 = x;
            SPEC[s] += PW[src] / nsrc;
        }
    }
    SPECN++;
}
static double mean_dist(int nsrc) {
    int *d = malloc(NNODE * sizeof(int)); long *q = malloc(NNODE * sizeof(long)); double tot = 0;
    for (int r = 0; r < nsrc; r++) {
        for (long i = 0; i < NNODE; i++) d[i] = -1;
        long src = (long)(runif() * NNODE), h = 0, tl = 0; double s = 0; q[tl++] = src; d[src] = 0;
        while (h < tl) { long x = q[h++]; s += d[x]; for (int k = 0; k < 8; k++) { long y = ADJ[x * 8 + k]; if (d[y] < 0) { d[y] = d[x] + 1; q[tl++] = y; } } }
        tot += s / tl / nsrc;
    }
    free(d); free(q); return tot;
}

/* S36: the intrinsic geometry of single slices (CAUSAL_SLICEDIM=1).  For every slice, on its dual graph (cubes joined across
   squares, 6-regular): the mean distance from a random cube to all cubes (binned by slice size, quarter-octaves: its growth
   with size gives the Hausdorff dimension) and, for slices of 64 cubes or more, the return probability of a lazy random walk
   (binned by octave: its decay gives the spectral dimension). */
#define SD_BINS 64
#define SD_SMAX 80
static double SD_N[SD_BINS], SD_R[SD_BINS], SD_RMAX[SD_BINS]; static long SD_C[SD_BINS];
static double SD_P[16][SD_SMAX + 1]; static long SD_PC[16];
static void slice_dims(void) {
    static int *adj = 0, *deg = 0, *dist = 0, *queue = 0; static double *pa = 0, *pb = 0; static int cap = 0;
    for (int t = 0; t < T; t++) {
        Slice *s = &K[t]; int n = s->n;
        if (n > cap) { cap = 2 * n; adj = realloc(adj, cap * 6 * sizeof(int)); deg = realloc(deg, cap * sizeof(int)); dist = realloc(dist, cap * sizeof(int)); queue = realloc(queue, cap * sizeof(int)); pa = realloc(pa, cap * sizeof(double)); pb = realloc(pb, cap * sizeof(double)); }
        memset(deg, 0, n * sizeof(int));
        for (size_t j = 0; j < s->sq.cap; j++) if (s->sq.t[j].st == 1) {
            int64_t v = s->sq.t[j].v; int a = (int)(v >> 32) - 1, b = (int)(v & 0xffffffff) - 1;
            int la = (int)s->cub.t[hm_find(&s->cub, (uint64_t)a, 0)].v, lb = (int)s->cub.t[hm_find(&s->cub, (uint64_t)b, 0)].v;
            adj[la * 6 + deg[la]++] = lb; adj[lb * 6 + deg[lb]++] = la;
        }
        for (int i = 0; i < n; i++) if (deg[i] != 6) die("slice dual graph not 6-regular");
        int bin = (int)floor(4 * log2((double)n)); if (bin >= SD_BINS) bin = SD_BINS - 1;
        for (int rep = 0; rep < 2; rep++) {
            for (int i = 0; i < n; i++) dist[i] = -1;
            int src = (int)(runif() * n), h = 0, tl = 0; double sum = 0; queue[tl++] = src; dist[src] = 0;
            while (h < tl) { int x = queue[h++]; sum += dist[x]; for (int k = 0; k < 6; k++) { int y = adj[x * 6 + k]; if (dist[y] < 0) { dist[y] = dist[x] + 1; queue[tl++] = y; } } }
            if (tl != n) die("slice not connected");
            SD_N[bin] += n; SD_R[bin] += sum / n; SD_RMAX[bin] += dist[queue[tl - 1]]; SD_C[bin]++;
        }
        if (n >= 64) {
            int oct = (int)floor(log2((double)n)); if (oct > 15) oct = 15;
            int src = (int)(runif() * n); memset(pa, 0, n * sizeof(double)); pa[src] = 1;
            for (int sg = 1; sg <= SD_SMAX; sg++) {
                for (int i = 0; i < n; i++) pb[i] = 0.5 * pa[i];
                for (int i = 0; i < n; i++) { double pr = pa[i]; if (pr == 0) continue; pr /= 12.0; for (int k = 0; k < 6; k++) pb[adj[i * 6 + k]] += pr; }
                double *x = pa; pa = pb; pb = x; SD_P[oct][sg] += pa[src];
            }
            SD_PC[oct]++;
        }
    }
}
static void print_slice_dims(void) {
    for (int b = 0; b < SD_BINS; b++) if (SD_C[b]) printf("Z %d %ld %.3f %.5f %.4f\n", b, SD_C[b], SD_N[b] / SD_C[b], SD_R[b] / SD_C[b], SD_RMAX[b] / SD_C[b]);
    for (int o = 0; o < 16; o++) if (SD_PC[o]) for (int sg = 1; sg <= SD_SMAX; sg++) printf("W %d %ld %d %.8g\n", o, SD_PC[o], sg, SD_P[o][sg] / SD_PC[o]);
}

static void print_conjugates(void) {
    double A = 0; long NS = 0, SM = 0;
    for (int t = 0; t < T; t++) { A += sl_V(&K[t]) + 2.0 * K[t].n; NS += K[t].n; for (int k = 0; k < ST[t].n; k++) SM += SNEW[ST[t].mv[k].m]; }
    printf("X %.0f %ld %ld %ld\n", A, NS, SM, N4());
    if (getenv("CAUSAL_STEPS")) {      /* S41: moves per step ("N ..."), and the types of the moves in steps of three moves or fewer ("O t:m.m.m ...") */
        printf("N"); for (int t = 0; t < T; t++) printf(" %d", ST[t].n); printf("\nO");
        for (int t = 0; t < T; t++) if (ST[t].n <= 3) { printf(" %d:", t); for (int k = 0; k < ST[t].n; k++) printf(k ? ".%d" : "%d", ST[t].mv[k].m); if (!ST[t].n) printf("-"); }
        printf("\n");
    }
    if (GH != 0 || getenv("CAUSAL_HINGE")) { long h = 0; for (int t = 0; t < T; t++) h += K[t].h2; printf("J %ld %ld\n", h, NS); }   /* hinge sum and slice volume */
}
int main(int argc, char **argv) {
    if (argc < 13) { fprintf(stderr, "usage: causal T N4bar k2s k2t k4|- eps therm meas every nsrc smax seed [check [po]]\n"); return 1; }
    T = atoi(argv[1]); N4BAR = atoi(argv[2]); K2S = atof(argv[3]); K2T = atof(argv[4]);
    int tune = argv[5][0] == '-' && argv[5][1] == 0 ? 1 : argv[5][0] == '~' ? 2 : 0; K4 = tune == 1 ? 2.0 : atof(argv[5] + (tune == 2));   /* "~x": tune from x */ EPS = atof(argv[6]);
    int therm = atoi(argv[7]), meas = atoi(argv[8]), every = atoi(argv[9]), nsrc = atoi(argv[10]), smax = atoi(argv[11]);
    uint64_t seed = strtoull(argv[12], 0, 10); int docheck = argc > 13 ? atoi(argv[13]) : 0; PO = argc > 14 ? atoi(argv[14]) : 0;
    if (T > 256) { fprintf(stderr, "T at most 256\n"); return 1; }
    rs[0] = hmix(seed + 1); rs[1] = hmix(seed + 2); rs[2] = hmix(seed + 3); rs[3] = hmix(seed + 4);
    K = calloc(T, sizeof(Slice)); ST = calloc(T, sizeof(Step));
    for (int t = 0; t < T; t++) { sl_init(&K[t]); for (int f = 0; f < 8; f++) sl_add(&K[t], f, FV[f]); }
    SPEC = calloc(smax + 1, sizeof(double));
    long sweep = N4BAR, tune_n = 0; double tune_sum = 0;
    /* S18 parallel tempering: with CAUSAL_SERVE set, the process is one replica and reads commands on stdin:
     *   S n k2t k4 [eps [delta]]   run n sweeps (of N4bar updates) at these couplings (and volume-constraint strength), then print "R A N4 moves" with A = sum_t (V_t + 2 N_t), the coupling-dependent
     *                part of the action being -k2t A + k4 N4 (k2s, eps and N4bar are common to all replicas)
     *   P            print the slice volumes ("P ...") and "M N4 moves meandist empty_steps"
     *   C            full consistency check, then "C ok"
     *   Q            print acceptance counts and exit */
    /* S18: CAUSAL_WL = "lnf0 lnfmin check_sweeps": after thermalization (k4 tuned, then fixed), learn the bias B(x) by Wang-Landau (B += lnf
     * at the current bin once per sweep; lnf halved when the histogram over the visited bins is flat to 20 percent and no new bin was
     * reached in the last check interval), then run `meas` sweeps at fixed bias, recording per bin the visits H, the largest-slice share and
     * the number of minimal slices.  Output "W bin x H B share minimal"; the equilibrium P(x) is proportional to H(x) exp(B(x)). */
    if (getenv("CAUSAL_NMAX")) NMAX = atol(getenv("CAUSAL_NMAX"));
    if (getenv("CAUSAL_DELTA")) DELTA = atof(getenv("CAUSAL_DELTA"));
    if (getenv("CAUSAL_MU")) MU = atof(getenv("CAUSAL_MU"));
    if (getenv("CAUSAL_G")) GH = atof(getenv("CAUSAL_G"));
    if (getenv("CAUSAL_MU_N0")) MU_N0 = atof(getenv("CAUSAL_MU_N0"));
    if (getenv("CAUSAL_THIN")) THIN = atoi(getenv("CAUSAL_THIN"));
    if (getenv("CAUSAL_XBIAS")) { { int nf = sscanf(getenv("CAUSAL_XBIAS"), "%lf %lf %lf", &XBK, &XBA, &XBB); if (nf < 2) die("CAUSAL_XBIAS"); if (nf == 2) XBB = XBA; XB0 = XBA; } S2 = 0; for (int t = 0; t < T; t++) S2 += sq_(K[t].n); WLON = 2; }
    if (getenv("CAUSAL_WL")) {
        double lnf, lnfmin; long chk; if (sscanf(getenv("CAUSAL_WL"), "%lf %lf %ld", &lnf, &lnfmin, &chk) != 3) die("CAUSAL_WL");
        for (long it = 0; it < (long)therm * sweep; it++) {
            update();
            if (tune) { tune_sum += N4(); tune_n++; if (tune_n == 10 * sweep) { double dk = 0.5 * 2 * EPS * (tune_sum / tune_n - N4BAR); K4 += dk > 1 ? 1 : dk < -1 ? -1 : dk; tune_sum = 0; tune_n = 0; } }
        }
        printf("K %.6f\n", K4);
        WLB = calloc(WLNB, sizeof(double)); long *H = calloc(WLNB, sizeof(long)); double *SH = calloc(WLNB, sizeof(double)), *MN = calloc(WLNB, sizeof(double));
        double *OC = calloc(WLNB, sizeof(double)), *LU = calloc(WLNB, sizeof(double));
        S2 = 0; for (int t = 0; t < T; t++) S2 += sq_(K[t].n);
        if (getenv("CAUSAL_WL_RANGE")) { if (sscanf(getenv("CAUSAL_WL_RANGE"), "%d %d", &WLLO, &WLHI) != 2) die("CAUSAL_WL_RANGE"); int b0 = wl_bin(S2); if (b0 < WLLO || b0 > WLHI) { fprintf(stderr, "causal: start bin %d outside the range\n", b0); return 1; } }
        WLON = 1; int stage = 0, nvis_old = 0;
        while (lnf >= lnfmin) {
            for (long it = 0; it < chk * sweep; it++) { update(); if (it % sweep == 0) { int b = wl_bin(S2); WLB[b] += lnf; H[b]++; } }   /* once per sweep */
            int nvis = 0; double mean = 0; long mn = -1;
            for (int b = 0; b < WLNB; b++) if (H[b]) { nvis++; mean += H[b]; if (mn < 0 || H[b] < mn) mn = H[b]; }
            mean /= nvis;
            if (getenv("CAUSAL_TRACE")) { int lo = WLNB, hi = -1; for (int b = 0; b < WLNB; b++) if (H[b]) { if (b < lo) lo = b; if (b > hi) hi = b; }
                int bc = wl_bin(S2); fprintf(stderr, "Q lnf %.3g bins %d..%d now %d min/mean %.2f B %.1f..%.1f\n", lnf, lo, hi, bc, mn / mean, WLB[lo], WLB[hi]); }
            if (getenv("CAUSAL_WL_FIXED") || (mn >= 0.8 * mean && nvis == nvis_old)) {   /* S38: CAUSAL_WL_FIXED: every stage lasts check_sweeps, no flatness test; the last, fixed-bias stage corrects what is left */
                long s2c = 0; for (int t = 0; t < T; t++) s2c += sq_(K[t].n); if (s2c != S2) die("S2 bookkeeping");
                int lo = WLNB, hi = -1; for (int b = 0; b < WLNB; b++) if (H[b]) { if (b < lo) lo = b; if (b > hi) hi = b; }
                fprintf(stderr, "WL stage %d lnf %.2g: bins %d..%d flat\n", stage++, lnf, lo, hi);
                lnf /= 2; memset(H, 0, WLNB * sizeof(long));
            }
            nvis_old = nvis;
        }
        memset(H, 0, WLNB * sizeof(long));
        for (long it = 0; it < (long)meas * sweep; it++) {
            update();
            if (it % sweep == 0) {
                int b = wl_bin(S2), mx = 0, nm = 0; long tot = 0;
                for (int t = 0; t < T; t++) { if (K[t].n > mx) mx = K[t].n; nm += K[t].n == 8; tot += K[t].n; }
                H[b]++; SH[b] += (double)mx / tot; MN[b] += nm;
                { double sb = 0, sb2 = 0; int lumps = 0; for (int t = 0; t < T; t++) { double bb = K[t].n - 8; sb += bb; sb2 += bb * bb; if (K[t].n > 8 && K[(t + T - 1) % T].n == 8) lumps++; } OC[b] += sb2 > 0 ? sb * sb / sb2 : 0; LU[b] += lumps; }
            }
        }
        if (docheck) check_all();
        for (int b = 0; b < WLNB; b++) if (H[b]) printf("W %d %.3f %ld %.6f %.4f %.3f %.3f %.3f\n", b, (b + 0.5) / WLNB, H[b], WLB[b], SH[b] / H[b], MN[b] / H[b], OC[b] / H[b], LU[b] / H[b]);
        const char *nm[10] = {"ins", "del", "fwd", "bwd", "com", "hop", "rel", "sl+", "sl-", "rly"};
        for (int k = 0; k < (PO >= 5 ? 9 : 7); k++) printf("A %s %ld %ld\n", nm[k], TRY[k], ACC[k]);
        return 0;
    }
    if (getenv("CAUSAL_SERVE")) {
        char line[256];
        while (fgets(line, sizeof line, stdin)) {
            if (line[0] == 'S') {
                long n; double a2, a4, ae = -1, ad = 1e300; if (sscanf(line + 1, "%ld %lf %lf %lf %lf", &n, &a2, &a4, &ae, &ad) < 3) die("bad S command");
                K2T = a2; K4 = a4; if (ae >= 0) EPS = ae; if (ad < 1e299) DELTA = ad;      /* S29: optional fifth argument, delta */
                for (long it = 0; it < n * sweep; it++) update();
                double A = 0; for (int t = 0; t < T; t++) A += sl_V(&K[t]) + 2.0 * K[t].n;
                long NS = 0; for (int t = 0; t < T; t++) NS += K[t].n;
                printf("R %.1f %ld %ld %ld\n", A, N4(), NMOVES, NS);          /* S29: NS = sum_t N_t, the conjugate of delta */
            } else if (line[0] == 'P') {
                build_dual(); double md = nsrc > 0 ? mean_dist(nsrc) : 0;
                printf("P"); for (int t = 0; t < T; t++) printf(" %d", K[t].n); printf("\n");
                int E = 0; for (int t = 0; t < T; t++) E += ST[t].n == 0; printf("M %ld %ld %.4f %d\n", N4(), NMOVES, md, E);
            } else if (line[0] == 'C') { check_all(); printf("C ok\n"); }
            else if (line[0] == 'Q') break;
            fflush(stdout);
        }
        const char *nm[10] = {"ins", "del", "fwd", "bwd", "com", "hop", "rel", "sl+", "sl-", "rly"};
        for (int k = 0; k < (PO >= 5 ? 9 : 7); k++) printf("A %s %ld %ld\n", nm[k], TRY[k], ACC[k]);
        return 0;
    }
    /* S17 hysteresis: CAUSAL_K2T0 = x runs the first half of thermalization at k2t = x, then switches to k2t */
    double k2t_final = K2T; const char *k0 = getenv("CAUSAL_K2T0"); if (k0) K2T = atof(k0);
    /* S20: CAUSAL_DELTA0 = x runs the first half of thermalization at delta = x */
    double delta_final = DELTA; const char *d0 = getenv("CAUSAL_DELTA0"); if (d0) DELTA = atof(d0);
    int mu0set = getenv("CAUSAL_MU0") != 0; double mu_final = MU; if (mu0set) MU = atof(getenv("CAUSAL_MU0"));
    /* S41: CAUSAL_RAMP = n0 moves the target volume linearly from n0 to N4bar over the first half of the thermalization (a start grown from a small history) */
    int ramp0 = getenv("CAUSAL_RAMP") ? atoi(getenv("CAUSAL_RAMP")) : 0, n4_final = N4BAR; if (ramp0) N4BAR = ramp0;
    for (long it = 0; it < (long)(therm + meas) * sweep; it++) {
        if (k0 && it == (long)therm * sweep / 2) K2T = k2t_final;
        { static long ce = -1; if (ce < 0) ce = getenv("CAUSAL_CHECK_SWEEPS") ? atol(getenv("CAUSAL_CHECK_SWEEPS")) : 0; if (ce && it % (ce * sweep) == 0) check_all(); }   /* debugging: full check every ce sweeps */
        if (d0 && it == (long)therm * sweep / 2) DELTA = delta_final;
        if (ramp0 && it % sweep == 0) { double fr = 2.0 * it / ((double)therm * sweep); N4BAR = fr >= 1 ? n4_final : ramp0 + (int)((n4_final - ramp0) * fr); }
        if (mu0set && it == (long)therm * sweep / 2) MU = mu_final;   /* S41 (SAMPLING_IDEAS C): CAUSAL_MU0, the value of mu for the first half of the thermalization */
        if (WLON == 2 && XBB != XBA && it >= (long)therm * sweep && it % sweep == 0) { double fr = (double)(it - (long)therm * sweep) / ((double)meas * sweep); XB0 = XBA + (XBB - XBA) * (fr < 0.5 ? 2 * fr : 2 - 2 * fr); }
        update();
        if (it < (long)therm * sweep) {
            if (tune) { tune_sum += N4(); tune_n++; if (tune_n == 10 * sweep) { double dk = 0.5 * 2 * EPS * (tune_sum / tune_n - N4BAR); K4 += dk > 1 ? 1 : dk < -1 ? -1 : dk;   /* S16: at most 1 per window, against windup */ if (getenv("CAUSAL_TRACE")) fprintf(stderr, "Q %ld %.0f %.4f %ld\n", it / sweep, tune_sum / tune_n, K4, NMOVES); tune_sum = 0; tune_n = 0; } }
            if (it == (long)therm * sweep - 1) printf("K %.6f\n", K4);
        } else if ((it - (long)therm * sweep) % (sweep * every) == 0) {
            if (docheck) check_all();
            build_dual();
            double md = nsrc > 0 ? mean_dist(nsrc) : 0;
            if (smax > 0) spectral(smax, nsrc > 0 ? nsrc : 1);
            printf("P"); for (int t = 0; t < T; t++) printf(" %d", K[t].n); printf("\n");
            { int E = 0; for (int t = 0; t < T; t++) E += ST[t].n == 0; printf("M %ld %ld %.4f %d\n", N4(), NMOVES, md, E); }
            print_conjugates();
            if (WLON == 2) printf("B %.5f %.5f\n", XB0, sqrt((double)S2) / N4BAR);
            { static int sd = -1; if (sd < 0) sd = getenv("CAUSAL_SLICEDIM") ? 1 : 0; if (sd) slice_dims(); }
            fflush(stdout);
        }
    }
    if (docheck) check_all();
    const char *nm[10] = {"ins", "del", "fwd", "bwd", "com", "hop", "rel", "sl+", "sl-", "rly"};
    for (int k = 0; k < (PO == 7 ? 10 : 9); k++) printf("A %s %ld %ld\n", nm[k], TRY[k], ACC[k]);
    if (PO == 8) printf("T %ld %ld %ld %ld %ld %ld %ld %ld\n", TWT[0], TWA[0], TWT[1], TWA[1], TWF[0], TWF[1], TWF[2], TWF[3]);
    if (PO == 7) printf("Y %ld %ld %ld %ld %ld %ld\n", SWFAIL[0], SWFAIL[1], SWFAIL[2], SWFAIL[3], SWFAIL[4], SWFAIL[5]);
    if (PO) printf("F %ld %ld %ld %ld %ld %ld\n", FAILS[0], FAILS[1], FAILS[2], FAILS[3], FAILS[4], FAILS[5]);
    if (PO) printf("H %ld %.3f\n", SHN, SHN ? SHDS / SHN : 0.0);
    if (PO >= 5) printf("G %ld %ld %ld %ld %ld %ld\n", SLFAIL[0], SLFAIL[1], SLFAIL[2], SLFAIL[3], SLFAIL[4], SLFAIL[5]);
    if (smax > 0) for (int s = 1; s <= smax; s++) printf("S %d %.8g\n", s, SPEC[s] / SPECN);
    if (getenv("CAUSAL_SLICEDIM")) print_slice_dims();
    return 0;
}
