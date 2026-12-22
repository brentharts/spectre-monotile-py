/*
 * toymodel_v16, PLAN_3PLUS1 Phase 2: the causal-history construction one dimension down, as a test of the method against 2D causal dynamical
 * triangulations, which are solved exactly (Ambjorn, Loll 1998; review: Zohren, hep-th/0609177).
 *
 * Slices are cycles of edges (closed 1D cube complexes).  The 1D bubble moves replace a path of m consecutive edges (m = 1, 2, 3) by a path of
 * 4 - m edges with the same two ends: the bottom and top of one square of the history (stars of faces of the boundary of a square and their
 * complements, Funar's moves in dimension one).  A history is T cycles, joined by prism layers K_t x I; every move between two slices is one
 * square.  Steps are partial orders of moves (moves with disjoint vertex sets commute), as in causal.c from S16 on: a history is counted once.
 * Strict conditions as in causal.c: two squares of a step share at most one edge (the later consumes at most one edge the earlier created), no
 * step holds a move together with its exact inverse, every slice has at least 3 edges (no two edges share both ends).
 *
 * Action: the 2D Regge action is topological (the history is a torus), so only the area counts: k4 per square, plus delta per prism square
 * (the counterpart of causal.c's prism coupling).  Optional volume term eps (N2 - N2bar)^2 with k4 tuned during thermalization.
 *
 * Updates (as causal.c po = 1): insertion of a straddle pair (a move at the end of step t, its inverse at the start of step t+1: slice t+1
 * changed), deletion of such a pair (a maximal move of step t and its inverse, minimal in step t+1), and shifts of a minimal (maximal) move
 * across a slice.  A proposed move on a cycle of N edges: a uniform edge, a direction and m uniform in {1, 2, 3}; every path of m edges then
 * has probability 1/(3N).
 *
 * Thin steps (thin = 1): every move of a step must be independent of every other (neither consumes an edge the other creates, no common
 * edge consumed), so each acts directly on the slice before it and every square spans one time unit between neighbouring slices, as every
 * triangle does in CDT.  With deep steps (thin = 0, the construction of causal.c) a step may chain moves, and the stretch between two
 * slices can hide any amount of history.
 *
 * Usage: causal2 T N2bar k4|- delta eps therm meas every seed [check [thin]]
 *   k4 "-": tuned from 2 during thermalization (then fixed); eps = 0 with a fixed k4 gives the grand-canonical ensemble.
 * Output: "K k4"; per measurement "P L_0 .. L_{T-1}" and "M N2 moves"; at the end "A kind tries accepted".
 *
 *   cc -O3 -march=native -o causal2 causal2.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

static void die(const char *m) { fprintf(stderr, "causal2: %s\n", m); exit(1); }

/* ------------------------------------------------------------------ random numbers (xoshiro256**) */
static uint64_t rs[4];
static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
static uint64_t rnext(void) { uint64_t r = rotl(rs[1] * 5, 7) * 9, t = rs[1] << 17; rs[2] ^= rs[0]; rs[3] ^= rs[1]; rs[1] ^= rs[2]; rs[0] ^= rs[3]; rs[2] ^= t; rs[3] = rotl(rs[3], 45); return r; }
static double runif(void) { return (rnext() >> 11) * 0x1.0p-53; }
static int rint_(int n) { return (int)(runif() * n); }
static uint64_t hmix(uint64_t x) { x += 0x9e3779b97f4a7c15ULL; x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL; x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL; return x ^ (x >> 31); }

/* ------------------------------------------------------------------ hash map: uint64 key (> 0) -> int64 value, linear probing */
typedef struct { uint64_t *k; int64_t *v; long cap, n; } HM;
static void hm_init(HM *m, long cap) { m->cap = cap; m->n = 0; m->k = calloc(cap, 8); m->v = calloc(cap, 8); }
static void hm_free(HM *m) { free(m->k); free(m->v); }
static long hm_pos(const HM *m, uint64_t k) { long i = hmix(k) & (m->cap - 1); while (m->k[i] && m->k[i] != k) i = (i + 1) & (m->cap - 1); return i; }
static void hm_put(HM *m, uint64_t k, int64_t v);
static void hm_grow(HM *m) { HM o = *m; hm_init(m, o.cap * 2); for (long i = 0; i < o.cap; i++) if (o.k[i]) hm_put(m, o.k[i], o.v[i]); hm_free(&o); }
static void hm_put(HM *m, uint64_t k, int64_t v) { if (2 * (m->n + 1) > m->cap) hm_grow(m); long i = hm_pos(m, k); if (!m->k[i]) { m->k[i] = k; m->n++; } m->v[i] = v; }
static int hm_get(const HM *m, uint64_t k, int64_t *v) { long i = hm_pos(m, k); if (!m->k[i]) return 0; if (v) *v = m->v[i]; return 1; }
static void hm_del(HM *m, uint64_t k) {
    long i = hm_pos(m, k); if (!m->k[i]) die("hm_del: missing key");
    m->k[i] = 0; m->n--;
    long j = i;
    for (;;) {                                         /* backward-shift deletion */
        j = (j + 1) & (m->cap - 1); if (!m->k[j]) break;
        long h = hmix(m->k[j]) & (m->cap - 1);
        if ((j > i && (h <= i || h > j)) || (j < i && (h <= i && h > j))) { m->k[i] = m->k[j]; m->v[i] = m->v[j]; m->k[j] = 0; i = j; }
    }
}

/* ------------------------------------------------------------------ slices: cycles of edges */
typedef struct {
    int n, cap; int64_t *eid; int64_t *ea, *eb;    /* edges in an array (for uniform choice) */
    HM pos;                                          /* edge id -> index */
    HM inc;                                          /* vertex -> two incident edge ids, packed: id1 * 2^32 + id2 (ids < 2^31) */
} Slice;
static void sl_init(Slice *s) { s->n = 0; s->cap = 16; s->eid = malloc(16 * 8); s->ea = malloc(16 * 8); s->eb = malloc(16 * 8); hm_init(&s->pos, 64); hm_init(&s->inc, 64); }
static void sl_free(Slice *s) { free(s->eid); free(s->ea); free(s->eb); hm_free(&s->pos); hm_free(&s->inc); }
static void inc_add(Slice *s, int64_t v, int64_t e) {
    int64_t p = 0; hm_get(&s->inc, v, &p);
    int64_t a = p >> 32, b = p & 0xffffffff;
    if (!a) a = e; else if (!b) b = e; else die("vertex with three edges");
    hm_put(&s->inc, v, (a << 32) | b);
}
static void inc_rem(Slice *s, int64_t v, int64_t e) {
    int64_t p; if (!hm_get(&s->inc, v, &p)) die("inc_rem: missing vertex");
    int64_t a = p >> 32, b = p & 0xffffffff;
    if (a == e) a = b, b = 0; else if (b == e) b = 0; else die("inc_rem: edge not at vertex");
    if (!a) hm_del(&s->inc, v); else hm_put(&s->inc, v, (a << 32) | b);
}
static void sl_add(Slice *s, int64_t id, int64_t a, int64_t b) {
    if (s->n == s->cap) { s->cap *= 2; s->eid = realloc(s->eid, s->cap * 8); s->ea = realloc(s->ea, s->cap * 8); s->eb = realloc(s->eb, s->cap * 8); }
    s->eid[s->n] = id; s->ea[s->n] = a; s->eb[s->n] = b; hm_put(&s->pos, id, s->n); s->n++;
    inc_add(s, a, id); inc_add(s, b, id);
}
static void sl_rem(Slice *s, int64_t id) {
    int64_t i; if (!hm_get(&s->pos, id, &i)) die("sl_rem: missing edge");
    inc_rem(s, s->ea[i], id); inc_rem(s, s->eb[i], id);
    hm_del(&s->pos, id); s->n--;
    if (i != s->n) { s->eid[i] = s->eid[s->n]; s->ea[i] = s->ea[s->n]; s->eb[i] = s->eb[s->n]; hm_put(&s->pos, s->eid[i], i); }
}
static int sl_has(const Slice *s, int64_t id) { return hm_get(&s->pos, id, 0); }
static void sl_copy(Slice *d, const Slice *s) { sl_init(d); for (int i = 0; i < s->n; i++) sl_add(d, s->eid[i], s->ea[i], s->eb[i]); }
static int64_t other_edge(const Slice *s, int64_t v, int64_t e) { int64_t p; if (!hm_get(&s->inc, v, &p)) die("other_edge"); int64_t a = p >> 32, b = p & 0xffffffff; return a == e ? b : a; }
static void ends(const Slice *s, int64_t e, int64_t *a, int64_t *b) { int64_t i; if (!hm_get(&s->pos, e, &i)) die("ends"); *a = s->ea[i]; *b = s->eb[i]; }

/* ------------------------------------------------------------------ moves */
typedef struct {
    int m;                     /* removes m edges (a path), creates 4 - m */
    int64_t rid[3], ra[3], rb[3], cid[3], ca[3], cb[3];
    int64_t vs[4]; char mx, mn;
} Move;
static int nr_(const Move *x) { return x->m; }
static int nc_(const Move *x) { return 4 - x->m; }
static int64_t NEXTE = 1, NEXTV = 1;
static void sort4(int64_t *v) { for (int i = 1; i < 4; i++) { int64_t x = v[i]; int j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; } }
static int THIN = 0;   /* thin steps: every move of a step acts on the slice before it (see below) */
static int disjoint_v(const Move *a, const Move *b) { int i = 0, j = 0; while (i < 4 && j < 4) { if (a->vs[i] == b->vs[j]) return 0; if (a->vs[i] < b->vs[j]) i++; else j++; } return 1; }
/* independent: neither consumes an edge the other creates, and they consume no common edge.  Independent moves give the same result in
 * either order (new labels are fresh), so they commute; with thin steps every pair in a step is independent and a step is a set. */
static int independent(const Move *a, const Move *b) {
    for (int i = 0; i < a->m; i++) { for (int j = 0; j < 4 - b->m; j++) if (a->rid[i] == b->cid[j]) return 0; for (int j = 0; j < b->m; j++) if (a->rid[i] == b->rid[j]) return 0; }
    for (int i = 0; i < b->m; i++) for (int j = 0; j < 4 - a->m; j++) if (b->rid[i] == a->cid[j]) return 0;
    return 1;
}
static int disjoint(const Move *a, const Move *b) { return THIN ? independent(a, b) : disjoint_v(a, b); }
static void apply(Slice *s, const Move *x, int inverse) {
    if (!inverse) { for (int i = 0; i < nr_(x); i++) sl_rem(s, x->rid[i]); for (int i = 0; i < nc_(x); i++) sl_add(s, x->cid[i], x->ca[i], x->cb[i]); }
    else { for (int i = 0; i < nc_(x); i++) sl_rem(s, x->cid[i]); for (int i = 0; i < nr_(x); i++) sl_add(s, x->rid[i], x->ra[i], x->rb[i]); }
}
static void inverse_of(const Move *a, Move *b) {
    *b = *a; b->m = 4 - a->m;
    memcpy(b->rid, a->cid, sizeof a->cid); memcpy(b->ra, a->ca, sizeof a->ca); memcpy(b->rb, a->cb, sizeof a->cb);
    memcpy(b->cid, a->rid, sizeof a->rid); memcpy(b->ca, a->ra, sizeof a->ra); memcpy(b->cb, a->rb, sizeof a->rb);
}
static int is_inverse(const Move *a, const Move *b) {
    if (a->m != 4 - b->m) return 0;
    for (int i = 0; i < nr_(a); i++) { int ok = 0; for (int j = 0; j < nc_(b); j++) ok |= a->rid[i] == b->cid[j]; if (!ok) return 0; }
    for (int i = 0; i < nc_(a); i++) { int ok = 0; for (int j = 0; j < nr_(b); j++) ok |= a->cid[i] == b->rid[j]; if (!ok) return 0; }
    return 1;
}
static int shares_ok(const Move *earlier, const Move *later) { int n = 0; for (int i = 0; i < nr_(later); i++) for (int j = 0; j < nc_(earlier); j++) n += later->rid[i] == earlier->cid[j]; return n <= 1; }
/* propose a move on slice s: uniform edge, direction, m; the path R = m consecutive edges; C = 4 - m new edges between the same ends */
static int propose_on(const Slice *s, Move *x) {
    if (s->n < 3) return 0;
    int i = rint_(s->n), d = rint_(2), m = 1 + rint_(3);
    int64_t e = s->eid[i], v0 = d ? s->eb[i] : s->ea[i], v = d ? s->ea[i] : s->eb[i];
    x->m = m; int64_t path[4]; path[0] = v0; path[1] = v;
    x->rid[0] = e; ends(s, e, &x->ra[0], &x->rb[0]);
    for (int k = 1; k < m; k++) {
        e = other_edge(s, v, e); int64_t a, b; ends(s, e, &a, &b);
        x->rid[k] = e; x->ra[k] = a; x->rb[k] = b; v = a == v ? b : a; path[k + 1] = v;
    }
    if (path[m] == path[0]) return 0;                  /* the path closed the cycle */
    if (s->n - m + (4 - m) < 3) return 0;              /* the slice would have fewer than 3 edges */
    int nc = 4 - m; int64_t w = path[0];
    for (int k = 0; k < nc; k++) {
        int64_t nw = k == nc - 1 ? path[m] : NEXTV++;
        x->cid[k] = NEXTE++; x->ca[k] = w; x->cb[k] = nw; w = nw;
    }
    /* vertex set of the square: the two ends, the m - 1 interior vertices of R and the 3 - m of C */
    int nv = 0; x->vs[nv++] = path[0]; x->vs[nv++] = path[m];
    for (int k = 1; k < m; k++) x->vs[nv++] = path[k];
    for (int k = 0; k < nc - 1; k++) x->vs[nv++] = x->cb[k];
    if (nv != 4) die("square vertex count");
    sort4(x->vs);
    return 1;
}

/* ------------------------------------------------------------------ steps as partial orders (flags as in causal.c) */
typedef struct { Move *mv; int n, cap, nmax, nmin; } Step;
static int calc_max(const Step *s, int i) { for (int j = i + 1; j < s->n; j++) if (!disjoint(&s->mv[i], &s->mv[j])) return 0; return 1; }
static int calc_min(const Step *s, int i) { for (int j = 0; j < i; j++) if (!disjoint(&s->mv[i], &s->mv[j])) return 0; return 1; }
static void set_flags(Step *s, int i, int mx, int mn) { s->nmax += mx - s->mv[i].mx; s->nmin += mn - s->mv[i].mn; s->mv[i].mx = (char)mx; s->mv[i].mn = (char)mn; }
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
static int nmax_after_append(const Step *s, const Move *m) { int k = 0; for (int j = 0; j < s->n; j++) if (s->mv[j].mx && !disjoint(&s->mv[j], m)) k++; return s->nmax + 1 - k; }
static int nmin_after_prepend(const Step *s, const Move *m) { int k = 0; for (int j = 0; j < s->n; j++) if (s->mv[j].mn && !disjoint(&s->mv[j], m)) k++; return s->nmin + 1 - k; }
static int pick_max(const Step *s) { for (;;) { int i = rint_(s->n); if (s->mv[i].mx) return i; } }
static int pick_min(const Step *s) { for (;;) { int i = rint_(s->n); if (s->mv[i].mn) return i; } }
static int ok_append(const Step *s, const Move *m) { for (int i = 0; i < s->n; i++) if (THIN ? !independent(&s->mv[i], m) : !shares_ok(&s->mv[i], m)) return 0; return 1; }
static int ok_prepend(const Step *s, const Move *m) { for (int i = 0; i < s->n; i++) if (THIN ? !independent(m, &s->mv[i]) : !shares_ok(m, &s->mv[i])) return 0; return 1; }
static int has_inverse(const Step *s, const Move *m) { for (int j = 0; j < s->n; j++) if (is_inverse(m, &s->mv[j]) || is_inverse(&s->mv[j], m)) return 1; return 0; }

/* ------------------------------------------------------------------ the history and its action */
static int T; static Slice *K; static Step *ST;
static double K4, DELTA, EPS; static long N2BAR, NMOVES;
static long N2(void) { long n = NMOVES; for (int t = 0; t < T; t++) n += K[t].n; return n; }
static double volterm(long n) { return EPS * (double)(n - N2BAR) * (n - N2BAR); }
static long TRY[4], ACC[4];

static int ins(void) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv, inv;
    TRY[0]++;
    if (!propose_on(s, &mv)) return 0;
    inverse_of(&mv, &inv);
    int N0 = s->n; long n2 = N2();
    if (!ok_append(&ST[t], &mv) || !ok_prepend(&ST[u], &inv)) return 0;
    long n2b = n2 + (4 - 2 * mv.m) + 2;
    double dS = (K4 + DELTA) * (4 - 2 * mv.m) + 2 * K4 + volterm(n2b) - volterm(n2);
    double logA = log(3.0 * N0) - log((double)nmax_after_append(&ST[t], &mv)) - dS;
    if (logA >= 0 || runif() < exp(logA)) { apply(s, &mv, 0); step_insert(&ST[t], ST[t].n, &mv); step_insert(&ST[u], 0, &inv); NMOVES += 2; ACC[0]++; return 1; }
    return 0;
}
static int del(void) {
    int t = rint_(T), u = (t + 1) % T;
    TRY[1]++;
    if (!ST[t].n || !ST[u].n) return 0;
    int i = pick_max(&ST[t]), j = -1;
    for (int k = 0; k < ST[u].n && j < 0; k++) if (ST[u].mv[k].mn && is_inverse(&ST[t].mv[i], &ST[u].mv[k])) j = k;
    if (j < 0) return 0;
    Move a = ST[t].mv[i]; int nmax = ST[t].nmax; Slice *s = &K[u];
    int N1 = s->n - (4 - 2 * a.m);                     /* slice size after the deletion */
    if (N1 < 3) return 0;
    long n2 = N2(), n2b = n2 - (4 - 2 * a.m) - 2;
    double dS = -(K4 + DELTA) * (4 - 2 * a.m) - 2 * K4 + volterm(n2b) - volterm(n2);
    double logA = -log(3.0 * N1) + log((double)nmax) - dS;
    if (logA >= 0 || runif() < exp(logA)) { apply(s, &a, 1); step_erase(&ST[t], i); step_erase(&ST[u], j); NMOVES -= 2; ACC[1]++; return 1; }
    return 0;
}
static int shift(int forward) {
    int t = rint_(T), u = (t + 1) % T; Slice *s = &K[u]; Move mv; int idx; double lsel;
    TRY[forward ? 2 : 3]++;
    if (forward) { if (!ST[u].n) return 0; idx = pick_min(&ST[u]); mv = ST[u].mv[idx]; if (has_inverse(&ST[t], &mv) || !ok_append(&ST[t], &mv)) return 0;
                   lsel = log((double)ST[u].nmin) - log((double)nmax_after_append(&ST[t], &mv)); }
    else { if (!ST[t].n) return 0; idx = pick_max(&ST[t]); mv = ST[t].mv[idx]; if (has_inverse(&ST[u], &mv) || !ok_prepend(&ST[u], &mv)) return 0;
           lsel = log((double)ST[t].nmax) - log((double)nmin_after_prepend(&ST[u], &mv)); }
    int dn = forward ? (4 - 2 * mv.m) : -(4 - 2 * mv.m);  /* forward: the move now acts before slice u */
    if (s->n + dn < 3) return 0;
    long n2 = N2(), n2b = n2 + dn;
    double dS = (K4 + DELTA) * dn + volterm(n2b) - volterm(n2);
    double logA = lsel - dS;
    if (logA >= 0 || runif() < exp(logA)) {
        apply(s, &mv, !forward);
        if (forward) { step_erase(&ST[u], idx); step_insert(&ST[t], ST[t].n, &mv); }
        else { step_erase(&ST[t], idx); step_insert(&ST[u], 0, &mv); }
        ACC[forward ? 2 : 3]++; return 1;
    }
    return 0;
}
static void update(void) { double r = runif(); if (r < 0.3) ins(); else if (r < 0.6) del(); else if (r < 0.8) shift(1); else shift(0); }

/* ------------------------------------------------------------------ checks */
static int is_cycle(const Slice *s) {
    if (s->n < 3) return 0;
    int64_t e0 = s->eid[0], v = s->eb[0], e = e0; int len = 1;
    for (;;) { e = other_edge(s, v, e); if (e == e0) break; int64_t a, b; ends(s, e, &a, &b); v = a == v ? b : a; if (++len > s->n) return 0; }
    return len == s->n && s->inc.n == s->n;
}
static void check_all(void) {
    long nm = 0;
    for (int t = 0; t < T; t++) {
        const Step *st = &ST[t]; nm += st->n;
        if (!is_cycle(&K[t])) die("slice is not one cycle");
        Slice cur; sl_copy(&cur, &K[t]);
        int a = 0, b = 0;
        for (int k = 0; k < st->n; k++) {
            const Move *x = &st->mv[k];
            for (int i = 0; i < nr_(x); i++) if (!sl_has(&cur, x->rid[i])) die("move removes an absent edge");
            apply(&cur, x, 0);
            if (!is_cycle(&cur)) die("intermediate slice is not one cycle");
            for (int j = 0; j < k; j++) { if (!shares_ok(&st->mv[j], x)) die("two squares share two edges"); if (is_inverse(&st->mv[j], x) || is_inverse(x, &st->mv[j])) die("inverse pair in a step"); }
            if (THIN) for (int j = 0; j < k; j++) if (!independent(&st->mv[j], x)) die("thin step holds dependent moves");
            if (x->mx != calc_max(st, k) || x->mn != calc_min(st, k)) die("flags");
            a += x->mx; b += x->mn;
        }
        if (a != st->nmax || b != st->nmin) die("flag counts");
        const Slice *nx = &K[(t + 1) % T];
        if (cur.n != nx->n) die("step does not reach the next slice (size)");
        for (int i = 0; i < nx->n; i++) if (!sl_has(&cur, nx->eid[i])) die("step does not reach the next slice (edges)");
        sl_free(&cur);
    }
    if (nm != NMOVES) die("move count");
}

int main(int argc, char **argv) {
    if (argc < 10) { fprintf(stderr, "usage: causal2 T N2bar k4|- delta eps therm meas every seed [check [thin]]\n"); return 1; }
    T = atoi(argv[1]); N2BAR = atol(argv[2]); int tune = strcmp(argv[3], "-") == 0; K4 = tune ? 2.0 : atof(argv[3]);
    DELTA = atof(argv[4]); EPS = atof(argv[5]); long therm = atol(argv[6]), meas = atol(argv[7]), every = atol(argv[8]);
    uint64_t seed = strtoull(argv[9], 0, 10); int docheck = argc > 10 ? atoi(argv[10]) : 0; THIN = argc > 11 ? atoi(argv[11]) : 0;
    for (int i = 0; i < 4; i++) rs[i] = hmix(seed * 4 + i + 1);
    K = calloc(T, sizeof(Slice)); ST = calloc(T, sizeof(Step));
    /* start: every slice the same triangle, all steps empty */
    int64_t v[3] = {NEXTV, NEXTV + 1, NEXTV + 2}; NEXTV += 3; int64_t e[3] = {NEXTE, NEXTE + 1, NEXTE + 2}; NEXTE += 3;
    for (int t = 0; t < T; t++) { sl_init(&K[t]); for (int i = 0; i < 3; i++) sl_add(&K[t], e[i], v[i], v[(i + 1) % 3]); }
    long sweep = N2BAR > 0 ? N2BAR : 1000; double tsum = 0; long tn = 0;
    for (long it = 0; it < (therm + meas) * sweep; it++) {
        update();
        if (it < therm * sweep) {
            if (tune) { tsum += N2(); if (++tn == 10 * sweep) { double dk = 0.5 * 2 * EPS * (tsum / tn - N2BAR); K4 += dk > 1 ? 1 : dk < -1 ? -1 : dk; tsum = 0; tn = 0; } }
            if (it == therm * sweep - 1) printf("K %.6f\n", K4);
        } else if ((it - therm * sweep) % (sweep * every) == 0) {
            if (docheck) check_all();
            printf("P"); for (int t = 0; t < T; t++) printf(" %d", K[t].n); printf("\n");
            printf("M %ld %ld\n", N2(), NMOVES); fflush(stdout);
        }
    }
    if (therm == 0) printf("K %.6f\n", K4);
    if (docheck) check_all();
    const char *nm[4] = {"ins", "del", "fwd", "bwd"};
    for (int k = 0; k < 4; k++) printf("A %s %ld %ld\n", nm[k], TRY[k], ACC[k]);
    return 0;
}
