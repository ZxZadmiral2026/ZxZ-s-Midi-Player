/* C+ MIDI Player - SDL2, no other dependencies */
#include <SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#endif
#include "font.h"
/* Envelope/filter update granularity inside a voice (tsf default 64). The envelope is a staircase counted from the start of each render call, so with
   64 the voices that straddle a block edge sit on a different staircase than the rest: a level step at every 64-sample boundary that is locked to
   the block in fast repeats (a ~94 Hz tone). 32 removes it for 5-12 kHz repeats at about +15..20% render time. */
#define TSF_RENDER_EFFECTSAMPLEBLOCK 32
#define TSF_IMPLEMENTATION
#include "tsf.h"


typedef union { uint32_t tick; float sec; } T;
/* 8 bytes per note: 1 billion notes is about 8 GB.
   m = duration (17 bits: ticks while loading, then milliseconds) | velocity << 17 | channel << 24 | (track & 15) << 28 */
typedef struct { T s; uint32_t m; } Note;
_Static_assert(sizeof(Note) == 8, "note size");
#define DURMAX 0x1FFFFu
static inline int VEL(const Note *n) { return n->m >> 17 & 127; }
static inline int CH(const Note *n) { return n->m >> 24 & 15; }
static inline int TRK(const Note *n) { return n->m >> 28; }
static inline float END(const Note *n) { return n->s.sec + (n->m & DURMAX) * 0.001f; }
#define CHUNK 32768u /* notes are stored in chunks so growing never copies them */
#define BLK 256u     /* block summaries for searching and skipping */
typedef struct { Note **c; float *bmax, *pmax; uint32_t len, nc, ccap; } Key;
static inline Note *at(const Key *k, uint32_t i) { return &k->c[i / CHUNK][i % CHUNK]; }
typedef struct { uint32_t tick, usq, order; } Tempo;
enum { ME_CC = 1, ME_PROG = 2, ME_PITCH = 3, ME_SYS_RESET = 4 };
typedef struct { /* one decoded channel event (the store below keeps them as bytes) */
    union { uint32_t tick; float sec; } t;
    uint32_t order;
    uint16_t val;
    uint8_t type, ch, cc, pad;
} MidiEv;
typedef struct { uint32_t tick; double sec, spt; } Seg; /* tempo segment: ticks -> seconds */
/* Seek point in the event stream, one per EV_CKN events, always at the start of a run. */
typedef struct { size_t off; uint32_t prevTick, tick, idx; float sec; uint8_t run; } EvCk;
#define EV_CKN 1024
typedef struct {
    Key k[128]; uint64_t total; int tracks; float length;
    uint64_t hist[128]; /* notes per MIDI velocity */
    float *starts; /* all note starts, bucketed counts */
    uint64_t *cum; int ncum; /* notes started before each 10 ms */
    /* Channel/GM events (CC, Program Change, Pitch Bend, GM/GS/XG Reset), sorted, as a byte stream of tick runs with running status
       (see the EvW writer below: ~2-4 bytes per event instead of 16). */
    uint8_t *evb; size_t evlen, nev; EvCk *evck; size_t nevck;
    Seg *seg; int nseg; /* tempo map kept for turning stream ticks into seconds */
} Song;

static int isSupportedCC(int cc) {
    switch (cc) {
    case 0: case 1: case 6: case 7: case 10: case 11:
    case 32: case 38: case 39: case 42: case 43:
    case 64: case 66: case 71: case 74:
    case 98: case 99: case 100: case 101:
    case 120: case 121: case 123:
        return 1;
    default:
        return 0;
    }
}
static int isGmResetSysex(const uint8_t *p, uint32_t l) {
    if (l >= 5 && p[0] == 0x7E && p[1] == 0x7F && p[2] == 0x09 && (p[3] == 0x01 || p[3] == 0x03)) return 1; /* GM1/GM2 On */
    if (l >= 9 && p[0] == 0x41 && p[2] == 0x42 && p[3] == 0x12 && p[4] == 0x40 && p[5] == 0x00 && p[6] == 0x7F && p[7] == 0x00) return 1; /* GS Reset */
    if (l >= 8 && p[0] == 0x43 && p[2] == 0x4C && p[3] == 0x00 && p[4] == 0x00 && p[5] == 0x7E && p[6] == 0x00) return 1; /* XG On */
    return 0;
}
static SDL_atomic_t loadPct, loadState; /* 0 idle, 1 loading, 2 done, 3 failed */
static Song *pending; static char loadPath[4096], loadErr[128], songName[256];

static void freeSong(Song *s) {
    if (!s) return;
    for (int i = 0; i < 128; i++) {
        Key *k = &s->k[i]; for (uint32_t j = 0; j < k->nc; j++) free(k->c[j]);
        free(k->c); free(k->bmax); free(k->pmax);
    }
    free(s->cum); free(s->evb); free(s->evck); free(s->seg); free(s);
}
static uint32_t be(const uint8_t *p, int n) { uint32_t v = 0; while (n--) v = v << 8 | *p++; return v; }
static uint32_t vlq(const uint8_t **p, const uint8_t *end) {
    uint32_t v = 0; for (int i = 0; i < 4 && *p < end; i++) { uint8_t b = *(*p)++; v = v << 7 | (b & 127); if (!(b & 128)) break; }
    return v;
}
static int cmpTempo(const void *a, const void *b) {
    const Tempo *x = a, *y = b;
    if (x->tick != y->tick) return x->tick < y->tick ? -1 : 1;
    return x->order < y->order ? -1 : x->order > y->order;
}
/* stable LSD radix sort by start tick */
static int sortKey(Key *k) {
    uint32_t n = k->len, i, prev = 0;
    for (i = 0; i < n && at(k, i)->s.tick >= prev; i++) prev = at(k, i)->s.tick;
    if (i >= n) return 1;
    Note *b = malloc(sizeof(Note) * (size_t)n); if (!b) return 0;
    for (int sh = 0; sh < 32; sh += 8) {
        size_t c[256] = {0}, pos = 0;
        for (i = 0; i < n; i++) c[at(k, i)->s.tick >> sh & 255]++;
        if (c[at(k, 0)->s.tick >> sh & 255] == n) continue;
        for (int j = 0; j < 256; j++) { size_t t = c[j]; c[j] = pos; pos += t; }
        for (i = 0; i < n; i++) { Note v = *at(k, i); b[c[v.s.tick >> sh & 255]++] = v; }
        for (i = 0; i < n; i += CHUNK) memcpy(k->c[i / CHUNK], b + i, sizeof(Note) * (n - i < CHUNK ? n - i : CHUNK));
    }
    free(b); return 1;
}
static double toSec(const Seg *g, int n, uint32_t t) {
    int lo = 0, hi = n - 1;
    while (lo < hi) { int m = (lo + hi + 1) / 2; if (g[m].tick <= t) lo = m; else hi = m - 1; }
    return g[lo].sec + (t - g[lo].tick) * g[lo].spt;
}
/* ---------- compact event store ----------
   A stream of runs; a run is all the events that share one tick:
       run   = varint(dt << 1 | multi)  [varint(count - 2) if multi]  event * count
       dt    = ticks since the previous run (the first run: since tick 0)
       event = a MIDI channel message with running status:  0xB0|ch cc val  /  0xC0|ch prog  /  0xE0|ch lsb msb
               (the status byte is left out when it equals the previous channel event's), or one 0xFF byte for a GM/GS/XG reset
   Tracks are written one by one (their ticks already ascend), then merged by (tick, track), which is the order the old sort gave. */
typedef struct {
    uint8_t *b; size_t len, cap; uint32_t n, lastTick; uint8_t run;
    uint8_t *pend; size_t plen, pcap; uint32_t pn, ptick; uint8_t phave, prun0; /* the run being collected */
    EvCk *ck; size_t nck, cck; int bad;
} EvW;
static void putv(uint8_t **p, uint64_t v) { while (v >= 128) { *(*p)++ = (uint8_t)(v | 128); v >>= 7; } *(*p)++ = (uint8_t)v; }
static uint64_t getv(const uint8_t **p, const uint8_t *e) {
    uint64_t v = 0; int s = 0;
    while (*p < e) { uint8_t b = *(*p)++; v |= (uint64_t)(b & 127) << s; if (!(b & 128) || (s += 7) > 63) break; }
    return v;
}
static int evGrow(uint8_t **b, size_t *cap, size_t need) {
    if (need <= *cap) return 1;
    size_t c = *cap ? *cap : 256; while (c < need) c *= 2;
    uint8_t *x = realloc(*b, c); if (!x) return 0; *b = x; *cap = c; return 1;
}
static void evwFlush(EvW *w) {
    if (!w->phave) return; w->phave = 0;
    if (w->n >= (uint32_t)(w->nck + 1) * EV_CKN) { /* seek point at this run */
        if (w->nck == w->cck) { size_t c = w->cck ? w->cck * 2 : 64; EvCk *x = realloc(w->ck, c * sizeof *x); if (!x) { w->bad = 1; return; } w->ck = x; w->cck = c; }
        w->ck[w->nck++] = (EvCk){w->len, w->lastTick, w->ptick, w->n, 0, w->prun0};
    }
    if (!evGrow(&w->b, &w->cap, w->len + w->plen + 16)) { w->bad = 1; return; }
    uint8_t *p = w->b + w->len; int multi = w->pn > 1;
    putv(&p, (uint64_t)(w->ptick - w->lastTick) << 1 | (uint64_t)multi);
    if (multi) putv(&p, w->pn - 2);
    memcpy(p, w->pend, w->plen); p += w->plen; w->len = (size_t)(p - w->b);
    w->lastTick = w->ptick; w->n += w->pn;
}
static void evwAdd(EvW *w, uint32_t tick, int type, int ch, int cc, int val) {
    if (w->bad) return;
    if (w->phave && tick != w->ptick) evwFlush(w);
    if (!w->phave) { w->phave = 1; w->ptick = tick; w->pn = 0; w->plen = 0; w->prun0 = w->run; }
    if (!evGrow(&w->pend, &w->pcap, w->plen + 4)) { w->bad = 1; return; }
    uint8_t *p = w->pend + w->plen;
    if (type == ME_SYS_RESET) *p++ = 0xFF;
    else {
        uint8_t st = type == ME_CC ? 0xB0 | ch : type == ME_PROG ? 0xC0 | ch : 0xE0 | ch;
        if (st != w->run) { *p++ = st; w->run = st; }
        if (type == ME_CC) { *p++ = (uint8_t)cc; *p++ = (uint8_t)(val & 127); }
        else if (type == ME_PROG) *p++ = (uint8_t)(val & 127);
        else { *p++ = (uint8_t)(val & 127); *p++ = (uint8_t)(val >> 7 & 127); }
    }
    w->plen = (size_t)(p - w->pend); w->pn++;
}
static int evwDone(EvW *w) { /* flush and give back the slack */
    evwFlush(w); free(w->pend); w->pend = NULL; w->pcap = 0;
    if (w->bad) return 0;
    if (w->len && w->len < w->cap) { uint8_t *x = realloc(w->b, w->len); if (x) { w->b = x; w->cap = w->len; } }
    return 1;
}
typedef struct { const uint8_t *p, *e; uint32_t tick, left, idx; uint8_t run; int si; } EvR; /* reader; tick = tick of the current run */
static int evrNext(EvR *r, uint32_t *tick, int *type, int *ch, int *cc, int *val) {
    if (!r->left) {
        if (r->p >= r->e) return 0;
        uint64_t v = getv(&r->p, r->e); r->tick += (uint32_t)(v >> 1); r->left = (v & 1) ? (uint32_t)getv(&r->p, r->e) + 2 : 1;
    }
    r->left--; r->idx++; *tick = r->tick;
    if (r->p >= r->e) return 0;
    uint8_t b = *r->p;
    if (b == 0xFF) { r->p++; *type = ME_SYS_RESET; *ch = *cc = *val = 0; return 1; }
    if (b & 128) { r->p++; r->run = b; }
    int st = r->run; *ch = st & 15; *cc = 0;
    if (r->e - r->p < ((st & 0xF0) == 0xC0 ? 1 : (st & 0xF0) == 0xB0 ? 2 : 2)) return 0;
    switch (st & 0xF0) {
    case 0xB0: *type = ME_CC; *cc = r->p[0]; *val = r->p[1]; r->p += 2; break;
    case 0xC0: *type = ME_PROG; *val = r->p[0]; r->p++; break;
    default: *type = ME_PITCH; *val = r->p[0] | (r->p[1] << 7); r->p += 2; break;
    }
    return 1;
}
static int segFor(const Seg *g, int n, uint32_t t) {
    int lo = 0, hi = n - 1;
    while (lo < hi) { int m = (lo + hi + 1) / 2; if (g[m].tick <= t) lo = m; else hi = m - 1; }
    return lo;
}
/* next event as the player uses it, with its time in seconds (same arithmetic as toSec) */
static int evrMidi(EvR *r, const Seg *g, int ng, MidiEv *out) {
    uint32_t tick; int type, ch, cc, val;
    if (!evrNext(r, &tick, &type, &ch, &cc, &val)) return 0;
    while (r->si + 1 < ng && g[r->si + 1].tick <= tick) r->si++;
    out->t.sec = (float)(g[r->si].sec + (tick - g[r->si].tick) * g[r->si].spt);
    out->order = r->idx - 1; out->val = (uint16_t)val; out->type = (uint8_t)type; out->ch = (uint8_t)ch; out->cc = (uint8_t)cc; out->pad = 0;
    return 1;
}
static EvR evrOpen(const Song *s) { return (EvR){s->evb, s->evb + s->evlen, 0, 0, 0, 0, 0}; }
/* reader positioned at the last seek point whose time is before t (never later than the first event at or after t) */
static EvR evrNear(const Song *s, float t) {
    size_t lo = 0, hi = s->nevck;
    while (lo < hi) { size_t m = lo + (hi - lo) / 2; if (s->evck[m].sec < t) lo = m + 1; else hi = m; }
    if (!lo) return evrOpen(s);
    const EvCk *c = &s->evck[lo - 1];
    return (EvR){s->evb + c->off, s->evb + s->evlen, c->prevTick, 0, c->idx, c->run, segFor(s->seg, s->nseg, c->prevTick)};
}
/* merge the per-track streams: by tick, then track */
typedef struct { EvR r; uint32_t tick; int type, ch, cc, val, alive; } EvSrc;
static int evLess(const EvSrc *s, int a, int b) { return s[a].tick != s[b].tick ? s[a].tick < s[b].tick : a < b; }
static int evMerge(EvW *out, EvW *src, size_t ns) {
    EvSrc *s = calloc(ns, sizeof *s); int *h = malloc(ns * sizeof *h); size_t hn = 0;
    if (!s || !h) { free(s); free(h); return 0; }
    for (size_t i = 0; i < ns; i++) {
        s[i].r = (EvR){src[i].b, src[i].b + src[i].len, 0, 0, 0, 0, 0};
        if (evrNext(&s[i].r, &s[i].tick, &s[i].type, &s[i].ch, &s[i].cc, &s[i].val)) h[hn++] = (int)i;
    }
    #define SIFT(i0) { size_t i = (i0); for (;;) { size_t c = 2 * i + 1; if (c >= hn) break; if (c + 1 < hn && evLess(s, h[c + 1], h[c])) c++; if (!evLess(s, h[c], h[i])) break; int t = h[c]; h[c] = h[i]; h[i] = t; i = c; } }
    for (size_t i = hn / 2; i-- > 0;) SIFT(i);
    while (hn) {
        int i = h[0];
        evwAdd(out, s[i].tick, s[i].type, s[i].ch, s[i].cc, s[i].val);
        if (!evrNext(&s[i].r, &s[i].tick, &s[i].type, &s[i].ch, &s[i].cc, &s[i].val)) h[0] = h[--hn];
        SIFT(0);
        if (out->bad) break;
    }
    free(s); free(h); return !out->bad;
}
/* finish: per-track streams -> the song's single stream */
static int evFinish(Song *s, EvW *tws, size_t ntws, const Seg *g, int ng) {
    EvW out = tws && ntws == 1 ? tws[0] : (EvW){0};
    if (ntws > 1) {
        int ok = evMerge(&out, tws, ntws) && evwDone(&out);
        for (size_t i = 0; i < ntws; i++) { free(tws[i].b); free(tws[i].ck); }
        if (!ok) { free(out.b); free(out.ck); free(out.pend); return 0; }
    }
    if (ntws) {
        s->evb = out.b; s->evlen = out.len; s->nev = out.n; s->evck = out.ck; s->nevck = out.nck;
        for (size_t i = 0; i < out.nck; i++) s->evck[i].sec = (float)toSec(g, ng, s->evck[i].tick);
        if (out.nck && out.nck < out.cck) { EvCk *x = realloc(s->evck, out.nck * sizeof *x); if (x) s->evck = x; }
        if (!out.nck) { free(s->evck); s->evck = NULL; }
    }
    return 1;
}
/* notes waiting for their note-off, oldest first */
typedef struct { uint32_t *v, head, len, cap; } Queue;
static int push(Queue *q, uint32_t x) {
    if (q->len == q->cap) {
        uint32_t c = q->cap ? q->cap * 2 : 16, *v = malloc(sizeof *v * (size_t)c); if (!v) return 0;
        for (uint32_t i = 0; i < q->len; i++) v[i] = q->v[(q->head + i) & (q->cap - 1)];
        free(q->v); q->v = v; q->cap = c; q->head = 0;
    }
    q->v[(q->head + q->len++) & (q->cap - 1)] = x; return 1;
}
static void closeNote(Key *k, Queue *q, uint32_t tick) {
    if (!q->len) return;
    Note *n = at(k, q->v[q->head]); q->head = (q->head + 1) & (q->cap - 1); q->len--;
    uint32_t d = tick - n->s.tick; n->m |= d < DURMAX ? d : DURMAX;
}
static int readAll(SDL_RWops *f, uint8_t *d, size_t n) {
    while (n) { size_t want = n < (1u << 25) ? n : 1u << 25, got = SDL_RWread(f, d, 1, want); if (!got) break; d += got; n -= got; }
    return !n;
}
static int parse(SDL_RWops *f, Song *s) {
    Sint64 size = SDL_RWsize(f), pos = 0; uint8_t h[20], *buf = NULL;
    if (size < 14 || !readAll(f, h, 14)) { strcpy(loadErr, "Not a MIDI file"); return 0; }
    if (!memcmp(h, "RIFF", 4)) { pos = 20; if (SDL_RWseek(f, pos, RW_SEEK_SET) < 0 || !readAll(f, h, 14)) { strcpy(loadErr, "Not a MIDI file"); return 0; } }
    if (memcmp(h, "MThd", 4)) { strcpy(loadErr, "Not a MIDI file"); return 0; }
    int div = be(h + 12, 2);
    if (!div) { strcpy(loadErr, "Bad MIDI header"); return 0; }
    pos += 8 + (Sint64)be(h + 4, 4);
    Tempo *tm = NULL; size_t ntm = 0, ctm = 0;
    Queue (*open)[128] = calloc(16, sizeof *open);
    int ok = 0, trk = 0;
    EvW tw = {0}, *tws = NULL; size_t ntws = 0, ctws = 0; /* the current track's events, and the finished tracks' */
    if (!open) goto oom;
    while (pos + 8 <= size) {
        if (SDL_RWseek(f, pos, RW_SEEK_SET) < 0 || !readAll(f, h, 8)) break;
        size_t len = be(h + 4, 4); int isTrk = !memcmp(h, "MTrk", 4);
        pos += 8; if ((Sint64)len > size - pos) len = size - pos;
        Sint64 trackAt = pos; pos += len;
        if (!isTrk || !len) continue;
        free(buf); if (!(buf = malloc(len))) goto oom;
        if (!readAll(f, buf, len)) { strcpy(loadErr, "Could not read file"); goto done; }
        const uint8_t *p = buf, *te = buf + len;
        uint32_t tick = 0; uint8_t run = 0; uint32_t ev = 0;
        while (p < te) {
            if (!(++ev & 0xFFFFF)) SDL_AtomicSet(&loadPct, (int)(80.0 * (trackAt + (p - buf)) / size));
            tick += vlq(&p, te); if (p >= te) break;
            uint8_t st = *p;
            if (st & 128) p++; else st = run;
            if (st == 0xFF) {
                if (p >= te) break;
                uint8_t type = *p++; uint32_t l = vlq(&p, te); if (l > (uint32_t)(te - p)) break;
                if (type == 0x51 && l == 3) {
                    if (ntm == ctm) { ctm = ctm ? ctm * 2 : 1024; Tempo *x = realloc(tm, ctm * sizeof *tm); if (!x) goto oom; tm = x; }
                    tm[ntm] = (Tempo){tick, be(p, 3), (uint32_t)ntm}; ntm++;
                }
                p += l; if (type == 0x2F) break;
                continue;
            }
            if (st == 0xF0 || st == 0xF7) {
                uint32_t l = vlq(&p, te); if (l > (uint32_t)(te - p)) break;
                if (st == 0xF0 && isGmResetSysex(p, l)) {
                    evwAdd(&tw, tick, ME_SYS_RESET, 0, 0, 0);
                }
                p += l; continue;
            }
            if (st < 0x80 || st >= 0xF0) break;
            run = st;
            int type = st & 0xF0, ch = st & 15, n = (type == 0xC0 || type == 0xD0) ? 1 : 2;
            if (te - p < n) break;
            int d1 = p[0] & 127, d2 = n == 2 ? p[1] & 127 : 0; p += n;
            if (type == 0xB0 && isSupportedCC(d1)) {
                evwAdd(&tw, tick, ME_CC, ch, d1, d2);
            } else if (type == 0xC0) {
                evwAdd(&tw, tick, ME_PROG, ch, 0, d1);
            } else if (type == 0xE0) {
                evwAdd(&tw, tick, ME_PITCH, ch, 0, d1 | (d2 << 7));
            }
            if (type != 0x80 && type != 0x90) continue;
            int key = d1, vel = d2;
            Key *k = &s->k[key];
            if (type == 0x90 && vel) {
                if (k->len == k->nc * CHUNK) {
                    if (k->nc == k->ccap) { uint32_t c = k->ccap ? k->ccap * 2 : 16; Note **x = realloc(k->c, c * sizeof *x); if (!x) goto oom; k->c = x; k->ccap = c; }
                    if (!(k->c[k->nc] = malloc(sizeof(Note) * CHUNK))) goto oom;
                    k->nc++;
                }
                if (!push(&open[ch][key], k->len)) goto oom;
                *at(k, k->len++) = (Note){{tick}, (uint32_t)vel << 17 | (uint32_t)ch << 24 | (uint32_t)(trk & 15) << 28};
                s->total++;
            } else if (type == 0x80 || type == 0x90) closeNote(k, &open[ch][key], tick);
        }
        for (int ch = 0; ch < 16; ch++) for (int key = 0; key < 128; key++)
            while (open[ch][key].len) closeNote(&s->k[key], &open[ch][key], tick);
        if (tw.bad) goto oom;
        if (tw.phave || tw.n) { /* this track had events: finish its stream and keep it for the merge */
            if (!evwDone(&tw)) goto oom;
            if (ntws == ctws) { ctws = ctws ? ctws * 2 : 8; EvW *x = realloc(tws, ctws * sizeof *x); if (!x) goto oom; tws = x; }
            tws[ntws++] = tw; tw = (EvW){0};
        }
        trk++;
    }
    s->tracks = trk;
    if (!s->total) { strcpy(loadErr, "No notes in this file"); goto done; }
    /* tempo map */
    if (ntm) qsort(tm, ntm, sizeof *tm, cmpTempo);
    Seg *g = malloc((ntm + 1) * sizeof *g); if (!g) goto oom;
    int ng = 1;
    if (div & 0x8000) { int fps = 256 - (div >> 8), tpf = div & 255; g[0] = (Seg){0, 0, 1.0 / ((fps == 29 ? 29.97 : fps) * (tpf ? tpf : 1))}; }
    else {
        g[0] = (Seg){0, 0, 0.5 / div};
        for (size_t i = 0; i < ntm; i++) {
            double sec = g[ng - 1].sec + (tm[i].tick - g[ng - 1].tick) * g[ng - 1].spt;
            if (tm[i].tick == g[ng - 1].tick) g[ng - 1].spt = tm[i].usq * 1e-6 / div;
            else g[ng++] = (Seg){tm[i].tick, sec, tm[i].usq * 1e-6 / div};
        }
    }
    if (!evFinish(s, tws, ntws, g, ng)) { free(g); goto oom; }
    free(tws); tws = NULL; ntws = 0;
    for (int key = 0; key < 128; key++) {
        Key *k = &s->k[key]; SDL_AtomicSet(&loadPct, 80 + key * 20 / 128);
        if (!k->len) continue;
        uint32_t nb = (k->len + BLK - 1) / BLK;
        if (!sortKey(k) || !(k->bmax = calloc(nb, sizeof(float))) || !(k->pmax = malloc(nb * sizeof(float)))) { free(g); goto oom; }
        float m = 0;
        for (uint32_t i = 0; i < k->len; i++) {
            Note *n = at(k, i);
            uint32_t tick = n->s.tick, dur = n->m & DURMAX; int vel = VEL(n);
            s->hist[vel]++;
            double a = toSec(g, ng, tick), ms = (toSec(g, ng, tick + dur) - a) * 1000;
            uint32_t d = ms >= DURMAX ? DURMAX : (uint32_t)(ms + 0.5); if (!d && dur) d = 1;
            n->s.sec = (float)a; n->m = (n->m & 0xFF000000u) | (uint32_t)vel << 17 | d;
            float end = END(n);
            if (end > m) m = end;
            if (end > k->bmax[i / BLK]) k->bmax[i / BLK] = end;
            k->pmax[i / BLK] = m;
        }
        if (m > s->length) s->length = m;
    }
    s->seg = g; s->nseg = ng; /* kept: the event stream turns its ticks into seconds with it */
    s->ncum = (int)(s->length * 100) + 2;
    if (!(s->cum = calloc(s->ncum, sizeof *s->cum))) goto oom;
    for (int key = 0; key < 128; key++) for (uint32_t i = 0; i < s->k[key].len; i++) {
        int b = (int)(at(&s->k[key], i)->s.sec * 100) + 1; if (b >= s->ncum) b = s->ncum - 1; s->cum[b]++;
    }
    for (int i = 1; i < s->ncum; i++) s->cum[i] += s->cum[i - 1];
    ok = 1; goto done;
oom: strcpy(loadErr, "Out of memory");
done: free(buf); free(tw.b); free(tw.pend); free(tw.ck); for (size_t i = 0; i < ntws; i++) { free(tws[i].b); free(tws[i].ck); } free(tws); free(tm); if (open) for (int i = 0; i < 16 * 128; i++) free(((Queue *)open)[i].v); free(open); return ok;
}
static int loader(void *arg) {
    (void)arg;
    SDL_RWops *f = SDL_RWFromFile(loadPath, "rb"); /* UTF-8 paths on all platforms */
    Song *s = calloc(1, sizeof *s); int ok = 0;
    if (!f) strcpy(loadErr, "Could not open file");
    else { if (s) ok = parse(f, s); else strcpy(loadErr, "Out of memory"); SDL_RWclose(f); }
    if (ok) pending = s; else freeSong(s);
    SDL_AtomicSet(&loadState, ok ? 2 : 3);
    return 0;
}

/* ---------- audio: see audio.h ---------- */
static Song *song;
static float wave[2048];
static SDL_AudioDeviceID dev;
static uint32_t lowerStart(const Key *k, float t) {
    uint32_t lo = 0, hi = k->len; while (lo < hi) { uint32_t m = lo + (hi - lo) / 2; if (at(k, m)->s.sec < t) lo = m + 1; else hi = m; } return lo;
}
#include "audio.h"
static void seek(double t) { audioSeek(t); }
static void strike(int key, int on) { audioStrike(key, on); }

/* ---------- drawing ---------- */
#define SIZEW 210
static uint32_t *px; static int W, H, pitch;
static const uint32_t PAL[16] = {0xFF4D6D,0x4DA3FF,0x5CE67A,0xFFC94D,0xB975FF,0x3DE0D0,0xFF8A3D,0xFF6BD6,
    0xA8E63D,0x6B7BFF,0xFFE95C,0x45C4FF,0xFF5C5C,0x7DFFB8,0xD98CFF,0xC9D1E0};
static void rect(int x, int y, int w, int h, uint32_t c) {
    if (x < 0) { w += x; x = 0; } if (y < 0) { h += y; y = 0; }
    if (x + w > W) w = W - x; if (y + h > H) h = H - y;
    for (int j = 0; j < h; j++) { uint32_t *r = px + (size_t)(y + j) * pitch + x; for (int i = 0; i < w; i++) r[i] = 0xFF000000u | c; }
}
static void text(int x, int y, const char *s, uint32_t c, int sc) {
    for (; *s && x < W; s++, x += 8 * sc) {
        int ch = (unsigned char)*s; if (ch < 32 || ch > 126) { if ((ch & 0xC0) == 0x80) { x -= 8 * sc; continue; } ch = '?'; }
        for (int r = 0; r < 16; r++) for (int b = 0; b < 8; b++) if (FONT[ch - 32][r] >> b & 1) rect(x + b * sc, y + r * sc, sc, sc, c);
    }
}
static int isBlack(int k) { int m = k % 12; return m == 1 || m == 3 || m == 6 || m == 8 || m == 10; }
static int find(int *skip, int i) { while (skip[i] != i) { skip[i] = skip[skip[i]]; i = skip[i]; } return i; }
static int dimSilent = 0;
/* each screen row of a column is painted at most once, newest note on top */
static void column(const Key *k, int x, int w, int top, int bot, double t, double span, int byTrack, int *skip) {
    int h = bot - top; float tEnd = (float)(t + span);
    uint32_t lo = 0, hi = (k->len + BLK - 1) / BLK; while (lo < hi) { uint32_t m = lo + (hi - lo) / 2; if (k->pmax[m] <= t) lo = m + 1; else hi = m; }
    lo *= BLK;
    uint32_t last = lowerStart(k, tEnd);
    for (int i = 0; i <= h; i++) skip[i] = i;
    double sc = h / span; int left = h;
    for (uint32_t i = last; i > lo && left > 0;) {
        if (i % BLK == 0) { /* skip a whole block if every row it could touch is already painted */
            uint32_t b = i / BLK - 1;
            int a0 = (int)((at(k, b * BLK)->s.sec - t) * sc), a1 = (int)((k->bmax[b] - t) * sc) + 1;
            if (a0 < 0) a0 = 0; if (a1 > h) a1 = h;
            if (k->bmax[b] <= t || (a0 < h && find(skip, a0) >= a1)) { i -= BLK; continue; }
        }
        const Note *n = at(k, --i);
        float end = END(n);
        if (end <= t) continue;
        uint32_t col = PAL[byTrack ? TRK(n) : CH(n)];
        int silent = VEL(n) <= A.minVel;
        if (silent && dimSilent) col = (col >> 2) & 0x3F3F3F;
        /* r counts rows upward from the keyboard */
        int r0 = (int)((n->s.sec - t) * sc), r1 = (int)((end - t) * sc);
        if (r0 < 0) r0 = 0; if (r1 <= r0) r1 = r0 + 1; if (r1 > h) r1 = h;
        uint32_t edge = ((col >> 1) & 0x7F7F7F);
        for (int r = find(skip, r0); r < r1; r = find(skip, r + 1)) {
            int y = bot - 1 - r;
            rect(x, y, w, 1, (r == r0 && r1 - r0 > 2) ? edge : col);
            if (w > 3) { rect(x, y, 1, 1, edge); rect(x + w - 1, y, 1, 1, edge); }
            skip[r] = r + 1; left--;
        }
    }
}

/* colour of the key if a note is down now; very short notes flash for 40 ms */
static uint32_t pressed(const Key *k, double t, int byTrack) {
    uint32_t i = lowerStart(k, (float)t + 1e-6f);
    while (i > 0) {
        uint32_t b = (i - 1) / BLK;
        if (k->pmax[b] <= t - 0.04) break;
        if (i % BLK == 0 && k->bmax[b] <= t - 0.04) { i -= BLK; continue; }
        const Note *n = at(k, --i);
        if (END(n) > t || n->s.sec > t - 0.04) return 0x1000000 | PAL[byTrack ? TRK(n) : CH(n)];
    }
    return 0;
}

/* columns never overlap, so worker threads can draw them side by side */
#define MAXTHREADS 16
static struct { SDL_sem *go[MAXTHREADS], *done; SDL_atomic_t next; int n, top, bot, byTrack, *skip[MAXTHREADS], cap; double t, span; uint32_t active[128]; } R;
static void columns(int id) {
    for (int k; (k = SDL_AtomicAdd(&R.next, 1)) < 128;) {
        int x = k * W / 128, w = (k + 1) * W / 128 - x; if (w < 1) w = 1;
        column(&song->k[k], x, w, R.top, R.bot, R.t, R.span, R.byTrack, R.skip[id]);
        R.active[k] = pressed(&song->k[k], R.t, R.byTrack);
    }
}
static int worker(void *arg) {
    int id = (int)(intptr_t)arg;
    for (;;) { SDL_SemWait(R.go[id]); columns(id); SDL_SemPost(R.done); }
    return 0;
}
static void startWorkers(void) {
    int want = SDL_GetCPUCount() - 1; if (want > MAXTHREADS) want = MAXTHREADS; if (want < 1) want = 1;
    R.done = SDL_CreateSemaphore(0); R.n = 1; /* slot 0 is the main thread */
    while (R.n < want) {
        R.go[R.n] = SDL_CreateSemaphore(0);
        SDL_Thread *t = SDL_CreateThread(worker, "draw", (void *)(intptr_t)R.n);
        if (!t) break; SDL_DetachThread(t); R.n++;
    }
}
static void drawNotes(int top, int bot, double t, double span, int byTrack) {
    if (bot - top + 1 > R.cap) { R.cap = bot - top + 1; for (int i = 0; i < R.n; i++) R.skip[i] = realloc(R.skip[i], sizeof(int) * R.cap); }
    R.top = top; R.bot = bot; R.t = t; R.span = span; R.byTrack = byTrack; SDL_AtomicSet(&R.next, 0);
    for (int i = 1; i < R.n; i++) SDL_SemPost(R.go[i]);
    columns(0);
    for (int i = 1; i < R.n; i++) SDL_SemWait(R.done);
}

/* ---------- ui ---------- */
static int sfMode = 0; /* 1 = choosing a SoundFont */
static int openDialog(char *out, int size) {
#ifdef _WIN32
    wchar_t path[4096] = {0}; OPENFILENAMEW o = {0};
    o.lStructSize = sizeof o; o.lpstrFilter = sfMode ? L"SoundFont files\0*.sf2\0" : L"MIDI files\0*.mid;*.midi\0All files\0*.*\0"; o.lpstrFile = path; o.nMaxFile = 4096;
    o.Flags = OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    return GetOpenFileNameW(&o) && WideCharToMultiByte(CP_UTF8, 0, path, -1, out, size, 0, 0);
#elif defined(__APPLE__)
    FILE *p = popen("osascript -e 'POSIX path of (choose file with prompt \"Open a MIDI file\")' 2>/dev/null", "r");
    if (!p) return 0; int ok = fgets(out, size, p) != NULL; pclose(p);
    if (ok) out[strcspn(out, "\n")] = 0; return ok && *out;
#else
    /* Linux/BSD: use whichever native file picker is installed (all strings are constants) */
    const char *cmd = NULL;
    if (system("command -v zenity >/dev/null 2>&1") == 0)
        cmd = sfMode ? "zenity --file-selection --title='Open a SoundFont' --file-filter='SoundFont | *.sf2 *.SF2' 2>/dev/null"
                     : "zenity --file-selection --title='Open a MIDI file' --file-filter='MIDI files | *.mid *.midi *.MID *.MIDI' --file-filter='All files | *' 2>/dev/null";
    else if (system("command -v kdialog >/dev/null 2>&1") == 0)
        cmd = sfMode ? "kdialog --getopenfilename . '*.sf2 *.SF2|SoundFont' 2>/dev/null"
                     : "kdialog --getopenfilename . '*.mid *.midi *.MID *.MIDI|MIDI files' 2>/dev/null";
    if (!cmd) {
        SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_INFORMATION, "No file picker found",
            "Install zenity or kdialog to use the Open button.\nYou can also drag a file onto the window or pass it on the command line.", NULL);
        return 0;
    }
    FILE *p = popen(cmd, "r");
    if (!p) return 0; int ok = fgets(out, size, p) != NULL; pclose(p);
    if (ok) out[strcspn(out, "\n")] = 0; return ok && *out;
#endif
}
static void startLoad(const char *path) {
    if (SDL_AtomicGet(&loadState) == 1) return;
    snprintf(loadPath, sizeof loadPath, "%s", path);
    /* release the old song first so two big files are never in memory together */
    Song *old = song; song = NULL; audioSetSong(NULL, 0); /* returns once the engine has let go of it */
    freeSong(old);
    SDL_AtomicSet(&loadPct, 0); SDL_AtomicSet(&loadState, 1);
    SDL_Thread *t = SDL_CreateThread(loader, "load", NULL);
    if (t) SDL_DetachThread(t); else SDL_AtomicSet(&loadState, 0);
}
static void commas(uint64_t v, char *out) {
    char t[32]; int n = snprintf(t, sizeof t, "%llu", (unsigned long long)v), j = 0;
    for (int i = 0; i < n; i++) { if (i && (n - i) % 3 == 0) out[j++] = ','; out[j++] = t[i]; } out[j] = 0;
}

/* Voices-per-key input box: click it (or press L), type a number, Enter to apply, Esc to cancel */
static char vbuf[8]; static int editing, fresh;
static void editBegin(void) { snprintf(vbuf, sizeof vbuf, "%d", A.maxLayers); editing = fresh = 1; SDL_StartTextInput(); }
static void editEnd(int commit) {
    if (commit && vbuf[0]) { int v = atoi(vbuf); v = v < 1 ? 1 : v > MAXL ? MAXL : v; audioSetLayers(v); }
    editing = 0; SDL_StopTextInput();
}
static void editType(const char *s) {
    for (; *s; s++) if (*s >= '0' && *s <= '9') { if (fresh) { vbuf[0] = 0; fresh = 0; } size_t n = strlen(vbuf); if (n < 4) { vbuf[n] = *s; vbuf[n + 1] = 0; } }
}

int main(int argc, char **argv) {
    SDL_SetHint("SDL_WINDOWS_DPI_AWARENESS", "permonitorv2");
    if (SDL_Init(SDL_INIT_VIDEO)) { SDL_ShowSimpleMessageBox(16, "Error", SDL_GetError(), NULL); return 1; }
    SDL_Window *win = SDL_CreateWindow("A+ MIDI Player", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1280, 720, SDL_WINDOW_RESIZABLE);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_PRESENTVSYNC);
    if (!ren) ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_SOFTWARE);
    if (!win || !ren) { SDL_ShowSimpleMessageBox(16, "Error", SDL_GetError(), NULL); return 1; }
    for (int i = 0; i < 2048; i++) { double a = i * 6.283185307 / 2048; wave[i] = (float)((sin(a) + .45 * sin(2 * a) + .22 * sin(3 * a) + .1 * sin(4 * a) + .05 * sin(6 * a)) / 1.4); }
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
        SDL_AudioSpec want = {0}; want.freq = RATE; want.format = AUDIO_F32SYS; want.channels = 2; want.samples = 1024; want.callback = audioCb;
        dev = SDL_OpenAudioDevice(NULL, 0, &want, NULL, 0);
    }
    audioStart(dev != 0); /* with no sound card the engine still runs the song clock */
    if (dev) SDL_PauseAudioDevice(dev, 0);
    startWorkers();
    SDL_EventState(SDL_DROPFILE, SDL_ENABLE);
    if (argc > 1 && argv[1][0] != '-') startLoad(argv[1]);
    SDL_Texture *tex = NULL; double span = 2.0; int byTrack = 0, run = 1, help = 0, mouseKey = -1, barDrag = 0, octave = 60;
    double fps = 60; Uint64 freq = SDL_GetPerformanceFrequency(), prev = SDL_GetPerformanceCounter(), lastAudio = prev; double lastPos = 0, shown = 0;
    static const SDL_Scancode piano[] = {SDL_SCANCODE_Z,SDL_SCANCODE_S,SDL_SCANCODE_X,SDL_SCANCODE_D,SDL_SCANCODE_C,SDL_SCANCODE_V,SDL_SCANCODE_G,
        SDL_SCANCODE_B,SDL_SCANCODE_H,SDL_SCANCODE_N,SDL_SCANCODE_J,SDL_SCANCODE_M,SDL_SCANCODE_COMMA};
    while (run) {
        int ww, wh; SDL_GetRendererOutputSize(ren, &ww, &wh);
        if (ww < 320) ww = 320; if (wh < 240) wh = 240;
        if (!tex || ww != W || wh != H) {
            if (tex) SDL_DestroyTexture(tex);
            W = ww; H = wh; tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, W, H);
        }
        int ui = H >= 1300 ? 2 : 1, barH = 30 * ui, kbH = H / 8, rollTop = barH, rollBot = H - kbH;
        SDL_Event e; int openReq = 0, sfReq = 0;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) run = 0;
            else if (e.type == SDL_TEXTINPUT) { if (editing) editType(e.text.text); }
            else if (e.type == SDL_DROPFILE) { startLoad(e.drop.file); SDL_free(e.drop.file); }
            else if (e.type == SDL_KEYDOWN || e.type == SDL_KEYUP) {
                int down = e.type == SDL_KEYDOWN; SDL_Keycode k = e.key.keysym.sym;
                if (editing) { /* the box owns the keyboard: no piano or shortcuts */
                    if (down && (k == SDLK_RETURN || k == SDLK_KP_ENTER)) editEnd(1);
                    else if (down && k == SDLK_ESCAPE) editEnd(0);
                    else if (down && k == SDLK_BACKSPACE) { if (fresh) { vbuf[0] = 0; fresh = 0; } else if (vbuf[0]) vbuf[strlen(vbuf) - 1] = 0; }
                    continue;
                }
                for (int i = 0; i < 13; i++) if (e.key.keysym.scancode == piano[i] && !e.key.repeat) strike(octave + i, down);
                if (!down) continue;
                if (k == SDLK_ESCAPE) run = 0;
                else if (k == SDLK_o) openReq = 1;
                else if (k == SDLK_SPACE && song) { if (!audioPlaying() && audioPos() >= song->length) seek(-1); audioPlay(!audioPlaying()); }
                else if (k == SDLK_r) seek(-1);
                else if (k == SDLK_LEFT) seek(audioPos() - 5);
                else if (k == SDLK_RIGHT) seek(audioPos() + 5);
                else if (k == SDLK_UP) { span /= 1.25; if (span < 0.1) span = 0.1; }
                else if (k == SDLK_DOWN) { span *= 1.25; if (span > 16) span = 16; }
                else if (k == SDLK_MINUS && A.speed > 0.15) A.speed -= 0.1;
                else if (k == SDLK_EQUALS && A.speed < 3.95) A.speed += 0.1;
                else if (k == SDLK_LEFTBRACKET && A.vol > 0.05f) A.vol -= 0.1f;
                else if (k == SDLK_RIGHTBRACKET && A.vol < 1.45f) A.vol += 0.1f;
                else if (k == SDLK_PAGEDOWN && octave > 24) octave -= 12;
                else if (k == SDLK_PAGEUP && octave < 96) octave += 12;
                else if ((k == SDLK_SEMICOLON && A.minVel > 0) || (k == SDLK_QUOTE && A.minVel < 126)) {
                    A.minVel += k == SDLK_QUOTE ? 1 : -1; audioReseek();
                }
                else if (k == SDLK_l) editBegin();
                else if (k == SDLK_p) { A.drums = !A.drums; audioReseek(); }
                else if (k == SDLK_i) dimSilent = !dimSilent;
                else if (k == SDLK_t) byTrack = !byTrack;
                else if (k == SDLK_F1) help = !help;
                else if (k == SDLK_F11 || k == SDLK_f) SDL_SetWindowFullscreen(win, SDL_GetWindowFlags(win) & SDL_WINDOW_FULLSCREEN_DESKTOP ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
            } else if (e.type == SDL_MOUSEBUTTONDOWN || e.type == SDL_MOUSEBUTTONUP || e.type == SDL_MOUSEMOTION) {
                int mx, my, lw, lh; Uint32 b = SDL_GetMouseState(&mx, &my); SDL_GetWindowSize(win, &lw, &lh);
                mx = mx * W / (lw ? lw : 1); my = my * H / (lh ? lh : 1);
                if (e.type == SDL_MOUSEBUTTONUP) { barDrag = 0; if (mouseKey >= 0) strike(mouseKey, 0); mouseKey = -1; }
                if (e.type == SDL_MOUSEBUTTONDOWN) {
                    int inBox = mx >= W - 272 * ui && mx < W - 136 * ui && my >= barH + 4 * ui && my < barH + 26 * ui;
                    if (editing && !inBox) editEnd(1);
                    if (inBox) { if (!editing) editBegin(); }
                    else if (my < barH) { if (mx < 70 * ui) openReq = 1; else barDrag = mx >= W - SIZEW * ui ? 2 : 1; }
                    else if (mx > W - 130 * ui && my < barH + 30 * ui) sfReq = 1;
                    else if (my >= rollBot) { mouseKey = mx * 128 / W; if (mouseKey > 127) mouseKey = 127; strike(mouseKey, 1); }
                }
                if (barDrag == 1 && (b & SDL_BUTTON_LMASK) && song) seek(song->length * (double)(mx - 70 * ui) / (W - (70 + SIZEW) * ui));
                if (barDrag == 2 && (b & SDL_BUTTON_LMASK)) { /* right = bigger notes */
                    double v = (double)(mx - (W - (SIZEW - 62) * ui)) / ((SIZEW - 74) * ui);
                    span = 16 * pow(0.1 / 16, v < 0 ? 0 : v > 1 ? 1 : v);
                }
            }
        }
        if (sfReq) { char p[4096]; sfMode = 1; int got = openDialog(p, sizeof p); sfMode = 0; if (got) { tsf *n = tsf_load_filename(p); if (n) { tsf_set_output(n, TSF_STEREO_INTERLEAVED, RATE, -10); audioSetSF(n); } else SDL_ShowSimpleMessageBox(16, "SoundFont", "Could not load it", win); } }
        if (openReq) { char path[4096]; if (openDialog(path, sizeof path)) startLoad(path); }
        int st = SDL_AtomicGet(&loadState);
        if (st == 2) {
            freeSong(song); song = pending; pending = NULL; audioSetSong(song, 1);
            const char *b = loadPath; for (const char *p = loadPath; *p; p++) if (*p == '/' || *p == '\\') b = p + 1;
            snprintf(songName, sizeof songName, "%.120s", b); loadErr[0] = 0; SDL_AtomicSet(&loadState, 0);
        } else if (st == 3) SDL_AtomicSet(&loadState, 0);

        /* smooth clock: follow the audio position, interpolate between callbacks */
        Uint64 now = SDL_GetPerformanceCounter(); double dt = (double)(now - prev) / freq; prev = now;
        if (dt > 0) fps = fps * 0.95 + 0.05 / dt;
        double pos = audioPos(); int playing = audioPlaying();
        if (pos != lastPos) { lastPos = pos; lastAudio = now; }
        if (playing) {
            double target = pos + (double)(now - lastAudio) / freq * A.speed;
            shown += dt * A.speed;
            if (fabs(target - shown) > 0.08) shown = target; else shown += (target - shown) * 0.05;
        } else shown = pos;
        double view = playing ? shown - 1024.0 / RATE * A.speed : shown;

        void *mem; int bytes;
        if (SDL_LockTexture(tex, NULL, &mem, &bytes)) continue;
        px = mem; pitch = bytes / 4;
        rect(0, 0, W, H, 0x0B0D12);
        for (int k = 0; k < 128; k += 12) rect(k * W / 128, rollTop, 1, rollBot - rollTop, 0x1C2030);
        if (song) drawNotes(rollTop, rollBot, view, span, byTrack); else memset(R.active, 0, sizeof R.active);
        const uint32_t *active = R.active;
        rect(0, rollBot - 2, W, 2, 0xC8324B);
        for (int k = 0; k < 128; k++) {
            int x = k * W / 128, w = (k + 1) * W / 128 - x;
            uint32_t c = active[k] ? active[k] & 0xFFFFFF : A.live[k] ? 0x4DA3FF : isBlack(k) ? 0x20232B : 0xE8EAF0;
            rect(x, rollBot, w, kbH, c); rect(x, rollBot, 1, kbH, 0x555A66);
            if (isBlack(k)) rect(x, rollBot + kbH * 2 / 3, w, kbH / 3, 0xC8CAD2);
        }
        rect(0, 0, W, barH, 0x171A23);
        rect(4 * ui, 4 * ui, 62 * ui, 22 * ui, 0x2D3446); text(19 * ui, 7 * ui, "Open", 0xFFFFFF, ui);
        char line[512];
        if (song) {
            double f = shown / song->length; if (f < 0) f = 0; if (f > 1) f = 1;
            rect(70 * ui, 0, (int)(f * (W - (70 + SIZEW) * ui)), barH, 0x2B3A5C);
            int b = (int)(shown * 100); if (b < 0) b = 0; if (b >= song->ncum) b = song->ncum - 1;
            uint64_t passed = song->cum[b], nps = passed - song->cum[b > 100 ? b - 100 : 0];
            char a[32], c[32], d[32]; commas(passed, a); commas(song->total, c); commas(nps, d);
            int s = shown < 0 ? 0 : (int)shown, l = (int)song->length;
            snprintf(line, sizeof line, "%s %d:%02d / %d:%02d   Notes %s / %s   NPS %s", playing ? ">" : "||", s / 60, s % 60, l / 60, l % 60, a, c, d);
            text(78 * ui, 7 * ui, line, 0xFFFFFF, ui);
            snprintf(line, sizeof line, "%s   tracks %d   speed %.1fx   %.0f fps   snd %d v %d%%   F1 help", songName, song->tracks, A.speed, fps, atomic_load(&E.statVoices), atomic_load(&E.statLoad));
            rect(4 * ui, barH + 4 * ui, (int)strlen(line) * 8 * ui + 8 * ui, 20 * ui, 0x0B0D12);
            text(8 * ui, barH + 6 * ui, line, 0xC9D1E0, ui);
            uint64_t quiet = 0; for (int i = 0; i <= A.minVel; i++) quiet += song->hist[i];
            commas(quiet, a);
            snprintf(line, sizeof line, "Silent notes: %s (velocity %d or lower)  ;' limit   I dim   drums %s (P)", a, A.minVel, A.drums ? "on" : "off");
            rect(4 * ui, barH + 26 * ui, (int)strlen(line) * 8 * ui + 8 * ui, 20 * ui, 0x0B0D12);
            text(8 * ui, barH + 28 * ui, line, 0xC9D1E0, ui);
        } else text(78 * ui, 7 * ui, "Drop a .mid file on this window, or either press the letter o capital, try it for yourself :D", 0xFFFFFF, ui);
        { /* note size slider, drawn over the right end of the top bar */
            int x0 = W - SIZEW * ui, tx = W - (SIZEW - 62) * ui, tw = (SIZEW - 74) * ui;
            double v = log(span / 16) / log(0.1 / 16);
            rect(x0, 0, SIZEW * ui, barH, 0x171A23);
            text(x0 + 8 * ui, 7 * ui, "Notes:", 0xFFFFFF, ui);
            rect(tx, 14 * ui, tw, 3 * ui, 0x4A5268);
            rect(tx + (int)(v * tw) - 4 * ui, 6 * ui, 8 * ui, 19 * ui, 0x4DA3FF);
        }
        { /* voices-per-key box */
            int x = W - 272 * ui, y = barH + 4 * ui;
            rect(x, y, 130 * ui, 22 * ui, editing ? 0x4DA3FF : 0x2D3446); rect(x + ui, y + ui, 128 * ui, 20 * ui, 0x0B0D12);
            text(x + 6 * ui, y + 3 * ui, "Voices/key", 0xC9D1E0, ui);
            char v[16]; if (editing) snprintf(v, sizeof v, "%s_", vbuf); else snprintf(v, sizeof v, "%d", A.maxLayers);
            text(x + 88 * ui, y + 3 * ui, v, editing ? 0xFFFFFF : 0xFFC94D, ui);
        }
        rect(W - 130 * ui, barH + 4 * ui, 124 * ui, 22 * ui, 0x2D3446);
        text(W - 120 * ui, barH + 7 * ui, "Add your SF!", 0xFFFFFF, ui);
        if (!song && SDL_AtomicGet(&loadState) != 1) { /* start screen */
            text(W / 2 - 14 * 12 * ui, H / 4 - 90 * ui, "A+ MIDI Player", 0xFFFFFF, 3 * ui);
            { const char *msg = "Runs about 1 billion notes! (this depends on ram), try a black mid file!"; text(W / 2 - (int)strlen(msg) * 8 * ui, H / 4 - 36 * ui, msg, 0xFFC94D, 2 * ui); }
        }
        if (SDL_AtomicGet(&loadState) == 1) { snprintf(line, sizeof line, "Loading... %d%%", SDL_AtomicGet(&loadPct)); text(W / 2 - 60 * ui * 2, H / 2 - 16, line, 0xFFFFFF, 2 * ui); }
        else if (loadErr[0]) text(W / 2 - (int)strlen(loadErr) * 8 * ui, H / 2, loadErr, 0xFF6B6B, 2 * ui);
        if (help || (!song && SDL_AtomicGet(&loadState) != 1)) {
            static const char *H_[] = {"Space  play / pause      R  restart", "Left/Right  skip 5s      Up/Down  note size", "- =  speed               [ ]  volume",
                "T  colour by track/channel", "F or F11  fullscreen     Esc  quit", "Play piano: Z S X D C V G B H N J M ,", "PageUp/PageDown  octave   or click keys", "; '  silent-note limit     P  drums", "I  dim silent notes     L  voices per key (pool = 128 x)"};
            for (int i = 0; i < 9; i++) text(W / 2 - 160 * ui, H / 4 + i * 22 * ui, H_[i], 0xC9D1E0, ui);
        }
        SDL_UnlockTexture(tex);
        SDL_RenderCopy(ren, tex, NULL, NULL);
        const char *shot = SDL_getenv("BMP_SHOT");
        if (shot && song && shown > 3) {
            SDL_Surface *sf = SDL_CreateRGBSurfaceWithFormat(0, W, H, 32, SDL_PIXELFORMAT_ARGB8888);
            SDL_RenderReadPixels(ren, NULL, SDL_PIXELFORMAT_ARGB8888, sf->pixels, sf->pitch); SDL_SaveBMP(sf, shot);
            printf("notes=%llu len=%.1f fps=%.0f\n", (unsigned long long)song->total, song->length, fps); run = 0;
        }
        SDL_RenderPresent(ren);
        SDL_Delay(1);
    }
    audioStop();
    if (dev) SDL_CloseAudioDevice(dev);
    SDL_Quit();
    return 0;
}
