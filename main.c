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
#define TSF_IMPLEMENTATION
#include "tsf.h"
static tsf *sf;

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
typedef struct {
    Key k[128]; uint64_t total; int tracks; float length;
    uint64_t hist[128]; /* notes per effective velocity */
    float *starts; /* all note starts, bucketed counts */
    uint64_t *cum; int ncum; /* notes started before each 10 ms */
} Song;

typedef struct { uint64_t at; uint32_t order; uint8_t val; } Cc; /* at = which<<40 | ch<<32 | tick */
static int cmpCc(const void *a, const void *b) {
    const Cc *x = a, *y = b;
    if (x->at != y->at) return x->at < y->at ? -1 : 1;
    return x->order < y->order ? -1 : x->order > y->order;
}
/* channel volume (CC7) or expression (CC11) in force at a tick */
static int ccAt(const Cc *c, size_t n, int which, int ch, uint32_t tick) {
    uint64_t base = (uint64_t)which << 40 | (uint64_t)ch << 32, at = base | tick;
    size_t lo = 0, hi = n; while (lo < hi) { size_t m = (lo + hi) / 2; if (c[m].at <= at) lo = m + 1; else hi = m; }
    return lo && c[lo - 1].at >= base ? c[lo - 1].val : 127;
}
static SDL_atomic_t loadPct, loadState; /* 0 idle, 1 loading, 2 done, 3 failed */
static Song *pending; static char loadPath[4096], loadErr[128], songName[256];

static void freeSong(Song *s) {
    if (!s) return;
    for (int i = 0; i < 128; i++) {
        Key *k = &s->k[i]; for (uint32_t j = 0; j < k->nc; j++) free(k->c[j]);
        free(k->c); free(k->bmax); free(k->pmax);
    }
    free(s->cum); free(s);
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
typedef struct { uint32_t tick; double sec, spt; } Seg;
static double toSec(const Seg *g, int n, uint32_t t) {
    int lo = 0, hi = n - 1;
    while (lo < hi) { int m = (lo + hi + 1) / 2; if (g[m].tick <= t) lo = m; else hi = m - 1; }
    return g[lo].sec + (t - g[lo].tick) * g[lo].spt;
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
/* sorts one key's notes and converts their ticks to seconds (runs on several threads) */
typedef struct { Song *s; const Seg *g; int ng; const Cc *cc; size_t ncc; SDL_atomic_t next, done, fail; float klen[128]; } KJob;
typedef struct { KJob *j; uint64_t *hist; } KArg;
static int keyWorker(void *p) {
    KArg *ar = p; KJob *j = ar->j; Song *s = j->s;
    for (;;) {
        int key = SDL_AtomicAdd(&j->next, 1); if (key >= 128) break;
        Key *k = &s->k[key];
        if (k->len && !SDL_AtomicGet(&j->fail)) {
            uint32_t nb = (k->len + BLK - 1) / BLK;
            if (!sortKey(k) || !(k->bmax = calloc(nb, sizeof(float))) || !(k->pmax = malloc(nb * sizeof(float)))) { SDL_AtomicSet(&j->fail, 1); }
            else {
                float m = 0;
                for (uint32_t i = 0; i < k->len; i++) {
                    Note *n = at(k, i);
                    uint32_t tick = n->s.tick, dur = n->m & DURMAX; int vel = VEL(n);
                    if (j->ncc) vel = vel * ccAt(j->cc, j->ncc, 0, CH(n), tick) * ccAt(j->cc, j->ncc, 1, CH(n), tick) / 16129;
                    ar->hist[vel]++;
                    double a = toSec(j->g, j->ng, tick), ms = (toSec(j->g, j->ng, tick + dur) - a) * 1000;
                    uint32_t d = ms >= DURMAX ? DURMAX : (uint32_t)(ms + 0.5); if (!d && dur) d = 1;
                    n->s.sec = (float)a; n->m = (n->m & 0xFF000000u) | (uint32_t)vel << 17 | d;
                    float end = END(n);
                    if (end > m) m = end;
                    if (end > k->bmax[i / BLK]) k->bmax[i / BLK] = end;
                    k->pmax[i / BLK] = m;
                }
                j->klen[key] = m;
            }
        }
        SDL_AtomicSet(&loadPct, 80 + SDL_AtomicAdd(&j->done, 1) * 20 / 128);
    }
    return 0;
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
    Cc *cc = NULL; size_t ncc = 0, ccc = 0;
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
            if (st == 0xF0 || st == 0xF7) { uint32_t l = vlq(&p, te); if (l > (uint32_t)(te - p)) break; p += l; continue; }
            if (st < 0x80 || st >= 0xF0) break;
            run = st;
            int type = st & 0xF0, ch = st & 15, n = (type == 0xC0 || type == 0xD0) ? 1 : 2;
            if (te - p < n) break;
            int key = p[0] & 127, vel = n == 2 ? p[1] & 127 : 0; p += n;
            if (type == 0xB0 && (key == 7 || key == 11)) {
                if (ncc == ccc) { ccc = ccc ? ccc * 2 : 1024; Cc *x = realloc(cc, ccc * sizeof *cc); if (!x) goto oom; cc = x; }
                cc[ncc] = (Cc){(uint64_t)(key == 11) << 40 | (uint64_t)ch << 32 | tick, (uint32_t)ncc, (uint8_t)vel}; ncc++;
            }
            if (type != 0x80 && type != 0x90) continue;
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
    if (ncc) qsort(cc, ncc, sizeof *cc, cmpCc);
    {   /* every key is independent, so the sorting and time conversion runs on all cores at once */
        KJob job = {0}; job.s = s; job.g = g; job.ng = ng; job.cc = cc; job.ncc = ncc;
        int nt = SDL_GetCPUCount(); if (nt < 1) nt = 1; if (nt > 8) nt = 8;
        static uint64_t hs[16][128]; memset(hs, 0, sizeof hs);
        KArg ar[16]; SDL_Thread *th[16] = {0};
        for (int t = 0; t < nt; t++) { ar[t] = (KArg){&job, hs[t]}; if (t) th[t] = SDL_CreateThread(keyWorker, "keys", &ar[t]); }
        keyWorker(&ar[0]);
        for (int t = 1; t < nt; t++) if (th[t]) SDL_WaitThread(th[t], NULL);
        if (SDL_AtomicGet(&job.fail)) { free(g); goto oom; }
        for (int t = 0; t < nt; t++) for (int v = 0; v < 128; v++) s->hist[v] += hs[t][v];
        for (int key = 0; key < 128; key++) if (job.klen[key] > s->length) s->length = job.klen[key];
    }
    free(g);
    s->ncum = (int)(s->length * 100) + 2;
    if (!(s->cum = calloc(s->ncum, sizeof *s->cum))) goto oom;
    for (int key = 0; key < 128; key++) for (uint32_t i = 0; i < s->k[key].len; i++) {
        int b = (int)(at(&s->k[key], i)->s.sec * 100) + 1; if (b >= s->ncum) b = s->ncum - 1; s->cum[b]++;
    }
    for (int i = 1; i < s->ncum; i++) s->cum[i] += s->cum[i - 1];
    ok = 1; goto done;
oom: strcpy(loadErr, "Out of memory");
done: free(buf); free(cc); free(tm); if (open) for (int i = 0; i < 16 * 128; i++) free(((Queue *)open)[i].v); free(open); return ok;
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

/* ---------- audio: one voice per key, so note density never overloads it ---------- */
#define RATE 48000
#define BLOCK 128
static Song *song;
static struct { double pos, speed; int playing; float vol; uint32_t next[128]; float held[128];
    float phase[128], amp[128]; int down[128], live[128]; float drum, lim, slim; int minVel, drums, curve; uint32_t rng; } A = { .speed = 1, .vol = 0.7f, .lim = 1, .slim = 1, .rng = 1, .curve = 1, .minVel = 5, .drums = 1 };
static float wave[2][2048]; /* wave[1] has fewer harmonics for the highest keys so they can't alias */
static SDL_AudioDeviceID dev;

static uint32_t lowerStart(const Key *k, float t) {
    uint32_t lo = 0, hi = k->len; while (lo < hi) { uint32_t m = lo + (hi - lo) / 2; if (at(k, m)->s.sec < t) lo = m + 1; else hi = m; } return lo;
}
static void seek(double t) {
    SDL_LockAudioDevice(dev);
    double max = song ? song->length : 0;
    A.pos = t > max ? max : t < -1 ? -1 : t;
    for (int i = 0; i < 128; i++) { A.next[i] = song ? lowerStart(&song->k[i], (float)A.pos) : 0; A.held[i] = 0; A.amp[i] = 0; }
    SDL_UnlockAudioDevice(dev);
}
/* velocity curve: 0 soft, 1 normal, 2 hard (applied to the built-in sound and to SoundFonts) */
static float curveVel(int vel) {
    float x = vel / 127.f; static const float g[3] = {0.65f, 1.0f, 1.6f};
    return powf(x, g[A.curve]);
}
static void audio(void *u, Uint8 *out, int bytes) {
    (void)u; float *f = (float *)out; int frames = bytes / 8;
    for (int off = 0; off < frames; off += BLOCK) {
        int n = frames - off < BLOCK ? frames - off : BLOCK; float mixL[BLOCK] = {0}, mixR[BLOCK] = {0};
        double t1 = A.pos + n * A.speed / RATE;
        if (A.playing && song) {
            /* sound is capped at 15 million notes per second; past that, extra notes are skipped (the picture still shows them all) */
            double budget = 15000000.0 * n * A.speed / RATE; static unsigned rot;
            for (int kk = 0; kk < 128; kk++) {
                int key = (kk + rot) & 127; /* start key moves each block so no pitch is favoured */
                Key *k = &song->k[key]; int vel = 0, drum = 0; uint32_t i = A.next[key];
                for (; i < k->len && at(k, i)->s.sec < t1; i++) {
                    if (budget < 1) { uint32_t j = lowerStart(k, (float)t1); if (j > i + 1) i = j - 1; }
                    budget -= 1;
                    Note *q = at(k, i);
                    if (VEL(q) <= A.minVel) continue; /* silent: never sounds */
                    if (CH(q) == 9) { if (A.drums && VEL(q) > drum) drum = VEL(q); continue; }
                    if (VEL(q) > vel) vel = VEL(q);
                    if (END(q) > A.held[key]) A.held[key] = END(q);
                }
                A.next[key] = i;
                if (vel) { float cv = curveVel(vel); A.amp[key] = 0.18f * cv * cv; }
                if (drum && drum / 127.f * 0.1f > A.drum) A.drum = drum / 127.f * 0.1f;
                A.down[key] = A.held[key] > t1;
                if (sf && vel) { tsf_note_off(sf, 0, key); tsf_note_on(sf, 0, key, curveVel(vel)); }
            }
            rot += 37; A.pos = t1;
            if (A.pos > song->length + 1) A.playing = 0;
        } else memset(A.down, 0, sizeof A.down);
        for (int key = 0; key < 128; key++) {
            float a = A.amp[key]; if (a < 0.0002f) { A.amp[key] = 0; continue; }
            float hz = 440.f * powf(2, (key - 69) / 12.f), step = hz * 2048 / RATE, ph = A.phase[key];
            float dec = (A.down[key] || A.live[key]) ? 0.9994f - key * 0.000004f : 0.975f;
            /* per-sample decay; low notes ring longer */
            float perSample = powf(dec, 1.f / 8);
            float gain = key < 48 ? 1.2f : key > 84 ? 0.6f : 1.f;
            /* low notes sit a little left, high notes a little right; the waveform is read with interpolation so high notes stay clean */
            const float *w = wave[key >= 96]; float pan = 0.5f + (key - 64) * 0.004f; pan = pan < 0.2f ? 0.2f : pan > 0.8f ? 0.8f : pan;
            float gl = sqrtf(1 - pan) * 1.4142f * gain, gr = sqrtf(pan) * 1.4142f * gain;
            for (int j = 0; j < n; j++) {
                int i0 = (int)ph; float fr = ph - i0, v = (w[i0 & 2047] + (w[(i0 + 1) & 2047] - w[i0 & 2047]) * fr) * a;
                mixL[j] += v * gl; mixR[j] += v * gr; ph += step; if (ph >= 2048) ph -= 2048; a *= perSample;
            }
            A.phase[key] = ph; A.amp[key] = a;
        }
        if (sf) for (int k = 0; k < 128; k++) if (!A.down[k] && !A.live[k]) tsf_note_off(sf, 0, k);
        for (int j = 0; j < n; j++) {
            if (A.drum > 0.0002f) { A.rng ^= A.rng << 13; A.rng ^= A.rng >> 17; A.rng ^= A.rng << 5; float nz = ((A.rng & 0xFFFF) / 32768.f - 1) * A.drum; mixL[j] += nz; mixR[j] += nz; A.drum *= 0.996f; }
            float l = mixL[j] * A.vol, r = mixR[j] * A.vol, mx = fabsf(l) > fabsf(r) ? fabsf(l) : fabsf(r), m = mx * A.lim;
            if (m > 0.9f) A.lim = 0.9f / mx; else A.lim += (1 - A.lim) * 0.0002f;
            f[(off + j) * 2] = l * A.lim; f[(off + j) * 2 + 1] = r * A.lim;
        }
        if (sf) {
            tsf_render_float(sf, f + off * 2, n, 0);
            /* many voices at once get a little quieter, so loud and soft notes stay different; a gentle limiter catches the rest */
            float g = A.vol / sqrtf(1.f + tsf_active_voice_count(sf) / 48.f);
            for (int j = 0; j < n; j++) {
                float l = f[(off + j) * 2] * g, r = f[(off + j) * 2 + 1] * g, m = fabsf(l) > fabsf(r) ? fabsf(l) : fabsf(r);
                if (m * A.slim > 0.85f) A.slim = 0.85f / m; else A.slim += (1 - A.slim) * 0.0004f;
                l *= A.slim; r *= A.slim;
                f[(off + j) * 2] = l > 0.95f ? 0.95f : l < -0.95f ? -0.95f : l; f[(off + j) * 2 + 1] = r > 0.95f ? 0.95f : r < -0.95f ? -0.95f : r;
            }
        }
    }
}
static void strike(int key, int on) {
    SDL_LockAudioDevice(dev); A.live[key] = on; if (on) A.amp[key] = 0.18f; if (sf && on) tsf_note_on(sf, 0, key, 0.8f); SDL_UnlockAudioDevice(dev);
}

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

static void drawScene(double view, double span, int byTrack, int rollTop, int rollBot, int kbH) {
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
    (void)out; (void)size; return 0;
#endif
}
static void startLoad(const char *path) {
    if (SDL_AtomicGet(&loadState) == 1) return;
    snprintf(loadPath, sizeof loadPath, "%s", path);
    /* release the old song first so two big files are never in memory together */
    if (dev) SDL_LockAudioDevice(dev);
    Song *old = song; song = NULL; A.playing = 0;
    if (dev) SDL_UnlockAudioDevice(dev);
    freeSong(old);
    SDL_AtomicSet(&loadPct, 0); SDL_AtomicSet(&loadState, 1);
    SDL_Thread *t = SDL_CreateThread(loader, "load", NULL);
    if (t) SDL_DetachThread(t); else SDL_AtomicSet(&loadState, 0);
}
static void commas(uint64_t v, char *out) {
    char t[32]; int n = snprintf(t, sizeof t, "%llu", (unsigned long long)v), j = 0;
    for (int i = 0; i < n; i++) { if (i && (n - i) % 3 == 0) out[j++] = ','; out[j++] = t[i]; } out[j] = 0;
}


/* ---------- render mode: draws every frame offline and plays the song through the loaded SoundFont into an MP4 ---------- */
#ifdef _WIN32
#define POPEN _popen
#define PCLOSE _pclose
#define QUOTE_ALL 1
#define NULLDEV "NUL"
#define WMODE "wb"
#define EXESFX ".exe"
#else
#define POPEN popen
#define PCLOSE pclose
#define QUOTE_ALL 0
#define NULLDEV "/dev/null"
#define WMODE "w"
#define EXESFX ""
#endif
#define RW 1920
#define RH 1080
#define RFPS 60
static void message(SDL_Window *win, const char *title, const char *text) { SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_INFORMATION, title, text, win); }
static void progress(SDL_Renderer *ren, SDL_Texture *tex, const char *what, double f, const char *path) {
    void *mem; int bytes; if (SDL_LockTexture(tex, NULL, &mem, &bytes)) return;
    px = mem; pitch = bytes / 4; int ui = H >= 1300 ? 2 : 1;
    rect(0, 0, W, H, 0x0B0D12);
    char line[300]; if (f < 0) f = 0; if (f > 1) f = 1;
    snprintf(line, sizeof line, "%s %d%%", what, (int)(f * 100));
    text(W / 2 - (int)strlen(line) * 8 * ui, H / 2 - 40 * ui, line, 0xFFFFFF, 2 * ui);
    rect(W / 4, H / 2, W / 2, 16 * ui, 0x2D3446); rect(W / 4, H / 2, (int)(f * (W / 2)), 16 * ui, 0x4DA3FF);
    text(W / 4, H / 2 + 32 * ui, "Esc = cancel", 0xC9D1E0, ui);
    snprintf(line, sizeof line, "%.200s", path); text(W / 4, H / 2 + 56 * ui, line, 0x8B93A7, ui);
    SDL_UnlockTexture(tex); SDL_RenderCopy(ren, tex, NULL, NULL); SDL_RenderPresent(ren);
}
static int cancelled(void) {
    SDL_Event e; int c = 0;
    while (SDL_PollEvent(&e)) if (e.type == SDL_QUIT || (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE)) c = 1;
    return c;
}
static void renderMp4(SDL_Window *win, SDL_Renderer *ren, SDL_Texture *tex, double span, int byTrack) {
    if (!song) { message(win, "Render", "Open a MIDI file first (click Open, or drop a .mid file on the window), then click Render MP4 again."); return; }
    if (!sf) {
        const SDL_MessageBoxButtonData btn[] = {{SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, 1, "Use built-in sound"}, {SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "Cancel"}};
        SDL_MessageBoxData box = {SDL_MESSAGEBOX_INFORMATION, win, "Render to MP4", "No SoundFont is loaded. Click \"Add your SF!\" first to render with your SoundFont, or use the built-in sound.", 2, btn, NULL};
        int pick = 0; if (SDL_ShowMessageBox(&box, &pick) || pick != 1) return;
    }
    /* output sits next to the MIDI file */
    char out[4200], raw[4300], log[4300], ff[4300] = "ffmpeg", cmd[13000]; int local = 0;
    snprintf(out, sizeof out, "%s", loadPath);
    { char *dot = strrchr(out, '.'), *s1 = strrchr(out, '/'), *s2 = strrchr(out, '\\'); char *sl = s1 > s2 ? s1 : s2; if (dot && (!sl || dot > sl)) *dot = 0; }
    strncat(out, ".mp4", sizeof out - strlen(out) - 1);
    snprintf(raw, sizeof raw, "%s.audio.tmp", out); snprintf(log, sizeof log, "%s.log", out);
    { const char *bp = SDL_GetBasePath(); if (bp) { char t[4300]; snprintf(t, sizeof t, "%sffmpeg%s", bp, EXESFX); FILE *f = fopen(t, "rb"); if (f) { fclose(f); snprintf(ff, sizeof ff, "\"%s\"", t); local = 1; } } }
    snprintf(cmd, sizeof cmd, QUOTE_ALL ? "\"%s -version 2>&1\"" : "%s -version 2>&1", ff);
    if (!local) { char b[64] = {0}; FILE *p = POPEN(cmd, "r"); if (p) { if (fread(b, 1, 14, p) < 1) b[0] = 0; PCLOSE(p); }
      if (!local && strncmp(b, "ffmpeg version", 14)) { message(win, "Render needs ffmpeg", "Could not find ffmpeg.exe. It must be in the same folder as this program and named exactly ffmpeg.exe, then try again.\nGet it from https://github.com/BtbN/FFmpeg-Builds/releases (ffmpeg-master-latest-win64-gpl.zip, the file is inside the bin folder)."); return; } }

    /* watermark: asked every time; the picture is watermark.png next to the program */
    char wmx[9000] = "";
    {
        const SDL_MessageBoxButtonData wb[] = {{SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, 1, "Yes"}, {SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "No"}};
        SDL_MessageBoxData wbox = {SDL_MESSAGEBOX_INFORMATION, win, "Watermark", "Do you want a watermark?", 2, wb, NULL};
        int want = 0; if (SDL_ShowMessageBox(&wbox, &want)) want = 0;
        if (want == 1) {
            char t[4300] = ""; const char *bp = SDL_GetBasePath(); FILE *f = NULL;
            if (bp) { snprintf(t, sizeof t, "%swatermark.png", bp); f = fopen(t, "rb"); }
            if (f) { fclose(f);
                snprintf(wmx, sizeof wmx, " -i \"%s\" -filter_complex \"[2:v]format=rgba,scale=%d:-1,colorchannelmixer=aa=0.85[w];[0:v][w]overlay=main_w-overlay_w-24:24[v]\" -map \"[v]\" -map 1:a", t, RW / 4);
            } else message(win, "Watermark", "watermark.png was not found next to this program, so this video will be made without a watermark.");
        }
    }

    /* 1. the sound: run the same synth, as fast as the computer can, into a temporary file */
    if (dev) SDL_PauseAudioDevice(dev, 1);
    double sv = A.speed, svpos = A.pos; A.speed = 1; seek(-1); A.playing = 1; if (sf) tsf_reset(sf);
    double secs = song->length + 4.0; long aframes = (long)(secs * RATE), done = 0; int ok = 1, stop = 0;
    FILE *fa = fopen(raw, "wb"); if (!fa) ok = 0;
    float *ab = malloc(1024 * 2 * sizeof(float)); Uint64 f0 = SDL_GetPerformanceFrequency(), last = 0;
    while (ok && done < aframes) {
        int n = aframes - done < 1024 ? (int)(aframes - done) : 1024;
        audio(NULL, (Uint8 *)ab, n * 8);
        if (fwrite(ab, 8, n, fa) != (size_t)n) ok = 0;
        done += n;
        Uint64 now = SDL_GetPerformanceCounter();
        if ((now - last) * 4 > f0) { last = now; if (cancelled()) { stop = 1; break; } progress(ren, tex, "Rendering sound", (double)done / aframes, out); }
    }
    free(ab); if (fa) fclose(fa);

    /* 2. the picture: every frame is drawn off screen and handed to ffmpeg */
    FILE *pipe = NULL; uint32_t *fb = NULL; long frames = (long)(secs * RFPS), fr = 0;
    if (ok && !stop) {
        snprintf(cmd, sizeof cmd, QUOTE_ALL ? "\"%s -y -loglevel error -f rawvideo -pix_fmt bgra -s %dx%d -r %d -i - -f f32le -ar %d -ac 2 -i \"%s\"%s -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p -c:a aac -b:a 192k -shortest \"%s\" 2> \"%s\"\""
            : "%s -y -loglevel error -f rawvideo -pix_fmt bgra -s %dx%d -r %d -i - -f f32le -ar %d -ac 2 -i \"%s\"%s -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p -c:a aac -b:a 192k -shortest \"%s\" 2> \"%s\"",
            ff, RW, RH, RFPS, RATE, raw, wmx, out, log);
        pipe = POPEN(cmd, WMODE); fb = malloc((size_t)RW * RH * 4);
        if (!pipe || !fb) ok = 0;
        uint32_t *spx = px; int sW = W, sH = H, sp = pitch, kb = RH / 8; last = 0;
        while (ok && fr < frames) {
            px = fb; W = RW; H = RH; pitch = RW;
            drawScene(-1.0 + (double)fr / RFPS, span, byTrack, 0, RH - kb, kb);
            px = spx; W = sW; H = sH; pitch = sp;
            if (fwrite(fb, 4, (size_t)RW * RH, pipe) != (size_t)RW * RH) ok = 0;
            fr++;
            Uint64 now = SDL_GetPerformanceCounter();
            if ((now - last) * 4 > f0) { last = now; if (cancelled()) { stop = 1; break; } progress(ren, tex, "Rendering video", (double)fr / frames, out); }
        }
    }
    free(fb); int code = pipe ? PCLOSE(pipe) : -1; remove(raw);
    A.speed = sv; A.playing = 0; seek(svpos < 0 ? 0 : svpos); if (sf) tsf_reset(sf); if (dev) SDL_PauseAudioDevice(dev, 0);
    if (stop) { remove(out); remove(log); message(win, "Render", "Cancelled."); }
    else if (!ok || code != 0) { char m[4400]; snprintf(m, sizeof m, "Rendering failed. Details may be in:\n%s", log); message(win, "Render", m); }
    else { remove(log); char m[4400]; snprintf(m, sizeof m, "Done! Saved:\n%s", out); message(win, "Render", m); }
}

int main(int argc, char **argv) {
    SDL_SetHint("SDL_WINDOWS_DPI_AWARENESS", "permonitorv2");
    if (SDL_Init(SDL_INIT_VIDEO)) { SDL_ShowSimpleMessageBox(16, "Error", SDL_GetError(), NULL); return 1; }
    SDL_Window *win = SDL_CreateWindow("A+ MIDI Player", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1280, 720, SDL_WINDOW_RESIZABLE);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_PRESENTVSYNC);
    if (!ren) ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_SOFTWARE);
    if (!win || !ren) { SDL_ShowSimpleMessageBox(16, "Error", SDL_GetError(), NULL); return 1; }
    for (int i = 0; i < 2048; i++) { double a = i * 6.283185307 / 2048; wave[0][i] = (float)((sin(a) + .45 * sin(2 * a) + .22 * sin(3 * a) + .1 * sin(4 * a) + .05 * sin(6 * a)) / 1.4); wave[1][i] = (float)((sin(a) + .35 * sin(2 * a)) / 1.2); }
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
        SDL_AudioSpec want = {0}; want.freq = RATE; want.format = AUDIO_F32SYS; want.channels = 2; want.samples = 1024; want.callback = audio;
        dev = SDL_OpenAudioDevice(NULL, 0, &want, NULL, 0);
        if (dev) SDL_PauseAudioDevice(dev, 0);
    }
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
        SDL_Event e; int openReq = 0, sfReq = 0, renderReq = 0;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) run = 0;
            else if (e.type == SDL_DROPFILE) { startLoad(e.drop.file); SDL_free(e.drop.file); }
            else if (e.type == SDL_KEYDOWN || e.type == SDL_KEYUP) {
                int down = e.type == SDL_KEYDOWN; SDL_Keycode k = e.key.keysym.sym;
                for (int i = 0; i < 13; i++) if (e.key.keysym.scancode == piano[i] && !e.key.repeat) strike(octave + i, down);
                if (!down) continue;
                if (k == SDLK_ESCAPE) run = 0;
                else if (k == SDLK_o) openReq = 1;
                else if (k == SDLK_e) renderReq = 1;
                else if (k == SDLK_SPACE && song) { if (!A.playing && A.pos >= song->length) seek(-1); SDL_LockAudioDevice(dev); A.playing = !A.playing; SDL_UnlockAudioDevice(dev); }
                else if (k == SDLK_r) seek(-1);
                else if (k == SDLK_LEFT) seek(A.pos - 5);
                else if (k == SDLK_RIGHT) seek(A.pos + 5);
                else if (k == SDLK_UP) { span /= 1.25; if (span < 0.1) span = 0.1; }
                else if (k == SDLK_DOWN) { span *= 1.25; if (span > 16) span = 16; }
                else if (k == SDLK_MINUS && A.speed > 0.15) A.speed -= 0.1;
                else if (k == SDLK_EQUALS && A.speed < 3.95) A.speed += 0.1;
                else if (k == SDLK_LEFTBRACKET && A.vol > 0.05f) A.vol -= 0.1f;
                else if (k == SDLK_RIGHTBRACKET && A.vol < 1.45f) A.vol += 0.1f;
                else if (k == SDLK_PAGEDOWN && octave > 24) octave -= 12;
                else if (k == SDLK_PAGEUP && octave < 96) octave += 12;
                else if ((k == SDLK_SEMICOLON && A.minVel > 0) || (k == SDLK_QUOTE && A.minVel < 126)) {
                    SDL_LockAudioDevice(dev); A.minVel += k == SDLK_QUOTE ? 1 : -1; SDL_UnlockAudioDevice(dev); seek(A.pos);
                }
                else if (k == SDLK_p) { A.drums = !A.drums; seek(A.pos); }
                else if (k == SDLK_k) { SDL_LockAudioDevice(dev); A.curve = (A.curve + 1) % 3; SDL_UnlockAudioDevice(dev); }
                else if (k == SDLK_i) dimSilent = !dimSilent;
                else if (k == SDLK_t) byTrack = !byTrack;
                else if (k == SDLK_F1) help = !help;
                else if (k == SDLK_F11 || k == SDLK_f) SDL_SetWindowFullscreen(win, SDL_GetWindowFlags(win) & SDL_WINDOW_FULLSCREEN_DESKTOP ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
            } else if (e.type == SDL_MOUSEBUTTONDOWN || e.type == SDL_MOUSEBUTTONUP || e.type == SDL_MOUSEMOTION) {
                int mx, my, lw, lh; Uint32 b = SDL_GetMouseState(&mx, &my); SDL_GetWindowSize(win, &lw, &lh);
                mx = mx * W / (lw ? lw : 1); my = my * H / (lh ? lh : 1);
                if (e.type == SDL_MOUSEBUTTONUP) { barDrag = 0; if (mouseKey >= 0) strike(mouseKey, 0); mouseKey = -1; }
                if (e.type == SDL_MOUSEBUTTONDOWN) {
                    if (my < barH) { if (mx < 70 * ui) openReq = 1; else barDrag = mx >= W - SIZEW * ui ? 2 : 1; }
                    else if (mx > W - 130 * ui && my < barH + 30 * ui) sfReq = 1;
                    else if (mx > W - 130 * ui && my < barH + 56 * ui) renderReq = 1;
                    else if (my >= rollBot) { mouseKey = mx * 128 / W; if (mouseKey > 127) mouseKey = 127; strike(mouseKey, 1); }
                }
                if (barDrag == 1 && (b & SDL_BUTTON_LMASK) && song) seek(song->length * (double)(mx - 70 * ui) / (W - (70 + SIZEW) * ui));
                if (barDrag == 2 && (b & SDL_BUTTON_LMASK)) { /* right = bigger notes */
                    double v = (double)(mx - (W - (SIZEW - 62) * ui)) / ((SIZEW - 74) * ui);
                    span = 16 * pow(0.1 / 16, v < 0 ? 0 : v > 1 ? 1 : v);
                }
            }
        }
        if (sfReq) { char p[4096]; sfMode = 1; int got = openDialog(p, sizeof p); sfMode = 0; if (got) { tsf *n = tsf_load_filename(p); if (n) { tsf_set_output(n, TSF_STEREO_INTERLEAVED, RATE, -10); tsf_set_max_voices(n, 512); SDL_LockAudioDevice(dev); tsf_close(sf); sf = n; SDL_UnlockAudioDevice(dev); } else SDL_ShowSimpleMessageBox(16, "SoundFont", "Could not load it", win); } }
        if (renderReq && SDL_AtomicGet(&loadState) != 1) { renderMp4(win, ren, tex, span, byTrack); prev = SDL_GetPerformanceCounter(); lastAudio = prev; shown = A.pos; }
        if (openReq) { char path[4096]; if (openDialog(path, sizeof path)) startLoad(path); }
        int st = SDL_AtomicGet(&loadState);
        if (st == 2) {
            SDL_LockAudioDevice(dev); freeSong(song); song = pending; pending = NULL; A.playing = 1; SDL_UnlockAudioDevice(dev);
            seek(-1);
            const char *b = loadPath; for (const char *p = loadPath; *p; p++) if (*p == '/' || *p == '\\') b = p + 1;
            snprintf(songName, sizeof songName, "%.120s", b); loadErr[0] = 0; SDL_AtomicSet(&loadState, 0);
        } else if (st == 3) SDL_AtomicSet(&loadState, 0);

        /* smooth clock: follow the audio position, interpolate between callbacks */
        Uint64 now = SDL_GetPerformanceCounter(); double dt = (double)(now - prev) / freq; prev = now;
        if (dt > 0) fps = fps * 0.95 + 0.05 / dt;
        if (!dev && A.playing && song) A.pos += dt * A.speed;
        SDL_LockAudioDevice(dev); double pos = A.pos; int playing = A.playing; SDL_UnlockAudioDevice(dev);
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
        drawScene(view, span, byTrack, rollTop, rollBot, kbH);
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
            snprintf(line, sizeof line, "%s   tracks %d   speed %.1fx   %.0f fps   F1 help", songName, song->tracks, A.speed, fps);
            rect(4 * ui, barH + 4 * ui, (int)strlen(line) * 8 * ui + 8 * ui, 20 * ui, 0x0B0D12);
            text(8 * ui, barH + 6 * ui, line, 0xC9D1E0, ui);
            uint64_t quiet = 0; for (int i = 0; i <= A.minVel; i++) quiet += song->hist[i];
            commas(quiet, a);
            snprintf(line, sizeof line, "Silent notes: %s (velocity %d or lower)  ;' limit   I dim   drums %s (P)   velocity curve: %s (K)", a, A.minVel, A.drums ? "on" : "off", A.curve == 0 ? "soft" : A.curve == 1 ? "normal" : "hard");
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
        rect(W - 130 * ui, barH + 4 * ui, 124 * ui, 22 * ui, 0x2D3446);
        text(W - 120 * ui, barH + 7 * ui, "Add your SF!", 0xFFFFFF, ui);
        rect(W - 130 * ui, barH + 30 * ui, 124 * ui, 22 * ui, 0x2D3446);
        text(W - 120 * ui, barH + 33 * ui, "Render MP4", 0xFFFFFF, ui);
        if (!song && SDL_AtomicGet(&loadState) != 1) { /* start screen */
            text(W / 2 - 17 * 12 * ui, H / 4 - 90 * ui, "ZxZ's MIDI Player", 0xFFFFFF, 3 * ui);
            { const char *msg = "Runs about 1 billion notes! (this depends on ram), try a black mid file!"; text(W / 2 - (int)strlen(msg) * 8 * ui, H / 4 - 36 * ui, msg, 0xFFC94D, 2 * ui); }
        }
        if (SDL_AtomicGet(&loadState) == 1) { snprintf(line, sizeof line, "Loading... %d%%", SDL_AtomicGet(&loadPct)); text(W / 2 - 60 * ui * 2, H / 2 - 16, line, 0xFFFFFF, 2 * ui); }
        else if (loadErr[0]) text(W / 2 - (int)strlen(loadErr) * 8 * ui, H / 2, loadErr, 0xFF6B6B, 2 * ui);
        if (help || (!song && SDL_AtomicGet(&loadState) != 1)) {
            static const char *H_[] = {"Space  play / pause      R  restart", "Left/Right  skip 5s      Up/Down  note size", "- =  speed               [ ]  volume",
                "T  colour by track/channel", "F or F11  fullscreen     Esc  quit", "Play piano: Z S X D C V G B H N J M ,", "PageUp/PageDown  octave   or click keys", "; '  silent-note limit     P  drums", "I  dim silent notes     E  render MP4", "K  velocity curve: soft / normal / hard"};
            for (int i = 0; i < 10; i++) text(W / 2 - 160 * ui, H / 4 + i * 22 * ui, H_[i], 0xC9D1E0, ui);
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
    if (dev) SDL_CloseAudioDevice(dev);
    SDL_Quit();
    return 0;
}
