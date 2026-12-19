/* A+ MIDI Player audio engine. Included by main.c after tsf.h, Song and lowerStart().
 *
 *  render thread --> ring (16384 frames) --> device callback (copy only, never blocks)
 *
 *  - Everything that makes sound runs on the render thread. The UI talks to it through a small command queue
 *    (seek, play, song, soundfont, voice limit, live keys), so the UI never waits for a busy audio block.
 *  - Every key owns a fixed range of SoundFont voices. Keys are independent, so they are rendered in parallel
 *    on worker threads (dynamic hand-out, one private accumulator per thread, summed at the end).
 *  - All onsets on a key inside one block collapse into ONE voice per matching region. Power-sum gain
 *    sqrt(sum v^2)/vmax stands in for the stack, so a thousand notes cost one voice start, not a thousand.
 *  - Each voice is released at the end time of its own notes (not "when the whole key is up"), the oldest voice
 *    on a key fades in 10 ms when Voices/key is exceeded (no more hard cut / restart of the whole key).
 *  - Lookahead peak limiter (1.3 ms) instead of an instant-attack gain clamp.
 *  - Event time is independent of block size. Every note start and end is placed at its own sample inside the block
 *    (each voice carries a start delay and a release offset that the renderer honours). A note arriving shortly after a
 *    voice started on its key (a randomized 6-18 ms hold-off, from the sample clock) does not start another voice: it
 *    kicks the running one at its own sample, adding its strength in power without a new attack, so fast repeats
 *    follow the MIDI timing instead of becoming a retrigger tone. BLOCK is purely a cost knob: a bigger block means
 *    fewer thread hand-offs and scans per second, and the sound stays the same.
 */
#include <stdatomic.h>
#define RATE 48000
#ifndef GRAIN
#define GRAIN 128        /* samples: song-position stamp spacing and the block size used when no song plays. Block sizes are multiples of it. */
#endif
#ifndef BLOCK
#define BLOCK 512        /* longest render block, samples, used while a song plays: a multiple of GRAIN that divides RINGF
                            (try -DBLOCK=128 .. 2048). With no song playing the engine renders GRAIN-sized blocks for live-key latency. */
#endif
#define MAXL 64          /* Voices/key limit (UI allows 1..64) */
#define MAXR 6           /* SoundFont regions sounding at once for one key+velocity (layers/stereo pairs) */
#define RINGF 16384u     /* output ring, frames (power of two, multiple of BLOCK) */
#define NSTAMP (RINGF / GRAIN)   /* song-position stamps, one per GRAIN frames of the ring */
_Static_assert(BLOCK % GRAIN == 0 && RINGF % BLOCK == 0, "BLOCK must be a multiple of GRAIN and divide RINGF");
#define LA 64            /* limiter lookahead, samples */
#define GMAX 16.f        /* largest gain a merged stack may add (+24 dB) */
#ifndef EXACT
#define EXACT 1          /* 1: every note starts its own voice at its exact (sub-sample) time; the hold-off merge below is only the fallback
                            when a key runs out of voices. 0: old behaviour, fast repeats become kicks. */
#endif
#ifndef XV
#define XV 320           /* extra voices per key for notes in flight at once (each fades 10 ms after being replaced): about XV/0.021 starts/s per key (15 kHz at 320) */
#endif
#ifndef STEAL
#define STEAL 1          /* which voice a full key gives up: 1 = the one with the least sound still to come, 0 = a fading one, else the oldest */
#endif
#define FADE_MIN 48      /* replaced voices fade over 8x the gap since the key's previous start, between FADE_MIN and FADE_MAX samples */
#define FADE_MAX 480
#define MERGE_MS 12      /* hold-off after a voice starts on a key, during which new notes kick it instead (each time 0.5x-1.5x of this) */
#define KMAX 64          /* kicks per key per block; closer than KMIN samples they are summed into one */
#define KMIN 8
#define MAXWORK 16
#define PAR_MIN 96       /* go parallel above this many sounding voices */

typedef struct { int v[MAXR], nv; unsigned tag; float end, amp; int rel; long long t0; int win, kblk, kfirst, kcount; } Slot; /* one voice group; t0/win: start (sample clock) and hold-off; k*: this block's kicks */
typedef struct { int off; float a; } Kick; /* a note landing on a running voice: sample in the block, strength */
typedef struct { Slot s[MAXL]; int head, n; } KeyRing;                          /* oldest first */
typedef struct { int start, stop, fresh, kfirst, kcount; float scale; int quick; } VT; /* scale: the voice's present strength (velocity x gain) */
/* VT: */ /* per voice, this block: samples to wait before it starts, sample to release at (-1 none), not rendered yet */
typedef struct { int type, a, b; double d; void *p; SDL_sem *ack; } Cmd;
enum { C_SEEK, C_PLAY, C_SONG, C_SF, C_POOL, C_STRIKE };

/* settings the UI changes directly (plain word-sized fields, read by the render thread) */
static struct { double speed; float vol; int minVel, drums, maxLayers; int live[128]; }
    A = { .speed = 1, .vol = 0.7f, .minVel = 5, .drums = 1, .maxLayers = 4 };

static struct {
    tsf *sf; Song *song; double pos; int playing, layers, R, V, vOverride; unsigned tag; float **remain; int nreg; /* per region: share of sample energy still to come, by 1024-sample chunk */
    uint32_t next[128]; float held[128];
    int hw[128]; /* per key: voices above this index in its range are all idle (scans stop there) */
    KeyRing kr[128]; Slot live[128]; int liveOn[128]; VT *vt; /* vt: one per voice of the pool */
    Kick kb[128][KMAX]; int kn[128]; long long clock; unsigned blk; /* this block's kicks per key; frames rendered so far; block serial */
    int bn; double bpos, bspd, bend; /* song time and speed at the start of the block being built (event offsets are measured from here) */
    float phase[128], amp[128]; float drum, drumPend; int drumAt; uint32_t rng; 
    /* limiter */
    float dly[LA][2], nd[LA + 1]; double gsum, gm[LA]; float gr; int di, ni, gi; int nolimit;
    /* output ring */
    float ring[RINGF * 2]; struct { double pos; float speed; } stamp[NSTAMP];
    atomic_uint wr, rd, flushGen, flushPos; unsigned rdl, cbGen;
    atomic_int heardQ, playPub; atomic_uint underruns;
    /* thread plumbing */
    SDL_Thread *th; SDL_sem *need; atomic_int quit; int hasDev; SDL_mutex *cm; Cmd cq[256]; int ncq;
    /* parallel voice rendering */
    SDL_Thread *wt[MAXWORK]; SDL_sem *go[MAXWORK], *done; int nw;
    atomic_int nextKey; int act[128], nact, nn; float acc[MAXWORK + 1][BLOCK * 2];
    /* stats for the HUD */
    atomic_int statVoices, statLoad;
} E = { .heardQ = -16384, .rng = 1, .gr = 1, .layers = 4, .R = 1 };

/* ---------- voices ---------- */
static inline int slotValid(const Slot *s, int i) {
    const struct tsf_voice *v = &E.sf->voices[s->v[i]]; return v->playingPreset != -1 && v->playIndex == s->tag;
}
static int slotAlive(const Slot *s) { for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) return 1; return 0; }
/* release at sample `at` of the block about to be rendered (the renderer does it, see voiceRender) */
static void slotRelease(Slot *s, int at) {
    if (s->rel) return; s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) E.vt[s->v[i]].stop = at;
}
/* fade out (10 ms) starting at sample `at` of the block being built: the voice keeps sounding until then, even if it has not started yet */
static void slotQuickAt(Slot *s, int at, int fade) {
    s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) { VT *t = &E.vt[s->v[i]]; if (t->stop < 0 || at < t->stop) { t->stop = at; t->quick = fade; } }
}
static void slotQuick(Slot *s) { /* 10 ms fade; a voice that never rendered a sample is simply dropped */
    s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) {
        struct tsf_voice *v = &E.sf->voices[s->v[i]]; if (E.vt[s->v[i]].fresh) tsf_voice_kill(v); else tsf_voice_endquick(E.sf, v);
    }
}
/* start every region of preset 0 that matches key+velocity, inside this key's own voice range */
static int voiceOn(int key, int vel, float gain, Slot *s, int delay, double adv) { /* adv: samples the note should already have played at sample `delay` (sub-sample start) */
    tsf *f = E.sf; s->nv = 0; s->rel = 0; s->tag = ++E.tag;
    if (!f || f->presetNum < 1 || !E.V) return 0;
    struct tsf_preset *pr = &f->presets[0]; struct tsf_region *rg = pr->regions, *re = rg + pr->regionNum;
    struct tsf_voice *base = f->voices + (size_t)key * E.V, *end = base + E.V, *scan = base;
    float fv = vel / 127.f;
    for (; rg != re && s->nv < E.R; rg++) {
        if (key < rg->lokey || key > rg->hikey || vel < rg->lovel || vel > rg->hivel) continue;
        struct tsf_voice *v = scan; while (v != end && v->playingPreset != -1) v++;
        if (v == end) break;
        scan = v + 1;
        v->region = rg; v->playingPreset = 0; v->playingKey = key; v->playIndex = s->tag; v->heldSustain = 0;
        v->noteGainDB = f->globalGainDB - rg->attenuation - tsf_gainToDecibels(1.0f / fv) + tsf_gainToDecibels(gain);
        tsf_voice_calcpitchratio(v, 0, f->outSampleRate);
        v->panFactorLeft = TSF_SQRTF(0.5f - rg->pan); v->panFactorRight = TSF_SQRTF(0.5f + rg->pan);
        v->sourceSamplePosition = rg->offset;
        if (adv > 0) v->sourceSamplePosition += adv * tsf_timecents2Secsd(v->pitchInputTimecents) * v->pitchOutputFactor;
        TSF_BOOL doLoop = (rg->loop_mode != TSF_LOOPMODE_NONE && rg->loop_start < rg->loop_end);
        v->loopStart = doLoop ? rg->loop_start : 0; v->loopEnd = doLoop ? rg->loop_end : 0;
        tsf_voice_envelope_setup(&v->ampenv, &rg->ampenv, key, (short)vel, TSF_TRUE, f->outSampleRate);
        tsf_voice_envelope_setup(&v->modenv, &rg->modenv, key, (short)vel, TSF_FALSE, f->outSampleRate);
        float fc = rg->initialFilterFc <= 13500 ? tsf_cents2Hertz((float)rg->initialFilterFc) / f->outSampleRate : 1.0f;
        v->lowpass.QInv = 1.0 / TSF_POW(10.0, (rg->initialFilterQ / 10.0f) / 20.0);
        v->lowpass.z1 = v->lowpass.z2 = 0; v->lowpass.active = fc < 0.499f;
        if (v->lowpass.active) tsf_voice_lowpass_setup(&v->lowpass, fc);
        tsf_voice_lfo_setup(&v->modlfo, rg->delayModLFO, rg->freqModLFO, f->outSampleRate);
        tsf_voice_lfo_setup(&v->viblfo, rg->delayVibLFO, rg->freqVibLFO, f->outSampleRate);
        E.vt[v - f->voices] = (VT){delay, -1, 1, 0, 0, fv * gain, 0};
        s->v[s->nv++] = (int)(v - f->voices); if ((int)(v - base) + 1 > E.hw[key]) E.hw[key] = (int)(v - base) + 1;
    }
    return s->nv;
}
/* (Re)build the voice pool for the current font and Voices/key. Render thread only. */
static void poolSetup(void) {
    for (int i = 0; i < 128; i++) { E.kr[i].n = E.kr[i].head = 0; E.liveOn[i] = 0; }
    memset(E.live, 0, sizeof E.live); for (int i = 0; i < E.nreg; i++) free(E.remain[i]); free(E.remain); E.remain = NULL; E.nreg = 0;
    E.V = 0; if (!E.sf) return;
    tsf *f = E.sf; if (f->presetNum > 0) { E.nreg = f->presets[0].regionNum; E.remain = calloc(E.nreg ? E.nreg : 1, sizeof *E.remain); if (!E.remain) E.nreg = 0; }
    int L = E.layers < 1 ? 1 : E.layers > MAXL ? MAXL : E.layers; E.layers = L;
    static uint8_t cnt[128][128]; memset(cnt, 0, sizeof cnt);
    if (f->presetNum > 0) for (int r = 0; r < f->presets[0].regionNum; r++) {
        const struct tsf_region *g = &f->presets[0].regions[r];
        for (int k = g->lokey; k <= g->hikey && k < 128; k++) for (int v = g->lovel; v <= g->hivel && v < 128; v++) cnt[k][v]++;
    }
    int R = 1; for (int k = 0; k < 128; k++) for (int v = 0; v < 128; v++) if (cnt[k][v] > R) R = cnt[k][v];
    E.R = R > MAXR ? MAXR : R; int V = E.vOverride ? E.vOverride : (L + 4 + (EXACT ? XV : 0)) * E.R + E.R; /* L slots + a few fading retired ones + the live key */
    size_t n = 128 * (size_t)V; struct tsf_voice *nv = realloc(f->voices, n * sizeof *nv);
    free(E.vt); E.vt = calloc(n, sizeof *E.vt); /* NULL after a failed realloc leaves the engine silent */
    if (!nv || !E.vt) { f->voiceNum = 0; return; }
    f->voices = nv; f->voiceNum = (int)n; f->maxVoiceNum = 0; E.V = V;
    for (size_t i = 0; i < n; i++) nv[i].playingPreset = -1;
    memset(E.hw, 0, sizeof E.hw);
}

/* ---------- triggering ---------- */
/* share of a region's sample energy that is still ahead of a voice (1 at the start, 0 at the end), from a chunked
   suffix sum of the sample data, built the first time a voice of that region is retired */
#define ECH 1024
static float regionRemain(const struct tsf_voice *v) {
    int ri = (int)(v->region - E.sf->presets[0].regions); if (ri < 0 || ri >= E.nreg) return 1;
    const struct tsf_region *g = v->region; unsigned len = g->end > g->offset ? g->end - g->offset : 0;
    if (!E.remain[ri]) {
        unsigned nc = len / ECH + 2; float *s = calloc(nc + 1, sizeof *s); if (!s) return 1;
        for (unsigned c = 0; c < nc - 1; c++) { double e = 0; const float *x = E.sf->fontSamples + g->offset + (size_t)c * ECH; unsigned m = len - c * ECH < ECH ? len - c * ECH : ECH; for (unsigned i = 0; i < m; i++) e += (double)x[i] * x[i]; s[c] = (float)e; }
        for (int c = (int)nc - 2; c >= 0; c--) s[c] += s[c + 1];
        float t = s[0] > 0 ? s[0] : 1; for (unsigned c = 0; c < nc; c++) s[c] /= t; E.remain[ri] = s;
    }
    double p = v->sourceSamplePosition - g->offset; if (p < 0) p = 0;
    unsigned c = (unsigned)(p / ECH); if (c > len / ECH + 1) c = len / ECH + 1; return E.remain[ri][c];
}
/* how loud a group is still going to be, in velocity-gain units: start loudness x envelope level x energy left in the sample */
static float slotLevel(const Slot *s) {
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) { const struct tsf_voice *v = &E.sf->voices[s->v[i]]; return E.vt[s->v[i]].scale * (E.vt[s->v[i]].fresh ? 1.f : v->ampenv.level) * sqrtf(regionRemain(v)); }
    return 0;
}
/* start a voice for one note at sample `delay` (abs: its place on the sample clock) */
static int trigger(int key, int vel, float end, int delay, double adv, long long abs) {
    float vn = vel / 127.f, g = 1;
    KeyRing *r = &E.kr[key]; float carry = 0;
    if (r->n >= E.layers) { /* retire a voice. Its remaining energy is not thrown away: it is added (power sum) to the voice
                               starting now, so a dense stack keeps its level. */
        int pick = 0;
        if (STEAL == 1) { /* the voice with the least sound still to come (a fading or quiet one goes before a loud sustained one) */
            float best = 1e30f; for (int i = 0; i < r->n; i++) { float l = slotLevel(&r->s[(r->head + i) % MAXL]); if (l < best) { best = l; pick = i; } }
        } else if (STEAL == 0) for (int i = 0; i < r->n; i++) if (r->s[(r->head + i) % MAXL].rel) { pick = i; break; }
        Slot *o = &r->s[(r->head + pick) % MAXL]; carry = slotLevel(o);
        if (EXACT) { /* the old voice plays on until the new one starts, then fades: quickly if starts are coming fast, so fast repeats do not pile up fading voices */
            long long gap = abs - r->s[(r->head + r->n - 1) % MAXL].t0; int fade = gap >= FADE_MAX / 8 ? FADE_MAX : gap * 8 < FADE_MIN ? FADE_MIN : (int)gap * 8;
            slotQuickAt(o, delay, fade);
        } else slotQuick(o);
        for (int i = pick; i + 1 < r->n; i++) r->s[(r->head + i) % MAXL] = r->s[(r->head + i + 1) % MAXL];
        r->n--;
    }
    float a = vn * g; a = sqrtf(a * a + carry * carry); g = a / vn; if (g > GMAX) g = GMAX;
    unsigned h = (unsigned)abs * 2654435761u ^ (unsigned)key * 40503u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; /* hold-off from a hash of when and where, so it does not depend on block size */
    Slot s; s.end = end; s.amp = vn * g; s.t0 = abs; s.win = (int)(MERGE_MS * RATE / 1000 * (0.5 + (h & 1023) / 1024.0)); s.kblk = -1; s.kfirst = s.kcount = 0;
    if (!voiceOn(key, vel, g, &s, delay, adv) && r->n && !EXACT) { /* range exhausted by fading voices: cut the oldest hard and retry once */
        Slot *o = &r->s[r->head];
        for (int i = 0; i < o->nv; i++) if (slotValid(o, i)) E.sf->voices[o->v[i]].playingPreset = -1;
        r->head = (r->head + 1) % MAXL; r->n--; voiceOn(key, vel, g, &s, delay, adv);
    }
    if (s.nv) r->s[(r->head + r->n++) % MAXL] = s;
    return s.nv;
}
/* sample (0..BLOCK-1) of the block being built at which song time `sec` falls */
static inline int offsetOf(double sec) { /* nearest sample, so a time exactly on a sample can't land one off at another block size */
    double o = (sec - E.bpos) * RATE / E.bspd + 0.5; return o <= 0 ? 0 : o >= E.bn ? E.bn - 1 : (int)o;
}
/* release finished groups at their own end sample (all: right now), drop dead ones */
static void tend(int key, double t, int all) {
    KeyRing *r = &E.kr[key]; int m = 0;
    for (int i = 0; i < r->n; i++) {
        Slot *s = &r->s[(r->head + i) % MAXL];
        if (!s->rel && (all || s->end <= t)) slotRelease(s, all ? 0 : offsetOf(s->end));
        if (slotAlive(s)) { if (m != i) r->s[(r->head + m) % MAXL] = *s; m++; }
    }
    r->n = m;
}
static void strikeNow(int key, int on) {
    E.liveOn[key] = on;
    if (on) { E.amp[key] = 0.18f; if (E.sf) { if (E.live[key].nv) slotQuick(&E.live[key]); voiceOn(key, 102, 1, &E.live[key], 0, 0); } }
    else if (E.sf && E.live[key].nv) slotRelease(&E.live[key], 0);
}

/* ---------- song clock ---------- */
static void flushRing(void) {
    if (!E.th) return;
    atomic_store(&E.flushPos, atomic_load(&E.wr)); atomic_fetch_add(&E.flushGen, 1);
}
static void doSeek(double t) {
    double max = E.song ? E.song->length : 0;
    E.pos = t > max ? max : t < -1 ? -1 : t;
    for (int i = 0; i < 128; i++) {
        E.next[i] = E.song ? lowerStart(&E.song->k[i], (float)E.pos) : 0; E.held[i] = 0; E.amp[i] = 0; E.kn[i] = 0;
        if (E.sf && E.V) tend(i, 0, 1);
    }
    flushRing();
}
/* A note landing on a running voice: record a kick at its own sample. Kicks closer than KMIN samples add up in power.
   (Kicks of one voice are contiguous in kb[key]: only the newest voice of a key is ever kicked.) */
static void kick(int key, Slot *s, int off, float a) {
    int n = E.kn[key]; Kick *k = E.kb[key];
    if (s->kblk != (int)E.blk) { s->kblk = (int)E.blk; s->kfirst = n; s->kcount = 0; }
    if (s->kcount && (off - k[n - 1].off < KMIN || n == KMAX)) k[n - 1].a = sqrtf(k[n - 1].a * k[n - 1].a + a * a);
    else { k[n] = (Kick){off, a}; E.kn[key] = n + 1; s->kcount++; }
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) { VT *t = &E.vt[s->v[i]]; t->kfirst = s->kfirst; t->kcount = s->kcount; }
}
/* One note start on a key, at sample `off` of this block. */
static void event(int key, int vel, float end, double o) {
    int off = o <= 0 ? 0 : o >= E.bn ? E.bn - 1 : (int)(o + 0.5); /* nearest sample: for kicks */
    if (end > E.held[key]) E.held[key] = end;
    if (!E.sf) { /* built-in synth: every note is a kick */
        int n = E.kn[key]; Kick *k = E.kb[key]; float vn = vel / 127.f, a = 0.18f * vn * vn;
        if (n && (off - k[n - 1].off < KMIN || n == KMAX)) k[n - 1].a = sqrtf(k[n - 1].a * k[n - 1].a + a * a); else { k[n] = (Kick){off, a}; E.kn[key] = n + 1; }
        return;
    }
    long long abs = E.clock + off; KeyRing *r = &E.kr[key];
    Slot *last = r->n ? &r->s[(r->head + r->n - 1) % MAXL] : NULL;
    if (!EXACT && last && !last->rel && abs - last->t0 < last->win && slotAlive(last)) { /* inside the hold-off: add to the running voice */
        if (end > last->end) last->end = end;
        kick(key, last, off, vel / 127.f); return;
    }
    /* exact start: first whole sample at or after the true time, with the sample already advanced by the fraction in between */
    int d = o <= 0 ? 0 : (int)ceil(o); if (d > E.bn - 1) d = E.bn - 1;
    double adv = d - o; if (adv < 0) adv = 0;
    if (!trigger(key, vel, end, d, adv, E.clock + d)) { /* no free voice on this key: fall back to adding to the newest one */
        last = r->n ? &r->s[(r->head + r->n - 1) % MAXL] : NULL;
        if (last && !last->rel && slotAlive(last)) { if (end > last->end) last->end = end; kick(key, last, off, vel / 127.f); }
    }
}
/* Walk the notes that start on this key before t1 (events up to here belong to this block) and play them. Past the budget,
   notes are skipped (the picture still shows them all). */
static void keyEvents(int key, double t1, double *budget) {
    Key *k = &E.song->k[key]; uint32_t i = E.next[key];
    for (; i < k->len && at(k, i)->s.sec < t1; i++) {
        if (*budget < 1) { uint32_t j = lowerStart(k, (float)t1); if (j > i + 1) i = j - 1; }
        *budget -= 1;
        Note *q = at(k, i); int v = VEL(q);
        if (v <= A.minVel) continue; /* silent: never sounds */
        double oo = (q->s.sec - E.bpos) * RATE / E.bspd; int off = offsetOf(q->s.sec);
        if (CH(q) == 9) { /* drums: one noise burst, the loudest in the block, at its first hit */
            if (A.drums) { float d = v / 127.f * 0.1f; if (d > E.drumPend) E.drumPend = d; if (off < E.drumAt) E.drumAt = off; }
            continue;
        }
        event(key, v, END(q), oo);
    }
    E.next[key] = i;
}
static void advance(int n) { /* move the song forward one block and start whatever begins in it */
    E.bpos = E.pos; E.bspd = A.speed; E.drumPend = 0; E.drumAt = BLOCK; E.blk++; memset(E.kn, 0, sizeof E.kn);
    double t1 = E.pos + n * E.bspd / RATE, budget = 15000000.0 * n * E.bspd / RATE; /* 15 million notes per second */
    double lim = E.bpos + (n - 1) * E.bspd / RATE; /* events before this start (rounded up) inside this block, the rest in the next, at a negative offset */
    E.bend = t1;
    static unsigned rot;
    for (int kk = 0; kk < 128; kk++) {
        int key = (kk + rot) & 127; /* start key moves each block so no pitch is favoured */
        keyEvents(key, lim, &budget);
        if (E.sf && E.V) tend(key, lim, 0);
    }
    rot += 37; E.pos = t1;
    if (E.pos > E.song->length + 1) { E.playing = 0; atomic_store(&E.playPub, 0); }
}

/* ---------- voice rendering, keys in parallel ---------- */
/* fade a voice out over `n` samples (what tsf_voice_endquick does, with a length of our own) */
static void voiceFade(struct tsf_voice *v, int n) {
    float s = (n < 24 ? 24 : n) / (float)RATE;
    v->ampenv.parameters.release = s; tsf_voice_envelope_nextsegment(&v->ampenv, TSF_SEGMENT_SUSTAIN, E.sf->outSampleRate);
    v->modenv.parameters.release = s; tsf_voice_envelope_nextsegment(&v->modenv, TSF_SEGMENT_SUSTAIN, E.sf->outSampleRate);
}
/* A kick on a running voice: its strength is added in power to the voice's level right now, with no new attack. Once the
   envelope has started to decay, the level to add to is the decayed one, so the gain is raised by that much more. */
static void applyKick(struct tsf_voice *v, VT *t, float a) {
    int seg = v->ampenv.segment; float L = seg < TSF_SEGMENT_DECAY ? 1.f : v->ampenv.level < 0.1f ? 0.1f : v->ampenv.level;
    float S = t->scale, S2 = sqrtf(S * S + a * a / (L * L)); if (S2 > GMAX) S2 = GMAX; if (S2 <= S) return;
    v->noteGainDB += tsf_gainToDecibels(S2 / S); t->scale = S2;
}
/* one voice for one block: wait `start` samples, apply its kicks and release at their own samples, run to the end of the block */
static void voiceRender(struct tsf_voice *v, VT *t, const Kick *kb, float *out, int n) {
    int cur = t->start, r = t->stop, ki = 0, kc = t->kcount, q = t->quick; const Kick *k = kb + t->kfirst;
    t->fresh = 0; t->start = 0; t->stop = -1; t->kcount = 0; t->quick = 0;
    if (cur >= n) { t->start = cur - n; if (r >= 0) { t->stop = r > cur ? r - n : cur - n; t->quick = q; } return; }
    if (r >= 0 && r < cur) r = cur;
    for (;;) {
        int ev = n, rel = 0;
        if (ki < kc) ev = k[ki].off > cur ? k[ki].off : cur;
        if (r >= 0 && r < ev) { ev = r; rel = 1; } /* a kick on the release sample goes first */
        if (ev >= n) break;
        if (ev > cur) { tsf_voice_render(E.sf, v, out + cur * 2, ev - cur); cur = ev; if (v->playingPreset == -1) return; }
        if (rel) { if (q) voiceFade(v, q); else tsf_voice_end(E.sf, v); r = -1; } else applyKick(v, t, k[ki++].a);
    }
    tsf_voice_render(E.sf, v, out + cur * 2, n - cur);
}
static void renderKeys(int id, float *out) {
    for (;;) {
        int i = atomic_fetch_add(&E.nextKey, 1); if (i >= E.nact) break;
        struct tsf_voice *v = E.sf->voices + (size_t)E.act[i] * E.V, *ve = v + E.hw[E.act[i]];
        for (; v != ve; v++) if (v->playingPreset != -1) voiceRender(v, &E.vt[v - E.sf->voices], E.kb[E.act[i]], out, E.nn);
    }
}
static int workerMain(void *arg) {
    int w = (int)(intptr_t)arg, id = w + 1;
    for (;;) {
        SDL_SemWait(E.go[w]); if (atomic_load(&E.quit)) break;
        memset(E.acc[id], 0, E.nn * 8); renderKeys(id, E.acc[id]); SDL_SemPost(E.done);
    }
    return 0;
}
static void renderVoices(float *o, int n) {
    int total = 0; E.nact = 0; E.nn = n; memset(o, 0, n * 8);
    for (int key = 0; key < 128; key++) {
        const struct tsf_voice *v = E.sf->voices + (size_t)key * E.V; int c = 0;
        int top = 0; for (int i = 0; i < E.hw[key]; i++) if (v[i].playingPreset != -1) { c++; top = i + 1; }
        E.hw[key] = top;
        if (c) { E.act[E.nact++] = key; total += c; }
    }
    atomic_store(&E.statVoices, total);
    if (!E.nact) return;
    atomic_store(&E.nextKey, 0);
    if (E.nw && total >= PAR_MIN) {
        for (int w = 0; w < E.nw; w++) SDL_SemPost(E.go[w]);
        renderKeys(0, o);
        for (int w = 0; w < E.nw; w++) SDL_SemWait(E.done);
        for (int t = 1; t <= E.nw; t++) { const float *a = E.acc[t]; for (int j = 0; j < n * 2; j++) o[j] += a[j]; }
    } else renderKeys(0, o);
}
static void synth(float *mix, int n) { /* built-in fallback sound, one oscillator per key */
    for (int key = 0; key < 128; key++) {
        float a = E.amp[key]; int nk = E.kn[key], ki = 0; const Kick *k = E.kb[key];
        if (a < 0.0002f && !nk) { E.amp[key] = 0; continue; }
        float hz = 440.f * powf(2, (key - 69) / 12.f), step = hz * 2048 / RATE, ph = E.phase[key];
        /* the key counts as down until its last note ends, to the sample; low notes ring longer while down */
        double h = E.held[key]; int dn = E.liveOn[key] ? n : !(E.playing && E.song) ? 0 : h > E.bend ? n : h > E.bpos ? offsetOf(h) : 0;
        float slow = powf(0.9994f - key * 0.000004f, 1.f / 8), fast = powf(0.975f, 1.f / 8), gain = key < 48 ? 1.2f : key > 84 ? 0.6f : 1.f;
        for (int j = 0; j < n; j++) {
            for (; ki < nk && k[ki].off <= j; ki++) { /* each note adds its strength in power at its own sample; from silence it starts at phase 0 */
                if (a < 0.0002f) ph = 0;
                a = sqrtf(a * a + k[ki].a * k[ki].a); if (a > 0.18f * GMAX) a = 0.18f * GMAX;
            }
            mix[j] += wave[(int)ph & 2047] * a * gain; ph += step; if (ph >= 2048) ph -= 2048; a *= j < dn ? slow : fast; }
        E.phase[key] = ph; E.amp[key] = a;
    }
}
/* volume, then a lookahead peak limiter: gain is the box average of a running minimum, so it is already down when a
   peak arrives and can never let one through; release is a slow one-pole. */
static void finish(float *o, int n) {
    const float T = 0.9f, REL = 0.00025f;
    for (int j = 0; j < n; j++) {
        float l = o[j * 2] * A.vol, r = o[j * 2 + 1] * A.vol;
        if (E.nolimit) { o[j * 2] = l; o[j * 2 + 1] = r; continue; }
        float pk = fmaxf(fabsf(l), fabsf(r)), need = pk > T ? T / pk : 1.f;
        E.nd[E.ni] = need; E.ni = E.ni == LA ? 0 : E.ni + 1;
        float gmin = 1; for (int k = 0; k <= LA; k++) if (E.nd[k] < gmin) gmin = E.nd[k];
        float relax = E.gr + (1 - E.gr) * REL; E.gr = gmin < relax ? gmin : relax;
        E.gsum += E.gr - E.gm[E.gi]; E.gm[E.gi] = E.gr; E.gi = E.gi == LA - 1 ? 0 : E.gi + 1;
        float g = (float)(E.gsum / LA), dl = E.dly[E.di][0], dr = E.dly[E.di][1];
        E.dly[E.di][0] = l; E.dly[E.di][1] = r; E.di = E.di == LA - 1 ? 0 : E.di + 1;
        o[j * 2] = dl * g; o[j * 2 + 1] = dr * g;
    }
}
/* one block of stereo audio */
static void renderBlock(float *o, int n) { /* n: a multiple of GRAIN, at most BLOCK */
    E.bn = n;
    if (E.playing && E.song) advance(n);
    else { memset(E.kn, 0, sizeof E.kn); if (E.sf && E.V) for (int k = 0; k < 128; k++) if (E.kr[k].n) tend(k, 0, 1); }
    if (E.sf && E.V) renderVoices(o, n);
    else {
        float mix[BLOCK] = {0}; synth(mix, n);
        for (int j = 0; j < n; j++) { /* drum noise */
            if (j == E.drumAt && E.drumPend > E.drum) E.drum = E.drumPend;
            if (E.drum > 0.0002f) { E.rng ^= E.rng << 13; E.rng ^= E.rng >> 17; E.rng ^= E.rng << 5; mix[j] += ((E.rng & 0xFFFF) / 32768.f - 1) * E.drum; E.drum *= 0.996f; }
            o[j * 2] = o[j * 2 + 1] = mix[j];
        }
    }
    finish(o, n); E.clock += n;
}

/* ---------- commands from the UI ---------- */
static void applyCmd(const Cmd *c) {
    switch (c->type) {
    case C_SEEK: doSeek(c->d > 1e18 ? E.pos : c->d); break;
    case C_PLAY: E.playing = c->a; atomic_store(&E.playPub, E.playing); break;
    case C_SONG: E.song = c->p; doSeek(-1); E.playing = c->a && c->p; atomic_store(&E.playPub, E.playing); break;
    case C_SF: { tsf *old = E.sf; E.sf = c->p; if (old) tsf_close(old); poolSetup(); break; }
    case C_POOL: E.layers = c->a; poolSetup(); break;
    case C_STRIKE: strikeNow(c->a, c->b); break;
    }
    if (c->ack) SDL_SemPost(c->ack);
}
static void postCmd(Cmd c, int wait) {
    if (!E.th) { applyCmd(&c); return; } /* offline: no thread, apply now */
    if (wait) c.ack = SDL_CreateSemaphore(0);
    SDL_LockMutex(E.cm);
    if (E.ncq < 256) E.cq[E.ncq++] = c; else if (c.ack) SDL_SemPost(c.ack);
    SDL_UnlockMutex(E.cm);
    if (wait) { SDL_SemWait(c.ack); SDL_DestroySemaphore(c.ack); }
}
static void applyCommands(void) {
    Cmd local[256]; int n;
    SDL_LockMutex(E.cm); n = E.ncq; memcpy(local, E.cq, n * sizeof(Cmd)); E.ncq = 0; SDL_UnlockMutex(E.cm);
    for (int i = 0; i < n; i++) applyCmd(&local[i]);
}
static void audioSeek(double t) { postCmd((Cmd){.type = C_SEEK, .d = t}, 0); }
static void audioReseek(void) { postCmd((Cmd){.type = C_SEEK, .d = 1e30}, 0); }
static void audioPlay(int on) { postCmd((Cmd){.type = C_PLAY, .a = on}, 0); }
static void audioSetSong(Song *s, int autoplay) { postCmd((Cmd){.type = C_SONG, .p = s, .a = autoplay}, 1); } /* returns once the old song is no longer in use */
static void audioSetSF(tsf *f) { postCmd((Cmd){.type = C_SF, .p = f}, 1); }
static void audioSetLayers(int n) { n = n < 1 ? 1 : n > MAXL ? MAXL : n; A.maxLayers = n; postCmd((Cmd){.type = C_POOL, .a = n}, 0); }
static void audioStrike(int key, int on) { A.live[key] = on; postCmd((Cmd){.type = C_STRIKE, .a = key, .b = on}, 0); }
static double audioPos(void) { return atomic_load(&E.heardQ) / 16384.0; }
static int audioPlaying(void) { return atomic_load(&E.playPub); }

/* ---------- ring and threads ---------- */
/* what the device wants: copy frames out of the ring (a gap plays silence) and note which song position that is */
static void pull(float *dst, int frames) {
    unsigned gen = atomic_load(&E.flushGen);
    if (gen != E.cbGen) { E.cbGen = gen; unsigned fp = atomic_load(&E.flushPos); if ((int)(fp - E.rdl) > 0) E.rdl = fp; }
    unsigned wr = atomic_load_explicit(&E.wr, memory_order_acquire), avail = wr - E.rdl;
    int n = avail < (unsigned)frames ? (int)avail : frames;
    for (int done = 0; done < n;) {
        unsigned at0 = E.rdl + done, i = at0 & (RINGF - 1); int c = n - done; if (c > (int)(RINGF - i)) c = RINGF - i;
        memcpy(dst + done * 2, E.ring + i * 2, c * 8); done += c;
    }
    if (n < frames) { memset(dst + n * 2, 0, (frames - n) * 8); if (E.rdl != 0 || wr != 0) atomic_fetch_add(&E.underruns, 1); }
    if (n) {
        unsigned last = E.rdl + n - 1; double p = E.stamp[(last / GRAIN) % NSTAMP].pos, sp = E.stamp[(last / GRAIN) % NSTAMP].speed;
        atomic_store(&E.heardQ, (int)lround((p + ((last % GRAIN) + 1) * sp / RATE) * 16384));
    }
    E.rdl += n; atomic_store_explicit(&E.rd, E.rdl, memory_order_release);
    if (E.need) SDL_SemPost(E.need);
}
static void audioCb(void *u, Uint8 *out, int bytes) { (void)u; pull((float *)out, bytes / 8); }
static int engineMain(void *arg) {
    (void)arg; Uint64 fq = SDL_GetPerformanceFrequency(), last = SDL_GetPerformanceCounter(); double owe = 0; static float scratch[1024 * 2];
    while (!atomic_load(&E.quit)) {
        applyCommands();
        unsigned wr = atomic_load(&E.wr), rd = atomic_load(&E.rd), fill = wr - rd, target = E.playing ? 2048 : 768;
        if (!E.hasDev) { /* no sound card: consume the ring by the wall clock so the song clock still runs */
            Uint64 now = SDL_GetPerformanceCounter(); owe += (double)(now - last) / fq * RATE; last = now;
            int f = (int)owe; if (f > 1024) f = 1024; if (f > 0) { pull(scratch, f); owe -= f; }
        }
        unsigned i = wr & (RINGF - 1); int n = E.playing && E.song ? BLOCK : GRAIN; if (n > (int)(RINGF - i)) n = RINGF - i; /* a block never wraps the ring */
        if (fill + n <= RINGF && fill < target) {
            Uint64 a = SDL_GetPerformanceCounter();
            for (int c = 0; c < n / GRAIN; c++) { /* where in the song each GRAIN chunk of this block sits */
                E.stamp[(wr / GRAIN + c) % NSTAMP].pos = E.pos + c * GRAIN * A.speed / RATE; E.stamp[(wr / GRAIN + c) % NSTAMP].speed = E.playing ? (float)A.speed : 0;
            }
            renderBlock(E.ring + i * 2, n);
            atomic_store_explicit(&E.wr, wr + n, memory_order_release);
            double ms = (double)(SDL_GetPerformanceCounter() - a) * 1000 / fq; /* load = share of the block's real time, smoothed */
            atomic_store(&E.statLoad, (int)(0.95 * atomic_load(&E.statLoad) + 0.05 * (ms / (n * 1000.0 / RATE)) * 100));
        } else SDL_SemWaitTimeout(E.need, 2);
    }
    return 0;
}
static void audioInitCore(int threads) { /* state without the engine thread (offline tests call this alone) */
    E.cm = SDL_CreateMutex(); E.done = SDL_CreateSemaphore(0);
    if (threads > MAXWORK) threads = MAXWORK;
    for (int w = 0; w < threads; w++) {
        E.go[w] = SDL_CreateSemaphore(0);
        if (!(E.wt[w] = SDL_CreateThread(workerMain, "audio-w", (void *)(intptr_t)w))) break; E.nw++;
    }
    for (int i = 0; i < NSTAMP; i++) E.stamp[i].pos = -1;
    for (int i = 0; i < LA + 1; i++) E.nd[i] = 1; for (int i = 0; i < LA; i++) E.gm[i] = 1; E.gsum = LA;
}
static void audioStart(int hasDev) {
    int cpu = SDL_GetCPUCount(), t = cpu / 2; const char *e = SDL_getenv("APLUS_AUDIO_THREADS"); /* extra render threads */
    if (e) t = atoi(e) - 1; if (t < 0) t = 0;
    audioInitCore(t); E.hasDev = hasDev; E.need = SDL_CreateSemaphore(0);
    E.th = SDL_CreateThread(engineMain, "audio", NULL);
}
static void audioStop(void) {
    if (!E.th) return;
    atomic_store(&E.quit, 1); SDL_SemPost(E.need); SDL_WaitThread(E.th, NULL); E.th = NULL;
    for (int w = 0; w < E.nw; w++) { SDL_SemPost(E.go[w]); SDL_WaitThread(E.wt[w], NULL); }
}
