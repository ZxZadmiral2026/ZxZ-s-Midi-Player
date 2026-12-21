/* stamp.h - A+ MIDI Player stamp synth (experimental): plays piles of notes without a voice per note.
 *
 * All notes of one key + sample sound the same, just started at different times. So they are played as one convolution: a list of note starts
 * with the sound of one note, the "stamp". Every kind of note has two stamps, held and fading after release (a release is an exponential fade,
 * so one stamp fits every note length). They are stored as spectra per slice of age: 512 samples up to 4 blocks old, 2048 up to 16 blocks, then 8192.
 * A note costs something when it starts and ends, and next to nothing in between.
 *
 * Each note is played either here or by a normal voice, from start to end. Voices play it when its kind has no big pile, when its stamp is not
 * ready yet (a background thread makes them), or when a MIDI event would change its sound before it ends (stamps cannot follow that).
 */
#ifndef APLUS_STAMP_H
#define APLUS_STAMP_H

#include "stamp_fft.h"
#if defined(__GLIBC__)
#include <malloc.h>
#endif

#define STAMP_N 512
#define STAMP_TIERS 3
#define STAMP_TOP (16 * STAMP_N)
#define STAMP_LEVELS 5         /* bin counts for sound that has faded by 0, 20, 40, 60, 80 dB */
#define STAMP_RING 32768       /* output kept ahead, samples */
#ifndef STAMP_SPREAD
#define STAMP_SPREAD 2         /* blocks of samples corrected at once after a note's end */
#endif
#define STAMP_WHEEL 1024       /* blocks ahead for which releases can be planned */
#ifndef STAMP_EPS
#define STAMP_EPS 2e-3f        /* parts of a stamp quieter than this are skipped */
#endif
#define STAMP_PER_THREAD 6000   /* sounding notes per thread from which on stamps are used: below, voices are faster */
#define STAMP_FROM 100.f       /* notes of a kind that have to sound at the same time for a stamp to pay */
#define STAMP_KEEP 50.f        /* ...and for it to stay in use */
#define STAMP_MAX_SEC 4.f      /* longer notes are left to voices */
#define STAMP_MAX_RELEASE 4.f  /* and so are sounds that ring longer after it */
#define STAMP_MB 256           /* memory for stamps and the notes on them; beyond, notes are left to voices. APLUS_STAMP_MB sets another limit */
#define STAMP_UNUSED_SEC 15    /* sounds not needed for this long are let go of */
#define STAMP_QUIET 2e-3f      /* released notes end when they have faded this far below the loudest ones */
#define STAMP_ENV_STEP 32      /* samples between the stored points of a volume envelope */
#define STAMP_KINDS_PER_KEY 96
#define STAMP_LOOKAHEAD 9.0    /* seconds of MIDI events known in advance */
#define STAMP_CHANGES 256
#define STAMP_CLASSES 8        /* sizes of list spectra: eighths of a full one */
#ifndef STAMP_NOTE_BINS
#define STAMP_NOTE_BINS 32     /* a list becomes a spectrum when it has more notes than one for this many bins */
#endif
#define STAMP_FREE 8           /* unused ones of each size kept per thread */
#define STAMP_AVX __attribute__((target("avx2,fma,f16c")))

static const int stampSize[STAMP_TIERS] = { STAMP_N, 4 * STAMP_N, STAMP_TOP };
static const int stampEvery[STAMP_TIERS] = { 1, 4, 16 };
static const int stampLo[STAMP_TIERS] = { 0, 4 * STAMP_N, STAMP_TOP };
static const int stampHi[STAMP_TIERS] = { 4 * STAMP_N, STAMP_TOP, 1 << 30 };
static const int stampFirst[STAMP_TIERS] = { 0, 1, 1 };

typedef struct {
    const uint8_t *shift;     /* for every 8 bins: how far below `scale` they are, in halvings */
    const signed char *bin;   /* 8 real and 8 imaginary parts in turn */
    float scale;
    int bins[STAMP_LEVELS];
} StampPart;

typedef struct StampSound {
    struct StampSound *next;
    int key;
    const RegionInfo *region;
    double pitch;
    float maxSec;
    atomic_int ready;
    float fade;                     /* release: exponent per sample */
    float fadeSlice[STAMP_TIERS], fadeSample[9]; /* over a slice, over 0..8 samples */
    int releaseSamples, parts[STAMP_TIERS], heldBins[STAMP_TIERS], releasedBins[STAMP_TIERS];
    long bytes;
    signed char *wave; uint8_t *waveShift; /* per 8 samples: how far below waveScale, in halvings */
                      /* the held sound without its volume envelope, and the envelope, for the direct parts */
    float waveScale;
    uint16_t *env; int waveLen; /* 65535: full volume; samples in wave, silence after them */
    void *memory; size_t memoryBytes; /* one block for all of it */
    StampPart *held[STAMP_TIERS], *released[STAMP_TIERS];
} StampSound;

typedef struct { /* some notes of a slice of time: listed in the key's pool. Once they are many, as a spectrum (16 bit floats), and only the ones not in it yet are listed. */
    uint16_t *spec;
    float scale, noteScale; /* of the spectrum and of the listed notes */
    int count, listed, numListed;
} StampList;

typedef struct { /* the notes that started in one slice of time */
    int group;
    float loudest; /* of the released ones, now */
    StampList held, released;
} StampSlot;

typedef struct StampKind {
    struct StampKind *next;
    StampSound *sound;
    int pan, phase, live, sounding, lastUsed, numEvents;
    float panL, panR, loudest;
    StampSlot *slots[STAMP_TIERS];
    int wheel[STAMP_WHEEL];
} StampKind;

typedef struct { StampKind *kind; int offset, length; float amp; } StampNote;
typedef struct { int next, start, length; union { int impulse, done; }; float amp; uint8_t tier, edge, move; } StampEvent;

typedef struct { int next; uint16_t pos, amp; /* 16 bit float */ } StampImpulse;

typedef struct {
    StampKind *kinds;
    StampSound *sounds;
    int numKinds, live, sounding;
    StampNote *notes; int numNotes, capNotes;
    StampEvent *events; int capEvents, freeEvent;
    StampImpulse *impulses; int capImpulses, freeImpulse;
} StampKey;

typedef struct { /* per thread */
    float *ringL, *ringR, *spec[STAMP_TIERS][4], *re, *im, *fftIn;
    int top[STAMP_TIERS];
    float *fftWork;
    float *tmpRe, *tmpIm;
    uint16_t *freeSpec[STAMP_TIERS][STAMP_CLASSES + 1][STAMP_FREE];
    int numFree[STAMP_TIERS][STAMP_CLASSES + 1];
} StampWorker;

static struct {
    int available, full, stopping, frames, idleBlocks;
    atomic_int active; /* some notes are sounding */
    int block;
    atomic_int nextPhase;
    StampKey keys[128];
    StampWorker workers[MAXWORK + 1];
    float *ring[STAMP_TIERS][2];
    float tail[2][STAMP_N]; int tailLeft;
    StampFft fft[STAMP_TIERS];
    /* background thread */
    SDL_Thread *builder; SDL_mutex *lock; SDL_cond *wake, *idle;
    StampSound *queue[4096]; int numQueued, building, quit;
    StampWorker buildWorker;
    atomic_llong bytes, listBytes; long long maxBytes; atomic_int trim;
    /* coming changes of each channel */
    EventReader scan; int scanning, hasEvent, pitch[16]; MidiEvent event; double scannedSec; uint8_t cc[16][128];
    double changes[16][STAMP_CHANGES]; int changeHead[16], changeCount[16];
} stamps;
static atomic_int stampsEnabled = 1;

/* zeroed, for alignedFree */
static float *stampAlloc(size_t floats) {
    size_t bytes = (floats * sizeof(float) + 63) & ~(size_t)63;
    float *p = alignedAlloc(bytes);
    if (!p) abort();
    memset(p, 0, bytes);
    return p;
}

/* Seconds a sound can still be heard after its release: a recording without a loop ends by itself, whatever its release time says */
static float stampRingOut(const RegionInfo *region, int key, double pitch) {
    const struct tsf_region *rg = region->region;
    float release = 0.625f * (rg->ampenv.release <= 0 ? TSF_FASTRELEASETIME : rg->ampenv.release); /* down to -50 dB */
    if (region->isLooped || release < 0.25f) return release;
    double note = key + rg->transpose + rg->tune / 100.0;
    double cents = (rg->pitch_keycenter + (note - rg->pitch_keycenter) * (rg->pitch_keytrack / 100.0)) * 100.0 + pitch * 100.0;
    float length = (float)((rg->end - rg->offset) / (tsf_timecents2Secsd(cents) * region->pitchOutputFactor) / RATE);
    return length < release ? length : release;
}

/* ---------- making stamps (background thread) ---------- */

STAMP_AVX static void stampToHalf(uint16_t *dst, const float *src, int n, float scale) {
    for (int i = 0; i < n; i += 8) {
        _mm_storeu_si128((__m128i *)(dst + i), _mm256_cvtps_ph(_mm256_mul_ps(_mm256_set1_ps(scale), _mm256_loadu_ps(src + i)), 0));
    }
}

/* faded: how far the sound has faded at least whenever this part is played */
static int stampMakePart(StampWorker *w, int tier, StampPart *part, const float *x, float *peak, float faded, long *bytes) {
    int size = stampSize[tier], n = size + 1;
    float *re = w->re, *im = w->im, biggest = 0.f;
    memset(re, 0, (n + 15) * sizeof(float));
    memset(im, 0, (n + 15) * sizeof(float));
    stampFftForward(&stamps.fft[tier], x, re, im, n, w->fftWork);
    float *mag = w->ringL;
    for (int i = 0; i < n; i++) {
        mag[i] = re[i] * re[i] + im[i] * im[i];
        if (mag[i] > biggest) biggest = mag[i];
    }
    biggest = sqrtf(biggest);
    if (biggest / size > *peak) *peak = biggest / size;
    float limit = STAMP_EPS * *peak * size / faded;
    for (int level = 0; level < STAMP_LEVELS; level++, limit *= 10.f) {
        int b = n;
        while (b && mag[b - 1] <= limit * limit) b--;
        part->bins[level] = (b + 7) & ~7;
    }
    int b = part->bins[0];
    if (!b) return 0;
    part->scale = biggest / 127.f;
    uint8_t *shift = malloc(b / 8 * 17);
    if (!shift) abort();
    signed char *bin = (signed char *)shift + b / 8;
    for (int i = 0; i < b; i += 8) {
        float most = 0.f;
        for (int j = i; j < i + 8; j++) most = fmaxf(most, fmaxf(fabsf(re[j]), fabsf(im[j])));
        int e = most > 0.f ? (int)floorf(log2f(biggest / most)) : 60;
        e = e < 0 ? 0 : e > 60 ? 60 : e;
        float scale = 127.f / biggest * ldexpf(1.f, e);
        shift[i / 8] = (uint8_t)e;
        for (int j = 0; j < 8; j++) {
            bin[i * 2 + j] = (signed char)lrintf(re[i + j] * scale);
            bin[i * 2 + 8 + j] = (signed char)lrintf(im[i + j] * scale);
        }
    }
    part->shift = shift;
    part->bin = bin;
    *bytes += b / 8 * 17;
    return b;
}

static void stampBuild(StampWorker *w, StampSound *s) {
    tsf *sf = audioEngine.soundFont;
    const struct tsf_region *orig = s->region->region;
    struct tsf_region rg = *orig;
    int held = (int)(s->maxSec * RATE) + STAMP_TOP + 64;
    int total = ((held + (int)(stampRingOut(s->region, s->key, s->pitch) * RATE)) / STAMP_TOP + 1) * STAMP_TOP;
    float *wave = stampAlloc(total + STAMP_N), *env = stampAlloc(total), *x = stampAlloc(STAMP_TOP);

    /* The sound of a voice held forever, without its volume envelope */
    rg.ampenv = (struct tsf_envelope){ .hold = 1e4f, .sustain = 1.f };
    struct tsf_voice voice;
    memset(&voice, 0, sizeof voice);
    voice.region = &rg;
    voice.playingPreset = s->region->presetIndex;
    voice.playingKey = s->key;
    voice.lpFres = TSF_NOT_SOUNDED;
    voice.noteGainDB = s->region->baseGainDB;
    voice.noteGain = tsf_decibelsToGain(voice.noteGainDB);
    double note = s->key + rg.transpose + rg.tune / 100.0;
    voice.pitchInputTimecents = (rg.pitch_keycenter + (note - rg.pitch_keycenter) * (rg.pitch_keytrack / 100.0)) * 100.0 + s->pitch * 100.0;
    voice.pitchOutputFactor = s->region->pitchOutputFactor;
    voice.pitchRatio = tsf_timecents2Secsd(voice.pitchInputTimecents) * voice.pitchOutputFactor;
    voice.sourceSamplePosition = rg.offset;
    voice.loopStart = s->region->loopStart;
    voice.loopEnd = s->region->loopEnd;
    tsf_voice_envelope_setup(&voice.ampenv, &rg.ampenv, s->key, 100, TSF_TRUE, RATE);
    tsf_voice_envelope_setup(&voice.modenv, &rg.modenv, s->key, 100, TSF_FALSE, RATE);
    voice.lowpass = s->region->lowpass;
    tsf_voice_lfo_setup(&voice.modlfo, rg.delayModLFO, rg.freqModLFO, RATE);
    tsf_voice_lfo_setup(&voice.viblfo, rg.delayVibLFO, rg.freqVibLFO, RATE);
    voice.panFactorLeft = voice.panFactorRight = 1.f;
    for (int i = 0; i < total && voice.playingPreset != -1; i += STAMP_N) {
        tsf_voice_render_mono(sf, &voice, wave + i, STAMP_N);
    }

    struct tsf_voice only;
    memset(&only, 0, sizeof only);
    struct tsf_envelope params = orig->ampenv;
    only.region = (struct tsf_region *)orig;
    tsf_voice_envelope_setup(&only.ampenv, &params, s->key, 100, TSF_TRUE, RATE);
    for (int i = 0; i < total; i++) {
        env[i] = only.ampenv.level;
        tsf_voice_envelope_process(&only.ampenv, 1, RATE);
    }

    for (int i = 0; i <= 8; i++) s->fadeSample[i] = expf(-s->fade * i);
    float heldPeak = 0.f, releasedPeak = 0.f;
    int lastEnd = (int)(s->maxSec * RATE);
    for (int t = 0; t < STAMP_TIERS; t++) {
        int size = stampSize[t], parts = t < STAMP_TIERS - 1 ? 4 : total / size;
        s->parts[t] = parts;
        s->fadeSlice[t] = expf(-s->fade * size);
        s->held[t] = calloc(parts, sizeof(StampPart));
        s->released[t] = calloc(parts, sizeof(StampPart));
        for (int p = stampFirst[t]; p < parts; p++) {
            const float *from = wave + p * size;
            if (p * size < held) {
                for (int i = 0; i < size; i++) x[i] = from[i] * env[p * size + i];
                int bins = stampMakePart(w, t, &s->held[t][p], x, &heldPeak, 1.f, &s->bytes);
                if (bins > s->heldBins[t]) s->heldBins[t] = bins;
            }
            for (int i = 0; i < size; i++) x[i] = from[i] * expf(-s->fade * i);
            float faded = p * size > lastEnd ? expf(-s->fade * (p * size - lastEnd)) : 1.f;
            int bins = faded < STAMP_QUIET ? 0 : stampMakePart(w, t, &s->released[t][p], x, &releasedPeak, faded, &s->bytes);
            if (bins > s->releasedBins[t]) s->releasedBins[t] = bins;
        }
    }

    float peak = 1e-9f;
    for (int i = 0; i < held; i++) peak = fmaxf(peak, fabsf(wave[i]));
    s->waveScale = peak / 127.f;
    int waveLen = held;
    while (waveLen > 8 && fabsf(wave[waveLen - 1]) * env[waveLen > STAMP_TOP ? waveLen - STAMP_TOP : 0] < 5e-4f * peak) waveLen--;
    s->waveLen = waveLen;
    int points = held / STAMP_ENV_STEP + 2;
    int groups = waveLen / 8 + 2;
    size_t waveBytes = (groups * 9 + 63 + 32) & ~(size_t)63, envBytes = (points * sizeof *s->env + 63) & ~(size_t)63;
    s->memoryBytes = waveBytes + envBytes + s->bytes + 32;
    char *block = s->memory = malloc(s->memoryBytes);
    if (!block) abort();
    s->wave = (signed char *)block;
    s->waveShift = (uint8_t *)block + groups * 8;
    s->env = (uint16_t *)(block + waveBytes);
    block += waveBytes + envBytes;
    for (int t = 0; t < STAMP_TIERS; t++) {
        for (int p = 0; p < 2 * s->parts[t]; p++) {
            StampPart *part = p & 1 ? &s->released[t][p / 2] : &s->held[t][p / 2];
            if (!part->shift) continue;
            size_t bytes = part->bins[0] / 8 * 17;
            memcpy(block, part->shift, bytes);
            free((void *)part->shift);
            part->shift = (const uint8_t *)block;
            part->bin = (const signed char *)block + part->bins[0] / 8;
            block += bytes;
        }
    }
    for (int g = 0; g < groups; g++) {
        float most = 0.f;
        for (int i = g * 8; i < g * 8 + 8; i++) most = fmaxf(most, i < total ? fabsf(wave[i]) : 0.f);
        int e = most > 0.f ? (int)floorf(log2f(peak / most)) : 60;
        e = e < 0 ? 0 : e > 60 ? 60 : e;
        s->waveShift[g] = (uint8_t)e;
        for (int i = g * 8; i < g * 8 + 8; i++) s->wave[i] = i < total ? (signed char)lrintf(fmaxf(-127.f, fminf(127.f, wave[i] / s->waveScale * ldexpf(1.f, e)))) : 0;
    }
    for (int i = 0; i < points; i++) s->env[i] = (uint16_t)lrintf(65535.f * fmaxf(0.f, fminf(1.f, env[i * STAMP_ENV_STEP < total ? i * STAMP_ENV_STEP : total - 1])));
    s->bytes = (long)s->memoryBytes;
    atomic_fetch_add(&stamps.bytes, s->bytes);
    alignedFree(wave);
    alignedFree(env);
    alignedFree(x);
}

static void stampInitWorker(StampWorker *w) {
    w->ringL = stampAlloc(STAMP_RING);
    w->ringR = stampAlloc(STAMP_RING);
    w->re = stampAlloc(STAMP_TOP + 32);
    w->im = stampAlloc(STAMP_TOP + 32);
    w->tmpRe = stampAlloc(STAMP_TOP + 32);
    w->tmpIm = stampAlloc(STAMP_TOP + 32);
    w->fftIn = stampAlloc(2 * STAMP_TOP);
    w->fftWork = stampAlloc(4 * STAMP_TOP + 64);
    for (int t = 0; t < STAMP_TIERS; t++) {
        for (int e = 0; e < 4; e++) w->spec[t][e] = stampAlloc(stampSize[t] + 16);
    }
}

static int stampBuilderThread(void *arg) {
    (void)arg;
    SDL_SetThreadPriority(SDL_THREAD_PRIORITY_LOW);
    StampWorker *w = &stamps.buildWorker;
    SDL_LockMutex(stamps.lock);
    while (!stamps.quit) {
        if (stamps.numQueued == 0) {
#if defined(__GLIBC__)
            if (atomic_exchange(&stamps.trim, 0)) {
                SDL_UnlockMutex(stamps.lock);
                malloc_trim(0); /* freed memory back to the system */
                SDL_LockMutex(stamps.lock);
                continue;
            }
#endif
            SDL_CondSignal(stamps.idle);
            SDL_CondWait(stamps.wake, stamps.lock);
            continue;
        }
        StampSound *s = stamps.queue[0];
        memmove(stamps.queue, stamps.queue + 1, --stamps.numQueued * sizeof stamps.queue[0]);
        stamps.building = 1;
        SDL_UnlockMutex(stamps.lock);
        stampBuild(w, s);
        atomic_store(&s->ready, 1);
        SDL_LockMutex(stamps.lock);
        stamps.building = 0;
    }
    SDL_UnlockMutex(stamps.lock);
    return 0;
}

static void stampInit(void) {
    const char *env = SDL_getenv("APLUS_STAMPS");
    if (env && !atoi(env)) stampsEnabled = 0;
    env = SDL_getenv("APLUS_STAMP_MB");
    stamps.maxBytes = (long long)(env ? atoi(env) : STAMP_MB) << 20;
    if (tsf_has_avx2 <= 0 || !__builtin_cpu_supports("f16c")) return;
#if defined(__GLIBC__)
    mallopt(M_MMAP_THRESHOLD, 64 << 10); /* a sound's block goes back to the system when it is freed */
#endif
    for (int i = 0; i <= audioEngine.numWorkers; i++) stampInitWorker(&stamps.workers[i]);
    stampInitWorker(&stamps.buildWorker);
    for (int t = 0; t < STAMP_TIERS; t++) stampFftInit(&stamps.fft[t], 2 * stampSize[t], stampAlloc);
    for (int t = 0; t < STAMP_TIERS; t++) {
        for (int e = 0; e < 2; e++) stamps.ring[t][e] = stampAlloc(STAMP_RING);
    }
    stamps.lock = SDL_CreateMutex();
    stamps.wake = SDL_CreateCond();
    stamps.idle = SDL_CreateCond();
    stamps.builder = SDL_CreateThread(stampBuilderThread, "stamps", NULL);
    stamps.available = stamps.builder != NULL;
}

/* ---------- lists of notes ---------- */

static inline int stampClassStep(int tier) {
    return stampSize[tier] / STAMP_CLASSES;
}

static uint16_t *stampGetSpec(StampWorker *w, int tier, int bins) {
    int class = (bins - 1) / stampClassStep(tier); /* the last one is for all bins, one more than the size */
    if (w->numFree[tier][class]) return w->freeSpec[tier][class][--w->numFree[tier][class]];
    size_t bytes = (size_t)((class + 1) * stampClassStep(tier) + 8) * 4;
    atomic_fetch_add_explicit(&stamps.listBytes, (long)bytes, memory_order_relaxed);
    uint16_t *p = malloc(bytes);
    if (!p) abort();
    return p;
}

static void stampFreeSpec(StampWorker *w, int tier, int bins, uint16_t *p) {
    int class = (bins - 1) / stampClassStep(tier);
    if (w->numFree[tier][class] < STAMP_FREE) {
        w->freeSpec[tier][class][w->numFree[tier][class]++] = p;
        return;
    }
    atomic_fetch_sub_explicit(&stamps.listBytes, (long)((class + 1) * stampClassStep(tier) + 8) * 4, memory_order_relaxed);
    free(p);
}

static void stampDropList(StampWorker *w, StampKey *k, int tier, int bins, StampList *list) {
    for (int i = list->listed, next; i; i = next) {
        next = k->impulses[i].next;
        k->impulses[i].next = k->freeImpulse;
        k->freeImpulse = i;
    }
    if (list->spec) stampFreeSpec(w, tier, bins, list->spec);
    memset(list, 0, sizeof *list);
}

static void stampDropSlot(StampWorker *w, StampKey *k, const StampSound *s, int tier, StampSlot *slot) {
    stampDropList(w, k, tier, s->heldBins[tier], &slot->held);
    stampDropList(w, k, tier, s->releasedBins[tier], &slot->released);
}

STAMP_AVX static int stampAddImpulse(StampKey *k, StampList *list, int pos, float amp) {
    if (!k->freeImpulse) {
        int old = k->capImpulses, cap = old ? old + old / 2 : 1024;
        k->impulses = realloc(k->impulses, (cap + 1) * sizeof *k->impulses);
        if (!k->impulses) abort();
        for (int i = cap; i > old; i--) {
            k->impulses[i].next = k->freeImpulse;
            k->freeImpulse = i;
        }
        k->capImpulses = cap;
    }
    int i = k->freeImpulse;
    k->freeImpulse = k->impulses[i].next;
    if (!list->listed) list->noteScale = 1.f;
    k->impulses[i] = (StampImpulse){ list->listed, (uint16_t)pos, _cvtss_sh(amp / list->noteScale, 0) };
    list->listed = i;
    list->numListed++;
    return i;
}

/* Makes the spectrum of a list: in tmpRe and tmpIm (the first `need` bins) if it has few notes, otherwise in list->spec */
STAMP_AVX static void stampUpdateList(StampWorker *w, StampKey *k, int tier, int bins, int need, float quiet, StampList *list) {
    if (list->spec && !list->listed) return;
    int size = stampSize[tier], keep = !list->spec && list->numListed * STAMP_NOTE_BINS <= bins;
    int rescale = keep && list->noteScale < 0.01f;
    float gain = list->noteScale;
    memset(w->fftIn, 0, size * sizeof(float));
    for (int *at = &list->listed; *at;) {
        int i = *at;
        StampImpulse *note = &k->impulses[i];
        float amp = _cvtsh_ss(note->amp) * gain;
        w->fftIn[note->pos] += amp;
        if (keep && fabsf(amp) > quiet) {
            if (rescale) note->amp = _cvtss_sh(amp, 0);
            at = &note->next;
            continue;
        }
        *at = note->next;
        note->next = k->freeImpulse;
        k->freeImpulse = i;
        list->numListed--;
    }
    if (rescale) list->noteScale = 1.f;
    float *re = w->tmpRe, *im = w->tmpIm;
    if (!keep) need = bins;
    int n = need < size + 1 ? need : size + 1;
    stampFftForward(&stamps.fft[tier], w->fftIn, re, im, n, w->fftWork);
    for (int i = n; i < need; i++) re[i] = im[i] = 0.f;
    if (keep) return;
    if (list->spec) {
        __m256 old = _mm256_set1_ps(list->scale);
        for (int i = 0; i < bins; i += 8) {
            _mm256_storeu_ps(re + i, _mm256_fmadd_ps(old, _mm256_cvtph_ps(_mm_loadu_si128((const __m128i *)(list->spec + i))), _mm256_loadu_ps(re + i)));
            _mm256_storeu_ps(im + i, _mm256_fmadd_ps(old, _mm256_cvtph_ps(_mm_loadu_si128((const __m128i *)(list->spec + bins + i))), _mm256_loadu_ps(im + i)));
        }
    } else {
        list->spec = stampGetSpec(w, tier, bins);
    }
    __m256 most = _mm256_setzero_ps(), noSign = _mm256_castsi256_ps(_mm256_set1_epi32(0x7FFFFFFF));
    for (int i = 0; i < bins; i += 8) {
        most = _mm256_max_ps(most, _mm256_max_ps(_mm256_and_ps(noSign, _mm256_loadu_ps(re + i)), _mm256_and_ps(noSign, _mm256_loadu_ps(im + i))));
    }
    float top[8], biggest = 1e-20f;
    _mm256_storeu_ps(top, most);
    for (int i = 0; i < 8; i++) biggest = fmaxf(biggest, top[i]);
    list->scale = biggest;
    stampToHalf(list->spec, re, bins, 1.f / biggest);
    stampToHalf(list->spec + bins, im, bins, 1.f / biggest);
}

static inline int stampSlotCount(const StampSound *s, int tier) {
    return s->parts[tier] + 2;
}

static inline StampSlot *stampSlotAt(StampKind *kind, int tier, int group) {
    StampSlot *slot = &kind->slots[tier][group % stampSlotCount(kind->sound, tier)];
    slot->group = group;
    return slot;
}

/* amp: at the time the slot is played next */
STAMP_AVX static void stampAddReleased(StampKey *k, const StampSound *s, int tier, StampSlot *slot, int pos, float amp) {
    if (!s->releasedBins[tier]) return;
    stampAddImpulse(k, &slot->released, pos, amp);
    slot->released.count++;
    slot->loudest = fmaxf(slot->loudest, fabsf(amp));
}

static inline float stampEnvAt(const StampSound *s, int t) {
    const uint16_t *p = s->env + t / STAMP_ENV_STEP;
    return (p[0] + (p[1] - p[0]) * (t % STAMP_ENV_STEP) * (1.f / STAMP_ENV_STEP)) * (1.f / 65535.f);
}

STAMP_AVX static void stampAddDirect(float *outL, float *outR, const float *wave, const float *env, float a, float w, const float *fade, float panL, float panR, int n) {
    float g[8];
    for (int i = 0; i < 8; i++) g[i] = w * fade[i];
    __m256 G = _mm256_loadu_ps(g), step = _mm256_set1_ps(fade[8]), A = _mm256_set1_ps(a), L = _mm256_set1_ps(panL), R = _mm256_set1_ps(panR);
    int i = 0;
    for (; i + 8 <= n; i += 8) {
        __m256 s = _mm256_loadu_ps(wave + i);
        __m256 x = _mm256_mul_ps(s, _mm256_fmadd_ps(A, _mm256_loadu_ps(env + i), G));
        _mm256_storeu_ps(outL + i, _mm256_fmadd_ps(x, L, _mm256_loadu_ps(outL + i)));
        _mm256_storeu_ps(outR + i, _mm256_fmadd_ps(x, R, _mm256_loadu_ps(outR + i)));
        G = _mm256_mul_ps(G, step);
    }
    _mm256_storeu_ps(g, G);
    for (int j = 0; i < n; i++, j++) {
        float x = wave[i] * (a * env[i] + g[j]);
        outL[i] += x * panL;
        outR[i] += x * panR;
    }
}

STAMP_AVX static void stampGetWave(const StampSound *s, int first, int last, float *out) {
    for (int g = first; g <= last; g++, out += 8) {
        __m256 scale = _mm256_castsi256_ps(_mm256_set1_epi32((127 - s->waveShift[g]) << 23)); /* 2^-shift */
        _mm256_storeu_ps(out, _mm256_mul_ps(scale, _mm256_cvtepi32_ps(_mm256_cvtepi8_epi32(_mm_loadl_epi64((const __m128i *)(s->wave + g * 8))))));
    }
}

static void stampPlan(StampKey *k, StampKind *kind, int block, StampEvent e);

/* The samples between a note's end and the slice edge where it changes lists, where its list plays the wrong stamp. Only those of the next blocks, the rest is
 * planned for later: many notes may end at once, and each has up to half a slice of them. e.done: samples done already, counted from the first one. */
static void stampCorrect(StampWorker *w, StampKey *k, StampKind *kind, StampEvent e) {
    int start = e.start, length = e.length, edge = e.edge == 255 ? stampHi[e.tier] : e.edge * stampSize[e.tier];
    float amp = e.amp, endAmp = amp * stampEnvAt(kind->sound, length);
    const StampSound *s = kind->sound;
    int from = length < edge ? length : edge, to = length < edge ? edge : length;
    float a = length < edge ? -amp : amp;
    float g = length < edge ? endAmp : -endAmp * expf(s->fade * (length - edge));
    if (to > s->waveLen) to = s->waveLen;
    int upTo = (stamps.block + STAMP_SPREAD) * STAMP_N - start;
    int first = from + e.done;
    if (to > upTo) {
        to = upTo;
        e.done = upTo - from;
        stampPlan(k, kind, stamps.block + STAMP_SPREAD, e);
    }
    for (int t = first; t < to;) {
        int at = (start + t) & (STAMP_RING - 1);
        int n = to - t < STAMP_RING - at ? to - t : STAMP_RING - at;
        if (n > 512) n = 512;
        float env[512 + STAMP_ENV_STEP], *e = env;
        for (int i = t / STAMP_ENV_STEP, last = (t + n - 1) / STAMP_ENV_STEP; i <= last; i++, e += STAMP_ENV_STEP) {
            float from = s->env[i] * (1.f / 65535.f), step = (s->env[i + 1] - s->env[i]) * (1.f / 65535.f / STAMP_ENV_STEP);
            for (int j = 0; j < STAMP_ENV_STEP; j++) e[j] = from + step * j;
        }
        float wave[512 + 16];
        stampGetWave(s, t / 8, (t + n - 1) / 8, wave);
        stampAddDirect(w->ringL + at, w->ringR + at, wave + t % 8, env + t % STAMP_ENV_STEP, a * s->waveScale, g * expf(-s->fade * (t - from)) * s->waveScale,
                       s->fadeSample, kind->panL, kind->panR, n);
        t += n;
    }
}

static void stampPlan(StampKey *k, StampKind *kind, int block, StampEvent e) {
    if (!k->freeEvent) {
        int old = k->capEvents, cap = old ? old * 2 : 1024;
        k->events = realloc(k->events, (cap + 1) * sizeof *k->events);
        if (!k->events) abort();
        for (int i = cap; i > old; i--) {
            k->events[i].next = k->freeEvent;
            k->freeEvent = i;
        }
        k->capEvents = cap;
    }
    int i = k->freeEvent;
    k->freeEvent = k->events[i].next;
    e.next = kind->wheel[block % STAMP_WHEEL];
    k->events[i] = e;
    kind->wheel[block % STAMP_WHEEL] = i;
    kind->numEvents++;
}

/* The end of a note is known when it starts, so its release is planned at once: in each tier it changes lists at the slice edge nearest to its end. */
static void stampStartNote(StampWorker *w, StampKey *k, StampKind *kind, int start, int length, float amp) {
    const StampSound *s = kind->sound;
    float endAmp = amp * stampEnvAt(s, length);
    kind->live = 1;
    kind->loudest = fmaxf(kind->loudest, amp);
    for (int t = 0; t < STAMP_TIERS; t++) {
        int size = stampSize[t], shifted = start + (kind->phase % stampEvery[t]) * STAMP_N;
        int group = shifted / size, pos = shifted % size, first = stampFirst[t], u = first, impulse = 0;
        StampSlot *slot = stampSlotAt(kind, t, group);
        if (length >= stampHi[t]) {
            u = 255;
        } else if (length > first * size) {
            int rest = length % size;
            u = length / size;
            if (rest > size / 2 || s->fade * rest > 2.f) u++;
            if (u * size >= stampHi[t]) u = 255;
        }
        if (u > first) {
            if (s->heldBins[t]) impulse = stampAddImpulse(k, &slot->held, pos, amp);
            slot->held.count++;
        }
        if (length >= stampHi[t]) continue;
        int edge = u == 255 ? stampHi[t] : u * size;
        if (length > stampLo[t] && length != edge) {
            int when = (start + (length < edge ? length : edge)) / STAMP_N;
            if (when <= stamps.block) {
                stampCorrect(w, k, kind, (StampEvent){ .start = start, .length = length, .amp = amp, .tier = t, .edge = u });
            } else {
                stampPlan(k, kind, when, (StampEvent){ .start = start, .length = length, .amp = amp, .tier = t, .edge = u });
            }
        }
        if (u == first) {
            stampAddReleased(k, s, t, slot, pos, endAmp * expf(s->fade * (length - edge)));
        } else if (u < 255) {
            stampPlan(k, kind, (group + u) * stampEvery[t] - kind->phase % stampEvery[t], (StampEvent){ .start = start, .length = length, .amp = amp, .tier = t, .edge = u, .move = 1, .impulse = impulse });
        }
    }
}

static void stampRunEvents(StampWorker *w, StampKey *k, StampKind *kind) {
    const StampSound *s = kind->sound;
    int i = kind->wheel[stamps.block % STAMP_WHEEL];
    kind->wheel[stamps.block % STAMP_WHEEL] = 0;
    while (i) {
        StampEvent e = k->events[i];
        k->events[i].next = k->freeEvent;
        k->freeEvent = i;
        kind->numEvents--;
        i = e.next;
        int t = e.tier, size = stampSize[t], edge = e.edge == 255 ? stampHi[t] : e.edge * size;
        if (!e.move) {
            stampCorrect(w, k, kind, e);
            continue;
        }
        float endAmp = e.amp * stampEnvAt(s, e.length);
        int shifted = e.start + (kind->phase % stampEvery[t]) * STAMP_N, group = shifted / size, pos = shifted % size;
        StampSlot *slot = stampSlotAt(kind, t, group);
        if (slot->held.count) {
            if (--slot->held.count == 0) {
                stampDropList(w, k, t, s->heldBins[t], &slot->held);
            } else if (e.impulse && !slot->held.spec) {
                k->impulses[e.impulse].amp = 0; /* still listed, the next update removes it */
            } else if (s->heldBins[t]) {
                stampAddImpulse(k, &slot->held, pos, -e.amp);
            }
        }
        stampAddReleased(k, s, t, slot, pos, endAmp * expf(s->fade * (e.length - edge)));
    }
}

/* ---------- playing ---------- */

/* A key's stamp work, in voices that take as long */
static inline int stampKeyWeight(int key) {
    return stamps.keys[key].live * 100;
}

/* list->spec == NULL: the spectrum is in tmpRe and tmpIm */
STAMP_AVX static void stampMultiply(StampWorker *w, const StampList *list, int bins, const StampPart *part, int n) {
    float *outRe = w->re, *outIm = w->im;
    const uint16_t *xRe = list->spec, *xIm = list->spec + bins;
    __m256 G = _mm256_set1_ps(list->spec ? list->scale * part->scale : part->scale);
    for (int i = 0; i < n; i += 8) {
        __m256 g = _mm256_mul_ps(G, _mm256_castsi256_ps(_mm256_set1_epi32((127 - part->shift[i / 8]) << 23))); /* 2^-shift */
        __m256 a = xRe ? _mm256_cvtph_ps(_mm_loadu_si128((const __m128i *)(xRe + i))) : _mm256_loadu_ps(w->tmpRe + i);
        __m256 b = xRe ? _mm256_cvtph_ps(_mm_loadu_si128((const __m128i *)(xIm + i))) : _mm256_loadu_ps(w->tmpIm + i);
        a = _mm256_mul_ps(g, a);
        b = _mm256_mul_ps(g, b);
        __m256 c = _mm256_cvtepi32_ps(_mm256_cvtepi8_epi32(_mm_loadl_epi64((const __m128i *)(part->bin + i * 2)))), d = _mm256_cvtepi32_ps(_mm256_cvtepi8_epi32(_mm_loadl_epi64((const __m128i *)(part->bin + i * 2 + 8))));
        _mm256_storeu_ps(outRe + i, _mm256_fnmadd_ps(b, d, _mm256_fmadd_ps(a, c, _mm256_loadu_ps(outRe + i))));
        _mm256_storeu_ps(outIm + i, _mm256_fmadd_ps(b, c, _mm256_fmadd_ps(a, d, _mm256_loadu_ps(outIm + i))));
    }
}

STAMP_AVX static void stampAddScaled(float *restrict out, const float *restrict in, float gain, int n) {
    for (int i = 0; i < n; i++) out[i] += in[i] * gain;
}

/* Adds the slices of a kind that begin in this block to the thread's spectra. The kinds take turns, so that the long slices are spread over the blocks. */
static void stampRunSlices(StampWorker *w, StampKey *k, StampKind *kind) {
    const StampSound *s = kind->sound;
    int live = 0, sounding = 0;
    kind->loudest *= 0.998f; /* half after 4 s */
    for (int t = 0; t < STAMP_TIERS; t++) {
        int size = stampSize[t], every = stampEvery[t], when = stamps.block + kind->phase % every;
        int due = when % every == 0, now = when / every, top = 0;
        for (int j = 0; j < stampSlotCount(s, t); j++) {
            StampSlot *slot = &kind->slots[t][j];
            if (!slot->held.count && !slot->released.count) continue;
            live = 1;
            if (t == STAMP_TIERS - 1) sounding += slot->held.count + slot->released.count;
            int p = now - slot->group;
            if (!due || p < stampFirst[t]) continue;
            if (p >= s->parts[t]) {
                stampDropSlot(w, k, s, t, slot);
                continue;
            }
            float loud = slot->loudest / kind->loudest;
            if (slot->released.count && loud < STAMP_QUIET) stampDropList(w, k, t, s->releasedBins[t], &slot->released);
            const StampPart *held = &s->held[t][p], *released = &s->released[t][p];
            int level = loud > 0.1f ? 0 : loud > 0.01f ? 1 : 2;
            int nHeld = slot->held.count ? held->bins[0] : 0, nReleased = slot->released.count ? released->bins[level] : 0;
            if (!top && (nHeld || nReleased)) {
                memset(w->re, 0, (size + 16) * sizeof(float));
                memset(w->im, 0, (size + 16) * sizeof(float));
                top = 8;
            }
            if (nHeld) {
                stampUpdateList(w, k, t, s->heldBins[t], nHeld, 0.f, &slot->held);
                stampMultiply(w, &slot->held, s->heldBins[t], held, nHeld);
                if (nHeld > top) top = nHeld;
            }
            if (slot->released.count) {
                if (nReleased) {
                    stampUpdateList(w, k, t, s->releasedBins[t], nReleased, 0.01f * STAMP_QUIET * kind->loudest, &slot->released);
                    stampMultiply(w, &slot->released, s->releasedBins[t], released, nReleased);
                }
                if (nReleased > top) top = nReleased;
                slot->released.scale *= s->fadeSlice[t];
                slot->released.noteScale *= s->fadeSlice[t];
                slot->loudest *= s->fadeSlice[t];
            }
            if (p == s->parts[t] - 1) stampDropSlot(w, k, s, t, slot);
        }
        if (!top) continue;
        if (top > w->top[t]) {
            for (int e = 0; e < 4; e++) memset(w->spec[t][e] + w->top[t], 0, (top - w->top[t]) * sizeof(float));
            w->top[t] = top;
        }
        stampAddScaled(w->spec[t][0], w->re, kind->panL, top);
        stampAddScaled(w->spec[t][1], w->im, kind->panL, top);
        stampAddScaled(w->spec[t][2], w->re, kind->panR, top);
        stampAddScaled(w->spec[t][3], w->im, kind->panR, top);
    }
    kind->live = live || kind->numEvents;
    kind->sounding = sounding;
}

/* All stamp work of a key in a block, on the thread that renders its voices */
static void stampRenderKey(int workerId, int key) {
    StampKey *k = &stamps.keys[key];
    if (!k->live && !k->numNotes) return;
    StampWorker *w = &stamps.workers[workerId];
    for (StampKind *kind = k->kinds; kind; kind = kind->next) {
        if (kind->live) stampRunEvents(w, k, kind);
    }
    for (int i = 0; i < k->numNotes; i++) {
        const StampNote *n = &k->notes[i];
        n->kind->lastUsed = (int)audioEngine.blockSerial;
        stampStartNote(w, k, n->kind, stamps.block * STAMP_N + n->offset, n->length, n->amp);
    }
    k->numNotes = 0;
    k->live = 0;
    k->sounding = 0;
    for (StampKind *kind = k->kinds; kind; kind = kind->next) {
        if (!kind->live) continue;
        stampRunSlices(w, k, kind);
        k->live += kind->live;
        k->sounding += kind->sounding;
    }
}

/* One tier and side of the output: adds up the threads' spectra and turns them into sound */
static int stampOutputJobs(int workerId, int workIdx) {
    int numDone = 0;
    uint64_t ticket;
    StampWorker *w = &stamps.workers[workerId];
    for (; workIdx >= 0; workIdx = claimWork(&ticket), numDone++) {
        int t = STAMP_TIERS - 1 - workIdx / 2, side = workIdx & 1, size = stampSize[t], any = 0;
        memset(w->re, 0, (size + 16) * sizeof(float));
        memset(w->im, 0, (size + 16) * sizeof(float));
        for (int i = 0; i <= audioEngine.numWorkers; i++) {
            const StampWorker *from = &stamps.workers[i];
            if (!from->top[t]) continue;
            any = 1;
            stampAddScaled(w->re, from->spec[t][side * 2], 1.f, from->top[t]);
            stampAddScaled(w->im, from->spec[t][side * 2 + 1], 1.f, from->top[t]);
        }
        if (!any) continue;
        stampFftInverse(&stamps.fft[t], w->re, w->im, w->fftIn, w->fftWork);
        float *ring = stamps.ring[t][side], norm = 1.f / (2 * size);
        int at = (stamps.block * STAMP_N) & (STAMP_RING - 1), n = STAMP_RING - at < 2 * size ? STAMP_RING - at : 2 * size;
        stampAddScaled(ring + at, w->fftIn, norm, n);
        stampAddScaled(ring, w->fftIn + n, norm, 2 * size - n);
    }
    return numDone;
}

static void stampAskTrim(void) {
    if (audioEngine.playing) return; /* it would hold up the audio threads when they need memory */
    atomic_store(&stamps.trim, 1);
    SDL_CondSignal(stamps.wake);
}

static void stampFreeKind(StampKind *kind) {
    for (int t = 0; t < STAMP_TIERS; t++) free(kind->slots[t]);
    free(kind);
}

static void stampFreeSound(StampSound *s) {
    for (int t = 0; t < STAMP_TIERS; t++) {
        free(s->held[t]);
        free(s->released[t]);
    }
    atomic_fetch_sub(&stamps.bytes, s->bytes);
    free(s->memory);
    free(s);
}

/* Is there a longer version of the same sound by now? */
static int stampSuperseded(const StampKey *k, const StampKind *kind) {
    for (const StampKind *other = k->kinds; other != kind; other = other->next) {
        if (other->sound->region == kind->sound->region && other->sound->pitch == kind->sound->pitch && other->pan == kind->pan && atomic_load(&other->sound->ready)) return 1;
    }
    return 0;
}

/* Lets go of what a key has not needed for a while. Between blocks, on the audio thread. */
static void stampFreeUnused(int key) {
    StampKey *k = &stamps.keys[key];
    int freed = 0;
    for (StampKind **at = &k->kinds; *at;) {
        StampKind *kind = *at;
        if (kind->live || !atomic_load(&kind->sound->ready) ||
            ((int)audioEngine.blockSerial - kind->lastUsed < STAMP_UNUSED_SEC * RATE / BLOCK && !stampSuperseded(k, kind))) {
            at = &kind->next;
            continue;
        }
        *at = kind->next;
        k->numKinds--;
        stampFreeKind(kind);
        freed = 1;
    }
    for (StampSound **at = &k->sounds; *at && freed;) {
        StampSound *s = *at;
        int used = !atomic_load(&s->ready);
        for (const StampKind *kind = k->kinds; kind && !used; kind = kind->next) used = kind->sound == s;
        if (used) {
            at = &s->next;
            continue;
        }
        *at = s->next;
        stampFreeSound(s);
    }
}

static void stampForgetNotes(void) {
    for (int key = 0; key < 128; key++) {
        StampKey *k = &stamps.keys[key];
        for (StampKind *kind = k->kinds; kind; kind = kind->next) {
            for (int t = 0; t < STAMP_TIERS; t++) {
                for (int j = 0; kind->slots[t] && j < stampSlotCount(kind->sound, t); j++) { /* no slots: may still be in the making */
                    stampDropSlot(&stamps.workers[0], k, kind->sound, t, &kind->slots[t][j]);
                }
            }
            memset(kind->wheel, 0, sizeof kind->wheel);
            kind->live = kind->sounding = kind->numEvents = 0;
            kind->loudest = 0.f;
        }
        k->live = k->numNotes = k->sounding = k->capEvents = k->freeEvent = k->capImpulses = k->freeImpulse = 0;
        free(k->events);
        free(k->impulses);
        k->events = NULL;
        k->impulses = NULL;
    }
    for (int i = 0; i <= audioEngine.numWorkers; i++) {
        memset(stamps.workers[i].ringL, 0, STAMP_RING * sizeof(float));
        memset(stamps.workers[i].ringR, 0, STAMP_RING * sizeof(float));
        memset(stamps.workers[i].top, 0, sizeof stamps.workers[i].top);
    }
    for (int t = 0; t < STAMP_TIERS; t++) {
        for (int e = 0; e < 2; e++) memset(stamps.ring[t][e], 0, STAMP_RING * sizeof(float));
    }
    for (int i = 0; i <= audioEngine.numWorkers; i++) {
        StampWorker *w = &stamps.workers[i];
        for (int t = 0; t < STAMP_TIERS; t++) {
            for (int c = 0; c <= STAMP_CLASSES; c++) {
                while (w->numFree[t][c]) free(w->freeSpec[t][c][--w->numFree[t][c]]);
            }
        }
    }
    atomic_store(&stamps.listBytes, 0);
    stampAskTrim();
    stamps.block = stamps.idleBlocks = 0;
    atomic_store(&stamps.active, 0);
}

/* Lets go of all sounds; call before the soundfont, its presets or the song change */
static void stampReset(void) {
    if (!stamps.available) return;
    SDL_LockMutex(stamps.lock);
    stamps.numQueued = 0;
    while (stamps.building) {
        SDL_CondWaitTimeout(stamps.idle, stamps.lock, 2);
    }
    SDL_UnlockMutex(stamps.lock);
    for (int key = 0; key < 128; key++) { /* sounds still waiting have no parts */
        for (StampKind *kind = stamps.keys[key].kinds; kind; kind = kind->next) {
            if (!atomic_load(&kind->sound->ready)) memset(kind->sound->parts, 0, sizeof kind->sound->parts);
        }
    }
    stampForgetNotes();
    for (int key = 0; key < 128; key++) {
        StampKey *k = &stamps.keys[key];
        for (StampKind *kind = k->kinds, *next; kind; kind = next) {
            next = kind->next;
            stampFreeKind(kind);
        }
        for (StampSound *s = k->sounds, *next; s; s = next) {
            next = s->next;
            stampFreeSound(s);
        }
        free(k->notes);
        memset(k, 0, sizeof *k);
    }
    atomic_store(&stamps.bytes, 0);
    stamps.stopping = stamps.tailLeft = stamps.scanning = 0;
}

/* Ends all stamped notes with a short fade, in the next rendered block (pause, seek) */
static void stampStop(void) {
    stamps.scanning = 0;
    if (stamps.active) stamps.stopping = 1;
}

/* ---------- which notes ---------- */

static int stampChangesSound(const MidiEvent *ev) {
    int ch = ev->channel & 15;
    if (ev->type == MIDI_EV_SYS_RESET) return 2;
    if (ev->type == MIDI_EV_PITCH) {
        int changed = stamps.pitch[ch] != (ev->value & 0x3FFF);
        stamps.pitch[ch] = ev->value & 0x3FFF;
        return changed;
    }
    if (ev->type != MIDI_EV_CC) return 0;
    switch (ev->cc) {
    case 1: case 7: case 10: case 11: case 39: case 42: case 43: case 64: case 66: case 71: case 74: {
        int changed = stamps.cc[ch][ev->cc] != (ev->value & 127);
        stamps.cc[ch][ev->cc] = ev->value & 127;
        return changed;
    }
    case 6: case 38: /* may set the pitch bend range or tuning */
        return 1;
    case 120: case 121: case 123:
        memset(stamps.cc[ch], 255, 128);
        stamps.pitch[ch] = -1;
        return 1;
    }
    return 0;
}

/* Reads the MIDI events ahead of the song position and notes when each channel changes. On the audio thread, before the block's notes. */
static void stampScanEvents(double nowSec) {
    if (!stamps.scanning) {
        stamps.scan = audioEngine.eventReader;
        stamps.hasEvent = audioEngine.hasNextMidiEvent;
        stamps.event = audioEngine.nextMidiEvent;
        stamps.scannedSec = nowSec;
        memset(stamps.cc, 255, sizeof stamps.cc); /* 255: unknown, counts as a change */
        for (int ch = 0; ch < 16; ch++) {
            const ChannelState *c = &audioEngine.channels[ch];
            stamps.pitch[ch] = c->pitchWheel;
            stamps.cc[ch][7] = (uint8_t)(c->volume >> 7);
            stamps.cc[ch][11] = (uint8_t)(c->expression >> 7);
            stamps.cc[ch][10] = (uint8_t)(c->pan >> 7);
            stamps.changeHead[ch] = stamps.changeCount[ch] = 0;
        }
        stamps.scanning = 1;
    }
    for (int ch = 0; ch < 16; ch++) {
        while (stamps.changeCount[ch] && stamps.changes[ch][stamps.changeHead[ch]] < nowSec) {
            stamps.changeHead[ch] = (stamps.changeHead[ch] + 1) % STAMP_CHANGES;
            stamps.changeCount[ch]--;
        }
    }
    const Song *song = audioEngine.song;
    for (int i = 0; i < 20000 && stamps.scannedSec < nowSec + STAMP_LOOKAHEAD; i++) {
        if (!stamps.hasEvent && !(song->numEvents && eventReaderNextMidi(&stamps.scan, song->segments, song->numSegments, &stamps.event))) {
            stamps.scannedSec = 1e30; /* no more events */
            return;
        }
        stamps.hasEvent = 1;
        int ch = stamps.event.channel & 15;
        if (stamps.changeCount[ch] == STAMP_CHANGES) return; /* goes on when some have passed */
        double sec = stamps.event.time.sec;
        int changes = sec >= nowSec ? stampChangesSound(&stamps.event) : (stampChangesSound(&stamps.event), 0);
        for (int c = 0; c < 16 && changes; c++) {
            if ((c == ch || changes == 2) && stamps.changeCount[c] < STAMP_CHANGES) {
                stamps.changes[c][(stamps.changeHead[c] + stamps.changeCount[c]++) % STAMP_CHANGES] = sec;
            }
        }
        stamps.scannedSec = sec;
        stamps.hasEvent = 0;
    }
}

static StampSound *stampRequest(StampKey *k, int key, const RegionInfo *region, double pitch, float sec) {
    for (StampSound *s = k->sounds; s; s = s->next) {
        if (s->region == region && s->pitch == pitch && s->maxSec >= sec) return s;
    }
    if (atomic_load(&stamps.bytes) + atomic_load(&stamps.listBytes) > stamps.maxBytes * 3 / 4) return NULL; /* the rest is for notes */
    float maxSec = 0.25f;
    while (maxSec < sec) maxSec *= 4.f;
    StampSound *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    const struct tsf_region *rg = region->region;
    s->key = key;
    s->region = region;
    s->pitch = pitch;
    s->maxSec = maxSec;
    s->releaseSamples = (int)((rg->ampenv.release <= 0 ? TSF_FASTRELEASETIME : rg->ampenv.release) * RATE);
    s->fade = 9.226f / s->releaseSamples;
    SDL_LockMutex(stamps.lock);
    int queued = stamps.numQueued < 4096;
    if (queued) stamps.queue[stamps.numQueued++] = s;
    SDL_CondSignal(stamps.wake);
    SDL_UnlockMutex(stamps.lock);
    if (!queued) {
        free(s);
        return NULL;
    }
    s->next = k->sounds;
    k->sounds = s;
    return s;
}

static StampKind *stampKindFor(StampKey *k, int key, const RegionInfo *region, const ChannelState *ch, float sec, int request) {
    float pan = region->pan + ch->panOffset;
    int panKey = (int)lrintf((pan < -0.5f ? -0.5f : pan > 0.5f ? 0.5f : pan) * 16384.f);
    StampKind *found = NULL;
    for (StampKind *kind = k->kinds; kind; kind = kind->next) {
        const StampSound *s = kind->sound;
        if (s->region != region || kind->pan != panKey || s->pitch != ch->pitchSemis || s->maxSec < sec) continue;
        if (atomic_load(&kind->sound->ready)) return kind; /* the longest one, they are added in front */
        if (!found) found = kind;
    }
    if (found) return found;
    if (!request || k->numKinds >= STAMP_KINDS_PER_KEY) return NULL;
    StampSound *s = stampRequest(k, key, region, ch->pitchSemis, sec);
    StampKind *kind = s ? calloc(1, sizeof *kind) : NULL;
    if (!kind) return NULL;
    kind->sound = s;
    kind->pan = panKey;
    kind->lastUsed = (int)audioEngine.blockSerial;
    kind->panL = sqrtf(0.5f - panKey / 16384.f);
    kind->panR = sqrtf(0.5f + panKey / 16384.f);
    kind->phase = atomic_fetch_add(&stamps.nextPhase, 1) & 0xFFFF;
    kind->next = k->kinds;
    k->kinds = kind;
    k->numKinds++;
    return kind;
}

/* How many notes like this one start per block, per key and channel: decides whether a stamp pays */
static struct { float rate; int block; } stampRates[128][16];

/* Takes the note if stamps can and should play it. Runs on the thread that handles the key. */
static int stampTakeNote(int key, int channelIdx, float amp, float endSec, int delaySamples, double advanceSamples, const RegionInfo *const *match, int need) {
    if (!stamps.frames || stamps.full) return 0;
    const ChannelState *ch = &audioEngine.channels[channelIdx];
    double speed = audioEngine.blockSpeed, startSec = audioEngine.blockStartPos + delaySamples * speed / RATE;
    float sec = (float)((endSec - startSec) / speed);
    if (sec > STAMP_MAX_SEC || advanceSamples >= 1.0 || ch->sustain || ch->sostenuto || ch->modWheel || ch->cutoff != 64 || ch->resonance != 64) return 0;
    if (sec < 1.f / RATE) sec = 1.f / RATE;

    float release = 0.f;
    for (int i = 0; i < need; i++) {
        float ring = stampRingOut(match[i], key, ch->pitchSemis);
        if (match[i]->region->loop_mode == TSF_LOOPMODE_SUSTAIN || ring > STAMP_MAX_RELEASE) return 0;
        if (ring > release) release = ring;
    }
    int block = (int)audioEngine.blockSerial, age = block - stampRates[key][channelIdx].block;
    float *rate = &stampRates[key][channelIdx].rate;
    if (age) {
        *rate = age > 0 && age < 100 ? *rate * powf(0.8f, (float)age) : 0.f;
        stampRates[key][channelIdx].block = block;
    }
    *rate += 0.2f;
    float pile = *rate * (sec + 0.6f * release) * RATE / BLOCK;
    if (pile < STAMP_KEEP) return 0;

    double until = endSec + release * speed;
    if (stamps.scannedSec < until || (stamps.changeCount[channelIdx] && stamps.changes[channelIdx][stamps.changeHead[channelIdx]] < until)) return 0;

    StampKey *k = &stamps.keys[key];
    StampKind *kinds[MAXR];
    int ready = 1;
    for (int i = 0; i < need; i++) {
        kinds[i] = stampKindFor(k, key, match[i], ch, sec, pile >= STAMP_FROM);
        if (!kinds[i] || !atomic_load(&kinds[i]->sound->ready)) {
            ready = 0;
        } else if (pile < STAMP_FROM && !kinds[i]->live) {
            ready = 0;
        }
    }
    if (!ready) return 0;
    if (advanceSamples > 0.5 && delaySamples > 0) delaySamples--;
    int length = (int)(sec * RATE);
    atomic_store(&stamps.active, 1);
    for (int i = 0; i < need; i++) {
        StampKind *kind = kinds[i];
        if (!kind->slots[0]) {
            for (int t = 0; t < STAMP_TIERS; t++) {
                kind->slots[t] = calloc(stampSlotCount(kind->sound, t), sizeof(StampSlot));
                if (!kind->slots[t]) abort();
            }
        }
        if (k->numNotes == k->capNotes) {
            k->capNotes = k->capNotes * 2 + 64;
            k->notes = realloc(k->notes, k->capNotes * sizeof *k->notes);
            if (!k->notes) abort();
        }
        k->notes[k->numNotes++] = (StampNote){ kind, delaySamples, length, amp };
    }
    return 1;
}

/* Before the notes of a block: may stamps take some? */
static void stampBeginBlock(int frames, int sounding) {
    int usable = stamps.available && stampsEnabled && !stamps.stopping && frames == STAMP_N && !audioEngine.soundFont->floatSamples;
    stamps.frames = usable && (sounding > STAMP_PER_THREAD * (audioEngine.numWorkers + 1)) ? frames : 0;
    if (stamps.available) stampFreeUnused((int)(audioEngine.blockSerial & 127));
    stamps.full = atomic_load(&stamps.bytes) + atomic_load(&stamps.listBytes) > stamps.maxBytes;
    if (stamps.frames) {
        stampScanEvents(audioEngine.blockStartPos);
    } else {
        stamps.scanning = 0;
    }
}

static int stampSounding(void) {
    int n = 0;
    for (int key = 0; key < 128 && stamps.active; key++) n += stamps.keys[key].sounding;
    return n;
}

/* After the keys: the stamps' output of this block */
static void stampFinishBlock(float *outL, float *outR, int frames) {
    if (stamps.active) {
        publishWork(WORK_STAMP, 2 * STAMP_TIERS, 2 * STAMP_TIERS - 1);
        uint64_t ticket;
        int numDone = stampOutputJobs(0, claimWork(&ticket));
        if (!reportWork(ticket, numDone)) {
            SDL_SemWait(audioEngine.workerDone);
        }
        float mix[2][STAMP_N] = { { 0 } };
        int at = (stamps.block * STAMP_N) & (STAMP_RING - 1), live = 0;
        for (int i = 0; i <= audioEngine.numWorkers; i++) {
            StampWorker *w = &stamps.workers[i];
            stampAddScaled(mix[0], w->ringL + at, 1.f, STAMP_N);
            stampAddScaled(mix[1], w->ringR + at, 1.f, STAMP_N);
            memset(w->ringL + at, 0, STAMP_N * sizeof(float));
            memset(w->ringR + at, 0, STAMP_N * sizeof(float));
            memset(w->top, 0, sizeof w->top);
        }
        for (int t = 0; t < STAMP_TIERS; t++) {
            for (int e = 0; e < 2; e++) {
                stampAddScaled(mix[e], stamps.ring[t][e] + at, 1.f, STAMP_N);
                memset(stamps.ring[t][e] + at, 0, STAMP_N * sizeof(float));
            }
        }
        for (int key = 0; key < 128; key++) live |= stamps.keys[key].live;
        if (stamps.stopping) {
            for (int i = 0; i < STAMP_N; i++) {
                float fade = 1.f - (i + 1) / (float)STAMP_N;
                stamps.tail[0][i] = mix[0][i] * fade;
                stamps.tail[1][i] = mix[1][i] * fade;
            }
            stamps.tailLeft = STAMP_N;
            stampForgetNotes();
        } else {
            stampAddScaled(outL, mix[0], 1.f, STAMP_N);
            stampAddScaled(outR, mix[1], 1.f, STAMP_N);
            stamps.block++;
            stamps.idleBlocks = live ? 0 : stamps.idleBlocks + 1;
            if (stamps.idleBlocks > STAMP_RING / STAMP_N) stampForgetNotes(); /* all has been played */
        }
    }
    stamps.stopping = 0;
    if (stamps.tailLeft) {
        int n = stamps.tailLeft < frames ? stamps.tailLeft : frames, from = STAMP_N - stamps.tailLeft;
        stampAddScaled(outL, stamps.tail[0] + from, 1.f, n);
        stampAddScaled(outR, stamps.tail[1] + from, 1.f, n);
        stamps.tailLeft -= n;
    }
}

#endif /* APLUS_STAMP_H */
