/* A+ MIDI Player audio engine. Included by main.c after tsf.h, Song and lowerStart().
 *
 *  render thread --> ring (16384 frames) --> device callback (copy only, never blocks)
 *
 *  - Everything that makes sound runs on the render thread. The UI talks to it through a small command queue
 *    (seek, play, song, soundfont, voice limit, live keys), so the UI never waits for a busy audio block.
 *  - Every key owns a fixed range of SoundFont voices. Keys are independent, so both event ingestion (under load /
 *    dense passages) and voice rendering run in parallel on worker threads with zero locks.
 *  - High-NPS safety: per-key onset bucket coalescing collapses bursts inside absolute-sample-clock windows into
 *    power-summed onsets (sqrt(sum v^2), max velocity layer, max end time). Once a bucket saturates GMAX^2 (or
 *    hits BUCKET_SCAN_CAP), the scanner jumps directly to the next bucket boundary via lowerStart(), checking
 *    bmax on skipped BLK chunks so long notes survive. Work per key per block is strictly bounded regardless of NPS.
 *  - One voice sounds like many: merged/kicked notes drive (1) a lightweight per-key high-pass transient exciter
 *    that gives the ear a crisp re-strike without a new voice, and (2) a per-key mid/side stereo micro-decorrelator
 *    (Haas tap, zero mono cancellation) scaled by the merged note count, completely bypassed on sparse single notes.
 *  - Bounded stealing & tails: per-key lazy min-heap (built at most once per block when full, O(log L) per steal,
 *    O(1) swap-remove), precomputed regionRemain() (no audio-thread calloc, loop-aware), proactive fusion of quiet
 *    released tails, and in-place retriggers whose crossfade tail is clamped to the gap until the next retrigger
 *    (total tail render cost per voice per block <= BLOCK + TAIL_MAX).
 *  - The limiter holds its gain for 80 ms after a peak and recovers over 400 ms, so subsonic notes (50 ms per cycle at 20 Hz) cannot ride it.
 *  - Velocity -> amplitude is (vel/127)^VELEXP (default 2.0, see the define); the note loop reads it from a table.
 *  - Quality is fixed (no load governor). The ring target grows after an underrun and shrinks again when things are calm.
 *  - Lookahead peak limiter (1.3 ms) instead of an instant-attack gain clamp.
 */
/* FIXED(block-rate tone): one key repeated at ~5-12 kHz gave a sharp tone at 48000/BLOCK Hz (93.75 Hz at BLOCK 512) plus harmonics, +20..25 dB over
 * the local spectrum. Causes, all block-locked (the tone moves with BLOCK):
 *  1. A voice has one `stop` per block and tend() only runs after the block's notes are ingested, so a replaced note's release was overwritten
 *     (steal before tend(), or a slot stolen twice in a block). The voice then sustained at full level until replaced. Now every retrigger carries
 *     its own `pre` release (see trigger() and kind 4 in voiceRenderMono).
 *  2. tsf's envelope is a staircase counted from each render call, so voices that straddle a block edge sat on a different 64-sample grid than the
 *     rest. main.c now sets TSF_RENDER_EFFECTSAMPLEBLOCK 32 (about +15..20% render time).
 *  3. RMAX / MAX_KEY_TRIGS were exactly BLOCK/KMIN, which a KMIN-spaced stream hits exactly; they now have 2x headroom.
 * Measured with tests/tone (offline harness, SDL shim): max prominence at the block rate and its harmonics, original -> fixed, TimGM6mb, 64 layers:
 *  6 kHz +25 -> +1 dB, 8 kHz +24 -> +1, 10 kHz +21 -> 0, normal music differs from the old output by -51 dB.
 * Still open: at exactly KMIN spacing (12 kHz, period 4 samples) notes closer than KMIN are summed by design and still show the tone (+27 dB);
 *  Voices/key 4..8 render almost silent at 10 kHz both before and after (not investigated); fuseQuietReleased still breaks block-size
 *  independence for sparse notes (~100 notes/s, -22 dB null between BLOCK 128 and 512); the key stereo-spread (side) channel has its own
 *  block-position dependent step (L/R only, not in the mono sum). tests/offline_new.inc is stale (doSeek signature, old Slot layout).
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
#define MAXL 1024        /* Voices/key limit (UI allows 1..1024) */
#ifndef VELEXP
#define VELEXP 2.0f      /* velocity -> amplitude = (vel/127)^VELEXP. 1: linear (TSF). 2: the SF2 / FluidSynth default (concave, 960 cB), -12 dB at vel 64.
                            2.5: steeper than that, -15 dB at vel 64 and -30 dB at vel 32. 3: cubic, -18 dB / -36 dB. */
#endif
static float velLut[128]; /* built once; the note loop asks for it per note */
static void velInit(void) { for (int v = 0; v < 128; v++) velLut[v] = VELEXP == 1.f ? v / 127.f : powf(v / 127.f, VELEXP); }
static inline float velAmp(int v) { return velLut[v & 127]; }
#ifndef LIM_HOLD_MS
#define LIM_HOLD_MS 80   /* limiter: after the gain was pulled down it is held for this long (longer than one cycle of the lowest notes, 20 Hz = 50 ms) */
#endif
#ifndef LIM_REL_MS
#define LIM_REL_MS 400   /* limiter: then it recovers with this time constant (it was 83 ms, short enough to follow a subsonic cycle and pump the gain) */
#endif
#define MAXR 6           /* SoundFont regions sounding at once for one key+velocity (layers/stereo pairs) */
#define IDLE_TARGET 1536u /* ring fill kept while no song plays: must exceed the device callback size (1024 frames) or every callback underruns */
#define RINGF 16384u     /* output ring, frames (power of two, multiple of BLOCK) */
#define NSTAMP (RINGF / GRAIN)   /* song-position stamps, one per GRAIN frames of the ring */
_Static_assert(BLOCK % GRAIN == 0 && RINGF % BLOCK == 0, "BLOCK must be a multiple of GRAIN and divide RINGF");
#define LA 64            /* limiter lookahead, samples */
#define GMAX 16.f        /* largest gain a merged stack may add (+24 dB) */
#define GMAX2 (GMAX * GMAX)
#ifndef EXACT
#define EXACT 1          /* 1: every note starts its own voice at its exact (sub-sample) time; coalescing/kicks kick in when a key is full or dense.
                            0: old behaviour, fast repeats inside hold-off become kicks. */
#endif
#ifndef XV
#define XV 0             /* extra fading voices per key (0 = strictly cap active voices at Voices/key * R; raise e.g. -DXV=320 for overlap) */
#endif
#ifndef STEAL
#define STEAL 1          /* which voice a full key gives up: 1 = min-heap by remaining perceptual energy, 0 = a fading one, else the oldest */
#endif
#define FADE_MIN 48      /* replaced voices fade over 2x-8x the gap since the key's previous start, between FADE_MIN and FADE_MAX samples */
#define FADE_MAX 480
#define TAIL_MAX 192     /* max in-place replacement crossfade tail (4 ms @ 48 kHz) */
#define TAIL_MIN_RENDER 12 /* below this gap between retriggers, skip separate old-tail render */
#define MERGE_MS 12      /* hold-off after a voice starts on a key, during which new notes kick it instead (each time 0.5x-1.5x of this) */
#define KMIN 4           /* notes on a key closer than this many samples (above 12 kHz) are added into one; nothing else limits the retrigger rate by count */
#define KMAX (BLOCK / KMIN) /* kicks per key per block: room for one per KMIN samples, so no per-block cap can make a block-periodic pattern */
#define XMAX (BLOCK / KMIN) /* exciter hits per key per block (each kick drives the transient exciter at its own sample) */
#define RMAX (2 * BLOCK / KMIN) /* in-block voice replacements per key: one per KMIN samples, with 2x headroom: a note-count cap that a stream can hit exactly (KMIN-sample spacing = BLOCK/KMIN notes per block) folds notes at the block rate */
#define RMIN 4           /* retriggers closer than RMIN samples on the same voice fuse in power */
#define BUCKET_SAMP 96   /* absolute-clock coalescing bucket width (~2 ms @ 48 kHz) for high-NPS saturation */
#define BUCKET_SCAN_CAP 512 /* hard scan cap per key per bucket before jumping to next bucket via lowerStart */
#define MAX_KEY_TRIGS (2 * BLOCK / KMIN) /* trigger() calls per key per block before folding the excess into kicks: one per KMIN samples, i.e. none in practice (a count cap here made a block-rate buzz) */
#define SPREAD_LEN 256   /* per-key Haas decorrelator ring length (power of two, ~5.3 ms @ 48 kHz) */
#define EV_SCAN_CAP 16384 /* hard cap on non-note CC/GM events processed per block (CC-spam safety) */
#define MAXWORK 16
#define PAR_MIN 96       /* go parallel above this many sounding voices */
#define VCHUNK 24
#define MAXWORKITEMS 4096

typedef struct { int key, beg, end, single; } WorkItem;
typedef struct {
    const struct tsf_region *rg;
    float pan, panL, panR, baseGainDB, baseFC, baseQInv;
    double pitchOut;
    struct tsf_voice_lowpass lp;
    unsigned int loopStart, loopEnd;
    int presetIdx, regIdx;
    uint8_t isLoop;
} RegInfo;
typedef struct { const RegInfo **r; int n; } KeyReg;
typedef struct {
    KeyReg keyReg[128];
    RegInfo *regInfo;
    const RegInfo **keyRegBuf;
    float **remain;
    int nreg, maxR;
} PresetData;
typedef struct {
    uint16_t bank, vol, expr, pan, pitchWheel, rpn, data;
    uint8_t bankSet, prog, mod, cutoff, reso, sustain, sostenuto;
    int presetIdx;
    float gain, gainDB, panOff, pitchRange, tuning, pitchSemis;
    int dirtyGain, dirtyPan, dirtyPitch, dirtyFilter, dirtySustain, dirtySostenuto;
    int allNotesOff, allSoundOff, sostLatch;
} ChState;
typedef struct {
    int v[MAXR], nv;
    unsigned tag;
    float end, amp, lvl;
    int rel, lvlBlk;
    long long t0;
    int win, kblk, kfirst, kcount;
    uint8_t ch, sustHeld, sostHeld;
} Slot; /* one voice group; t0/win: start (sample clock) and hold-off; k*: this block's kicks */
typedef struct { int off; float a; } Kick; /* a note landing on a running voice: sample in the block, strength */
typedef struct { int off, vel, fade, next, ch; float gain; double adv; const RegInfo *info; int pre; } Retrig; /* exact in-block voice replacement; pre = block offset at which the note being replaced ends (release it first), -1 = none */
typedef struct {
    Slot s[MAXL];
    int head, n;
    uint16_t heap[MAXL], hpos[MAXL];
    int hlen, heapBlk, lastIdx;
    long long lastT0;
} KeyRing;
typedef struct {
    int start, stop, fresh, kfirst, kcount;
    float scale, baseGainDB, basePan, baseFC, baseQInv;
    double basePitchTC;
    int quick, rhead, rtail;
    uint8_t baseLpActive;
    long long last; /* sample clock of this voice's latest start or retrigger: its crossfade tail never outlasts the interval since then */
} VT;
typedef struct { int type, a, b; double d; void *p; SDL_sem *ack; } Cmd;
enum { C_SEEK, C_PLAY, C_SONG, C_SF, C_POOL, C_STRIKE };

/* settings the UI changes directly (plain word-sized fields, read by the render thread) */
static struct { double speed; float vol; int minVel, drums, maxLayers; int live[128]; }
    A = { .speed = 1, .vol = 0.7f, .minVel = 5, .drums = 1, .maxLayers = 4 };

static struct {
    tsf *sf; Song *song; double pos; int playing, layers, R, V, vOverride;
    unsigned keyTag[128];
    PresetData *presets; int npresets, hasDrumKit;
    ChState ch[16];
    int anyChDirty; /* bitmask of channels with any pending live update this block */
    EvR evr; MidiEv evHead; int evHave; /* event stream reader and the one event looked at but not yet used */
    int keyCh[128]; /* fallback synth last channel per key */
    uint32_t next[128]; float held[128];
    int *freeStk[128], *actList[128], *freeBuf, *actBuf, freeTop[128], actLen[128];
    KeyRing kr[128]; Slot live[128]; int liveOn[128]; VT *vt; /* vt: one per voice of the pool */
    Kick kb[128][KMAX]; int kn[128]; Retrig rb[128][RMAX]; int rn[128];
    float keyDrumPend[128]; int keyDrumAt[128];
    int keyMerged[128]; Kick xb[128][XMAX]; int xn[128]; float keySpreadT[128]; /* xb: exciter hits this block */
    /* per-key "one voice sounds like many" DSP state (owned by a single thread when unsplit) */
    float spreadBuf[128][SPREAD_LEN]; int spreadIdx[128]; float keySpread[128], keySpreadLP[128];
    float transEnv[128], transLP[128];
    /* effective quality settings: fixed at full quality (set in poolSetup) */
    int effLayers, effMaxR, effTail, effCoal, effRmin, effDSP;
    int playBlocks, primed, playTarget, calmBlocks; unsigned lastUnder; /* adaptive ring target */
    long long clock; unsigned blk; /* frames rendered so far; block serial */
    int bn; double bpos, bspd, bend; /* song time and speed at the start of the block being built */
    float lim; /* event cutoff time for this block */
    /* built-in synth precomputed tables */
    float phase[128], amp[128];
    float synthStep[128], synthSlow[128], synthFast, synthGain[128];
    float drum, drumPend; int drumAt; uint32_t rng;
    /* limiter */
    float dly[LA][2], nd[LA + 1]; double gsum, gm[LA]; float gr; int di, ni, gi, limHold; int nolimit;
    /* output ring */
    float ring[RINGF * 2]; struct { double pos; float speed; } stamp[NSTAMP];
    atomic_uint wr, rd, flushGen, flushPos; unsigned rdl, cbGen;
    atomic_int heardQ, playPub; atomic_uint underruns;
    /* thread plumbing */
    SDL_Thread *th; SDL_sem *need; atomic_int quit; int hasDev; SDL_mutex *cm; Cmd cq[256]; int ncq;
    /* parallel work */
    SDL_Thread *wt[MAXWORK]; SDL_sem *go[MAXWORK], *done; int nw;
    atomic_int nextWork, workMode; /* workMode: 0 = render, 1 = ingest */
    int ingKeys[128], nIng;
    WorkItem work[MAXWORKITEMS]; int nwork, nn;
    float accL[MAXWORK + 1][BLOCK], accR[MAXWORK + 1][BLOCK], mono[MAXWORK + 1][BLOCK];
    float kBufL[MAXWORK + 1][BLOCK], kBufR[MAXWORK + 1][BLOCK];
    float tailL[MAXWORK + 1][TAIL_MAX], tailR[MAXWORK + 1][TAIL_MAX]; int tailLen[MAXWORK + 1];
    /* stats for the HUD */
    atomic_int statVoices, statLoad;
} E = { .heardQ = -16384, .rng = 1, .gr = 1, .layers = 4, .R = 1, .effLayers = 4, .effMaxR = 1, .effTail = TAIL_MAX, .effRmin = RMIN, .effDSP = 1, .playTarget = 2048 };

/* ---------- MIDI channels & presets ---------- */
static void chRecomputeGain(ChState *c) {
    float v = (c->vol / 16383.f) * (c->expr / 16383.f);
    c->gain = v * v * v;
    c->gainDB = c->gain > 1e-6f ? tsf_gainToDecibels(c->gain) : -120.f;
}
static void chRecomputePan(ChState *c) {
    c->panOff = (c->pan / 16383.f) - 0.5f;
}
static void chRecomputePitch(ChState *c) {
    c->pitchSemis = (((float)c->pitchWheel - 8192.f) / 8192.f) * c->pitchRange + c->tuning;
}
static int resolvePresetForCh(int ch, const ChState *c) {
    if (!E.sf || E.npresets <= 0) return 0;
    if (ch == 9) {
        if (!E.hasDrumKit) return -1;
        int idx = tsf_get_presetindex(E.sf, 128, c->prog);
        if (idx < 0) idx = tsf_get_presetindex(E.sf, 128, 0);
        if (idx < 0) {
            for (int i = 0; i < E.npresets; i++)
                if (E.sf->presets[i].bank == 128) { idx = i; break; }
        }
        return idx >= 0 && idx < E.npresets ? idx : -1;
    }
    int bank = c->bankSet ? (int)(c->bank & 0x3FFF) : 0;
    int idx = tsf_get_presetindex(E.sf, bank, c->prog);
    if (idx < 0 && bank != 0) idx = tsf_get_presetindex(E.sf, 0, c->prog);
    if (idx < 0) idx = tsf_get_presetindex(E.sf, 0, 0);
    if (idx < 0) idx = 0;
    return idx < E.npresets ? idx : 0;
}
static void chResetControllers(int ch, int resetPreset) {
    ChState *c = &E.ch[ch];
    int keepProg = c->prog, keepBank = c->bank, keepBankSet = c->bankSet;
    memset(c, 0, sizeof *c);
    c->vol = 16383; c->expr = 16383; c->pan = 8192; c->pitchWheel = 8192; c->rpn = 0xFFFF;
    c->cutoff = 64; c->reso = 64; c->pitchRange = 2.f;
    if (!resetPreset) { c->prog = (uint8_t)keepProg; c->bank = (uint16_t)keepBank; c->bankSet = (uint8_t)keepBankSet; }
    chRecomputeGain(c); chRecomputePan(c); chRecomputePitch(c);
    c->presetIdx = resolvePresetForCh(ch, c);
}
static void resetAllChannels(void) {
    for (int ch = 0; ch < 16; ch++) chResetControllers(ch, 1);
    E.anyChDirty = 0;
}
static void clearChDirty(void) {
    for (int ch = 0; ch < 16; ch++) {
        ChState *c = &E.ch[ch];
        c->dirtyGain = c->dirtyPan = c->dirtyPitch = c->dirtyFilter = 0;
        c->dirtySustain = c->dirtySostenuto = 0;
        c->allNotesOff = c->allSoundOff = c->sostLatch = 0;
    }
    E.anyChDirty = 0;
}
static void applyChEvent(const MidiEv *ev, int live) {
    int ch = ev->ch & 15;
    ChState *c = &E.ch[ch];
    switch (ev->type) {
    case ME_SYS_RESET:
        for (int k = 0; k < 16; k++) {
            chResetControllers(k, 1);
            if (live) {
                E.ch[k].allSoundOff = 1;
                E.anyChDirty |= (1 << k);
            }
        }
        return;
    case ME_PROG:
        c->prog = (uint8_t)(ev->val & 127);
        c->presetIdx = resolvePresetForCh(ch, c);
        return;
    case ME_PITCH:
        if (c->pitchWheel != (uint16_t)(ev->val & 0x3FFF)) {
            c->pitchWheel = (uint16_t)(ev->val & 0x3FFF);
            if (live) { c->dirtyPitch = 1; E.anyChDirty |= (1 << ch); }
        }
        return;
    case ME_CC: {
        int val = ev->val & 127;
        switch (ev->cc) {
        case 0:  c->bank = (uint16_t)(0x8000 | val); c->bankSet = 1; break;
        case 32: c->bank = (uint16_t)((c->bank & 0x8000 ? ((c->bank & 0x7F) << 7) : 0) | val); c->bankSet = 1; break;
        case 1:
            if (c->mod != (uint8_t)val) {
                c->mod = (uint8_t)val;
                if (live) { c->dirtyPitch = 1; E.anyChDirty |= (1 << ch); }
            }
            break;
        case 7:
            c->vol = (uint16_t)(val == 127 ? 16383 : ((c->vol & 0x7F) | (val << 7)));
            if (live) { c->dirtyGain = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 39:
            c->vol = (uint16_t)((c->vol & 0x3F80) | val);
            if (live) { c->dirtyGain = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 11:
            c->expr = (uint16_t)(val == 127 ? 16383 : ((c->expr & 0x7F) | (val << 7)));
            if (live) { c->dirtyGain = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 43:
            c->expr = (uint16_t)((c->expr & 0x3F80) | val);
            if (live) { c->dirtyGain = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 10:
            c->pan = (uint16_t)(val == 127 ? 16383 : ((c->pan & 0x7F) | (val << 7)));
            if (live) { c->dirtyPan = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 42:
            c->pan = (uint16_t)((c->pan & 0x3F80) | val);
            if (live) { c->dirtyPan = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 101: c->rpn = (uint16_t)(((c->rpn == 0xFFFF ? 0 : c->rpn) & 0x7F) | (val << 7)); break;
        case 100: c->rpn = (uint16_t)(((c->rpn == 0xFFFF ? 0 : c->rpn) & 0x3F80) | val); break;
        case 98: case 99: c->rpn = 0xFFFF; break;
        case 6:
            c->data = (uint16_t)((c->data & 0x7F) | (val << 7));
            goto data_entry;
        case 38:
            c->data = (uint16_t)((c->data & 0x3F80) | val);
        data_entry:
            if (c->rpn == 0) {
                c->pitchRange = (c->data >> 7) + 0.01f * (c->data & 0x7F);
                if (live) { c->dirtyPitch = 1; E.anyChDirty |= (1 << ch); }
            } else if (c->rpn == 1) {
                c->tuning = (float)(int)c->tuning + ((float)c->data - 8192.f) / 8192.f;
                if (live) { c->dirtyPitch = 1; E.anyChDirty |= (1 << ch); }
            } else if (c->rpn == 2 && ev->cc == 6) {
                c->tuning = ((float)val - 64.f) + (c->tuning - (float)(int)c->tuning);
                if (live) { c->dirtyPitch = 1; E.anyChDirty |= (1 << ch); }
            }
            break;
        case 64: {
            uint8_t on = (uint8_t)(val >= 64);
            if (c->sustain && !on && live) { c->dirtySustain = 1; E.anyChDirty |= (1 << ch); }
            c->sustain = on;
            break;
        }
        case 66: {
            uint8_t on = (uint8_t)(val >= 64);
            if (!c->sostenuto && on && live) { c->sostLatch = 1; E.anyChDirty |= (1 << ch); }
            if (c->sostenuto && !on && live) { c->dirtySostenuto = 1; E.anyChDirty |= (1 << ch); }
            c->sostenuto = on;
            break;
        }
        case 71:
            if (c->reso != (uint8_t)val) {
                c->reso = (uint8_t)val;
                if (live) { c->dirtyFilter = 1; E.anyChDirty |= (1 << ch); }
            }
            break;
        case 74:
            if (c->cutoff != (uint8_t)val) {
                c->cutoff = (uint8_t)val;
                if (live) { c->dirtyFilter = 1; E.anyChDirty |= (1 << ch); }
            }
            break;
        case 120:
            if (live) { c->allSoundOff = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 123:
            if (live) { c->allNotesOff = 1; E.anyChDirty |= (1 << ch); }
            break;
        case 121:
            chResetControllers(ch, 0);
            if (live) {
                c->dirtyGain = c->dirtyPan = c->dirtyPitch = c->dirtyFilter = 1;
                c->dirtySustain = c->dirtySostenuto = 1;
                E.anyChDirty |= (1 << ch);
            }
            break;
        }
    } break;
    }
}
static int evPeek(void) { /* the next event, without using it */
    if (!E.evHave) E.evHave = evrMidi(&E.evr, E.song->seg, E.song->nseg, &E.evHead);
    return E.evHave;
}
static void evSkipTo(float t) { /* drop every event before t unapplied (CC-spam safety), jumping by seek points */
    EvR near = evrNear(E.song, t);
    if (near.idx > E.evr.idx) { E.evr = near; E.evHave = 0; }
    while (evPeek() && E.evHead.t.sec < t) E.evHave = 0;
}
static void applyMidiEvents(double lim) {
    clearChDirty();
    if (!E.song || !E.song->nev) return;
    int scanned = 0;
    while (evPeek() && E.evHead.t.sec < lim) {
        E.evHave = 0; applyChEvent(&E.evHead, 1);
        if (++scanned >= EV_SCAN_CAP) { evSkipTo((float)lim); break; }
    }
    /* Recompute derived floats once per changed channel (and add gentle CC1 vibrato LFO when mod > 0). */
    double tSec = (double)E.clock / RATE;
    float lfo = sinf((float)(tSec * 6.283185307 * 5.5));
    for (int ch = 0; ch < 16; ch++) {
        ChState *c = &E.ch[ch];
        if (c->dirtyGain) chRecomputeGain(c);
        if (c->dirtyPan) chRecomputePan(c);
        if (c->dirtyPitch || c->mod > 0) {
            chRecomputePitch(c);
            if (c->mod > 0) {
                c->pitchSemis += lfo * (c->mod / 127.f) * 0.5f; /* +-50 cents max vibrato */
                c->dirtyPitch = 1;
                E.anyChDirty |= (1 << ch);
            }
        }
    }
}

/* ---------- voices ---------- */
static inline int slotValid(const Slot *s, int i) {
    const struct tsf_voice *v = &E.sf->voices[s->v[i]]; return v->playingPreset != -1 && v->playIndex == s->tag;
}
static int slotAlive(const Slot *s) { for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) return 1; return 0; }
/* release at sample `at` of the block about to be rendered (the renderer does it, see voiceRenderMono) */
static void slotRelease(Slot *s, int at) {
    if (s->rel) return; s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) E.vt[s->v[i]].stop = at;
}
/* fade out starting at sample `at` of the block being built: the voice keeps sounding until then, even if it has not started yet */
static void slotQuickAt(Slot *s, int at, int fade) {
    s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) {
        VT *t = &E.vt[s->v[i]];
        if (t->stop < 0 || at < t->stop) { t->stop = at; t->quick = fade; }
        else if (!t->quick || fade < t->quick) t->quick = fade;
    }
}
static void slotQuick(Slot *s) { /* 10 ms fade; a voice that never rendered a sample is simply dropped */
    s->rel = 1;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) {
        struct tsf_voice *v = &E.sf->voices[s->v[i]]; if (E.vt[s->v[i]].fresh) tsf_voice_kill(v); else tsf_voice_endquick(E.sf, v);
    }
}
static void reclaimKey(int key) {
    struct tsf_voice *base = E.sf->voices + (size_t)key * E.V;
    int *al = E.actList[key], n = E.actLen[key], m = 0;
    for (int i = 0; i < n; i++) {
        int loc = al[i];
        if (base[loc].playingPreset != -1) al[m++] = loc;
        else E.freeStk[key][E.freeTop[key]++] = loc;
    }
    E.actLen[key] = m;
}
static void applyChPanToVoice(struct tsf_voice *v, const VT *t, const ChState *c) {
    float newpan = t->basePan + c->panOff;
    if      (newpan <= -0.5f) { v->panFactorLeft = 1.f; v->panFactorRight = 0.f; }
    else if (newpan >=  0.5f) { v->panFactorLeft = 0.f; v->panFactorRight = 1.f; }
    else { v->panFactorLeft = TSF_SQRTF(0.5f - newpan); v->panFactorRight = TSF_SQRTF(0.5f + newpan); }
}
static void applyChFilterToVoice(struct tsf_voice *v, const VT *t, const ChState *c) {
    float fcCents = t->baseFC + ((float)c->cutoff - 64.f) * 80.f;
    float fc = fcCents <= 13500.f ? tsf_cents2Hertz(fcCents) / E.sf->outSampleRate : 1.0f;
    float qMul = (c->reso != 64) ? TSF_POWF(2.f, (64.f - (float)c->reso) / 64.f) : 1.f;
    float z1 = v->lowpass.z1, z2 = v->lowpass.z2;
    v->lowpass.QInv = t->baseQInv * qMul;
    v->lowpass.active = (fc < 0.499f);
    if (v->lowpass.active) {
        tsf_voice_lowpass_setup(&v->lowpass, fc);
        v->lowpass.z1 = z1; v->lowpass.z2 = z2;
    } else {
        v->lowpass.a0 = v->lowpass.a1 = v->lowpass.b1 = v->lowpass.b2 = 0.f;
    }
}
static void voiceInitFromReg(struct tsf_voice *v, int key, int ch, int vel, float gain, double adv, unsigned tag, const RegInfo *info, VT *vtOut) {
    tsf *f = E.sf;
    const ChState *c = &E.ch[ch & 15];
    struct tsf_region *rg = (struct tsf_region *)info->rg;
    float fv = velAmp(vel);
    float velGainDB = tsf_gainToDecibels(gain) - tsf_gainToDecibels(1.0f / fv);
    float baseGainDB = info->baseGainDB + velGainDB;
    v->region = rg; v->playingPreset = info->presetIdx; v->playingKey = key; v->playingChannel = ch & 15; v->playIndex = tag; v->heldSustain = 0;
    v->noteGainDB = baseGainDB + c->gainDB;
    v->noteGain = c->gain > 1e-6f ? tsf_decibelsToGain(v->noteGainDB) : 0.f;
    double note = key + rg->transpose + rg->tune / 100.0;
    double adjustedPitch = rg->pitch_keycenter + (note - rg->pitch_keycenter) * (rg->pitch_keytrack / 100.0);
    double basePitchTC = adjustedPitch * 100.0;
    v->pitchInputTimecents = basePitchTC + c->pitchSemis * 100.0;
    v->pitchOutputFactor = info->pitchOut;
    v->pitchRatio = tsf_timecents2Secsd(v->pitchInputTimecents) * info->pitchOut;
    v->sourceSamplePosition = rg->offset;
    if (adv > 0) v->sourceSamplePosition += adv * v->pitchRatio;
    v->loopStart = info->loopStart; v->loopEnd = info->loopEnd;
    tsf_voice_envelope_setup(&v->ampenv, &rg->ampenv, key, (short)vel, TSF_TRUE, f->outSampleRate);
    tsf_voice_envelope_setup(&v->modenv, &rg->modenv, key, (short)vel, TSF_FALSE, f->outSampleRate);
    v->lowpass = info->lp;
    tsf_voice_lfo_setup(&v->modlfo, rg->delayModLFO, rg->freqModLFO, f->outSampleRate);
    tsf_voice_lfo_setup(&v->viblfo, rg->delayVibLFO, rg->freqVibLFO, f->outSampleRate);
    if (vtOut) {
        vtOut->baseGainDB = baseGainDB;
        vtOut->basePan = info->pan;
        vtOut->basePitchTC = basePitchTC;
        vtOut->baseFC = info->baseFC;
        vtOut->baseQInv = info->baseQInv;
        vtOut->baseLpActive = (uint8_t)(info->lp.active ? 1 : 0);
        if (c->panOff != 0.f) applyChPanToVoice(v, vtOut, c);
        else { v->panFactorLeft = info->panL; v->panFactorRight = info->panR; }
        if (c->cutoff != 64 || c->reso != 64) applyChFilterToVoice(v, vtOut, c);
    } else {
        v->panFactorLeft = info->panL; v->panFactorRight = info->panR;
    }
}
/* start every matching region of channel `ch`'s active preset inside this key's own voice range */
static int voiceOnCh(int key, int ch, int vel, float gain, Slot *s, int delay, double adv) {
    tsf *f = E.sf; s->nv = 0; s->rel = 0; s->ch = (uint8_t)(ch & 15); s->sustHeld = 0; s->sostHeld = 0;
    s->tag = ++E.keyTag[key]; s->lvlBlk = -1;
    if (!f || !E.presets || E.npresets < 1 || !E.V) return 0;
    int pi = E.ch[s->ch].presetIdx;
    if (pi < 0 || pi >= E.npresets) return 0;
    if (!E.freeTop[key]) reclaimKey(key);
    if (!E.freeTop[key]) return 0;
    const KeyReg *kr = &E.presets[pi].keyReg[key];
    struct tsf_voice *base = f->voices + (size_t)key * E.V;
    float fv = velAmp(vel);
    int maxR = E.effMaxR > 0 && E.effMaxR < E.R ? E.effMaxR : E.R;
    for (int ri = 0; ri < kr->n && s->nv < maxR; ri++) {
        const RegInfo *info = kr->r[ri];
        const struct tsf_region *rg = info->rg;
        if (vel < rg->lovel || vel > rg->hivel) continue;
        if (!E.freeTop[key]) break;
        int loc = E.freeStk[key][--E.freeTop[key]];
        struct tsf_voice *v = base + loc;
        int vi = (int)(v - f->voices);
        E.actList[key][E.actLen[key]++] = loc;
        VT *vt = &E.vt[vi];
        *vt = (VT){delay, -1, 1, 0, 0, fv * gain, 0.f, 0.f, 13500.f, 1.f, 0.0, 0, -1, -1, 0, E.clock + delay};
        voiceInitFromReg(v, key, s->ch, vel, gain, adv, s->tag, info, vt);
        s->v[s->nv++] = vi;
    }
    return s->nv;
}
/* Public signature preserved for tests/offline_new.inc */
static int voiceOn(int key, int vel, float gain, Slot *s, int delay, double adv) {
    return voiceOnCh(key, 0, vel, gain, s, delay, adv);
}
#define ECH 1024
static void buildRemainForRegion(PresetData *pd, int r, const struct tsf_region *g) {
    unsigned len = g->end > g->offset ? g->end - g->offset : 0;
    if (!len) return;
    unsigned nc = len / ECH + 2;
    float *s = calloc(nc + 1, sizeof *s);
    if (!s) return;
    for (unsigned c = 0; c < nc - 1; c++) {
        double e = 0;
        const float *x = E.sf->fontSamples + g->offset + (size_t)c * ECH;
        unsigned m = len - c * ECH < ECH ? len - c * ECH : ECH;
        for (unsigned i = 0; i < m; i++) e += (double)x[i] * x[i];
        s[c] = (float)e;
    }
    for (int c = (int)nc - 2; c >= 0; c--) s[c] += s[c + 1];
    float t = s[0] > 0 ? s[0] : 1.f;
    for (unsigned c = 0; c < nc; c++) s[c] /= t;
    pd->remain[r] = s;
}
static void freePresetCache(void) {
    if (!E.presets) return;
    for (int p = 0; p < E.npresets; p++) {
        PresetData *pd = &E.presets[p];
        for (int r = 0; r < pd->nreg; r++) free(pd->remain[r]);
        free(pd->remain);
        free(pd->regInfo);
        free(pd->keyRegBuf);
    }
    free(E.presets);
    E.presets = NULL;
    E.npresets = 0;
    E.hasDrumKit = 0;
}
/* a merged/kicked note drives the transient exciter at its own sample; hits closer than KMIN add up, so the exciter follows the note rate, not the block rate */
static void addExc(int key, int off, float amt) {
    int n = E.xn[key]; Kick *x = E.xb[key];
    if (n && (off - x[n - 1].off < KMIN || n == XMAX)) x[n - 1].a += amt; else { x[n] = (Kick){off, amt}; E.xn[key] = n + 1; }
}
static void resetKeyDSP(int key) {
    memset(E.spreadBuf[key], 0, sizeof E.spreadBuf[key]);
    E.spreadIdx[key] = 0;
    E.keySpread[key] = 0;
    E.keySpreadLP[key] = 0;
    E.transEnv[key] = 0;
    E.transLP[key] = 0;
    E.keyMerged[key] = 0;
    E.xn[key] = 0; E.keySpreadT[key] = 0;
}
/* (Re)build the voice pool and multi-preset cache for the current font and Voices/key. Render thread only. */
static void poolSetup(void) {
    for (int i = 0; i < 128; i++) {
        E.kr[i].n = E.kr[i].head = E.kr[i].hlen = 0;
        E.kr[i].heapBlk = -1; E.kr[i].lastIdx = -1; E.kr[i].lastT0 = 0;
        E.liveOn[i] = 0; E.freeTop[i] = E.actLen[i] = 0;
        resetKeyDSP(i);
    }
    memset(E.live, 0, sizeof E.live);
    freePresetCache();
    E.V = 0; if (!E.sf) { resetAllChannels(); return; }
    tsf *f = E.sf;
    int L = E.layers < 1 ? 1 : E.layers > MAXL ? MAXL : E.layers; E.layers = L;
    int maxR = 1;
    if (f->presetNum > 0) {
        E.presets = calloc((size_t)f->presetNum, sizeof *E.presets);
        if (E.presets) E.npresets = f->presetNum;
        static uint8_t cnt[128][128];
        /* Precompute remain[] for all non-looped regions when font is reasonably sized; otherwise preset 0 only */
        size_t totalRegSamp = 0;
        for (int p = 0; p < E.npresets; p++) {
            const struct tsf_preset *pr = &f->presets[p];
            for (int r = 0; r < pr->regionNum; r++) {
                const struct tsf_region *g = &pr->regions[r];
                if (g->end > g->offset && (g->loop_mode == TSF_LOOPMODE_NONE || g->loop_start >= g->loop_end))
                    totalRegSamp += (size_t)(g->end - g->offset);
            }
        }
        int precomputeAll = (totalRegSamp <= (64u << 20));
        for (int p = 0; p < E.npresets; p++) {
            const struct tsf_preset *pr = &f->presets[p];
            if (pr->bank == 128) E.hasDrumKit = 1;
            PresetData *pd = &E.presets[p];
            int nr = pr->regionNum;
            pd->nreg = nr;
            pd->remain = calloc(nr ? (size_t)nr : 1, sizeof *pd->remain);
            if (!pd->remain) pd->nreg = 0;
            pd->regInfo = malloc((nr ? (size_t)nr : 1) * sizeof *pd->regInfo);
            int totalKR = 0;
            memset(cnt, 0, sizeof cnt);
            for (int r = 0; r < nr; r++) {
                const struct tsf_region *g = &pr->regions[r];
                TSF_BOOL doLoop = (g->loop_mode != TSF_LOOPMODE_NONE && g->loop_start < g->loop_end);
                if (pd->regInfo) {
                    RegInfo *ri = &pd->regInfo[r];
                    ri->rg = g;
                    ri->presetIdx = p;
                    ri->regIdx = r;
                    ri->isLoop = (uint8_t)(doLoop ? 1 : 0);
                    ri->pan = g->pan;
                    ri->panL = TSF_SQRTF(0.5f - g->pan);
                    ri->panR = TSF_SQRTF(0.5f + g->pan);
                    ri->baseGainDB = f->globalGainDB - g->attenuation;
                    ri->pitchOut = g->sample_rate / (tsf_timecents2Secsd(g->pitch_keycenter * 100.0) * f->outSampleRate);
                    ri->loopStart = doLoop ? g->loop_start : 0;
                    ri->loopEnd = doLoop ? g->loop_end : 0;
                    ri->baseFC = (float)g->initialFilterFc;
                    float fc = g->initialFilterFc <= 13500 ? tsf_cents2Hertz((float)g->initialFilterFc) / f->outSampleRate : 1.0f;
                    ri->baseQInv = (float)(1.0 / TSF_POW(10.0, (g->initialFilterQ / 10.0f) / 20.0));
                    ri->lp.QInv = ri->baseQInv;
                    ri->lp.z1 = ri->lp.z2 = 0;
                    ri->lp.active = fc < 0.499f;
                    if (ri->lp.active) tsf_voice_lowpass_setup(&ri->lp, fc);
                    else ri->lp.a0 = ri->lp.a1 = ri->lp.b1 = ri->lp.b2 = 0;
                }
                if (!doLoop && pd->remain && (precomputeAll || p == 0)) buildRemainForRegion(pd, r, g);
                for (int k = g->lokey; k <= g->hikey && k < 128; k++) {
                    pd->keyReg[k].n++; totalKR++;
                    for (int v = g->lovel; v <= g->hivel && v < 128; v++) cnt[k][v]++;
                }
            }
            int pR = 1;
            for (int k = 0; k < 128; k++) for (int v = 0; v < 128; v++) if (cnt[k][v] > pR) pR = cnt[k][v];
            if (pR > MAXR) pR = MAXR;
            pd->maxR = pR;
            if (pR > maxR) maxR = pR;
            pd->keyRegBuf = malloc((totalKR ? (size_t)totalKR : 1) * sizeof *pd->keyRegBuf);
            if (pd->regInfo && pd->keyRegBuf) {
                int off = 0;
                for (int k = 0; k < 128; k++) { pd->keyReg[k].r = pd->keyRegBuf + off; off += pd->keyReg[k].n; pd->keyReg[k].n = 0; }
                for (int r = 0; r < nr; r++) {
                    const struct tsf_region *g = &pr->regions[r];
                    for (int k = g->lokey; k <= g->hikey && k < 128; k++) pd->keyReg[k].r[pd->keyReg[k].n++] = &pd->regInfo[r];
                }
            } else for (int k = 0; k < 128; k++) pd->keyReg[k].n = 0;
        }
    }
    /* Cap R gracefully for huge multi-preset GM SoundFonts when Voices/key is very large to avoid OOM. */
    if (E.npresets > 1 && L * maxR > 1024) {
        int cap = 1024 / L;
        if (cap < 2) cap = 2;
        if (maxR > cap) maxR = cap;
    }
    E.R = maxR > MAXR ? MAXR : maxR;
    E.effLayers = L; E.effMaxR = E.R; E.effTail = TAIL_MAX; E.effCoal = 0; E.effRmin = RMIN; E.effDSP = 1;
    int V = E.vOverride ? E.vOverride : (L + (EXACT ? XV : 0)) * E.R;
    size_t n = 128 * (size_t)V; struct tsf_voice *nv = realloc(f->voices, n * sizeof *nv);
    if (nv) f->voices = nv;
    free(E.vt); E.vt = calloc(n, sizeof *E.vt);
    E.freeBuf = malloc(n * sizeof *E.freeBuf); E.actBuf = malloc(n * sizeof *E.actBuf);
    if (!nv || !E.vt || !E.freeBuf || !E.actBuf) { f->voiceNum = 0; return; }
    f->voiceNum = (int)n; f->maxVoiceNum = 0; E.V = V;
    for (size_t i = 0; i < n; i++) { nv[i].playingPreset = -1; E.vt[i].rhead = E.vt[i].rtail = -1; }
    memset(E.tailLen, 0, sizeof E.tailLen); memset(E.tailL, 0, sizeof E.tailL); memset(E.tailR, 0, sizeof E.tailR);
    for (int k = 0; k < 128; k++) {
        E.freeStk[k] = E.freeBuf + (size_t)k * V; E.actList[k] = E.actBuf + (size_t)k * V;
        for (int i = 0; i < V; i++) E.freeStk[k][i] = V - 1 - i;
        E.freeTop[k] = V; E.actLen[k] = 0;
    }
    for (int ch = 0; ch < 16; ch++) E.ch[ch].presetIdx = resolvePresetForCh(ch, &E.ch[ch]);
}

/* ---------- triggering & O(log L) stealing ---------- */
static float regionRemain(const struct tsf_voice *v) {
    if (!E.presets || v->playingPreset < 0 || v->playingPreset >= E.npresets) return 1.f;
    const PresetData *pd = &E.presets[v->playingPreset];
    if (!pd->remain) return 1.f;
    int ri = (int)(v->region - E.sf->presets[v->playingPreset].regions);
    if (ri < 0 || ri >= pd->nreg) return 1.f;
    const struct tsf_region *g = v->region;
    if (g->loop_mode != TSF_LOOPMODE_NONE && g->loop_start < g->loop_end) return 1.f;
    const float *s = pd->remain[ri];
    if (!s) return 1.f;
    unsigned len = g->end > g->offset ? g->end - g->offset : 0;
    double p = v->sourceSamplePosition - g->offset; if (p < 0) p = 0;
    unsigned c = (unsigned)(p / ECH); if (c > len / ECH + 1) c = len / ECH + 1;
    return s[c];
}
/* Perceptual remaining loudness across ALL valid regions of a slot: protects voices in delay/attack, accounts for loops. */
static float slotLevel(Slot *s) {
    if (s->lvlBlk == (int)E.blk) return s->lvl;
    float best = 0.f;
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) {
        const struct tsf_voice *v = &E.sf->voices[s->v[i]];
        float env;
        if (E.vt[s->v[i]].fresh) env = 1.f;
        else if (!s->rel && v->ampenv.segment <= TSF_SEGMENT_ATTACK) env = 1.f;
        else env = v->ampenv.level;
        float rem = (v->region->loop_mode != TSF_LOOPMODE_NONE && v->region->loop_start < v->region->loop_end)
                    ? (s->rel ? 0.5f : 1.f)
                    : sqrtf(regionRemain(v));
        float l = E.vt[s->v[i]].scale * env * rem;
        if (l > best) best = l;
    }
    s->lvl = best; s->lvlBlk = (int)E.blk;
    return best;
}
static inline float slotPrio(Slot *s) {
    /* Voices that started in the last 20 ms are ranked only by facts on the sample clock (their start gain and age, OLDEST stolen first),
       never by the envelope level sampled at a block boundary: that sample is what made a fast run depend on where block edges fall.
       Equal-gain young voices used to tie, so a just-started voice could be cut at its own first sample and only some notes would sound. */
    long long age = E.clock + E.bn - s->t0; if (age < 0) age = 0;
    float l = age < 960 ? s->amp : slotLevel(s);
    if (s->rel) l *= 0.25f;
    return l * (1.f + 1.f / (1.f + (float)age * (1.f / 240.f)));
}

/* Binary min-heap over KeyRing slots (STEAL == 1). Rebuilt lazily at most once per block per key when full. */
static inline void krSwapHeap(KeyRing *r, int a, int b) {
    uint16_t sa = r->heap[a], sb = r->heap[b];
    r->heap[a] = sb; r->heap[b] = sa;
    r->hpos[sb] = (uint16_t)a; r->hpos[sa] = (uint16_t)b;
}
static void krSiftUp(KeyRing *r, int i) {
    float p = slotPrio(&r->s[r->heap[i]]);
    while (i > 0) {
        int par = (i - 1) >> 1;
        if (slotPrio(&r->s[r->heap[par]]) <= p) break;
        krSwapHeap(r, i, par);
        i = par;
    }
}
static void krSiftDown(KeyRing *r, int i) {
    int n = r->hlen;
    float p = slotPrio(&r->s[r->heap[i]]);
    for (;;) {
        int c = (i << 1) + 1;
        if (c >= n) break;
        float cp = slotPrio(&r->s[r->heap[c]]);
        if (c + 1 < n) {
            float rp = slotPrio(&r->s[r->heap[c + 1]]);
            if (rp < cp) { cp = rp; c++; }
        }
        if (p <= cp) break;
        krSwapHeap(r, i, c);
        i = c;
    }
}
static void krEnsureHeap(KeyRing *r) {
    if (r->heapBlk == (int)E.blk && r->hlen == r->n) return;
    r->hlen = r->n; r->heapBlk = (int)E.blk;
    for (int i = 0; i < r->n; i++) {
        (void)slotLevel(&r->s[i]);
        r->heap[i] = (uint16_t)i;
        r->hpos[i] = (uint16_t)i;
    }
    for (int i = (r->n >> 1) - 1; i >= 0; i--) krSiftDown(r, i);
}
static inline void krHeapUpdate(KeyRing *r, int idx) {
    if (r->heapBlk != (int)E.blk) return;
    int hp = r->hpos[idx];
    krSiftUp(r, hp);
    krSiftDown(r, r->hpos[idx]);
}
static inline void krHeapPush(KeyRing *r, int idx) {
    if (r->heapBlk != (int)E.blk) return;
    int hp = r->hlen++;
    r->heap[hp] = (uint16_t)idx;
    r->hpos[idx] = (uint16_t)hp;
    krSiftUp(r, hp);
}
static void krSwapRemove(KeyRing *r, int pick) {
    if (r->heapBlk == (int)E.blk) {
        int hp = r->hpos[pick];
        int lastH = --r->hlen;
        if (hp < lastH) {
            r->heap[hp] = r->heap[lastH];
            r->hpos[r->heap[hp]] = (uint16_t)hp;
            krSiftUp(r, hp);
            krSiftDown(r, r->hpos[r->heap[hp]]);
        }
    }
    int tail = --r->n;
    if (pick != tail) {
        r->s[pick] = r->s[tail];
        if (r->heapBlk == (int)E.blk) {
            int tp = r->hpos[tail];
            r->heap[tp] = (uint16_t)pick;
            r->hpos[pick] = (uint16_t)tp;
        }
        if (r->lastIdx == tail) r->lastIdx = pick;
        else if (r->lastIdx == pick) r->lastIdx = r->n - 1;
    } else if (r->lastIdx == pick) {
        r->lastIdx = r->n - 1;
    }
}

/* queue an exact in-block replacement on voice `vi` (fuses retriggers closer than effRmin) */
static void queueRetrig(int key, int vi, int ch, int off, int vel, float gain, double adv, int fade, const RegInfo *info, int pre) {
    VT *t = &E.vt[vi];
    if (t->stop >= 0 && t->stop >= off) { t->stop = -1; t->quick = 0; }
    if (t->rtail >= 0) {
        Retrig *prev = &E.rb[key][t->rtail];
        if (E.rn[key] >= RMAX || (off >= prev->off && off - prev->off < E.effRmin)) {
            float pa = prev->gain * velAmp(prev->vel), na = gain * velAmp(vel);
            float tot = sqrtf(pa * pa + na * na);
            if (vel > prev->vel) { prev->vel = vel; prev->info = info; prev->ch = ch; }
            float pfv = velAmp(prev->vel);
            float ng = tot / (pfv > 0 ? pfv : 1.f);
            prev->gain = ng > GMAX ? GMAX : ng;
            if (off > prev->off && E.rn[key] >= RMAX) { prev->off = off; prev->adv = adv; }
            E.keyMerged[key]++;
            return;
        }
    } else if (E.rn[key] >= RMAX) {
        return;
    }
    int idx = E.rn[key]++;
    E.rb[key][idx] = (Retrig){off, vel, fade, -1, ch, gain, adv, info, pre};
    if (t->rtail >= 0) E.rb[key][t->rtail].next = idx; else t->rhead = idx;
    t->rtail = idx;
}
/* Proactive overlap removal: if a key has >= 2 quiet released slots, fold the weaker one's RMS energy into the survivor. */
static void fuseQuietReleased(int key, int effLayers) {
    KeyRing *r = &E.kr[key];
    if (r->n < 2) return;
    int minN = effLayers > 4 ? effLayers / 2 : 4;
    if (r->n < minN) return;
    int q1 = -1, q2 = -1;
    for (int i = 0; i < r->n; i++) {
        Slot *s = &r->s[(r->head + i) % MAXL];
        if (!s->rel) continue;
        int ok = 0;
        for (int j = 0; j < s->nv; j++) if (slotValid(s, j)) {
            const struct tsf_voice *v = &E.sf->voices[s->v[j]];
            if (!E.vt[s->v[j]].fresh && v->ampenv.segment == TSF_SEGMENT_RELEASE && v->ampenv.level < 0.18f) { ok = 1; break; }
        }
        if (!ok) continue;
        if (q1 < 0) q1 = i;
        else { q2 = i; break; }
    }
    if (q1 < 0 || q2 < 0) return;
    Slot *a = &r->s[(r->head + q1) % MAXL];
    Slot *b = &r->s[(r->head + q2) % MAXL];
    float la = slotLevel(a), lb = slotLevel(b);
    if (la < lb) { Slot *tmp = a; a = b; b = tmp; int ti = q1; q1 = q2; q2 = ti; float tf = la; la = lb; lb = tf; }
    /* Fold b's remaining level into a and release b immediately */
    if (la > 1e-5f) {
        float ratio = sqrtf(la * la + lb * lb) / la;
        if (ratio > 2.f) ratio = 2.f;
        for (int j = 0; j < a->nv; j++) if (slotValid(a, j)) {
            struct tsf_voice *v = &E.sf->voices[a->v[j]];
            int vi = a->v[j];
            float dGain = tsf_gainToDecibels(ratio);
            E.vt[vi].baseGainDB += dGain;
            v->noteGainDB = E.vt[vi].baseGainDB + E.ch[a->ch].gainDB;
            v->noteGain = E.ch[a->ch].gain > 1e-6f ? tsf_decibelsToGain(v->noteGainDB) : 0.f;
            E.vt[vi].scale *= ratio;
        }
        a->lvlBlk = -1;
#if STEAL == 1
        krHeapUpdate(r, q1);
#endif
    }
    slotQuick(b);
    E.keyMerged[key]++;
}
static inline int offsetOf(double sec);
/* start a voice for one note at sample `delay` (abs: its place on the sample clock) */
static int trigger(int key, int ch, int vel, float end, float gainIn, int delay, double adv, long long abs, int mergedAdd) {
    ch &= 15;
    if (!E.presets || E.npresets < 1) return 0;
    int pi = E.ch[ch].presetIdx;
    if (pi < 0 || pi >= E.npresets) return 0;
    if (E.ch[ch].gain <= 1e-6f) return 0; /* muted by CC7/CC11 = 0 */
    float vn = velAmp(vel), g = gainIn > 0 ? gainIn : 1.f;
    if (g > GMAX) g = GMAX;
    KeyRing *r = &E.kr[key]; float carry = 0;
    const KeyReg *kr = &E.presets[pi].keyReg[key]; const RegInfo *match[MAXR]; int need = 0;
    int maxR = E.effMaxR > 0 && E.effMaxR < E.R ? E.effMaxR : E.R;
    for (int ri = 0; ri < kr->n && need < maxR; ri++) {
        const struct tsf_region *rg = kr->r[ri]->rg;
        if (vel >= rg->lovel && vel <= rg->hivel) match[need++] = kr->r[ri];
    }
    if (!need) return 0;
    int effL = E.effLayers > 0 && E.effLayers < E.layers ? E.effLayers : E.layers;
    if (E.freeTop[key] < need) reclaimKey(key);
    if (r->n >= effL || E.freeTop[key] < need) {
        if (!r->n) return 0;
        /* Fast path: if retrigger queue is already saturated and we have no free pool space, fuse directly into newest slot. */
        if (E.rn[key] >= RMAX && E.freeTop[key] < need) {
            E.keyMerged[key] += (mergedAdd > 0 ? mergedAdd : 1);
            return 0;
        }
        int pick = 0;
#if STEAL == 1
        krEnsureHeap(r);
        pick = r->heap[0];
        Slot *o = &r->s[pick];
#else
        for (int i = 0; i < r->n; i++) if (r->s[(r->head + i) % MAXL].rel) { pick = i; break; }
        Slot *o = &r->s[(r->head + pick) % MAXL];
#endif
        /* A voice created earlier in this same block has not rendered yet. Dropping it would erase every note of the block but the last few
           (a block-rate buzz); with EXACT it instead keeps sounding until the new note's own sample and fades there. */
        int allFresh = o->nv > 0;
        for (int i = 0; i < o->nv; i++) if (slotValid(o, i) && !E.vt[o->v[i]].fresh) { allFresh = 0; break; }
        if (EXACT) allFresh = 0;
        /* A steal must behave the same wherever the block edges fall. Free voices only reappear when reclaimKey() runs (block start), so
           "use a free voice when there is one" made the first notes of every block fade the old voice one way and the rest another way:
           an amplitude pattern repeating at the block rate (~94 Hz at BLOCK 512) that drowned out fast retriggers. When the stolen slot
           already holds enough voices the note takes them over in place; free voices are only used to top up a slot that has too few. */
        int ov = 0;
        for (int i = 0; i < o->nv; i++) if (slotValid(o, i)) ov++;
        if (allFresh) {
            carry = slotLevel(o);
            for (int i = 0; i < o->nv; i++) if (slotValid(o, i)) E.sf->voices[o->v[i]].playingPreset = -1;
#if STEAL == 1
            krSwapRemove(r, pick);
#else
            for (int i = pick; i + 1 < r->n; i++) r->s[(r->head + i) % MAXL] = r->s[(r->head + i + 1) % MAXL];
            r->n--;
#endif
            reclaimKey(key);
            E.keyMerged[key] += 1 + mergedAdd;
        } else if (E.freeTop[key] >= need && ov < need) {
            /* Old voice still fades out smoothly via slotQuickAt; do not snowball its accumulated gain back into a fresh t=0 attack. */
            carry = 0.f;
            if (EXACT) {
                long long gap = abs - r->lastT0;
                int fadeMax = E.effTail > 0 ? (E.effTail < FADE_MAX ? E.effTail : FADE_MAX) : FADE_MAX;
                int fade = gap >= fadeMax / 8 ? fadeMax : gap * 8 < FADE_MIN ? FADE_MIN : (int)gap * 8;
                slotQuickAt(o, delay, fade);
            } else slotQuick(o);
#if STEAL == 1
            krSwapRemove(r, pick);
#else
            for (int i = pick; i + 1 < r->n; i++) r->s[(r->head + i) % MAXL] = r->s[(r->head + i + 1) % MAXL];
            r->n--;
#endif
            E.keyMerged[key] += 1 + mergedAdd;
        } else {
            /* Pool is strictly full: replace slot `o` IN-PLACE with bounded crossfade tail (clamped in voiceRenderMono).
               Do NOT feed `o`'s full accumulated gain back into a fresh t=0 attack (causes runaway +12 dB snowball). */
            int nrep = 0;
            /* The note being replaced may already have ended (its end can lie in this block, before `delay`) without tend() having released it:
               tend() runs after the whole block is ingested, and the VT holds a single `stop`, so a second steal of the same voice in one block
               (voice life < BLOCK: fast repeats on a small layer count) or a steal before tend() overwrote that release. The voice then
               sustained at full level until replaced; every voice began in the last note-length samples of a block did it, and the rest did it
               whenever it was stolen twice per block: a level pattern locked to the block (~94 Hz at BLOCK 512). Queue the release with the
               retrigger itself so each replacement carries its own. */
            int pre = -1;
            if (!o->rel && o->end <= (float)(E.bpos + (double)delay * E.bspd / RATE) && !E.ch[ch & 15].sustain && !o->sostHeld && !o->sustHeld) {
                pre = offsetOf(o->end); if (pre > delay) pre = delay;
            }
            for (int i = 0; i < o->nv; i++) {
                if (!slotValid(o, i)) continue;
                if (nrep < need) {
                    long long gap = abs - r->lastT0;
                    int tailCap = E.effTail > 0 ? E.effTail : TAIL_MAX;
                    int fade = gap >= tailCap / 2 ? tailCap : gap * 2 < FADE_MIN ? FADE_MIN : (int)gap * 2;
                    queueRetrig(key, o->v[i], ch, delay, vel, g, adv, fade, match[nrep++], pre);
                } else { VT *t = &E.vt[o->v[i]]; if (t->stop < 0 || delay < t->stop) { t->stop = delay; t->quick = FADE_MIN; } }
            }
            if (!nrep) return 0;
            unsigned h = (unsigned)abs * 2654435761u ^ (unsigned)key * 40503u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
            o->end = end; o->amp = vn * g; o->lvl = vn * g; o->lvlBlk = (int)E.blk;
            o->rel = 0; o->ch = (uint8_t)ch; o->sustHeld = 0; o->sostHeld = 0;
            o->t0 = abs; o->win = (int)(MERGE_MS * RATE / 1000 * (0.5 + (h & 1023) / 1024.0));
            r->lastT0 = abs;
#if STEAL == 1
            r->lastIdx = pick;
            krHeapUpdate(r, pick);
#else
            Slot ns = *o;
            for (int i = pick; i + 1 < r->n; i++) r->s[(r->head + i) % MAXL] = r->s[(r->head + i + 1) % MAXL];
            r->s[(r->head + r->n - 1) % MAXL] = ns;
#endif
            E.keyMerged[key] += 1 + mergedAdd;
            return nrep;
        }
        if (E.freeTop[key] < need) return 0;
    }
    float a = vn * g; a = sqrtf(a * a + carry * carry); g = a / vn; if (g > GMAX) g = GMAX;
    unsigned h = (unsigned)abs * 2654435761u ^ (unsigned)key * 40503u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
    Slot s;
    s.end = end; s.amp = vn * g; s.lvl = vn * g; s.lvlBlk = (int)E.blk;
    s.t0 = abs; s.win = (int)(MERGE_MS * RATE / 1000 * (0.5 + (h & 1023) / 1024.0));
    s.kblk = -1; s.kfirst = s.kcount = 0; s.ch = (uint8_t)ch; s.sustHeld = 0; s.sostHeld = 0;
    if (!voiceOnCh(key, ch, vel, g, &s, delay, adv)) return 0;
    if (s.nv) {
#if STEAL == 1
        int idx = r->n++;
        r->s[idx] = s;
        r->lastIdx = idx;
        r->lastT0 = abs;
        krHeapPush(r, idx);
#else
        r->s[(r->head + r->n++) % MAXL] = s;
        r->lastT0 = abs;
#endif
    }
    if (mergedAdd > 0) {
        E.keyMerged[key] += mergedAdd;
        addExc(key, delay, vn * 0.25f);
    }
    return s.nv;
}
static inline int offsetOf(double sec) {
    double o = (sec - E.bpos) * RATE / E.bspd + 0.5; return o <= 0 ? 0 : o >= E.bn ? E.bn - 1 : (int)o;
}
/* release finished groups at their own end sample (respecting sustain & sostenuto), drop dead ones */
static void tend(int key, double t, int all) {
    KeyRing *r = &E.kr[key]; int m = 0;
#if STEAL == 1
    int removed = 0;
    for (int i = 0; i < r->n; i++) {
        Slot *s = &r->s[i];
        if (!s->rel) {
            if (all) {
                slotRelease(s, 0);
                krHeapUpdate(r, i);
            } else if (s->end <= t) {
                const ChState *c = &E.ch[s->ch];
                if (c->sustain) {
                    s->sustHeld = 1;
                } else if (!s->sostHeld) {
                    slotRelease(s, offsetOf(s->end));
                    krHeapUpdate(r, i);
                }
            }
        }
        if (slotAlive(s)) { if (m != i) { r->s[m] = *s; removed = 1; } m++; }
        else removed = 1;
    }
    if (removed) {
        r->heapBlk = -1;
        r->lastIdx = m - 1;
    }
    r->n = m;
#else
    for (int i = 0; i < r->n; i++) {
        Slot *s = &r->s[(r->head + i) % MAXL];
        if (!s->rel) {
            if (all) slotRelease(s, 0);
            else if (s->end <= t) {
                const ChState *c = &E.ch[s->ch];
                if (c->sustain) s->sustHeld = 1;
                else if (!s->sostHeld) slotRelease(s, offsetOf(s->end));
            }
        }
        if (slotAlive(s)) { if (m != i) r->s[(r->head + m) % MAXL] = *s; m++; }
    }
    r->n = m;
#endif
}
/* Apply dirty per-channel CC/pitch/pan/filter/sustain/sostenuto/panic updates ONLY to active slots on `key`. */
static void syncKeyChannels(int key) {
    if (!E.anyChDirty || !E.sf || !E.V) return;
    KeyRing *r = &E.kr[key];
    for (int i = 0; i < r->n; i++) {
#if STEAL == 1
        Slot *s = &r->s[i];
#else
        Slot *s = &r->s[(r->head + i) % MAXL];
#endif
        int ch = s->ch & 15;
        if (!(E.anyChDirty & (1 << ch))) continue;
        const ChState *c = &E.ch[ch];
        if (c->allSoundOff) {
            slotQuick(s);
            continue;
        }
        if (c->sostLatch && !s->rel) s->sostHeld = 1;
        if (c->dirtySostenuto) s->sostHeld = 0;
        if (c->dirtySustain) s->sustHeld = 0;
        if (!s->rel && ((c->allNotesOff && !c->sustain && !s->sostHeld) ||
                        ((c->dirtySustain || c->dirtySostenuto) && s->end <= E.lim && !c->sustain && !s->sostHeld))) {
            slotRelease(s, 0);
#if STEAL == 1
            krHeapUpdate(r, i);
#endif
        }
        if (c->dirtyGain || c->dirtyPan || c->dirtyPitch || c->dirtyFilter) {
            for (int j = 0; j < s->nv; j++) if (slotValid(s, j)) {
                int vi = s->v[j];
                struct tsf_voice *v = &E.sf->voices[vi];
                const VT *t = &E.vt[vi];
                if (c->dirtyGain) {
                    v->noteGainDB = t->baseGainDB + c->gainDB;
                    v->noteGain = c->gain > 1e-6f ? tsf_decibelsToGain(v->noteGainDB) : 0.f;
                }
                if (c->dirtyPan) applyChPanToVoice(v, t, c);
                if (c->dirtyPitch) {
                    v->pitchInputTimecents = t->basePitchTC + c->pitchSemis * 100.0;
                    v->pitchRatio = tsf_timecents2Secsd(v->pitchInputTimecents) * v->pitchOutputFactor;
                }
                if (c->dirtyFilter) applyChFilterToVoice(v, t, c);
            }
        }
    }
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
    E.primed = 0; E.playBlocks = 0; /* the ring is empty on purpose: not a sign of overload until it has filled again */
}
static void doSeek(double t) {
    double max = E.song ? E.song->length : 0;
    E.pos = t > max ? max : t < -1 ? -1 : t;
    resetAllChannels();
    E.evHave = 0;
    if (E.song) E.evr = evrOpen(E.song);
    if (E.song && E.song->nev) {
        while (evPeek() && E.evHead.t.sec <= E.pos) { E.evHave = 0; applyChEvent(&E.evHead, 0); }
        for (int ch = 0; ch < 16; ch++) {
            chRecomputeGain(&E.ch[ch]);
            chRecomputePan(&E.ch[ch]);
            chRecomputePitch(&E.ch[ch]);
            E.ch[ch].presetIdx = resolvePresetForCh(ch, &E.ch[ch]);
        }
    }
    for (int i = 0; i < 128; i++) {
        E.next[i] = E.song ? lowerStart(&E.song->k[i], (float)E.pos) : 0;
        E.held[i] = 0; E.amp[i] = 0; E.kn[i] = 0; E.rn[i] = 0;
        E.keyDrumPend[i] = 0; E.keyDrumAt[i] = BLOCK; E.keyCh[i] = 0;
        resetKeyDSP(i);
        if (E.sf && E.V) tend(i, 0, 1);
    }
    memset(E.tailLen, 0, sizeof E.tailLen); memset(E.tailL, 0, sizeof E.tailL); memset(E.tailR, 0, sizeof E.tailR);
    flushRing();
}
static Slot *newestSlot(int key) {
    KeyRing *r = &E.kr[key];
    if (!r->n) return NULL;
#if STEAL == 1
    int idx = (r->lastIdx >= 0 && r->lastIdx < r->n) ? r->lastIdx : r->n - 1;
    return &r->s[idx];
#else
    return &r->s[(r->head + r->n - 1) % MAXL];
#endif
}
static void kick(int key, Slot *s, int off, float a) {
    int n = E.kn[key]; Kick *k = E.kb[key];
    if (s->kblk != (int)E.blk) { s->kblk = (int)E.blk; s->kfirst = n; s->kcount = 0; }
    s->lvlBlk = -1;
    if (s->kcount && (off - k[n - 1].off < KMIN || n == KMAX)) k[n - 1].a = sqrtf(k[n - 1].a * k[n - 1].a + a * a);
    else { k[n] = (Kick){off, a}; E.kn[key] = n + 1; s->kcount++; }
    for (int i = 0; i < s->nv; i++) if (slotValid(s, i)) { VT *t = &E.vt[s->v[i]]; t->kfirst = s->kfirst; t->kcount = s->kcount; }
    E.keyMerged[key]++;
    addExc(key, off, a);
}
/* One coalesced or exact note start on a key, at sample offset `o` of this block. */
static void eventEx(int key, int ch, int vel, float gain, float end, double o, int mergedAdd, int *trigsLeft) {
    ch &= 15;
    int off = o <= 0 ? 0 : o >= E.bn ? E.bn - 1 : (int)(o + 0.5);
    if (end > E.held[key]) E.held[key] = end;
    E.keyCh[key] = ch;
    if (!E.sf) { /* built-in synth: every note is a kick, scaled by channel volume/expression */
        int n = E.kn[key]; Kick *k = E.kb[key]; float vn = vel / 127.f, a = 0.18f * vn * vn * gain * E.ch[ch].gain;
        if (a <= 1e-6f) return;
        if (n && (off - k[n - 1].off < KMIN || n == KMAX)) k[n - 1].a = sqrtf(k[n - 1].a * k[n - 1].a + a * a);
        else { k[n] = (Kick){off, a}; E.kn[key] = n + 1; }
        return;
    }
    long long abs = E.clock + off;
    Slot *last = newestSlot(key);
    if (!EXACT && last && !last->rel && abs - last->t0 < last->win && slotAlive(last)) {
        if (end > last->end) last->end = end;
        kick(key, last, off, velAmp(vel) * gain);
        return;
    }
    if (*trigsLeft <= 0 && last && !last->rel && slotAlive(last)) {
        if (end > last->end) last->end = end;
        kick(key, last, off, velAmp(vel) * gain);
        return;
    }
    int d = o <= 0 ? 0 : (int)ceil(o); if (d > E.bn - 1) d = E.bn - 1;
    double adv = d - o; if (adv < 0) adv = 0;
    (*trigsLeft)--;
    if (!trigger(key, ch, vel, end, gain, d, adv, E.clock + d, mergedAdd)) {
        last = newestSlot(key);
        if (last && !last->rel && slotAlive(last)) {
            if (end > last->end) last->end = end;
            kick(key, last, off, velAmp(vel) * gain);
        }
    }
}
/* Walk notes on `key` before `t1`.
 * When `E.effCoal == 0` and a key is sparse, every note passes straight through at its exact sub-sample time.
 * When a bucket saturates (energy >= GMAX^2 or scan cap hit), jump straight to the next bucket boundary via
 * lowerStart(), updating maxEnd from k->bmax on skipped BLK chunks so long notes remain held.
 */
static void advanceKey(int key) {
    Key *k = &E.song->k[key];
    double t1 = E.lim;
    uint32_t i = E.next[key];
    E.kn[key] = 0; E.rn[key] = 0;
    E.keyDrumPend[key] = 0; E.keyDrumAt[key] = BLOCK;
    E.keyMerged[key] = 0; E.xn[key] = 0;
    if (E.sf && E.V) {
        if (E.anyChDirty) syncKeyChannels(key);
        fuseQuietReleased(key, E.effLayers);
    }
    int trigsLeft = MAX_KEY_TRIGS;
    int coalW = E.effCoal; /* 0 at low load; 48/96/192 under load */
    double bSec = (double)(coalW > 0 ? coalW : BUCKET_SAMP) * E.bspd / RATE;
    double bStart = E.bpos;
    int useSfDrums = (E.sf && E.hasDrumKit);
    while (i < k->len && at(k, i)->s.sec < t1) {
        Note *q0 = at(k, i);
        double o0 = (q0->s.sec - E.bpos) * RATE / E.bspd;
        /* Fast path: when the next note is far enough away, emit exact sub-sample onset. */
        if (coalW == 0 && trigsLeft > 0) {
            Note *qNext = (i + 1 < k->len) ? at(k, i + 1) : NULL;
            if (!qNext || qNext->s.sec >= t1 || (qNext->s.sec - q0->s.sec) * RATE / E.bspd >= KMIN) {
                i++;
                int v = VEL(q0), ch = CH(q0);
                if (v <= A.minVel) continue;
                if (ch == 9) {
                    if (!A.drums) continue;
                    if (!useSfDrums) {
                        if (!E.sf) {
                            float d = v / 127.f * 0.1f * E.ch[9].gain;
                            int off = offsetOf(q0->s.sec);
                            if (d > E.keyDrumPend[key]) E.keyDrumPend[key] = d;
                            if (off < E.keyDrumAt[key]) E.keyDrumAt[key] = off;
                        }
                        continue;
                    }
                }
                eventEx(key, ch, v, 1.f, END(q0), o0, 0, &trigsLeft);
                continue;
            }
        }
        /* Coalescing bucket aligned to absolute sample clock so block size never alters dense behavior. */
        long long abs0 = E.clock + (o0 <= 0 ? 0 : (long long)o0);
        int bw = coalW > 0 ? coalW : KMIN;
        long long bIdx = abs0 / bw;
        double bEnd = (double)((bIdx + 1) * bw - E.clock) * E.bspd / RATE + E.bpos;
        if (bEnd > t1) bEnd = t1;
        if (bEnd <= q0->s.sec) bEnd = q0->s.sec + bSec * 0.1;
        double sumSq = 0.0; int maxVel = 0, maxCh = 0, cnt = 0, scanned = 0; float maxEnd = 0.f;
        double firstO = o0; int hasPitched = 0;
        for (; i < k->len && at(k, i)->s.sec < bEnd; i++) {
            scanned++;
            Note *q = at(k, i);
            int v = VEL(q), ch = CH(q);
            if (v <= A.minVel) {
                if (scanned >= BUCKET_SCAN_CAP) { i++; break; }
                continue;
            }
            if (ch == 9) {
                if (!A.drums) { if (scanned >= BUCKET_SCAN_CAP) { i++; break; } continue; }
                if (!useSfDrums) {
                    if (!E.sf) {
                        float d = v / 127.f * 0.1f * E.ch[9].gain;
                        int off = offsetOf(q->s.sec);
                        if (d > E.keyDrumPend[key]) E.keyDrumPend[key] = d;
                        if (off < E.keyDrumAt[key]) E.keyDrumAt[key] = off;
                    }
                    if (scanned >= BUCKET_SCAN_CAP) { i++; break; }
                    continue;
                }
            }
            float vn = velAmp(v);
            float e = END(q);
            if (!hasPitched) { firstO = (q->s.sec - E.bpos) * RATE / E.bspd; maxCh = ch; hasPitched = 1; }
            sumSq += (double)vn * vn;
            if (v > maxVel) { maxVel = v; maxCh = ch; }
            if (e > maxEnd) maxEnd = e;
            cnt++;
            if (sumSq >= GMAX2 || scanned >= BUCKET_SCAN_CAP) {
                uint32_t j = lowerStart(k, (float)bEnd);
                if (j > i + 1) {
                    uint32_t bi = (i + 1) / BLK, bj = (j - 1) / BLK;
                    for (uint32_t b = bi; b < bj; b++) if (k->bmax[b] > maxEnd) maxEnd = k->bmax[b];
                    float eLast = END(at(k, j - 1));
                    if (eLast > maxEnd) maxEnd = eLast;
                    i = j;
                } else i++;
                break;
            }
        }
        (void)bStart;
        if (hasPitched && maxVel > 0) {
            float mvn = velAmp(maxVel);
            float gain = (float)sqrt(sumSq) / mvn;
            if (gain > GMAX) gain = GMAX;
            eventEx(key, maxCh, maxVel, gain, maxEnd, firstO, cnt > 1 ? cnt - 1 : 0, &trigsLeft);
        }
    }
    E.next[key] = i;
    if (E.sf && E.V) tend(key, t1, 0);
}
static void runIngest(void) {
    for (;;) {
        int wi = atomic_fetch_add(&E.nextWork, 1);
        if (wi >= E.nIng) break;
        advanceKey(E.ingKeys[wi]);
    }
}
static void advance(int n) {
    E.bpos = E.pos; E.bspd = A.speed; E.drumPend = 0; E.drumAt = BLOCK; E.blk++;
    double t1 = E.pos + n * E.bspd / RATE;
    double lim = E.bpos + (n - 1) * E.bspd / RATE;
    E.bend = t1; E.lim = (float)lim;
    applyMidiEvents(lim);
    E.nIng = 0;
    int needPar = 0;
    for (int key = 0; key < 128; key++) {
        const Key *k = &E.song->k[key];
        int hasEv = (E.next[key] < k->len && at(k, E.next[key])->s.sec < E.lim);
        if (hasEv) {
            E.ingKeys[E.nIng++] = key;
            if (E.next[key] + 16 < k->len && at(k, E.next[key] + 16)->s.sec < E.lim) needPar = 1;
        } else {
            E.kn[key] = 0; E.rn[key] = 0;
            E.keyDrumPend[key] = 0; E.keyDrumAt[key] = BLOCK;
            E.keyMerged[key] = 0; E.xn[key] = 0;
            if (E.sf && E.V && E.kr[key].n) E.ingKeys[E.nIng++] = key;
        }
    }
    if (E.nIng) {
        if (E.nw && needPar && E.nIng >= 4) {
            atomic_store(&E.workMode, 1);
            atomic_store(&E.nextWork, 0);
            for (int w = 0; w < E.nw; w++) SDL_SemPost(E.go[w]);
            runIngest();
            for (int w = 0; w < E.nw; w++) SDL_SemWait(E.done);
            atomic_store(&E.workMode, 0);
        } else {
            for (int idx = 0; idx < E.nIng; idx++) advanceKey(E.ingKeys[idx]);
        }
        /* Reduce per-key drum hits deterministically */
        for (int idx = 0; idx < E.nIng; idx++) {
            int key = E.ingKeys[idx];
            if (E.keyDrumPend[key] > E.drumPend) E.drumPend = E.keyDrumPend[key];
            if (E.keyDrumAt[key] < E.drumAt) E.drumAt = E.keyDrumAt[key];
        }
    }
    E.pos = t1;
    if (E.pos > E.song->length + 1) { E.playing = 0; atomic_store(&E.playPub, 0); }
}

/* ---------- voice rendering, keys in parallel ---------- */
static void voiceFade(struct tsf_voice *v, int n) {
    float s = (n < 24 ? 24 : n) / (float)RATE;
    v->ampenv.parameters.release = s; tsf_voice_envelope_nextsegment(&v->ampenv, TSF_SEGMENT_SUSTAIN, E.sf->outSampleRate);
    v->modenv.parameters.release = s; tsf_voice_envelope_nextsegment(&v->modenv, TSF_SEGMENT_SUSTAIN, E.sf->outSampleRate);
}
static void applyKick(struct tsf_voice *v, VT *t, float a) {
    int seg = v->ampenv.segment; float L = seg < TSF_SEGMENT_DECAY ? 1.f : v->ampenv.level < 0.1f ? 0.1f : v->ampenv.level;
    float S = t->scale; if (S <= 0.f) return;
    float S2 = sqrtf(S * S + a * a / (L * L)); if (S2 > GMAX) S2 = GMAX; if (S2 <= S) return;
    float dGain = tsf_gainToDecibels(S2 / S);
    const ChState *c = &E.ch[v->playingChannel & 15];
    t->baseGainDB += dGain;
    v->noteGainDB = t->baseGainDB + c->gainDB;
    v->noteGain = c->gain > 1e-6f ? tsf_decibelsToGain(v->noteGainDB) : 0.f;
    t->scale = S2;
}
static void renderSpanToOut(struct tsf_voice *v, float *mono, float *outL, float *outR, int cur, int len, int stereo) {
    if (!stereo) { tsf_voice_render_mono(E.sf, v, mono + cur, len); return; }
    float tb[BLOCK];
    while (len > 0) {
        int c = len > BLOCK ? BLOCK : len;
        memset(tb, 0, (size_t)c * sizeof(float));
        tsf_voice_render_mono(E.sf, v, tb, c);
        float pL = v->panFactorLeft, pR = v->panFactorRight;
        for (int i = 0; i < c; i++) { outL[cur + i] += tb[i] * pL; outR[cur + i] += tb[i] * pR; }
        cur += c; len -= c;
    }
}
/* Bounded in-place retrigger: the fade is capped by the interval since this voice last started, so the tails of one voice never add up to more than BLOCK + TAIL_MAX samples of rendering per block. */
static void applyRetrig(int id, int key, struct tsf_voice *v, VT *t, const Retrig *rg, float *outL, float *outR, int cur, int n, int nextOff) {
    (void)nextOff;
    if (v->playingPreset != -1 && rg->fade > 0) {
        int fade = rg->fade > TAIL_MAX ? TAIL_MAX : rg->fade;
        /* Cap the tail by the time since this voice last started, a fact known right here. The old cap was the gap to the voice's NEXT
           retrigger in this block, which the last retrigger of every block cannot see: it kept its full tail (48 instead of ~38 samples in a
           fast stream), spilled into the next block, and made the level swell around every block edge, i.e. a ~94 Hz tone at BLOCK 512.
           In a steady stream both caps are equal, and this one does not depend on where the block ends. */
        long long gapPrev = E.clock + cur - t->last;
        if (gapPrev < fade) fade = gapPrev < 0 ? 0 : (int)gapPrev;
        if (fade >= TAIL_MIN_RENDER) {
            struct tsf_voice old = *v;
            float tb[TAIL_MAX];
            memset(tb, 0, (size_t)fade * sizeof(float));
            tsf_voice_render_mono(E.sf, &old, tb, fade);
            float pL = old.panFactorLeft, pR = old.panFactorRight;
            float inv = 1.0f / (float)(fade + 1);
            int inBlk = n - cur; if (inBlk > fade) inBlk = fade;
            for (int i = 0; i < inBlk; i++) {
                float m = tb[i] * (1.0f - (float)(i + 1) * inv);
                outL[cur + i] += m * pL; outR[cur + i] += m * pR;
            }
            int spill = fade - inBlk;
            if (spill > 0) {
                float *tL = E.tailL[id], *tR = E.tailR[id];
                for (int i = 0; i < spill; i++) {
                    float m = tb[inBlk + i] * (1.0f - (float)(inBlk + i + 1) * inv);
                    tL[i] += m * pL; tR[i] += m * pR;
                }
                if (spill > E.tailLen[id]) E.tailLen[id] = spill;
            }
        }
    }
    t->last = E.clock + cur;
    voiceInitFromReg(v, key, rg->ch, rg->vel, rg->gain, rg->adv, v->playIndex, rg->info, t);
    t->scale = velAmp(rg->vel) * rg->gain;
    t->fresh = 0;
}
static void voiceRenderMono(int id, int key, struct tsf_voice *v, VT *t, const Kick *kb, float *mono, float *outL, float *outR, int n, float curPanL, float curPanR) {
    int cur = t->start, r = t->stop, ki = 0, kc = t->kcount, q = t->quick, ri = t->rhead;
    const Kick *k = kb + t->kfirst; const Retrig *rb = E.rb[key]; int preri = -1;
    int useStereo = (v->panFactorLeft != curPanL || v->panFactorRight != curPanR);
    t->fresh = 0; t->start = 0; t->stop = -1; t->kcount = 0; t->quick = 0; t->rhead = t->rtail = -1;
    if (cur >= n && ri < 0) { t->start = cur - n; if (r >= 0) { t->stop = r > cur ? r - n : cur - n; t->quick = q; } return; }
    if (cur > n) cur = n;
    if (r >= 0 && r < cur) r = cur;
    for (;;) {
        int ev = n, kind = 0; /* 1=rel, 2=kick, 3=retrig */
        if (ki < kc) { int ko = k[ki].off > cur ? k[ki].off : cur; if (ko < ev) { ev = ko; kind = 2; } }
        if (r >= 0 && r < ev) { ev = r; kind = 1; }
        if (ri >= 0) { int ro = rb[ri].off > cur ? rb[ri].off : cur; if (ro < ev || (ro == ev && kind != 0)) { ev = ro; kind = 3; } }
        if (ri >= 0 && ri != preri && rb[ri].pre >= 0) { int po = rb[ri].pre > cur ? rb[ri].pre : cur; if (po <= ev) { ev = po; kind = 4; } } /* 4 = release of the note this retrigger replaces */
        if (ev >= n && kind == 0) break;
        if (ev > cur) {
            if (v->playingPreset != -1) renderSpanToOut(v, mono, outL, outR, cur, ev - cur, useStereo);
            cur = ev;
            if (v->playingPreset == -1 && ri < 0) return;
        }
        if (kind == 3) {
            int nextOff = (rb[ri].next >= 0) ? rb[rb[ri].next].off : -1;
            applyRetrig(id, key, v, t, &rb[ri], outL, outR, cur, n, nextOff);
            useStereo = (v->panFactorLeft != curPanL || v->panFactorRight != curPanR);
            ri = rb[ri].next;
            if (r >= 0 && r <= ev) { r = -1; q = 0; }
        } else if (kind == 4) {
            if (v->playingPreset != -1) tsf_voice_end(E.sf, v);
            preri = ri;
        } else if (kind == 1) {
            if (v->playingPreset != -1) { if (q) voiceFade(v, q); else tsf_voice_end(E.sf, v); }
            r = -1; q = 0;
        } else {
            if (v->playingPreset != -1) applyKick(v, t, k[ki].a);
            ki++;
        }
    }
    if (v->playingPreset != -1 && n > cur) renderSpanToOut(v, mono, outL, outR, cur, n - cur, useStereo);
}
static void flushMono(const float *mono, float *outL, float *outR, int n, float panL, float panR) {
    for (int j = 0; j < n; j++) { float m = mono[j]; outL[j] += m * panL; outR[j] += m * panR; }
}
/* Per-key "one voice sounds like many" post-pass:
 *  1) 1-pole high-pass transient exciter triggered by coalesced/kicked hits (re-strike feel without new voice).
 *  2) Pure mid/side Haas stereo decorrelator (+side L, -side R -> zero mono cancellation!) scaled by merged count.
 * Only called on unsplit keys (single thread owner) and completely bypassed when idle. */
static void applyKeyCoalesceDSP(int key, float *kL, float *kR, float *outL, float *outR, int n) {
    float tr = E.transEnv[key], trLP = E.transLP[key];
    const Kick *xb = E.xb[key]; int xn = E.xn[key], xi = 0;
    float sp = E.keySpread[key], spLP = E.keySpreadLP[key], spT = E.keySpreadT[key];
    float *buf = E.spreadBuf[key];
    int idx = E.spreadIdx[key];
    int tap = 43 + ((key * 17) % 137);
    for (int j = 0; j < n; j++) {
        float l = kL[j], r = kR[j];
        for (; xi < xn && xb[xi].off <= j; xi++) { tr += xb[xi].a; if (tr > 1.f) tr = 1.f; }
        if (spT > sp) sp += (spT - sp) * 0.004f; /* glide to the new spread over ~5 ms instead of jumping at the block edge */
        if (tr > 1e-5f) {
            float m = 0.5f * (l + r);
            float hp = m - trLP;
            trLP += 0.18f * hp;
            float exc = hp * tr * 0.22f;
            l += exc; r += exc;
            tr *= 0.978f;
        } else {
            tr = 0.f;
            trLP *= 0.95f;
        }
        if (sp > 0.001f) {
            float m = 0.5f * (l + r);
            buf[idx] = m;
            float d = buf[(idx + SPREAD_LEN - tap) & (SPREAD_LEN - 1)];
            spLP += 0.45f * (d - spLP);
            float side = spLP * (0.28f * sp);
            outL[j] += l + side;
            outR[j] += r - side;
            idx = (idx + 1) & (SPREAD_LEN - 1);
            sp *= 0.99992f;
        } else {
            outL[j] += l;
            outR[j] += r;
            sp = 0.f; spLP = 0.f;
        }
    }
    if (fabsf(trLP) < 1e-6f) trLP = 0.f;
    if (fabsf(spLP) < 1e-6f) spLP = 0.f;
    E.transEnv[key] = tr; E.transLP[key] = trLP;
    E.keySpread[key] = sp; E.keySpreadLP[key] = spLP; E.spreadIdx[key] = idx; E.keySpreadT[key] = 0;
}
static void renderKeys(int id, float *outL, float *outR) {
    float *mono = E.mono[id]; int n = E.nn;
    for (;;) {
        int wi = atomic_fetch_add(&E.nextWork, 1); if (wi >= E.nwork) break;
        const WorkItem *w = &E.work[wi];
        int key = w->key;
        struct tsf_voice *base = E.sf->voices + (size_t)key * E.V;
        const int *al = E.actList[key]; const Kick *kb = E.kb[key];
        int useKeyDSP = 0;
        if (w->single) {
            int mc = E.keyMerged[key];
            if (mc > 0) {
                float target = 0.25f + 0.18f * log2f((float)(mc + 1));
                if (target > 1.0f) target = 1.0f;
                if (target > E.keySpreadT[key]) E.keySpreadT[key] = target;
            }
            useKeyDSP = (E.keySpread[key] > 0.001f || E.keySpreadT[key] > 0.f || E.transEnv[key] > 1e-5f || E.xn[key] > 0) && E.effDSP;
        }
        float *dstL = useKeyDSP ? E.kBufL[id] : outL;
        float *dstR = useKeyDSP ? E.kBufR[id] : outR;
        if (useKeyDSP) {
            memset(dstL, 0, (size_t)n * sizeof(float));
            memset(dstR, 0, (size_t)n * sizeof(float));
        }
        float curPanL = -1.f, curPanR = -1.f; int dirty = 0;
        for (int j = w->beg; j < w->end; j++) {
            struct tsf_voice *v = base + al[j];
            if (v->playingPreset == -1) continue;
            VT *t = &E.vt[v - E.sf->voices];
            if (t->start >= n && t->rhead < 0) { voiceRenderMono(id, key, v, t, kb, mono, dstL, dstR, n, curPanL, curPanR); continue; }
            float pL = v->panFactorLeft, pR = v->panFactorRight;
            if (dirty && (pL != curPanL || pR != curPanR)) { flushMono(mono, dstL, dstR, n, curPanL, curPanR); dirty = 0; }
            if (!dirty) { memset(mono, 0, (size_t)n * sizeof(float)); curPanL = pL; curPanR = pR; dirty = 1; }
            voiceRenderMono(id, key, v, t, kb, mono, dstL, dstR, n, curPanL, curPanR);
        }
        if (dirty) flushMono(mono, dstL, dstR, n, curPanL, curPanR);
        if (useKeyDSP) applyKeyCoalesceDSP(key, dstL, dstR, outL, outR, n);
    }
}
static int workerMain(void *arg) {
    int w = (int)(intptr_t)arg, id = w + 1;
    for (;;) {
        SDL_SemWait(E.go[w]); if (atomic_load(&E.quit)) break;
        if (atomic_load(&E.workMode) == 1) {
            runIngest();
        } else {
            memset(E.accL[id], 0, (size_t)E.nn * sizeof(float));
            memset(E.accR[id], 0, (size_t)E.nn * sizeof(float));
            renderKeys(id, E.accL[id], E.accR[id]);
        }
        SDL_SemPost(E.done);
    }
    return 0;
}
static void renderVoices(float *o, int n) {
    int total = 0, actKeys = 0; E.nwork = 0; E.nn = n;
    for (int key = 0; key < 128; key++) {
        reclaimKey(key);
        int c = E.actLen[key]; if (!c) continue;
        total += c; actKeys++;
    }
    /* Keep 1 WorkItem per key whenever enough keys are active (gives lock-free per-key DSP ownership).
       Only split a key across VCHUNK chunks when very few keys hold many voices. */
    int splitKeys = (E.nw > 0 && actKeys < (E.nw + 1) * 2);
    for (int key = 0; key < 128; key++) {
        int c = E.actLen[key]; if (!c) continue;
        if (!splitKeys || c <= VCHUNK) {
            E.work[E.nwork++] = (WorkItem){key, 0, c, 1};
            continue;
        }
        int maxW = MAXWORKITEMS - 1 - (127 - key);
        for (int b = 0; b < c; b += VCHUNK) {
            int e = b + VCHUNK; if (e > c || E.nwork >= maxW) e = c;
            E.work[E.nwork++] = (WorkItem){key, b, e, 0};
            if (e == c) break;
        }
    }
    atomic_store(&E.statVoices, total);
    memset(E.accL[0], 0, (size_t)n * sizeof(float)); memset(E.accR[0], 0, (size_t)n * sizeof(float));
    for (int t = 0; t <= E.nw; t++) {
        int tl = E.tailLen[t]; if (!tl) continue;
        int take = tl < n ? tl : n;
        for (int j = 0; j < take; j++) { E.accL[0][j] += E.tailL[t][j]; E.accR[0][j] += E.tailR[t][j]; }
        int rem = tl - take;
        if (rem > 0) {
            memmove(E.tailL[t], E.tailL[t] + take, (size_t)rem * sizeof(float));
            memmove(E.tailR[t], E.tailR[t] + take, (size_t)rem * sizeof(float));
            memset(E.tailL[t] + rem, 0, (size_t)take * sizeof(float));
            memset(E.tailR[t] + rem, 0, (size_t)take * sizeof(float));
        } else {
            memset(E.tailL[t], 0, (size_t)tl * sizeof(float));
            memset(E.tailR[t], 0, (size_t)tl * sizeof(float));
        }
        E.tailLen[t] = rem;
    }
    if (E.nwork) {
        atomic_store(&E.workMode, 0);
        atomic_store(&E.nextWork, 0);
        if (E.nw && total >= PAR_MIN) {
            for (int w = 0; w < E.nw; w++) SDL_SemPost(E.go[w]);
            renderKeys(0, E.accL[0], E.accR[0]);
            for (int w = 0; w < E.nw; w++) SDL_SemWait(E.done);
            for (int t = 1; t <= E.nw; t++) {
                const float *al = E.accL[t], *ar = E.accR[t];
                for (int j = 0; j < n; j++) { E.accL[0][j] += al[j]; E.accR[0][j] += ar[j]; }
            }
        } else renderKeys(0, E.accL[0], E.accR[0]);
    }
    const float *ol = E.accL[0], *or_ = E.accR[0];
    for (int j = 0; j < n; j++) { o[j * 2] = ol[j]; o[j * 2 + 1] = or_[j]; }
}
static void synth(float *mix, int n) { /* built-in fallback sound, one oscillator per key */
    float fast = E.synthFast;
    for (int key = 0; key < 128; key++) {
        float a = E.amp[key]; int nk = E.kn[key], ki = 0; const Kick *k = E.kb[key];
        if (a < 0.0002f && !nk) { E.amp[key] = 0; continue; }
        const ChState *c = &E.ch[E.keyCh[key] & 15];
        float step = E.synthStep[key], ph = E.phase[key];
        if (c->pitchSemis != 0.f) step *= powf(2.f, c->pitchSemis / 12.f);
        double h = E.held[key]; int dn = E.liveOn[key] ? n : c->sustain ? n : !(E.playing && E.song) ? 0 : h > E.bend ? n : h > E.bpos ? offsetOf(h) : 0;
        float slow = E.synthSlow[key], gain = E.synthGain[key];
        for (int j = 0; j < n; j++) {
            for (; ki < nk && k[ki].off <= j; ki++) {
                if (a < 0.0002f) ph = 0;
                a = sqrtf(a * a + k[ki].a * k[ki].a); if (a > 0.18f * GMAX) a = 0.18f * GMAX;
            }
            mix[j] += wave[(int)ph & 2047] * a * gain; ph += step; if (ph >= 2048) ph -= 2048; a *= j < dn ? slow : fast;
        }
        E.phase[key] = ph; E.amp[key] = a;
    }
}
/* volume, then a lookahead peak limiter */
static void finish(float *o, int n) {
    const float T = 0.9f, REL = 1.f / (RATE * LIM_REL_MS / 1000.f); const int HOLD = RATE * LIM_HOLD_MS / 1000;
    for (int j = 0; j < n; j++) {
        float l = o[j * 2] * A.vol, r = o[j * 2 + 1] * A.vol;
        if (E.nolimit) { o[j * 2] = l; o[j * 2 + 1] = r; continue; }
        float pk = fmaxf(fabsf(l), fabsf(r)), need = pk > T ? T / pk : 1.f;
        E.nd[E.ni] = need; E.ni = E.ni == LA ? 0 : E.ni + 1;
        float gmin = 1; for (int k = 0; k <= LA; k++) if (E.nd[k] < gmin) gmin = E.nd[k];
        if (gmin <= E.gr && gmin < 1.f) { E.gr = gmin; E.limHold = HOLD; } /* a peak at least as demanding as the current gain: hold there */
        else if (E.limHold > 0) E.limHold--;                                /* holding: no recovery yet */
        else { float relax = E.gr + (1 - E.gr) * REL; E.gr = gmin < relax ? gmin : relax; }
        E.gsum += E.gr - E.gm[E.gi]; E.gm[E.gi] = E.gr; E.gi = E.gi == LA - 1 ? 0 : E.gi + 1;
        float g = (float)(E.gsum / LA), dl = E.dly[E.di][0], dr = E.dly[E.di][1];
        E.dly[E.di][0] = l; E.dly[E.di][1] = r; E.di = E.di == LA - 1 ? 0 : E.di + 1;
        o[j * 2] = dl * g; o[j * 2 + 1] = dr * g;
    }
}
/* one block of stereo audio */
#ifdef AUDIO_BURN_US /* test only: busy-wait this many microseconds per block, to emulate a slower machine */
static void burn(void) { Uint64 t = SDL_GetPerformanceCounter(), fq = SDL_GetPerformanceFrequency(); while ((SDL_GetPerformanceCounter() - t) * 1000000 / fq < AUDIO_BURN_US) ; }
#endif
static void renderBlock(float *o, int n) {
    E.bn = n;
#ifdef AUDIO_BURN_US
    if (E.th && E.playing) burn();
#endif
    if (E.playing && E.song) advance(n);
    else { memset(E.kn, 0, sizeof E.kn); memset(E.rn, 0, sizeof E.rn); memset(E.xn, 0, sizeof E.xn); if (E.sf && E.V) for (int k = 0; k < 128; k++) if (E.kr[k].n) tend(k, 0, 1); }
    if (E.sf && E.V) renderVoices(o, n);
    else {
        float mix[BLOCK] = {0}; synth(mix, n);
        for (int j = 0; j < n; j++) {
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
    if (!E.th) { applyCmd(&c); return; }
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
static void audioSetSong(Song *s, int autoplay) { postCmd((Cmd){.type = C_SONG, .p = s, .a = autoplay}, 1); }
static void audioSetSF(tsf *f) { postCmd((Cmd){.type = C_SF, .p = f}, 1); }
static void audioSetLayers(int n) { n = n < 1 ? 1 : n > MAXL ? MAXL : n; A.maxLayers = n; postCmd((Cmd){.type = C_POOL, .a = n}, 0); }
static void audioStrike(int key, int on) { A.live[key] = on; postCmd((Cmd){.type = C_STRIKE, .a = key, .b = on}, 0); }
static double audioPos(void) { return atomic_load(&E.heardQ) / 16384.0; }
static int audioPlaying(void) { return atomic_load(&E.playPub); }

/* ---------- ring and threads ---------- */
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
        unsigned wr = atomic_load(&E.wr), rd = atomic_load(&E.rd), fill = wr - rd, target = E.playing ? (unsigned)E.playTarget : IDLE_TARGET;
        if (!E.playing) { E.primed = 0; E.playBlocks = 0; } else if (fill >= target || E.playBlocks >= 48) E.primed = 1; /* a machine too slow to ever fill the ring must still be judged: ~0.5 s of playing arms the underrun handling */
        unsigned under = atomic_load(&E.underruns);
        if (under != E.lastUnder) { /* the ring did run dry: buffer more from now on */
            E.lastUnder = under; E.calmBlocks = 0;
            if (E.primed) { E.playTarget += 2048; if (E.playTarget > 8192) E.playTarget = 8192; }
        }
        if (!E.hasDev) {
            Uint64 now = SDL_GetPerformanceCounter(); owe += (double)(now - last) / fq * RATE; last = now;
            int f = (int)owe; if (f > 1024) f = 1024; if (f > 0) { pull(scratch, f); owe -= f; }
        }
        unsigned i = wr & (RINGF - 1); int n = E.playing && E.song ? BLOCK : GRAIN; if (n > (int)(RINGF - i)) n = RINGF - i;
        if (fill + n <= RINGF && fill < target) {
            Uint64 a = SDL_GetPerformanceCounter();
            if (E.primed && ++E.calmBlocks >= 512) { E.calmBlocks = 0; if (E.playTarget > 2048) E.playTarget -= 256; } /* ~5 s calm: shrink the buffer again */
            for (int c = 0; c < n / GRAIN; c++) {
                E.stamp[(wr / GRAIN + c) % NSTAMP].pos = E.pos + c * GRAIN * A.speed / RATE; E.stamp[(wr / GRAIN + c) % NSTAMP].speed = E.playing ? (float)A.speed : 0;
            }
            renderBlock(E.ring + i * 2, n); if (E.playing) E.playBlocks++;
            atomic_store_explicit(&E.wr, wr + n, memory_order_release);
            double ms = (double)(SDL_GetPerformanceCounter() - a) * 1000 / fq;
            atomic_store(&E.statLoad, (int)(0.95 * atomic_load(&E.statLoad) + 0.05 * (ms / (n * 1000.0 / RATE)) * 100));
        } else SDL_SemWaitTimeout(E.need, 2);
    }
    return 0;
}
static void audioInitCore(int threads) {
    velInit();
    E.cm = SDL_CreateMutex(); E.done = SDL_CreateSemaphore(0);
    resetAllChannels();
    E.synthFast = powf(0.975f, 1.f / 8);
    for (int k = 0; k < 128; k++) {
        float hz = 440.f * powf(2.f, (k - 69) / 12.f);
        E.synthStep[k] = hz * 2048.f / RATE;
        E.synthSlow[k] = powf(0.9994f - k * 0.000004f, 1.f / 8);
        E.synthGain[k] = k < 48 ? 1.2f : k > 84 ? 0.6f : 1.f;
    }
    if (threads > MAXWORK) threads = MAXWORK;
    for (int w = 0; w < threads; w++) {
        E.go[w] = SDL_CreateSemaphore(0);
        if (!(E.wt[w] = SDL_CreateThread(workerMain, "audio-w", (void *)(intptr_t)w))) break; E.nw++;
    }
    for (int i = 0; i < NSTAMP; i++) E.stamp[i].pos = -1;
    for (int i = 0; i < LA + 1; i++) E.nd[i] = 1; for (int i = 0; i < LA; i++) E.gm[i] = 1; E.gsum = LA;
}
static void audioStart(int hasDev) {
    int cpu = SDL_GetCPUCount(), t = cpu / 2; const char *e = SDL_getenv("APLUS_AUDIO_THREADS");
    if (e) t = atoi(e) - 1; if (t < 0) t = 0;
    audioInitCore(t); E.hasDev = hasDev; E.need = SDL_CreateSemaphore(0);
    E.th = SDL_CreateThread(engineMain, "audio", NULL);
}
static void audioStop(void) {
    if (!E.th) return;
    atomic_store(&E.quit, 1); SDL_SemPost(E.need); SDL_WaitThread(E.th, NULL); E.th = NULL;
    for (int w = 0; w < E.nw; w++) { SDL_SemPost(E.go[w]); SDL_WaitThread(E.wt[w], NULL); }
}
