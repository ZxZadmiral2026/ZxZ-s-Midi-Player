/* limiter.h - A+ MIDI Player: master volume, multiband limiter and the final peak limiter.
 *
 * The sound is split into four bands. When their sum would be too loud, the bands that are louder than usual in the song are turned down first: a bass hit does
 * not duck the melody with it, but music that is dense all the time keeps its tone. Nothing is turned down as long as the sum fits. The peak limiter after it takes care of what is left, so the output never exceeds LIM_THRESH.
 */
#ifndef APLUS_LIMITER_H
#define APLUS_LIMITER_H

#ifndef LIM_MULTIBAND
#define LIM_MULTIBAND 1 /* 0: only the final peak limiter */
#endif
#define MB_BANDS 4
#define MB_HOP 8                        /* samples per gain step */
#define MB_STEPS 8                      /* gain steps the gain is smoothed over */
#define MB_DELAY ((MB_STEPS + 1) * MB_HOP) /* 1.5 ms: the smoothed gain has arrived when the peak plays */

static const float mbCrossover[MB_BANDS - 1] = { 150.f, 800.f, 4500.f }; /* Hz */
#define MB_THRESH (LIM_THRESH * 1.2f)   /* short peaks are better left to the peak limiter */
#define MB_USUAL_SEC 1.f                /* time over which the usual balance of the bands is measured */
#define MB_FLOOR 0.33f
static const float mbShare[MB_BANDS] = { 0.34f, 0.34f, 0.21f, 0.11f };   /* that balance at the start; a band is never given less than MB_FLOOR of it */
static const float mbHoldMs[MB_BANDS] = { 30.f, 15.f, 8.f, 5.f };        /* decay of the measured band levels, longer than a period */
static const float mbRelease[MB_BANDS] = { 1.5f, 1.f, 0.7f, 0.5f };      /* release times compared to LIM_REL_... */

typedef struct { float b0, b1, b2, a1, a2; } Biquad;
typedef struct { float z1[2], z2[2]; } BiquadState; /* left, right */

static struct {
    int ready, hopPos, delayPos, needPos, histPos;
    Biquad low[MB_BANDS - 1], high[MB_BANDS - 1], allpass[MB_BANDS - 1];
    BiquadState lowState[MB_BANDS - 1][2], highState[MB_BANDS - 1][2], allpassState[2];
    float delay[MB_DELAY][MB_BANDS][2];
    float peak[MB_BANDS], sumPeak, level[MB_BANDS], sumLevel, usual[MB_BANDS];
    float need[MB_BANDS][MB_STEPS + 1], hist[MB_BANDS][MB_STEPS], reduced[MB_BANDS];
    LimiterRelease release[MB_BANDS];
    float gain[MB_BANDS], gainStep[MB_BANDS]; /* what is applied now */
} multiband;

static void multibandInit(void) {
    memset(&multiband, 0, sizeof multiband);
    for (int i = 0; i < MB_BANDS - 1; i++) {
        /* second order Butterworth; two in a row make a Linkwitz-Riley crossover, whose halves add up to an allpass */
        double w = 2.0 * 3.14159265358979 * mbCrossover[i] / RATE, c = cos(w), alpha = sin(w) * 0.70710678118655, a0 = 1.0 + alpha;
        float a1 = (float)(-2.0 * c / a0), a2 = (float)((1.0 - alpha) / a0);
        multiband.low[i] = (Biquad){ (float)((1.0 - c) / 2.0 / a0), (float)((1.0 - c) / a0), (float)((1.0 - c) / 2.0 / a0), a1, a2 };
        multiband.high[i] = (Biquad){ (float)((1.0 + c) / 2.0 / a0), (float)(-(1.0 + c) / a0), (float)((1.0 + c) / 2.0 / a0), a1, a2 };
        multiband.allpass[i] = (Biquad){ a2, a1, 1.f, a1, a2 };
    }
    for (int b = 0; b < MB_BANDS; b++) {
        multiband.gain[b] = multiband.reduced[b] = 1.f;
        multiband.usual[b] = mbShare[b];
        for (int i = 0; i <= MB_STEPS; i++) multiband.need[b][i] = 1.f;
        for (int i = 0; i < MB_STEPS; i++) multiband.hist[b][i] = 1.f;
    }
    multiband.ready = 1;
}

static inline void biquadRun(const Biquad *f, BiquadState *s, const float *in, float *out) {
    for (int e = 0; e < 2; e++) {
        float x = in[e], y = f->b0 * x + s->z1[e];
        s->z1[e] = f->b1 * x - f->a1 * y + s->z2[e];
        s->z2[e] = f->b2 * x - f->a2 * y;
        out[e] = y;
    }
}

static inline void multibandSplit(int i, const float *in, float *low, float *high) {
    float x[2];
    biquadRun(&multiband.low[i], &multiband.lowState[i][0], in, x);
    biquadRun(&multiband.low[i], &multiband.lowState[i][1], x, low);
    biquadRun(&multiband.high[i], &multiband.highState[i][0], in, x);
    biquadRun(&multiband.high[i], &multiband.highState[i][1], x, high);
}

/* The gain one step of `samples` later if nothing holds it down. The release is slower the more has been turned down lately, which keeps dense music steady.
 * But when more gain would have been fine for a while, a loud part is over: then the gain quickly returns to what was needed in that time instead of swelling
 * up slowly under the music that follows. That while is short after a single crash; after regular hits it lasts until the next one is overdue. */
static inline float limiterRelax(LimiterRelease *r, float gain, float needed, int samples, float times) {
    float relaxed, recovered, target;
    if (needed < 0.6f * r->calmLeast) { /* a hit: much louder than just before */
        int gap = r->sinceHit / LIM_PART_SAMPLES;
        if (LIM_PREDICT && gap >= LIM_CALM) {
            int until = gap + gap / 4 + 2, regular = abs(gap - r->gap) <= 1 + r->gap / 5; /* twice the same time between hits */
            r->watch = regular && until < LIM_PARTS ? until : LIM_CALM;
            r->gap = gap;
        }
        r->sinceHit = 0;
    } else if (r->sinceHit < RATE) {
        r->sinceHit += samples;
    }
    r->least[r->pos] = needed < r->least[r->pos] ? needed : r->least[r->pos];
    r->samples += samples;
    if (r->samples >= LIM_PART_SAMPLES) {
        r->samples = 0;
        if (r->watch < LIM_CALM || r->sinceHit > r->watch * LIM_PART_SAMPLES) {
            r->watch = LIM_CALM;
        }
        r->calmLeast = r->watchLeast = 1.f;
        for (int i = 0, at = r->pos; i < r->watch; i++, at = at ? at - 1 : LIM_PARTS - 1) {
            r->watchLeast = r->least[at] < r->watchLeast ? r->least[at] : r->watchLeast;
            if (i == LIM_CALM - 1) {
                r->calmLeast = r->watchLeast;
            }
        }
        r->pos = (r->pos + 1) % LIM_PARTS;
        r->least[r->pos] = 1.f;
    }
    target = r->least[r->pos] < r->watchLeast ? r->least[r->pos] : r->watchLeast;
#if LIM_ADAPT
    r->depth += ((1.f - gain) - r->depth) * (samples / (LIM_DEPTH_MS * 0.001f * RATE));
    float weight = r->depth * (1.f / LIM_DEPTH_FULL);
    if (weight > 1.f) {
        weight = 1.f;
    }
    float fast = 1.f / (LIM_REL_FAST_MS * 0.001f * RATE), slow = 1.f / (LIM_REL_SLOW_MS * 0.001f * RATE);
    relaxed = gain + (1.f - gain) * (fast + (slow - fast) * weight) * samples / times;
#else
    relaxed = gain + (1.f - gain) * samples / (LIM_REL_MS * 0.001f * RATE * times);
#endif
    recovered = gain + (target - gain) * samples / (LIM_RECOVER_MS * 0.001f * RATE);
    if (r->watch > LIM_CALM) { /* another hit is expected: no more gain than the last ones left room for */
        return recovered > gain ? recovered : gain;
    }
    return recovered > relaxed ? recovered : relaxed;
}

/* Once per MB_HOP samples: how far each band has to be turned down */
static void multibandStep(void) {
    float needed[MB_BANDS], sum = 0.f;
    for (int b = 0; b < MB_BANDS; b++) {
        float held = multiband.level[b] * (1.f - MB_HOP / (mbHoldMs[b] * 0.001f * RATE));
        multiband.level[b] = multiband.peak[b] > held ? multiband.peak[b] : held;
        multiband.peak[b] = 0.f;
        needed[b] = 1.f;
        sum += multiband.level[b];
    }
    float held = multiband.sumLevel * (1.f - MB_HOP / (mbHoldMs[1] * 0.001f * RATE));
    multiband.sumLevel = multiband.sumPeak > held ? multiband.sumPeak : held;
    multiband.sumPeak = 0.f;

    if (sum > 0.01f) {
        for (int b = 0; b < MB_BANDS; b++) {
            multiband.usual[b] += (multiband.level[b] / sum - multiband.usual[b]) * (MB_HOP / (MB_USUAL_SEC * RATE));
        }
    }

    if (multiband.sumLevel > MB_THRESH) {
        /* The bands together come down as far as the sum has to. All bands above a common ceiling (times
         * their usual share) go down to it, the others stay. */
        float left = sum * MB_THRESH / multiband.sumLevel, shares = 0.f, ceiling = 0.f, share[MB_BANDS];
        int limited[MB_BANDS], changed = 1;
        for (int b = 0; b < MB_BANDS; b++) {
            limited[b] = 1;
            share[b] = fmaxf(multiband.usual[b], mbShare[b] * MB_FLOOR);
            shares += share[b];
        }
        while (changed) {
            changed = 0;
            ceiling = left / shares;
            for (int b = 0; b < MB_BANDS; b++) {
                if (limited[b] && multiband.level[b] <= ceiling * share[b]) {
                    limited[b] = 0;
                    left -= multiband.level[b];
                    shares -= share[b];
                    changed = 1;
                }
            }
            if (shares < 1e-6f) {
                break;
            }
        }
        for (int b = 0; b < MB_BANDS; b++) {
            if (limited[b]) {
                needed[b] = ceiling * share[b] / multiband.level[b];
            }
        }
    }

    for (int b = 0; b < MB_BANDS; b++) {
        multiband.need[b][multiband.needPos] = needed[b];
        float least = 1.f, mean = 0.f, now = multiband.reduced[b];
        for (int i = 0; i <= MB_STEPS; i++) {
            least = multiband.need[b][i] < least ? multiband.need[b][i] : least;
        }
        float relaxed = limiterRelax(&multiband.release[b], now, needed[b], MB_HOP, mbRelease[b]);
        multiband.reduced[b] = multiband.hist[b][multiband.histPos] = least < relaxed ? least : relaxed;
        for (int i = 0; i < MB_STEPS; i++) {
            mean += multiband.hist[b][i];
        }
        multiband.gainStep[b] = (mean * (1.f / MB_STEPS) - multiband.gain[b]) * (1.f / MB_HOP);
    }
    multiband.needPos = multiband.needPos == MB_STEPS ? 0 : multiband.needPos + 1;
    multiband.histPos = multiband.histPos == MB_STEPS - 1 ? 0 : multiband.histPos + 1;
}

/* One stereo sample in place, MB_DELAY samples late */
static inline void multibandRun(float *x) {
    float lower[2], upper[2], band[MB_BANDS][2], total[2] = { 0.f, 0.f };
    multibandSplit(1, x, lower, upper);
    /* each half also gets the phase shift of the other half's crossover, or they would not add up */
    biquadRun(&multiband.allpass[2], &multiband.allpassState[0], lower, lower);
    biquadRun(&multiband.allpass[0], &multiband.allpassState[1], upper, upper);
    multibandSplit(0, lower, band[0], band[1]);
    multibandSplit(2, upper, band[2], band[3]);

    float (*delayed)[2] = multiband.delay[multiband.delayPos];
    multiband.delayPos = multiband.delayPos == MB_DELAY - 1 ? 0 : multiband.delayPos + 1;
    x[0] = x[1] = 0.f;
    for (int b = 0; b < MB_BANDS; b++) {
        float l = fabsf(band[b][0]), r = fabsf(band[b][1]), most = l > r ? l : r;
        multiband.peak[b] = most > multiband.peak[b] ? most : multiband.peak[b];
        multiband.gain[b] += multiband.gainStep[b];
        for (int e = 0; e < 2; e++) {
            total[e] += band[b][e];
            x[e] += delayed[b][e] * multiband.gain[b];
            delayed[b][e] = band[b][e];
        }
    }
    float l = fabsf(total[0]), r = fabsf(total[1]), most = l > r ? l : r;
    multiband.sumPeak = most > multiband.sumPeak ? most : multiband.sumPeak;
    if (++multiband.hopPos == MB_HOP) {
        multiband.hopPos = 0;
        multibandStep();
    }
}

/* Master volume, then the limiters */
static void applyOutputLimiter(float *stereo, int frames) {
    const float thresh = LIM_THRESH;
    if (audioEngine.bypassLimiter) {
        for (int i = 0; i < frames * 2; i++) {
            stereo[i] *= audioSettings.volume;
        }
        return;
    }
    if (LIM_MULTIBAND && !multiband.ready) {
        multibandInit();
    }

    for (int i = 0; i < frames; i++) {
        float x[2] = { stereo[i * 2] * audioSettings.volume, stereo[i * 2 + 1] * audioSettings.volume };
        if (LIM_MULTIBAND) {
            multibandRun(x);
        }

        float peak = fmaxf(fabsf(x[0]), fabsf(x[1]));
        float needed = peak > thresh ? thresh / peak : 1.f;
        audioEngine.limNeed[audioEngine.limNeedIdx] = needed;
        audioEngine.limNeedIdx = (audioEngine.limNeedIdx == LA) ? 0 : (audioEngine.limNeedIdx + 1);

        float minNeeded = 1.f;
        for (int k = 0; k <= LA; k++) {
            if (audioEngine.limNeed[k] < minNeeded) {
                minNeeded = audioEngine.limNeed[k];
            }
        }

        float relax = limiterRelax(&audioEngine.limRelease, audioEngine.limGain, needed, 1.f, 1.f);
        audioEngine.limGain = minNeeded < relax ? minNeeded : relax;
        audioEngine.limGainSum += audioEngine.limGain - audioEngine.limGainHist[audioEngine.limGainIdx];
        audioEngine.limGainHist[audioEngine.limGainIdx] = audioEngine.limGain;
        audioEngine.limGainIdx = (audioEngine.limGainIdx == LA - 1) ? 0 : (audioEngine.limGainIdx + 1);

        float smoothedGain = (float)(audioEngine.limGainSum / LA);
        for (int e = 0; e < 2; e++) {
            stereo[i * 2 + e] = audioEngine.limDelay[audioEngine.limDelayIdx][e] * smoothedGain;
            audioEngine.limDelay[audioEngine.limDelayIdx][e] = x[e];
        }
        audioEngine.limDelayIdx = (audioEngine.limDelayIdx == LA - 1) ? 0 : (audioEngine.limDelayIdx + 1);
    }
}

#endif /* APLUS_LIMITER_H */
