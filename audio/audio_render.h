/* audio_render.h - Voice rendering, per-key coalesce DSP, fallback synth, and peak limiter. */
#ifndef APLUS_AUDIO_RENDER_H
#define APLUS_AUDIO_RENDER_H

#include "audio_config.h"
#include "audio_pool.h"
#include "audio_steal.h"

_Static_assert(BLOCK <= TSF_LANES_MAXN, "TSF_LANES_MAXN must cover the longest block");
static struct tsf_lanes voiceLanes[MAXWORK + 1];

/* Filters ringing out are very slow otherwise. */
static void flushDenormalsToZero(void) {
#if defined(TSF_HAVE_LANES)
    _mm_setcsr(_mm_getcsr() | 0x8040);
#endif
}

static void setFadeOutTime(struct tsf_voice *voice, int fadeSamples) {
    voice->ampParams.release = voice->modParams.release = (float)(fadeSamples < 24 ? 24 : fadeSamples) / (float)RATE;
}

static void fadeVoiceOut(struct tsf_voice *voice, int fadeSamples) {
    setFadeOutTime(voice, fadeSamples);
    tsf_voice_envelope_nextsegment(&voice->ampenv, TSF_SEGMENT_SUSTAIN, audioEngine.soundFont->outSampleRate);
    tsf_voice_envelope_nextsegment(&voice->modenv, TSF_SEGMENT_SUSTAIN, audioEngine.soundFont->outSampleRate);
}

static void applyKickToVoice(struct tsf_voice *voice, VoiceTiming *vt, float kickAmp) {
    int seg = voice->ampenv.segment;
    float envLevel;
    if (seg < TSF_SEGMENT_DECAY) {
        envLevel = 1.f;
    } else if (voice->ampenv.level < 0.1f) {
        envLevel = 0.1f;
    } else {
        envLevel = voice->ampenv.level;
    }

    float prevScale = vt->scale;
    if (prevScale <= 0.f) {
        return;
    }
    float newScale = sqrtf(prevScale * prevScale + (kickAmp * kickAmp) / (envLevel * envLevel));
    if (newScale > GMAX) {
        newScale = GMAX;
    }
    if (newScale <= prevScale) {
        return;
    }

    float dGainDB = tsf_gainToDecibels(newScale / prevScale);
    vt->baseGainDB += dGainDB;
    applyChannelGainToVoice(voice, vt->baseGainDB, &audioEngine.channels[voice->playingChannel & 15]);
    vt->scale = newScale;
}

static void renderVoiceSpan(struct tsf_voice *voice, float *mono, float *outL, float *outR,
                            int start, int length, int useStereo) {
    if (!useStereo) {
        tsf_voice_render_mono(audioEngine.soundFont, voice, mono + start, length);
        return;
    }
    float temp[BLOCK];
    while (length > 0) {
        int chunk = length > BLOCK ? BLOCK : length;
        memset(temp, 0, (size_t)chunk * sizeof(float));
        tsf_voice_render_mono(audioEngine.soundFont, voice, temp, chunk);
        mixMonoPanned(temp, outL + start, outR + start, chunk, voice->panFactorLeft, voice->panFactorRight);
        start += chunk;
        length -= chunk;
    }
}

/* Bounded in-place retrigger: crossfade tail is capped by elapsed time since previous start,
 * preventing block-boundary swells when retriggers spill into the next block. */
static void applyVoiceRetrig(int workerId, int key, struct tsf_voice *voice, VoiceTiming *vt,
                             const PendingRetrig *retrig, float *outL, float *outR,
                             int curOffset, int blockFrames) {
    if (voice->playingPreset != -1 && retrig->fadeSamples > 0) {
        int fade = retrig->fadeSamples > TAIL_MAX ? TAIL_MAX : retrig->fadeSamples;
        long long gapPrev = audioEngine.sampleClock + curOffset - vt->lastStartClock;
        if (gapPrev < fade) {
            fade = gapPrev < 0 ? 0 : (int)gapPrev;
        }
        if (fade >= TAIL_MIN_RENDER) {
            struct tsf_voice oldVoice = *voice;
            float temp[TAIL_MAX];
            memset(temp, 0, (size_t)fade * sizeof(float));
            tsf_voice_render_mono(audioEngine.soundFont, &oldVoice, temp, fade);
            float pL = oldVoice.panFactorLeft;
            float pR = oldVoice.panFactorRight;
            float inv = 1.0f / (float)(fade + 1);

            int inBlock = blockFrames - curOffset;
            if (inBlock > fade) {
                inBlock = fade;
            }
            for (int i = 0; i < inBlock; i++) {
                float sample = temp[i] * (1.0f - (float)(i + 1) * inv);
                outL[curOffset + i] += sample * pL;
                outR[curOffset + i] += sample * pR;
            }
            int spill = fade - inBlock;
            if (spill > 0) {
                float *tL = audioEngine.tailL[workerId];
                float *tR = audioEngine.tailR[workerId];
                for (int i = 0; i < spill; i++) {
                    float sample = temp[inBlock + i] * (1.0f - (float)(inBlock + i + 1) * inv);
                    tL[i] += sample * pL;
                    tR[i] += sample * pR;
                }
                if (spill > audioEngine.tailLen[workerId]) {
                    audioEngine.tailLen[workerId] = spill;
                }
            }
        }
    }

    vt->lastStartClock = audioEngine.sampleClock + curOffset;
    voiceInitFromRegion(voice, key, retrig->channel, retrig->velocity, retrig->gain,
                        retrig->advanceSamples, voice->playIndex, retrig->info, vt);
    vt->scale = velocityCurve(retrig->velocity) * retrig->gain;
    vt->fresh = 0;
}

static void renderVoiceWithEvents(int workerId, int key, struct tsf_voice *voice, VoiceTiming *vt,
                                  const NoteKick *keyKicks, float *mono, float *outL, float *outR,
                                  int blockFrames, float curPanL, float curPanR) {
    int cur = vt->startOffset;
    int stopOff = vt->stopOffset;
    int kickIdx = 0;
    int kickCount = vt->kickCount;
    int quickFade = vt->quickFade;
    int retrigIdx = vt->retrigHead;
    int preReleaseHandledFor = -1;

    const NoteKick *kicks = keyKicks + vt->kickFirst;
    const PendingRetrig *retrigBuf = audioEngine.retrigs[key];
    int useStereo = (voice->panFactorLeft != curPanL || voice->panFactorRight != curPanR);

    vt->fresh = 0;
    vt->startOffset = 0;
    vt->stopOffset = -1;
    vt->kickCount = 0;
    vt->quickFade = 0;
    vt->retrigHead = -1;
    vt->retrigTail = -1;

    if (cur >= blockFrames && retrigIdx < 0) {
        vt->startOffset = cur - blockFrames;
        if (stopOff >= 0) {
            vt->stopOffset = (stopOff > cur) ? (stopOff - blockFrames) : (cur - blockFrames);
            vt->quickFade = quickFade;
        }
        return;
    }

    if (cur > blockFrames) {
        cur = blockFrames;
    }
    if (stopOff >= 0 && stopOff < cur) {
        stopOff = cur;
    }

    for (;;) {
        int nextEventOff = blockFrames;
        int kind = 0; /* 0 = none, 1 = release, 2 = kick, 3 = retrigger, 4 = pre-retrig release */

        if (kickIdx < kickCount) {
            int ko = kicks[kickIdx].offset > cur ? kicks[kickIdx].offset : cur;
            if (ko < nextEventOff) {
                nextEventOff = ko;
                kind = 2;
            }
        }
        if (stopOff >= 0 && stopOff < nextEventOff) {
            nextEventOff = stopOff;
            kind = 1;
        }
        if (retrigIdx >= 0) {
            int ro = retrigBuf[retrigIdx].offset > cur ? retrigBuf[retrigIdx].offset : cur;
            if (ro < nextEventOff || (ro == nextEventOff && kind != 0)) {
                nextEventOff = ro;
                kind = 3;
            }
        }
        if (retrigIdx >= 0 && retrigIdx != preReleaseHandledFor && retrigBuf[retrigIdx].preReleaseOffset >= 0) {
            int po = retrigBuf[retrigIdx].preReleaseOffset > cur ? retrigBuf[retrigIdx].preReleaseOffset : cur;
            if (po <= nextEventOff) {
                nextEventOff = po;
                kind = 4;
            }
        }

        if (nextEventOff >= blockFrames && kind == 0) {
            break;
        }
        if (nextEventOff > cur) {
            if (voice->playingPreset != -1) {
                renderVoiceSpan(voice, mono, outL, outR, cur, nextEventOff - cur, useStereo);
            }
            cur = nextEventOff;
            if (voice->playingPreset == -1 && retrigIdx < 0) {
                return;
            }
        }

        if (kind == 3) {
            applyVoiceRetrig(workerId, key, voice, vt, &retrigBuf[retrigIdx], outL, outR, cur, blockFrames);
            useStereo = (voice->panFactorLeft != curPanL || voice->panFactorRight != curPanR);
            retrigIdx = retrigBuf[retrigIdx].nextIndex;
            if (stopOff >= 0 && stopOff <= nextEventOff) {
                stopOff = -1;
                quickFade = 0;
            }
        } else if (kind == 4) {
            if (voice->playingPreset != -1) {
                tsf_voice_end(audioEngine.soundFont, voice);
            }
            preReleaseHandledFor = retrigIdx;
        } else if (kind == 1) {
            if (voice->playingPreset != -1) {
                if (quickFade) {
                    fadeVoiceOut(voice, quickFade);
                } else {
                    tsf_voice_end(audioEngine.soundFont, voice);
                }
            }
            stopOff = -1;
            quickFade = 0;
        } else {
            if (voice->playingPreset != -1) {
                applyKickToVoice(voice, vt, kicks[kickIdx].amp);
            }
            kickIdx++;
        }
    }

    if (voice->playingPreset != -1 && blockFrames > cur) {
        /* dense: what follows the last restart goes side by side with other voices again */
        if (audioEngine.dense && voice->fxPos == 0 &&
            tsf_lanes_add(audioEngine.soundFont, &voiceLanes[workerId], voice, cur, blockFrames, outL, outR)) {
            return;
        }
        renderVoiceSpan(voice, mono, outL, outR, cur, blockFrames - cur, useStereo);
    }
}

#if defined(TSF_HAVE_LANES)
/* Output of the one-pole lowpass y += (1 - a) (x - y) for 8 samples, built up in 3 steps from (1 - a) x. last: its output before them; updated. powers: a^1 to a^8. */
TSF_AVX2_INLINE __m256 onePole8(__m256 x, __m256 powers, __m256 *last) {
    const __m256 zero = _mm256_setzero_ps();
    x = _mm256_fmadd_ps(_mm256_blend_ps(_mm256_permutevar8x32_ps(x, _mm256_setr_epi32(0, 0, 1, 2, 3, 4, 5, 6)), zero, 0x01), _mm256_permutevar8x32_ps(powers, _mm256_setzero_si256()), x);
    x = _mm256_fmadd_ps(_mm256_blend_ps(_mm256_permutevar8x32_ps(x, _mm256_setr_epi32(0, 0, 0, 1, 2, 3, 4, 5)), zero, 0x03), _mm256_permutevar8x32_ps(powers, _mm256_set1_epi32(1)), x);
    x = _mm256_fmadd_ps(_mm256_permute2f128_ps(x, x, 0x08), _mm256_permutevar8x32_ps(powers, _mm256_set1_epi32(3)), x);
    x = _mm256_fmadd_ps(*last, powers, x);
    *last = _mm256_permutevar8x32_ps(x, _mm256_set1_epi32(7));
    return x;
}

TSF_AVX2_INLINE __m256 powersOf(float a) {
    float p[8];
    p[0] = a;
    for (int i = 1; i < 8; i++) {
        p[i] = p[i - 1] * a;
    }
    return _mm256_loadu_ps(p);
}

/* applyKeyCoalesceDsp for dense passages: 8 samples at a time, with the strength of the decorrelator updated once per 8 samples. */
TSF_AVX2_FN static void applyKeyCoalesceDspFast(int key, const float *keyL, const float *keyR, float *outL, float *outR, int frames) {
    float line[SPREAD_LEN + BLOCK]; /* the ring from its oldest sample on, then this block */
    float *ring = audioEngine.spreadBuf[key];
    int ringIdx = audioEngine.spreadIdx[key];
    int tapDelay = 43 + ((key * 17) % 137);
    memcpy(line, ring + ringIdx, (size_t)(SPREAD_LEN - ringIdx) * sizeof(float));
    memcpy(line + SPREAD_LEN - ringIdx, ring, (size_t)ringIdx * sizeof(float));

    const NoteKick *hits = audioEngine.exciterHits[key];
    int numHits = audioEngine.numExciterHits[key];
    int hitIdx = 0;
    float transEnv = audioEngine.transEnv[key];
    float spread = audioEngine.keySpread[key];
    float target = audioEngine.keySpreadTarget[key];
    const __m256 transPowers = powersOf(0.82f);
    const __m256 spreadPowers = powersOf(0.55f);
    const __m256 envPowers = powersOf(0.978f);
    __m256 transLP = _mm256_set1_ps(audioEngine.transLP[key]);
    __m256 spreadLP = _mm256_set1_ps(audioEngine.keySpreadLP[key]);

    for (int i = 0; i < frames; i += 8) {
        __m256 l = _mm256_loadu_ps(keyL + i);
        __m256 r = _mm256_loadu_ps(keyR + i);
        __m256 mid = _mm256_mul_ps(_mm256_add_ps(l, r), _mm256_set1_ps(0.5f));

        int hit = hitIdx < numHits && hits[hitIdx].offset < i + 8;
        if (hit || transEnv > 1e-5f) {
            __m256 env;
            if (hit) {
                float e[8];
                for (int k = 0; k < 8; k++) {
                    for (; hitIdx < numHits && hits[hitIdx].offset <= i + k; hitIdx++) {
                        transEnv += hits[hitIdx].amp;
                        if (transEnv > 1.f) {
                            transEnv = 1.f;
                        }
                    }
                    e[k] = transEnv;
                    transEnv *= 0.978f;
                }
                env = _mm256_loadu_ps(e);
            } else {
                env = _mm256_mul_ps(envPowers, _mm256_set1_ps(transEnv * (1.f / 0.978f)));
                transEnv *= 0.8369655f; /* 0.978^8 */
            }
            __m256 before = transLP;
            __m256 lp = onePole8(_mm256_mul_ps(mid, _mm256_set1_ps(0.18f)), transPowers, &transLP);
            before = _mm256_blend_ps(_mm256_permutevar8x32_ps(lp, _mm256_setr_epi32(0, 0, 1, 2, 3, 4, 5, 6)), before, 0x01);
            __m256 exc = _mm256_mul_ps(_mm256_mul_ps(_mm256_sub_ps(mid, before), env), _mm256_set1_ps(0.22f));
            l = _mm256_add_ps(l, exc);
            r = _mm256_add_ps(r, exc);
            mid = _mm256_add_ps(mid, exc);
        } else {
            transEnv = 0.f;
            transLP = _mm256_mul_ps(transLP, _mm256_set1_ps(0.6634204f)); /* 0.95^8 */
        }

        _mm256_storeu_ps(line + SPREAD_LEN + i, mid);
        if (target > spread) {
            spread += (target - spread) * 0.0315544f; /* 1 - (1 - 0.004)^8 */
        }
        if (spread > 0.001f) {
            __m256 delayed = _mm256_loadu_ps(line + SPREAD_LEN + i - tapDelay);
            __m256 side = onePole8(_mm256_mul_ps(delayed, _mm256_set1_ps(0.45f)), spreadPowers, &spreadLP);
            side = _mm256_mul_ps(side, _mm256_set1_ps(0.28f * spread));
            l = _mm256_add_ps(l, side);
            r = _mm256_sub_ps(r, side);
            spread *= 0.9993602f; /* 0.99992^8 */
        } else {
            spread = 0.f;
            spreadLP = _mm256_setzero_ps();
        }
        _mm256_storeu_ps(outL + i, _mm256_add_ps(_mm256_loadu_ps(outL + i), l));
        _mm256_storeu_ps(outR + i, _mm256_add_ps(_mm256_loadu_ps(outR + i), r));
    }

    memcpy(ring, line + frames, SPREAD_LEN * sizeof(float));
    audioEngine.spreadIdx[key] = 0;
    audioEngine.transEnv[key] = transEnv;
    audioEngine.transLP[key] = _mm256_cvtss_f32(transLP);
    audioEngine.keySpread[key] = spread;
    audioEngine.keySpreadLP[key] = _mm256_cvtss_f32(spreadLP);
    audioEngine.keySpreadTarget[key] = 0.f;
}
#endif

/* Per-key post-pass when notes were coalesced/kicked:
 *  1. 1-pole high-pass transient exciter for crisp re-strike sensation.
 *  2. Mid/side Haas stereo decorrelator (+side L, -side R -> zero mono cancellation). */
static void applyKeyCoalesceDsp(int key, const float *keyL, const float *keyR,
                                float *outL, float *outR, int frames) {
#if defined(TSF_HAVE_LANES)
    if (audioEngine.dense && tsf_has_avx2 > 0 && frames % 8 == 0) {
        applyKeyCoalesceDspFast(key, keyL, keyR, outL, outR, frames);
        return;
    }
#endif
    float transEnv = audioEngine.transEnv[key];
    float transLP = audioEngine.transLP[key];
    const NoteKick *hits = audioEngine.exciterHits[key];
    int numHits = audioEngine.numExciterHits[key];
    int hitIdx = 0;

    float spread = audioEngine.keySpread[key];
    float spreadLP = audioEngine.keySpreadLP[key];
    float spreadTarget = audioEngine.keySpreadTarget[key];
    float *ring = audioEngine.spreadBuf[key];
    int ringIdx = audioEngine.spreadIdx[key];
    int tapDelay = 43 + ((key * 17) % 137);

    for (int i = 0; i < frames; i++) {
        float l = keyL[i];
        float r = keyR[i];
        for (; hitIdx < numHits && hits[hitIdx].offset <= i; hitIdx++) {
            transEnv += hits[hitIdx].amp;
            if (transEnv > 1.f) {
                transEnv = 1.f;
            }
        }
        if (spreadTarget > spread) {
            spread += (spreadTarget - spread) * 0.004f;
        }
        if (transEnv > 1e-5f) {
            float mid = 0.5f * (l + r);
            float hp = mid - transLP;
            transLP += 0.18f * hp;
            float exc = hp * transEnv * 0.22f;
            l += exc;
            r += exc;
            transEnv *= 0.978f;
        } else {
            transEnv = 0.f;
            transLP *= 0.95f;
        }
        if (spread > 0.001f) {
            float mid = 0.5f * (l + r);
            ring[ringIdx] = mid;
            float delayed = ring[(ringIdx + SPREAD_LEN - tapDelay) & (SPREAD_LEN - 1)];
            spreadLP += 0.45f * (delayed - spreadLP);
            float side = spreadLP * (0.28f * spread);
            outL[i] += l + side;
            outR[i] += r - side;
            ringIdx = (ringIdx + 1) & (SPREAD_LEN - 1);
            spread *= 0.99992f;
        } else {
            outL[i] += l;
            outR[i] += r;
            spread = 0.f;
            spreadLP = 0.f;
        }
    }

    if (fabsf(transLP) < 1e-6f) transLP = 0.f;
    if (fabsf(spreadLP) < 1e-6f) spreadLP = 0.f;
    audioEngine.transEnv[key] = transEnv;
    audioEngine.transLP[key] = transLP;
    audioEngine.keySpread[key] = spread;
    audioEngine.keySpreadLP[key] = spreadLP;
    audioEngine.spreadIdx[key] = ringIdx;
    audioEngine.keySpreadTarget[key] = 0.f;
}

/* Renders a voice side by side with others, or merges it into a loop group (audio_loops.h). 0 = not possible, nothing done. Handles no events inside the
 * block except a release: in dense passages many voices may be released at once. */
static int renderVoiceInLanes(int key, int vi, struct tsf_lanes *lanes, int frames, float *outL, float *outR, int *loopBudget) {
    struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
    VoiceTiming *vt = &audioEngine.voiceTiming[vi];
    int stop = vt->stopOffset;
    if (vt->retrigHead >= 0 || vt->kickCount > 0 || (stop >= 0 && (!audioEngine.dense || stop >= frames))) {
        return 0;
    }
    if (vt->quickFade) {
        setFadeOutTime(voice, vt->quickFade);
    }
    int added = tsf_lanes_add_until(audioEngine.soundFont, lanes, voice, vt->startOffset, stop, frames, outL, outR);
    if (!added) {
        return 0;
    }
    vt->startOffset = 0;
    vt->stopOffset = -1;
    vt->quickFade = 0;
    vt->fresh = 0;
    if (voice->playingPreset == -1) {
        audioEngine.voiceOwner[vi] = VOICE_DEAD;
    } else if (added == 2 && lanes->bank && (int32_t)(audioEngine.renderSerial - audioEngine.voiceLoop[vi].retryAt) >= 0) {
        loopTryMerge(key, vi, loopBudget);
    }
    return 1;
}

#if defined(TSF_HAVE_LANES)
/* Whether nothing happens to the voice in this block: no start, stop, restart, kick or fade. */
TSF_AVX2_INLINE int voiceIsUneventful(const VoiceTiming *vt) {
    /* startOffset 0, stopOffset -1, kickCount 0 and retrigHead -1, fresh 0, -, quickFade 0 */
    const __m256i expected = _mm256_setr_epi32(0, -1, (int)0xFFFF0000u, 0, 0, 0, 0, 0);
    const __m256i relevant = _mm256_setr_epi32(-1, -1, -1, 0xFF, 0, -1, 0, 0);
    return _mm256_testz_si256(_mm256_xor_si256(_mm256_loadu_si256((const __m256i *)vt), expected), relevant);
}

/* The voices of a dense key that just go on playing, in groups of 8. The others stay in `rest`; returns their number. */
TSF_AVX2_FN static int renderSteadyVoices(int key, struct tsf_lanes *lanes, const int *activeList, int count, int frames, int *loopBudget, int *rest) {
    int first = key * audioEngine.voicesPerKey;
    int numRest = 0;
    int numPending = 0;
    int pending[TSF_STEADY] = {0};
    struct tsf_voice *voices[TSF_STEADY];
    for (int j = 0; j < count; j++) {
        if (j + 12 < count && audioEngine.voiceLoop[first + activeList[j + 12]].group < 0) { /* the voice pool is larger than L2 in dense passages and visited in list order */
            const char *ahead = (const char *)&audioEngine.soundFont->voices[first + activeList[j + 12]];
            __builtin_prefetch(ahead, 1);
            __builtin_prefetch(ahead + 64, 1);
            __builtin_prefetch(&audioEngine.voiceTiming[first + activeList[j + 12]], 1);
        }
        int vi = first + activeList[j];
        if (audioEngine.voiceLoop[vi].group < 0) { /* otherwise its group is rendered instead */
            struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
            if (!voiceIsUneventful(&audioEngine.voiceTiming[vi]) || voice->playingPreset == -1) {
                rest[numRest++] = activeList[j];
            } else {
                pending[numPending] = activeList[j];
                voices[numPending++] = voice;
            }
        }
        if (numPending == TSF_STEADY || (j == count - 1 && numPending > 0)) {
            for (int i = numPending; i < TSF_STEADY; i++) {
                voices[i] = voices[0];
            }
            int done = tsf_bus_add_steady(audioEngine.soundFont, lanes, voices, (1 << numPending) - 1, frames);
            for (int i = 0; i < numPending; i++) {
                vi = first + pending[i];
                if (!(done & (1 << i))) {
                    rest[numRest++] = pending[i];
                } else if ((int32_t)(audioEngine.renderSerial - audioEngine.voiceLoop[vi].retryAt) >= 0) {
                    loopTryMerge(key, vi, loopBudget);
                }
            }
            numPending = 0;
        }
    }
    return numRest;
}
#endif

/* Renders work items from an already claimed one on, mixing into out; returns the number of items done. */
static int renderWorkerKeys(int workerId, int workIdx, float *outL, float *outR) {
    float *mono = audioEngine.monoBuf[workerId];
    int frames = audioEngine.renderFrames;
    struct tsf_lanes *lanes = &voiceLanes[workerId];
    flushDenormalsToZero();

    int numDone = 0;
    uint64_t ticket;
    for (; workIdx >= 0; workIdx = claimWork(&ticket)) {
        numDone++;
        RenderWorkItem *item = &audioEngine.workItems[workIdx];
        int key = item->key;
        if (item->advance) {
            advanceKeyNotes(key);
            audioEngine.keyReclaimed[key] = 0;
            item->end = audioEngine.activeVoiceCount[key];
            if (item->end == 0) {
                keyBanks[key].count = 0;
                loopClearKey(key);
                stampRenderKey(workerId, key);
                continue;
            }
        }
        if (item->begin == 0) {
            stampRenderKey(workerId, key);
            if (item->end == 0) {
                continue;
            }
        }
        int first = key * audioEngine.voicesPerKey;
        const int *activeList = audioEngine.activeVoiceList[key];
        const NoteKick *keyKicks = audioEngine.kicks[key];

        int useKeyDsp = 0;
        if (item->singleOwner) {
            int merged = audioEngine.keyMergedCount[key];
            if (merged > 0) {
                float target = 0.25f + 0.18f * log2f((float)(merged + 1));
                if (target > 1.0f) target = 1.0f;
                if (target > audioEngine.keySpreadTarget[key]) {
                    audioEngine.keySpreadTarget[key] = target;
                }
            }
            useKeyDsp = audioEngine.keySpread[key] > 0.001f ||
                        audioEngine.keySpreadTarget[key] > 0.f ||
                        audioEngine.transEnv[key] > 1e-5f ||
                        audioEngine.numExciterHits[key] > 0;
        }

        float *dstL = useKeyDsp ? audioEngine.keyBufL[workerId] : outL;
        float *dstR = useKeyDsp ? audioEngine.keyBufR[workerId] : outR;
        if (useKeyDsp) {
            tsf_lanes_flush(lanes, outL, outR); /* lanes left over from keys that mix straight into the output */
            memset(dstL, 0, (size_t)frames * sizeof(float));
            memset(dstR, 0, (size_t)frames * sizeof(float));
        }

        float curPanL = -1.f;
        float curPanR = -1.f;
        int monoDirty = 0;

        /* A key split between threads does not collect for its bank, but the first part lets it ring out. */
        struct tsf_bank *bank = item->begin == 0 ? &keyBanks[key] : NULL;
        if (bank) {
            int collect = audioEngine.dense && item->singleOwner && item->end >= BANK_KEY_VOICES;
            tsf_bank_begin(lanes, bank, frames, audioEngine.soundFont->outSampleRate, (TSF_BOOL)collect, (tsf_u64)audioEngine.sampleClock);
            if (!audioEngine.splitKeys) {
                loopTendKey(key);
            }
            loopRenderKey(key, lanes, frames, dstL, dstR);
        }
        int loopBudget = LOOP_BUDGET;
        int begin = item->begin;
        int end = item->end;
#if defined(TSF_HAVE_LANES)
        int rest[2 * MAXL * MAXR + 64];
        if (lanes->bank && tsf_has_avx2 > 0 && !audioEngine.soundFont->floatSamples && audioEngine.soundFont->outSampleRate >= 40000.f &&
            frames <= TSF_LANES_MAXN && frames % TSF_LANES_FX == 0) {
            end = renderSteadyVoices(key, lanes, activeList, end, frames, &loopBudget, rest);
            activeList = rest;
        }
#endif
        for (int j = begin; j < end; j++) {
#if defined(__GNUC__) || defined(__clang__)
            if (j + 4 < end && audioEngine.voiceLoop[first + activeList[j + 4]].group < 0) { /* the voice pool is larger than L2 in dense passages and visited in list order */
                int ahead = first + activeList[j + 4];
                for (size_t line = 0; line < offsetof(struct tsf_voice, playingKey); line += 64) {
                    __builtin_prefetch((const char *)&audioEngine.soundFont->voices[ahead] + line, 1);
                }
                __builtin_prefetch(&audioEngine.voiceTiming[ahead], 1);
            }
#endif
            int vi = first + activeList[j];
            if (audioEngine.voiceLoop[vi].group >= 0) {
                continue; /* its group is rendered instead */
            }
            struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
            if (voice->playingPreset == -1) {
                continue;
            }
            VoiceTiming *vt = &audioEngine.voiceTiming[vi];
            if (vt->startOffset >= frames && vt->retrigHead < 0) { /* starts in a later block: only moves its offsets */
                renderVoiceWithEvents(workerId, key, voice, vt, keyKicks, mono, dstL, dstR, frames, curPanL, curPanR);
                continue;
            }
            if (renderVoiceInLanes(key, vi, lanes, frames, dstL, dstR, &loopBudget)) {
                continue;
            }
            float pL = voice->panFactorLeft;
            float pR = voice->panFactorRight;
            if (monoDirty && (pL != curPanL || pR != curPanR)) {
                mixMonoPanned(mono, dstL, dstR, frames, curPanL, curPanR);
                monoDirty = 0;
            }
            if (!monoDirty) {
                memset(mono, 0, (size_t)frames * sizeof(float));
                curPanL = pL;
                curPanR = pR;
                monoDirty = 1;
            }
            renderVoiceWithEvents(workerId, key, voice, vt, keyKicks, mono, dstL, dstR, frames, curPanL, curPanR);
            syncVoiceOwner(vi);
        }

        if (bank) {
            tsf_bank_end(lanes, bank, dstL, dstR);
        }
        if (monoDirty) {
            mixMonoPanned(mono, dstL, dstR, frames, curPanL, curPanR);
        }
        if (useKeyDsp) {
            tsf_lanes_flush(lanes, dstL, dstR);
            applyKeyCoalesceDsp(key, dstL, dstR, outL, outR, frames);
        }
    }
    tsf_lanes_flush(lanes, outL, outR);
    return numDone;
}

static int audioWorkerThread(void *arg) {
    int workerIdx = (int)(intptr_t)arg;
    int workerId = workerIdx + 1;
    for (;;) {
        SDL_SemWait(audioEngine.workerGo[workerIdx]);
        if (atomic_load(&audioEngine.quitFlag)) {
            break;
        }
        uint64_t ticket;
        int workIdx = claimWork(&ticket);
        if (workIdx < 0) {
            continue; /* the others were faster; nobody is waiting for this worker */
        }
        int numDone;
        if (ticket & WORK_INGEST) {
            numDone = runParallelIngest(workIdx);
        } else if (ticket & WORK_STAMP) {
            numDone = stampOutputJobs(workerId, workIdx);
        } else {
            memset(audioEngine.accL[workerId], 0, (size_t)audioEngine.renderFrames * sizeof(float));
            memset(audioEngine.accR[workerId], 0, (size_t)audioEngine.renderFrames * sizeof(float));
            numDone = renderWorkerKeys(workerId, workIdx, audioEngine.accL[workerId], audioEngine.accR[workerId]);
            audioEngine.workerMixed[workerId] = 1;
        }
        if (reportWork(ticket, numDone)) {
            SDL_SemPost(audioEngine.workerDone);
        }
    }
    return 0;
}

static void drainSpilledCrossfadeTails(int frames) {
    for (int t = 0; t <= audioEngine.numWorkers; t++) {
        int len = audioEngine.tailLen[t];
        if (len == 0) {
            continue;
        }
        int take = len < frames ? len : frames;
        for (int i = 0; i < take; i++) {
            audioEngine.accL[0][i] += audioEngine.tailL[t][i];
            audioEngine.accR[0][i] += audioEngine.tailR[t][i];
        }
        int remain = len - take;
        if (remain > 0) {
            memmove(audioEngine.tailL[t], audioEngine.tailL[t] + take, (size_t)remain * sizeof(float));
            memmove(audioEngine.tailR[t], audioEngine.tailR[t] + take, (size_t)remain * sizeof(float));
            memset(audioEngine.tailL[t] + remain, 0, (size_t)take * sizeof(float));
            memset(audioEngine.tailR[t] + remain, 0, (size_t)take * sizeof(float));
        } else {
            memset(audioEngine.tailL[t], 0, (size_t)len * sizeof(float));
            memset(audioEngine.tailR[t], 0, (size_t)len * sizeof(float));
        }
        audioEngine.tailLen[t] = remain;
    }
}

/* Dense passages: filters may lag a moving cutoff slightly (exposed high notes would get faint extra tones from that), and
 * released voices end at a higher gain. Most voices of a dense passage are release tails far below the rest, so there they
 * may end earlier. N uncorrelated tails add up like sqrt(N); the floor keeps their sum a fixed distance below the current mix.
 * Sparse passages are left alone: there it can be heard, and costs nothing. */
static void updateDensePrecision(int totalVoices) {
    float floorDb = (float)APLUS_RELEASE_DB_THRESH;
    audioEngine.dense = totalVoices > DENSE_FROM;
    tsf_lanesCents = audioEngine.dense ? DENSE_FILTER_CENTS : 0.f;
    if (audioEngine.dense && audioEngine.mixLevel > 0.f) {
        float density = log2f(totalVoices / DENSE_FROM) / log2f(DENSE_FULL / DENSE_FROM);
        float byDensity = floorDb + (RELEASE_DB_DENSE - floorDb) * (density < 1.f ? density : 1.f);
        float byLevel = 20.f * log10f(RELEASE_MASK * audioEngine.mixLevel / sqrtf((float)totalVoices));
        float raised = byDensity < byLevel ? byDensity : byLevel;
        raised = floorf(raised * 2.f) * 0.5f; /* steps, so that rounding differences between runs do not matter */
        if (raised > floorDb) {
            floorDb = raised;
        }
    }
    tsf_releaseKill = powf(10.f, floorDb / 20.f);
}

static void renderAllVoices(float *outStereo, int frames) {
    int totalVoices = 0;
    int activeKeys = 0;
    int notesPending = 0;
    audioEngine.numWorkItems = 0;
    audioEngine.renderFrames = frames;
    audioEngine.renderSerial++;

    for (int key = 0; key < 128; key++) {
        if (audioEngine.keyNotesPending[key]) { /* voices as of the last block; finished ones are returned with the notes */
            totalVoices += audioEngine.activeVoiceCount[key];
            notesPending = 1;
            continue;
        }
        if (!audioEngine.keyReclaimed[key]) {
            reclaimKeyVoices(key);
        }
        audioEngine.keyReclaimed[key] = 0;
        int count = audioEngine.activeVoiceCount[key];
        if (count == 0) {
            keyBanks[key].count = 0;
            loopClearKey(key);
        } else {
            totalVoices += count;
            activeKeys++;
        }
    }
    int stamped = stampSounding();
    totalVoices += stamped;

    int splitKeys = (audioEngine.numWorkers > 0 && !notesPending && activeKeys < SPLIT_KEYS_BELOW);
    audioEngine.splitKeys = splitKeys;
    for (int key = 0; key < 128; key++) {
        int count = audioEngine.activeVoiceCount[key];
        int advance = audioEngine.keyNotesPending[key];
        audioEngine.keyNotesPending[key] = 0;
        int stampWeight = stampKeyWeight(key);
        if (count == 0 && !advance && !stampWeight && !stamps.keys[key].numNotes) {
            continue;
        }
        if (splitKeys) {
            loopTendKey(key); /* otherwise done by the thread that renders the key */
        }
        if (!splitKeys || count <= VCHUNK) {
            audioEngine.workItems[audioEngine.numWorkItems++] = (RenderWorkItem){ .key = key, .begin = 0, .end = count, .advance = advance, .weight = count + stampWeight, .singleOwner = 1 };
            continue;
        }
        int maxWork = MAXWORKITEMS - 1 - (127 - key);
        for (int b = 0; b < count; b += VCHUNK) {
            int e = b + VCHUNK;
            if (e > count || audioEngine.numWorkItems >= maxWork) {
                e = count;
            }
            audioEngine.workItems[audioEngine.numWorkItems++] = (RenderWorkItem){ .key = key, .begin = b, .end = e, .weight = e - b };
            if (e == count) {
                break;
            }
        }
    }

    /* Heaviest items first, so that no worker is left alone with a long key at the end of the block. */
    for (int i = 1; i < audioEngine.numWorkItems && !splitKeys; i++) {
        RenderWorkItem item = audioEngine.workItems[i];
        int j = i;
        for (; j > 0 && audioEngine.workItems[j - 1].weight < item.weight; j--) {
            audioEngine.workItems[j] = audioEngine.workItems[j - 1];
        }
        audioEngine.workItems[j] = item;
    }

    atomic_store(&audioEngine.statActiveVoices, totalVoices - stamped);
    atomic_store(&audioEngine.statStampedNotes, stamped);
    updateDensePrecision(totalVoices);
    memset(audioEngine.accL[0], 0, (size_t)frames * sizeof(float));
    memset(audioEngine.accR[0], 0, (size_t)frames * sizeof(float));
    drainSpilledCrossfadeTails(frames);

    if (audioEngine.numWorkItems > 0) {
        publishWork(0, audioEngine.numWorkItems, totalVoices >= PAR_MIN ? totalVoices / VOICES_PER_HELPER : 0);
        uint64_t ticket;
        int numDone = renderWorkerKeys(0, claimWork(&ticket), audioEngine.accL[0], audioEngine.accR[0]);
        if (!reportWork(ticket, numDone)) {
            SDL_SemWait(audioEngine.workerDone);
        }
        for (int t = 1; t <= audioEngine.numWorkers; t++) {
            if (!audioEngine.workerMixed[t]) {
                continue;
            }
            audioEngine.workerMixed[t] = 0;
            const float *al = audioEngine.accL[t];
            const float *ar = audioEngine.accR[t];
            for (int i = 0; i < frames; i++) {
                audioEngine.accL[0][i] += al[i];
                audioEngine.accR[0][i] += ar[i];
            }
        }
    }

    stampFinishBlock(audioEngine.accL[0], audioEngine.accR[0], frames);
    const float *outL = audioEngine.accL[0];
    const float *outR = audioEngine.accR[0];
    float energy = 0.f;
    for (int i = 0; i < frames; i++) {
        outStereo[i * 2] = outL[i];
        outStereo[i * 2 + 1] = outR[i];
        energy += outL[i] * outL[i] + outR[i] * outR[i];
    }
    float level = sqrtf(energy / (2.f * frames));
    float rise = frames / (0.1f * RATE); /* 100 ms */
    audioEngine.mixLevel = level < audioEngine.mixLevel ? level : audioEngine.mixLevel + (level - audioEngine.mixLevel) * rise;
}

/* Built-in fallback oscillator bank used when no SoundFont is loaded. */
static void renderFallbackSynth(float *mixMono, int frames) {
    float fastDecay = audioEngine.synthDecayFast;
    for (int key = 0; key < 128; key++) {
        float amp = audioEngine.synthAmp[key];
        int numKicks = audioEngine.numKicks[key];
        int kickIdx = 0;
        const NoteKick *kicks = audioEngine.kicks[key];
        if (amp < 0.0002f && numKicks == 0) {
            audioEngine.synthAmp[key] = 0.f;
            continue;
        }
        const ChannelState *ch = &audioEngine.channels[audioEngine.fallbackKeyChannel[key] & 15];
        float step = audioEngine.synthPhaseStep[key];
        float phase = audioEngine.synthPhase[key];
        if (ch->pitchSemis != 0.f) {
            step *= powf(2.f, ch->pitchSemis / 12.f);
        }

        double heldUntil = audioEngine.keyHeldUntilSec[key];
        int sustainFrames;
        if (audioEngine.liveKeyOn[key] || ch->sustain) {
            sustainFrames = frames;
        } else if (!(audioEngine.playing && audioEngine.song)) {
            sustainFrames = 0;
        } else if (heldUntil > audioEngine.blockEndPos) {
            sustainFrames = frames;
        } else if (heldUntil > audioEngine.blockStartPos) {
            sustainFrames = blockSampleOffset(heldUntil);
        } else {
            sustainFrames = 0;
        }

        float slowDecay = audioEngine.synthDecaySlow[key];
        float keyGain = audioEngine.synthKeyGain[key];
        for (int i = 0; i < frames; i++) {
            for (; kickIdx < numKicks && kicks[kickIdx].offset <= i; kickIdx++) {
                if (amp < 0.0002f) {
                    phase = 0.f;
                }
                float ka = kicks[kickIdx].amp;
                amp = sqrtf(amp * amp + ka * ka);
                if (amp > 0.18f * GMAX) {
                    amp = 0.18f * GMAX;
                }
            }
            mixMono[i] += fallbackWaveTable[(int)phase & 2047] * amp * keyGain;
            phase += step;
            if (phase >= 2048.f) {
                phase -= 2048.f;
            }
            amp *= (i < sustainFrames) ? slowDecay : fastDecay;
        }
        audioEngine.synthPhase[key] = phase;
        audioEngine.synthAmp[key] = amp;
    }
}

/* Apply master volume followed by the lookahead peak limiter. */
static void applyOutputLimiter(float *stereo, int frames) {
    const float thresh = LIM_THRESH;
    const float fixedRel = 1.0f / (LIM_REL_MS * 0.001f * (float)RATE);
    const float fastRel = 1.0f / (LIM_REL_FAST_MS * 0.001f * (float)RATE);
    const float slowRel = 1.0f / (LIM_REL_SLOW_MS * 0.001f * (float)RATE);
    const float depthCoeff = 1.0f / (LIM_DEPTH_MS * 0.001f * (float)RATE);
    (void)fixedRel;
    (void)fastRel;
    (void)slowRel;
    (void)depthCoeff;

    for (int i = 0; i < frames; i++) {
        float l = stereo[i * 2] * audioSettings.volume;
        float r = stereo[i * 2 + 1] * audioSettings.volume;
        if (audioEngine.bypassLimiter) {
            stereo[i * 2] = l;
            stereo[i * 2 + 1] = r;
            continue;
        }

        float peak = fmaxf(fabsf(l), fabsf(r));
        float needed = peak > thresh ? thresh / peak : 1.f;
        audioEngine.limNeed[audioEngine.limNeedIdx] = needed;
        audioEngine.limNeedIdx = (audioEngine.limNeedIdx == LA) ? 0 : (audioEngine.limNeedIdx + 1);

        float minNeeded = 1.f;
        for (int k = 0; k <= LA; k++) {
            if (audioEngine.limNeed[k] < minNeeded) {
                minNeeded = audioEngine.limNeed[k];
            }
        }

#if LIM_ADAPT
        audioEngine.limDepth += ((1.f - audioEngine.limGain) - audioEngine.limDepth) * depthCoeff;
        float weight = audioEngine.limDepth * (1.f / LIM_DEPTH_FULL);
        if (weight > 1.f) {
            weight = 1.f;
        }
        float relax = audioEngine.limGain + (1.f - audioEngine.limGain) * (fastRel + (slowRel - fastRel) * weight);
#else
        float relax = audioEngine.limGain + (1.f - audioEngine.limGain) * fixedRel;
#endif

        audioEngine.limGain = minNeeded < relax ? minNeeded : relax;
        audioEngine.limGainSum += audioEngine.limGain - audioEngine.limGainHist[audioEngine.limGainIdx];
        audioEngine.limGainHist[audioEngine.limGainIdx] = audioEngine.limGain;
        audioEngine.limGainIdx = (audioEngine.limGainIdx == LA - 1) ? 0 : (audioEngine.limGainIdx + 1);

        float smoothedGain = (float)(audioEngine.limGainSum / LA);
        float dlyL = audioEngine.limDelay[audioEngine.limDelayIdx][0];
        float dlyR = audioEngine.limDelay[audioEngine.limDelayIdx][1];
        audioEngine.limDelay[audioEngine.limDelayIdx][0] = l;
        audioEngine.limDelay[audioEngine.limDelayIdx][1] = r;
        audioEngine.limDelayIdx = (audioEngine.limDelayIdx == LA - 1) ? 0 : (audioEngine.limDelayIdx + 1);

        stereo[i * 2] = dlyL * smoothedGain;
        stereo[i * 2 + 1] = dlyR * smoothedGain;
    }
}

#ifdef AUDIO_BURN_US
/* Test hook: busy-wait per block to emulate a slower CPU. */
static void simulateCpuLoad(void) {
    Uint64 start = SDL_GetPerformanceCounter();
    Uint64 freq = SDL_GetPerformanceFrequency();
    while ((SDL_GetPerformanceCounter() - start) * 1000000 / freq < AUDIO_BURN_US) {
    }
}
#endif

static void renderAudioBlock(float *outStereo, int frames) {
    audioEngine.blockFrames = frames;
#ifdef AUDIO_BURN_US
    if (audioEngine.engineThread && audioEngine.playing) {
        simulateCpuLoad();
    }
#endif

    if (!audioEngine.playing || !audioEngine.song || frames != STAMP_N) {
        stampStop();
    }
    if (audioEngine.playing && audioEngine.song) {
        advanceSongBlock(frames);
    } else {
        memset(audioEngine.numKicks, 0, sizeof audioEngine.numKicks);
        memset(audioEngine.numRetrigs, 0, sizeof audioEngine.numRetrigs);
        memset(audioEngine.numExciterHits, 0, sizeof audioEngine.numExciterHits);
        if (audioEngine.soundFont && audioEngine.voicesPerKey) {
            for (int k = 0; k < 128; k++) {
                if (audioEngine.keyRings[k].count > 0) {
                    tendKeySlots(k, 0.0, 1);
                }
            }
        }
    }

    if (audioEngine.soundFont && audioEngine.voicesPerKey) {
        renderAllVoices(outStereo, frames);
    } else {
        float mix[BLOCK] = {0};
        renderFallbackSynth(mix, frames);
        for (int i = 0; i < frames; i++) {
            if (i == audioEngine.drumPendingAt && audioEngine.drumPending > audioEngine.drumAmp) {
                audioEngine.drumAmp = audioEngine.drumPending;
            }
            if (audioEngine.drumAmp > 0.0002f) {
                audioEngine.rngState ^= audioEngine.rngState << 13;
                audioEngine.rngState ^= audioEngine.rngState >> 17;
                audioEngine.rngState ^= audioEngine.rngState << 5;
                mix[i] += ((audioEngine.rngState & 0xFFFF) / 32768.f - 1.f) * audioEngine.drumAmp;
                audioEngine.drumAmp *= 0.996f;
            }
            outStereo[i * 2] = outStereo[i * 2 + 1] = mix[i];
        }
    }

    applyOutputLimiter(outStereo, frames);
    audioEngine.sampleClock += frames;
}

#endif /* APLUS_AUDIO_RENDER_H */
