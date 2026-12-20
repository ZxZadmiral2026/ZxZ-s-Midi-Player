/* audio_render.h - Voice rendering, per-key coalesce DSP, fallback synth, and peak limiter. */
#ifndef APLUS_AUDIO_RENDER_H
#define APLUS_AUDIO_RENDER_H

#include "audio_config.h"
#include "audio_pool.h"
#include "audio_steal.h"

static void fadeVoiceOut(struct tsf_voice *voice, int fadeSamples) {
    float sec = (float)(fadeSamples < 24 ? 24 : fadeSamples) / (float)RATE;
    voice->ampenv.parameters.release = sec;
    tsf_voice_envelope_nextsegment(&voice->ampenv, TSF_SEGMENT_SUSTAIN, audioEngine.soundFont->outSampleRate);
    voice->modenv.parameters.release = sec;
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
    const ChannelState *ch = &audioEngine.channels[voice->playingChannel & 15];
    vt->baseGainDB += dGainDB;
    voice->noteGainDB = vt->baseGainDB + ch->gainDB;
    voice->noteGain = (ch->gain > 1e-6f) ? tsf_decibelsToGain(voice->noteGainDB) : 0.f;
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
        float pL = voice->panFactorLeft;
        float pR = voice->panFactorRight;
        for (int i = 0; i < chunk; i++) {
            outL[start + i] += temp[i] * pL;
            outR[start + i] += temp[i] * pR;
        }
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
        renderVoiceSpan(voice, mono, outL, outR, cur, blockFrames - cur, useStereo);
    }
}

static inline void flushMonoPanBuffer(const float *mono, float *outL, float *outR,
                                      int frames, float panL, float panR) {
    for (int i = 0; i < frames; i++) {
        float m = mono[i];
        outL[i] += m * panL;
        outR[i] += m * panR;
    }
}

/* Per-key post-pass when notes were coalesced/kicked:
 *  1. 1-pole high-pass transient exciter for crisp re-strike sensation.
 *  2. Mid/side Haas stereo decorrelator (+side L, -side R -> zero mono cancellation). */
static void applyKeyCoalesceDsp(int key, const float *keyL, const float *keyR,
                                float *outL, float *outR, int frames) {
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

#if defined(TSF_HAVE_LANES)
_Static_assert(BLOCK <= TSF_LANES_MAXN, "TSF_LANES_MAXN must cover the longest block");
static struct tsf_lanes voiceLanes[MAXWORK + 1];
#endif

/* Renders work items from an already claimed one on, mixing into out; returns the number of items done. */
static int renderWorkerKeys(int workerId, int workIdx, float *outL, float *outR) {
    float *mono = audioEngine.monoBuf[workerId];
    int frames = audioEngine.renderFrames;
#if defined(TSF_HAVE_LANES)
    struct tsf_lanes *lanes = &voiceLanes[workerId];
#endif

    int numDone = 0;
    uint64_t ticket;
    for (; workIdx >= 0; workIdx = claimWork(&ticket)) {
        numDone++;
        const RenderWorkItem *item = &audioEngine.workItems[workIdx];
        int key = item->key;
        struct tsf_voice *base = audioEngine.soundFont->voices + (size_t)key * audioEngine.voicesPerKey;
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
            useKeyDsp = (audioEngine.keySpread[key] > 0.001f ||
                         audioEngine.keySpreadTarget[key] > 0.f ||
                         audioEngine.transEnv[key] > 1e-5f ||
                         audioEngine.numExciterHits[key] > 0) &&
                        audioEngine.effKeyDsp;
        }

        float *dstL = useKeyDsp ? audioEngine.keyBufL[workerId] : outL;
        float *dstR = useKeyDsp ? audioEngine.keyBufR[workerId] : outR;
        if (useKeyDsp) {
#if defined(TSF_HAVE_LANES)
            tsf_lanes_flush(lanes, outL, outR); /* lanes left over from keys that mix straight into the output */
#endif
            memset(dstL, 0, (size_t)frames * sizeof(float));
            memset(dstR, 0, (size_t)frames * sizeof(float));
        }

        float curPanL = -1.f;
        float curPanR = -1.f;
        int monoDirty = 0;

        for (int j = item->begin; j < item->end; j++) {
#if defined(__GNUC__) || defined(__clang__)
            if (j + 4 < item->end) { /* the voice pool is larger than L2 in dense passages and visited in list order */
                const char *next = (const char *)(base + activeList[j + 4]);
                for (size_t line = 0; line < sizeof(struct tsf_voice); line += 64) {
                    __builtin_prefetch(next + line, 1);
                }
                next = (const char *)&audioEngine.voiceTiming[(base - audioEngine.soundFont->voices) + activeList[j + 4]];
                __builtin_prefetch(next, 1);
                __builtin_prefetch(next + 64, 1);
            }
#endif
            struct tsf_voice *voice = base + activeList[j];
            if (voice->playingPreset == -1) {
                continue;
            }
            VoiceTiming *vt = &audioEngine.voiceTiming[voice - audioEngine.soundFont->voices];
            if (vt->startOffset >= frames && vt->retrigHead < 0) {
                renderVoiceWithEvents(workerId, key, voice, vt, keyKicks, mono, dstL, dstR, frames, curPanL, curPanR);
                continue;
            }
#if defined(TSF_HAVE_LANES)
            /* No event inside this block (nearly every voice in dense passages): render it side by side with others. */
            if (vt->retrigHead < 0 && vt->stopOffset < 0 && vt->kickCount == 0 &&
                tsf_lanes_add(audioEngine.soundFont, lanes, voice, vt->startOffset, frames, dstL, dstR)) {
                vt->fresh = 0;
                vt->startOffset = 0;
                if (lanes->count == TSF_LANES) {
                    tsf_lanes_flush(lanes, dstL, dstR);
                }
                continue;
            }
#endif
            float pL = voice->panFactorLeft;
            float pR = voice->panFactorRight;
            if (monoDirty && (pL != curPanL || pR != curPanR)) {
                flushMonoPanBuffer(mono, dstL, dstR, frames, curPanL, curPanR);
                monoDirty = 0;
            }
            if (!monoDirty) {
                memset(mono, 0, (size_t)frames * sizeof(float));
                curPanL = pL;
                curPanR = pR;
                monoDirty = 1;
            }
            renderVoiceWithEvents(workerId, key, voice, vt, keyKicks, mono, dstL, dstR, frames, curPanL, curPanR);
        }

        if (monoDirty) {
            flushMonoPanBuffer(mono, dstL, dstR, frames, curPanL, curPanR);
        }
        if (useKeyDsp) {
#if defined(TSF_HAVE_LANES)
            tsf_lanes_flush(lanes, dstL, dstR);
#endif
            applyKeyCoalesceDsp(key, dstL, dstR, outL, outR, frames);
        }
    }
#if defined(TSF_HAVE_LANES)
    tsf_lanes_flush(lanes, outL, outR);
#endif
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

static void renderAllVoices(float *outStereo, int frames) {
    int totalVoices = 0;
    int activeKeys = 0;
    audioEngine.numWorkItems = 0;
    audioEngine.renderFrames = frames;

    for (int key = 0; key < 128; key++) {
        reclaimKeyVoices(key);
        int count = audioEngine.activeVoiceCount[key];
        if (count > 0) {
            totalVoices += count;
            activeKeys++;
        }
    }

    int splitKeys = (audioEngine.numWorkers > 0 && activeKeys < SPLIT_KEYS_BELOW);
    for (int key = 0; key < 128; key++) {
        int count = audioEngine.activeVoiceCount[key];
        if (count == 0) {
            continue;
        }
        if (!splitKeys || count <= VCHUNK) {
            audioEngine.workItems[audioEngine.numWorkItems++] = (RenderWorkItem){ key, 0, count, 1 };
            continue;
        }
        int maxWork = MAXWORKITEMS - 1 - (127 - key);
        for (int b = 0; b < count; b += VCHUNK) {
            int e = b + VCHUNK;
            if (e > count || audioEngine.numWorkItems >= maxWork) {
                e = count;
            }
            audioEngine.workItems[audioEngine.numWorkItems++] = (RenderWorkItem){ key, b, e, 0 };
            if (e == count) {
                break;
            }
        }
    }

    /* Heaviest items first, so that no worker is left alone with a long key at the end of the block. */
    for (int i = 1; i < audioEngine.numWorkItems && !splitKeys; i++) {
        RenderWorkItem item = audioEngine.workItems[i];
        int j = i;
        for (; j > 0 && audioEngine.workItems[j - 1].end - audioEngine.workItems[j - 1].begin < item.end - item.begin; j--) {
            audioEngine.workItems[j] = audioEngine.workItems[j - 1];
        }
        audioEngine.workItems[j] = item;
    }

    atomic_store(&audioEngine.statActiveVoices, totalVoices);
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

    const float *outL = audioEngine.accL[0];
    const float *outR = audioEngine.accR[0];
    for (int i = 0; i < frames; i++) {
        outStereo[i * 2] = outL[i];
        outStereo[i * 2 + 1] = outR[i];
    }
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
