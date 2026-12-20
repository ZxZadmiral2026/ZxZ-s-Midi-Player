/* audio_steal.h - Voice stealing min-heap, coalescing, retriggers, and per-block note ingestion. */
#ifndef APLUS_AUDIO_STEAL_H
#define APLUS_AUDIO_STEAL_H

#include "audio_config.h"
#include "audio_midi.h"
#include "audio_pool.h"

static inline int blockSampleOffset(double sec) {
    double offset = (sec - audioEngine.blockStartPos) * RATE / audioEngine.blockSpeed + 0.5;
    if (offset <= 0.0) {
        return 0;
    }
    if (offset >= audioEngine.blockFrames) {
        return audioEngine.blockFrames - 1;
    }
    return (int)offset;
}

static float regionRemainingEnergy(const struct tsf_voice *voice) {
    if (!audioEngine.presets || voice->playingPreset < 0 || voice->playingPreset >= audioEngine.numPresets) {
        return 1.f;
    }
    const PresetCache *cache = &audioEngine.presets[voice->playingPreset];
    if (!cache->remainEnergy) {
        return 1.f;
    }
    int regIdx = (int)(voice->region - audioEngine.soundFont->presets[voice->playingPreset].regions);
    if (regIdx < 0 || regIdx >= cache->numRegions) {
        return 1.f;
    }
    const struct tsf_region *rg = voice->region;
    if (rg->loop_mode != TSF_LOOPMODE_NONE && rg->loop_start < rg->loop_end) {
        return 1.f;
    }
    const float *energy = cache->remainEnergy[regIdx];
    if (!energy) {
        return 1.f;
    }
    unsigned len = rg->end > rg->offset ? rg->end - rg->offset : 0;
    double pos = voice->sourceSamplePosition - rg->offset;
    if (pos < 0.0) {
        pos = 0.0;
    }
    unsigned chunk = (unsigned)(pos / REMAIN_CHUNK_SAMPLES);
    if (chunk > len / REMAIN_CHUNK_SAMPLES + 1) {
        chunk = len / REMAIN_CHUNK_SAMPLES + 1;
    }
    return energy[chunk];
}

/* Perceptual remaining loudness across all valid regions of a slot. */
static float computeSlotLevel(VoiceSlot *slot) {
    if (slot->levelBlock == (int)audioEngine.blockSerial) {
        return slot->cachedLevel;
    }
    float best = 0.f;
    for (int i = 0; i < slot->numVoices; i++) {
        if (!slotVoiceValid(slot, i)) {
            continue;
        }
        int vi = slot->voiceIndices[i];
        const struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
        float env;
        if (audioEngine.voiceTiming[vi].fresh) {
            env = 1.f;
        } else if (!slot->isReleasing && voice->ampenv.segment <= TSF_SEGMENT_ATTACK) {
            env = 1.f;
        } else {
            env = voice->ampenv.level;
        }
        int isLooped = (voice->region->loop_mode != TSF_LOOPMODE_NONE &&
                        voice->region->loop_start < voice->region->loop_end);
        float rem = isLooped ? (slot->isReleasing ? 0.5f : 1.f) : sqrtf(regionRemainingEnergy(voice));
        float level = audioEngine.voiceTiming[vi].scale * env * rem;
        if (level > best) {
            best = level;
        }
    }
    slot->cachedLevel = best;
    slot->levelBlock = (int)audioEngine.blockSerial;
    return best;
}

/* Priority for stealing (lower = stolen first).
 * Voices younger than 20 ms are ranked only by sample-clock facts (startAmp and age)
 * rather than block-boundary envelope samples, keeping fast runs block-size independent. */
static inline float computeSlotPriority(VoiceSlot *slot) {
    long long age = audioEngine.sampleClock + audioEngine.blockFrames - slot->startClock;
    if (age < 0) {
        age = 0;
    }
    float level = (age < 960) ? slot->startAmp : computeSlotLevel(slot);
    if (slot->isReleasing) {
        level *= 0.25f;
    }
    return level * (1.f + 1.f / (1.f + (float)age * (1.f / 240.f)));
}

/* Binary min-heap over KeyVoiceRing slots (used when STEAL == 1). */
static inline void keyRingSwapHeap(KeyVoiceRing *ring, int a, int b) {
    uint16_t slotA = ring->heap[a];
    uint16_t slotB = ring->heap[b];
    ring->heap[a] = slotB;
    ring->heap[b] = slotA;
    ring->heapPos[slotB] = (uint16_t)a;
    ring->heapPos[slotA] = (uint16_t)b;
}

static void keyRingSiftUp(KeyVoiceRing *ring, int idx) {
    float prio = computeSlotPriority(&ring->slots[ring->heap[idx]]);
    while (idx > 0) {
        int parent = (idx - 1) >> 1;
        if (computeSlotPriority(&ring->slots[ring->heap[parent]]) <= prio) {
            break;
        }
        keyRingSwapHeap(ring, idx, parent);
        idx = parent;
    }
}

static void keyRingSiftDown(KeyVoiceRing *ring, int idx) {
    int count = ring->heapLen;
    float prio = computeSlotPriority(&ring->slots[ring->heap[idx]]);
    for (;;) {
        int child = (idx << 1) + 1;
        if (child >= count) {
            break;
        }
        float childPrio = computeSlotPriority(&ring->slots[ring->heap[child]]);
        if (child + 1 < count) {
            float rightPrio = computeSlotPriority(&ring->slots[ring->heap[child + 1]]);
            if (rightPrio < childPrio) {
                childPrio = rightPrio;
                child++;
            }
        }
        if (prio <= childPrio) {
            break;
        }
        keyRingSwapHeap(ring, idx, child);
        idx = child;
    }
}

static void keyRingEnsureHeap(KeyVoiceRing *ring) {
    if (ring->heapBlock == (int)audioEngine.blockSerial && ring->heapLen == ring->count) {
        return;
    }
    ring->heapLen = ring->count;
    ring->heapBlock = (int)audioEngine.blockSerial;
    for (int i = 0; i < ring->count; i++) {
        (void)computeSlotLevel(&ring->slots[i]);
        ring->heap[i] = (uint16_t)i;
        ring->heapPos[i] = (uint16_t)i;
    }
    for (int i = (ring->count >> 1) - 1; i >= 0; i--) {
        keyRingSiftDown(ring, i);
    }
}

static inline void keyRingHeapUpdate(KeyVoiceRing *ring, int slotIdx) {
    if (ring->heapBlock != (int)audioEngine.blockSerial) {
        return;
    }
    int heapIdx = ring->heapPos[slotIdx];
    keyRingSiftUp(ring, heapIdx);
    keyRingSiftDown(ring, ring->heapPos[slotIdx]);
}

static inline void keyRingHeapPush(KeyVoiceRing *ring, int slotIdx) {
    if (ring->heapBlock != (int)audioEngine.blockSerial) {
        return;
    }
    int heapIdx = ring->heapLen++;
    ring->heap[heapIdx] = (uint16_t)slotIdx;
    ring->heapPos[slotIdx] = (uint16_t)heapIdx;
    keyRingSiftUp(ring, heapIdx);
}

static void keyRingSwapRemove(KeyVoiceRing *ring, int pick) {
    if (ring->heapBlock == (int)audioEngine.blockSerial) {
        int heapIdx = ring->heapPos[pick];
        int lastHeap = --ring->heapLen;
        if (heapIdx < lastHeap) {
            ring->heap[heapIdx] = ring->heap[lastHeap];
            ring->heapPos[ring->heap[heapIdx]] = (uint16_t)heapIdx;
            keyRingSiftUp(ring, heapIdx);
            keyRingSiftDown(ring, ring->heapPos[ring->heap[heapIdx]]);
        }
    }
    int tail = --ring->count;
    if (pick != tail) {
        ring->slots[pick] = ring->slots[tail];
        if (ring->heapBlock == (int)audioEngine.blockSerial) {
            int tailHeapPos = ring->heapPos[tail];
            ring->heap[tailHeapPos] = (uint16_t)pick;
            ring->heapPos[pick] = (uint16_t)tailHeapPos;
        }
        if (ring->lastSlotIndex == tail) {
            ring->lastSlotIndex = pick;
        } else if (ring->lastSlotIndex == pick) {
            ring->lastSlotIndex = ring->count - 1;
        }
    } else if (ring->lastSlotIndex == pick) {
        ring->lastSlotIndex = ring->count - 1;
    }
}

static inline VoiceSlot *newestSlotOnKey(int key) {
    KeyVoiceRing *ring = &audioEngine.keyRings[key];
    if (ring->count == 0) {
        return NULL;
    }
#if STEAL == 1
    int idx = (ring->lastSlotIndex >= 0 && ring->lastSlotIndex < ring->count)
                  ? ring->lastSlotIndex
                  : ring->count - 1;
    return &ring->slots[idx];
#else
    return &ring->slots[(ring->head + ring->count - 1) % MAXL];
#endif
}

/* Queue an exact in-block replacement on voice `voiceIdx` (fuses retriggers closer than effRetrigMin). */
static void queueVoiceRetrig(int key, int voiceIdx, int channelIdx, int offset, int velocity,
                             float gain, double advanceSamples, int fadeSamples,
                             const RegionInfo *info, int preReleaseOffset) {
    VoiceTiming *vt = &audioEngine.voiceTiming[voiceIdx];
    if (vt->stopOffset >= 0 && vt->stopOffset >= offset) {
        vt->stopOffset = -1;
        vt->quickFade = 0;
    }
    if (vt->retrigTail >= 0) {
        PendingRetrig *prev = &audioEngine.retrigs[key][vt->retrigTail];
        int queueFull = (audioEngine.numRetrigs[key] >= RMAX);
        int tooClose = (offset >= prev->offset && offset - prev->offset < audioEngine.effRetrigMin);
        if (queueFull || tooClose) {
            float prevAmp = prev->gain * velocityCurve(prev->velocity);
            float newAmp = gain * velocityCurve(velocity);
            float combined = sqrtf(prevAmp * prevAmp + newAmp * newAmp);
            if (velocity > prev->velocity) {
                prev->velocity = velocity;
                prev->info = info;
                prev->channel = channelIdx;
            }
            float prevVelCurve = velocityCurve(prev->velocity);
            float newGain = combined / (prevVelCurve > 0.f ? prevVelCurve : 1.f);
            prev->gain = newGain > GMAX ? GMAX : newGain;
            if (offset > prev->offset && queueFull) {
                prev->offset = offset;
                prev->advanceSamples = advanceSamples;
            }
            audioEngine.keyMergedCount[key]++;
            return;
        }
    } else if (audioEngine.numRetrigs[key] >= RMAX) {
        return;
    }

    int idx = audioEngine.numRetrigs[key]++;
    audioEngine.retrigs[key][idx] = (PendingRetrig){
        .offset           = offset,
        .velocity         = velocity,
        .fadeSamples      = fadeSamples,
        .nextIndex        = -1,
        .channel          = channelIdx,
        .gain             = gain,
        .advanceSamples   = advanceSamples,
        .info             = info,
        .preReleaseOffset = preReleaseOffset
    };
    if (vt->retrigTail >= 0) {
        audioEngine.retrigs[key][vt->retrigTail].nextIndex = idx;
    } else {
        vt->retrigHead = idx;
    }
    vt->retrigTail = idx;
}

/* Proactive overlap reduction: if >= 2 quiet released slots exist, fold the weaker one's RMS energy into the survivor. */
static void fuseQuietReleasedSlots(int key, int effLayers) {
    KeyVoiceRing *ring = &audioEngine.keyRings[key];
    if (ring->count < 2) {
        return;
    }
    int minSlots = effLayers > 4 ? effLayers / 2 : 4;
    if (ring->count < minSlots) {
        return;
    }

    int first = -1;
    int second = -1;
    for (int i = 0; i < ring->count; i++) {
        VoiceSlot *slot = &ring->slots[(ring->head + i) % MAXL];
        if (!slot->isReleasing) {
            continue;
        }
        int isQuiet = 0;
        for (int j = 0; j < slot->numVoices; j++) {
            if (!slotVoiceValid(slot, j)) {
                continue;
            }
            int vi = slot->voiceIndices[j];
            const struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
            if (!audioEngine.voiceTiming[vi].fresh &&
                voice->ampenv.segment == TSF_SEGMENT_RELEASE &&
                voice->ampenv.level < 0.18f) {
                isQuiet = 1;
                break;
            }
        }
        if (!isQuiet) {
            continue;
        }
        if (first < 0) {
            first = i;
        } else {
            second = i;
            break;
        }
    }
    if (first < 0 || second < 0) {
        return;
    }

    VoiceSlot *a = &ring->slots[(ring->head + first) % MAXL];
    VoiceSlot *b = &ring->slots[(ring->head + second) % MAXL];
    float levelA = computeSlotLevel(a);
    float levelB = computeSlotLevel(b);
    if (levelA < levelB) {
        VoiceSlot *tmpSlot = a; a = b; b = tmpSlot;
        int tmpIdx = first; first = second; second = tmpIdx;
        float tmpLvl = levelA; levelA = levelB; levelB = tmpLvl;
    }

    if (levelA > 1e-5f) {
        float ratio = sqrtf(levelA * levelA + levelB * levelB) / levelA;
        if (ratio > 2.f) {
            ratio = 2.f;
        }
        float dGainDB = tsf_gainToDecibels(ratio);
        for (int j = 0; j < a->numVoices; j++) {
            if (!slotVoiceValid(a, j)) {
                continue;
            }
            int vi = a->voiceIndices[j];
            struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
            audioEngine.voiceTiming[vi].baseGainDB += dGainDB;
            voice->noteGainDB = audioEngine.voiceTiming[vi].baseGainDB + audioEngine.channels[a->channel].gainDB;
            voice->noteGain = (audioEngine.channels[a->channel].gain > 1e-6f)
                                  ? tsf_decibelsToGain(voice->noteGainDB)
                                  : 0.f;
            audioEngine.voiceTiming[vi].scale *= ratio;
        }
        a->levelBlock = -1;
#if STEAL == 1
        keyRingHeapUpdate(ring, first);
#endif
    }
    slotQuickFadeNow(b);
    audioEngine.keyMergedCount[key]++;
}

static inline unsigned hashNoteAbs(long long absClock, int key) {
    unsigned h = (unsigned)absClock * 2654435761u ^ (unsigned)key * 40503u;
    h ^= h >> 15;
    h *= 2246822519u;
    h ^= h >> 13;
    return h;
}

static inline int computeMergeWindowSamples(long long absClock, int key) {
    unsigned h = hashNoteAbs(absClock, key);
    return (int)(MERGE_MS * RATE / 1000 * (0.5 + (h & 1023) / 1024.0));
}

static void removeSlotFromRing(KeyVoiceRing *ring, int pick) {
#if STEAL == 1
    keyRingSwapRemove(ring, pick);
#else
    for (int i = pick; i + 1 < ring->count; i++) {
        ring->slots[(ring->head + i) % MAXL] = ring->slots[(ring->head + i + 1) % MAXL];
    }
    ring->count--;
#endif
}

/* Replace a stolen slot in-place with bounded crossfade tails so voice count never overflows. */
static int replaceSlotInPlace(int key, KeyVoiceRing *ring, int pick, VoiceSlot *victim,
                              int channelIdx, int velocity, float endSec, float gain,
                              int delaySamples, double advanceSamples, long long absClock,
                              const RegionInfo **match, int need, int mergedAdd) {
    int replaced = 0;
    /* Queue the replaced note's own release offset inside the retrigger so a second steal
     * in the same block cannot overwrite its release and leave it sustaining (block-rate buzz). */
    int preReleaseOffset = -1;
    double eventTime = audioEngine.blockStartPos + (double)delaySamples * audioEngine.blockSpeed / RATE;
    if (!victim->isReleasing && victim->endSec <= (float)eventTime &&
        !audioEngine.channels[channelIdx & 15].sustain &&
        !victim->sostenutoHeld && !victim->sustainHeld) {
        preReleaseOffset = blockSampleOffset(victim->endSec);
        if (preReleaseOffset > delaySamples) {
            preReleaseOffset = delaySamples;
        }
    }

    for (int i = 0; i < victim->numVoices; i++) {
        if (!slotVoiceValid(victim, i)) {
            continue;
        }
        int vi = victim->voiceIndices[i];
        if (replaced < need) {
            long long gap = absClock - ring->lastStartClock;
            int tailCap = audioEngine.effTailMax > 0 ? audioEngine.effTailMax : TAIL_MAX;
            int fade;
            if (gap >= tailCap / 2) {
                fade = tailCap;
            } else if (gap * 2 < FADE_MIN) {
                fade = FADE_MIN;
            } else {
                fade = (int)gap * 2;
            }
            queueVoiceRetrig(key, vi, channelIdx, delaySamples, velocity, gain,
                             advanceSamples, fade, match[replaced++], preReleaseOffset);
        } else {
            VoiceTiming *vt = &audioEngine.voiceTiming[vi];
            if (vt->stopOffset < 0 || delaySamples < vt->stopOffset) {
                vt->stopOffset = delaySamples;
                vt->quickFade = FADE_MIN;
            }
        }
    }

    if (replaced == 0) {
        return 0;
    }

    float amp = velocityCurve(velocity) * gain;
    victim->endSec = endSec;
    victim->startAmp = amp;
    victim->cachedLevel = amp;
    victim->levelBlock = (int)audioEngine.blockSerial;
    victim->isReleasing = 0;
    victim->channel = (uint8_t)channelIdx;
    victim->sustainHeld = 0;
    victim->sostenutoHeld = 0;
    victim->startClock = absClock;
    victim->mergeWindow = computeMergeWindowSamples(absClock, key);
    ring->lastStartClock = absClock;

#if STEAL == 1
    ring->lastSlotIndex = pick;
    keyRingHeapUpdate(ring, pick);
#else
    VoiceSlot copy = *victim;
    for (int i = pick; i + 1 < ring->count; i++) {
        ring->slots[(ring->head + i) % MAXL] = ring->slots[(ring->head + i + 1) % MAXL];
    }
    ring->slots[(ring->head + ring->count - 1) % MAXL] = copy;
#endif
    audioEngine.keyMergedCount[key] += 1 + mergedAdd;
    return replaced;
}

/* Start a voice slot for one note at sample offset `delaySamples` (absClock on sample clock). */
static int triggerNoteVoice(int key, int channelIdx, int velocity, float endSec, float gainIn,
                            int delaySamples, double advanceSamples, long long absClock, int mergedAdd) {
    channelIdx &= 15;
    if (!audioEngine.presets || audioEngine.numPresets < 1) {
        return 0;
    }
    int presetIdx = audioEngine.channels[channelIdx].presetIndex;
    if (presetIdx < 0 || presetIdx >= audioEngine.numPresets) {
        return 0;
    }
    if (audioEngine.channels[channelIdx].gain <= 1e-6f) {
        return 0; /* muted by CC7/CC11 = 0 */
    }

    float velAmp = velocityCurve(velocity);
    float gain = gainIn > 0.f ? gainIn : 1.f;
    if (gain > GMAX) {
        gain = GMAX;
    }

    const KeyRegionList *kr = &audioEngine.presets[presetIdx].keyRegions[key];
    const RegionInfo *match[MAXR];
    int need = 0;
    int maxR = (audioEngine.effMaxRegions > 0 && audioEngine.effMaxRegions < audioEngine.regionsPerSlot)
                   ? audioEngine.effMaxRegions
                   : audioEngine.regionsPerSlot;
    for (int i = 0; i < kr->count && need < maxR; i++) {
        const struct tsf_region *rg = kr->regions[i]->region;
        if (velocity >= rg->lovel && velocity <= rg->hivel) {
            match[need++] = kr->regions[i];
        }
    }
    if (need == 0) {
        return 0;
    }

    KeyVoiceRing *ring = &audioEngine.keyRings[key];
    float carryLevel = 0.f;
    int effLayers = (audioEngine.effLayers > 0 && audioEngine.effLayers < audioEngine.layers)
                        ? audioEngine.effLayers
                        : audioEngine.layers;
    if (audioEngine.freeVoiceTop[key] < need) {
        reclaimKeyVoices(key);
    }

    if (ring->count >= effLayers || audioEngine.freeVoiceTop[key] < need) {
        if (ring->count == 0) {
            return 0;
        }
        if (audioEngine.numRetrigs[key] >= RMAX && audioEngine.freeVoiceTop[key] < need) {
            audioEngine.keyMergedCount[key] += (mergedAdd > 0 ? mergedAdd : 1);
            return 0;
        }

        int pick = 0;
#if STEAL == 1
        keyRingEnsureHeap(ring);
        pick = ring->heap[0];
        VoiceSlot *victim = &ring->slots[pick];
#else
        for (int i = 0; i < ring->count; i++) {
            if (ring->slots[(ring->head + i) % MAXL].isReleasing) {
                pick = i;
                break;
            }
        }
        VoiceSlot *victim = &ring->slots[(ring->head + pick) % MAXL];
#endif

        int allFresh = (victim->numVoices > 0);
        for (int i = 0; i < victim->numVoices; i++) {
            if (slotVoiceValid(victim, i) && !audioEngine.voiceTiming[victim->voiceIndices[i]].fresh) {
                allFresh = 0;
                break;
            }
        }
        if (EXACT) {
            allFresh = 0;
        }

        int validCount = 0;
        for (int i = 0; i < victim->numVoices; i++) {
            if (slotVoiceValid(victim, i)) {
                validCount++;
            }
        }

        if (allFresh) {
            carryLevel = computeSlotLevel(victim);
            for (int i = 0; i < victim->numVoices; i++) {
                if (slotVoiceValid(victim, i)) {
                    audioEngine.soundFont->voices[victim->voiceIndices[i]].playingPreset = -1;
                }
            }
            removeSlotFromRing(ring, pick);
            reclaimKeyVoices(key);
            audioEngine.keyMergedCount[key] += 1 + mergedAdd;
        } else if (audioEngine.freeVoiceTop[key] >= need && validCount < need) {
            carryLevel = 0.f;
            if (EXACT) {
                long long gap = absClock - ring->lastStartClock;
                int fadeMax = (audioEngine.effTailMax > 0 && audioEngine.effTailMax < FADE_MAX)
                                  ? audioEngine.effTailMax
                                  : FADE_MAX;
                int fade;
                if (gap >= fadeMax / 8) {
                    fade = fadeMax;
                } else if (gap * 8 < FADE_MIN) {
                    fade = FADE_MIN;
                } else {
                    fade = (int)gap * 8;
                }
                slotQuickFadeAt(victim, delaySamples, fade);
            } else {
                slotQuickFadeNow(victim);
            }
            removeSlotFromRing(ring, pick);
            audioEngine.keyMergedCount[key] += 1 + mergedAdd;
        } else {
            return replaceSlotInPlace(key, ring, pick, victim, channelIdx, velocity, endSec, gain,
                                      delaySamples, advanceSamples, absClock, match, need, mergedAdd);
        }

        if (audioEngine.freeVoiceTop[key] < need) {
            return 0;
        }
    }

    float combinedAmp = velAmp * gain;
    combinedAmp = sqrtf(combinedAmp * combinedAmp + carryLevel * carryLevel);
    gain = combinedAmp / velAmp;
    if (gain > GMAX) {
        gain = GMAX;
    }

    VoiceSlot slot = {
        .endSec      = endSec,
        .startAmp    = velAmp * gain,
        .cachedLevel = velAmp * gain,
        .levelBlock  = (int)audioEngine.blockSerial,
        .startClock  = absClock,
        .mergeWindow = computeMergeWindowSamples(absClock, key),
        .kickBlock   = -1,
        .channel     = (uint8_t)channelIdx
    };
    if (!startVoiceSlotOnChannel(key, channelIdx, velocity, gain, &slot, delaySamples, advanceSamples)) {
        return 0;
    }
    if (slot.numVoices > 0) {
#if STEAL == 1
        int idx = ring->count++;
        ring->slots[idx] = slot;
        ring->lastSlotIndex = idx;
        ring->lastStartClock = absClock;
        keyRingHeapPush(ring, idx);
#else
        ring->slots[(ring->head + ring->count++) % MAXL] = slot;
        ring->lastStartClock = absClock;
#endif
    }
    if (mergedAdd > 0) {
        audioEngine.keyMergedCount[key] += mergedAdd;
        addExciterHit(key, delaySamples, velAmp * 0.25f);
    }
    return slot.numVoices;
}

/* Release finished slots at their own end sample (respecting sustain/sostenuto) and drop dead ones. */
static void tendKeySlots(int key, double cutoffSec, int releaseAll) {
    KeyVoiceRing *ring = &audioEngine.keyRings[key];
    int kept = 0;
#if STEAL == 1
    int removed = 0;
    for (int i = 0; i < ring->count; i++) {
        VoiceSlot *slot = &ring->slots[i];
        if (!slot->isReleasing) {
            if (releaseAll) {
                slotReleaseAt(slot, 0);
                keyRingHeapUpdate(ring, i);
            } else if (slot->endSec <= cutoffSec) {
                const ChannelState *ch = &audioEngine.channels[slot->channel];
                if (ch->sustain) {
                    slot->sustainHeld = 1;
                } else if (!slot->sostenutoHeld) {
                    slotReleaseAt(slot, blockSampleOffset(slot->endSec));
                    keyRingHeapUpdate(ring, i);
                }
            }
        }
        if (slotIsAlive(slot)) {
            if (kept != i) {
                ring->slots[kept] = *slot;
                removed = 1;
            }
            kept++;
        } else {
            removed = 1;
        }
    }
    if (removed) {
        ring->heapBlock = -1;
        ring->lastSlotIndex = kept - 1;
    }
    ring->count = kept;
#else
    for (int i = 0; i < ring->count; i++) {
        VoiceSlot *slot = &ring->slots[(ring->head + i) % MAXL];
        if (!slot->isReleasing) {
            if (releaseAll) {
                slotReleaseAt(slot, 0);
            } else if (slot->endSec <= cutoffSec) {
                const ChannelState *ch = &audioEngine.channels[slot->channel];
                if (ch->sustain) {
                    slot->sustainHeld = 1;
                } else if (!slot->sostenutoHeld) {
                    slotReleaseAt(slot, blockSampleOffset(slot->endSec));
                }
            }
        }
        if (slotIsAlive(slot)) {
            if (kept != i) {
                ring->slots[(ring->head + kept) % MAXL] = *slot;
            }
            kept++;
        }
    }
    ring->count = kept;
#endif
}

/* Apply dirty per-channel CC/pitch/pan/filter/sustain/sostenuto updates to active slots on `key`. */
static void syncKeyChannelStates(int key) {
    if (!audioEngine.dirtyChannelMask || !audioEngine.soundFont || !audioEngine.voicesPerKey) {
        return;
    }
    KeyVoiceRing *ring = &audioEngine.keyRings[key];
    for (int i = 0; i < ring->count; i++) {
#if STEAL == 1
        VoiceSlot *slot = &ring->slots[i];
#else
        VoiceSlot *slot = &ring->slots[(ring->head + i) % MAXL];
#endif
        int chIdx = slot->channel & 15;
        if (!(audioEngine.dirtyChannelMask & (1 << chIdx))) {
            continue;
        }
        const ChannelState *ch = &audioEngine.channels[chIdx];
        if (ch->allSoundOff) {
            slotQuickFadeNow(slot);
            continue;
        }
        if (ch->sostenutoLatch && !slot->isReleasing) {
            slot->sostenutoHeld = 1;
        }
        if (ch->dirtySostenuto) {
            slot->sostenutoHeld = 0;
        }
        if (ch->dirtySustain) {
            slot->sustainHeld = 0;
        }
        int shouldRelease = (ch->allNotesOff && !ch->sustain && !slot->sostenutoHeld) ||
                            ((ch->dirtySustain || ch->dirtySostenuto) &&
                             slot->endSec <= audioEngine.blockEventLimit &&
                             !ch->sustain && !slot->sostenutoHeld);
        if (!slot->isReleasing && shouldRelease) {
            slotReleaseAt(slot, 0);
#if STEAL == 1
            keyRingHeapUpdate(ring, i);
#endif
        }
        if (ch->dirtyGain || ch->dirtyPan || ch->dirtyPitch || ch->dirtyFilter) {
            for (int j = 0; j < slot->numVoices; j++) {
                if (!slotVoiceValid(slot, j)) {
                    continue;
                }
                int vi = slot->voiceIndices[j];
                struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
                const VoiceTiming *vt = &audioEngine.voiceTiming[vi];
                if (ch->dirtyGain) {
                    voice->noteGainDB = vt->baseGainDB + ch->gainDB;
                    voice->noteGain = (ch->gain > 1e-6f) ? tsf_decibelsToGain(voice->noteGainDB) : 0.f;
                }
                if (ch->dirtyPan) {
                    applyChannelPanToVoice(voice, vt, ch);
                }
                if (ch->dirtyPitch) {
                    voice->pitchInputTimecents = vt->basePitchTC + ch->pitchSemis * 100.0;
                    voice->pitchRatio = tsf_timecents2Secsd(voice->pitchInputTimecents) * voice->pitchOutputFactor;
                }
                if (ch->dirtyFilter) {
                    applyChannelFilterToVoice(voice, vt, ch);
                }
            }
        }
    }
}

static void kickVoiceSlot(int key, VoiceSlot *slot, int offset, float amp) {
    int count = audioEngine.numKicks[key];
    NoteKick *kicks = audioEngine.kicks[key];
    if (slot->kickBlock != (int)audioEngine.blockSerial) {
        slot->kickBlock = (int)audioEngine.blockSerial;
        slot->kickFirst = count;
        slot->kickCount = 0;
    }
    slot->levelBlock = -1;
    if (slot->kickCount > 0 && (offset - kicks[count - 1].offset < KMIN || count == KMAX)) {
        float prev = kicks[count - 1].amp;
        kicks[count - 1].amp = sqrtf(prev * prev + amp * amp);
    } else {
        kicks[count] = (NoteKick){ offset, amp };
        audioEngine.numKicks[key] = count + 1;
        slot->kickCount++;
    }
    for (int i = 0; i < slot->numVoices; i++) {
        if (slotVoiceValid(slot, i)) {
            VoiceTiming *vt = &audioEngine.voiceTiming[slot->voiceIndices[i]];
            vt->kickFirst = slot->kickFirst;
            vt->kickCount = slot->kickCount;
        }
    }
    audioEngine.keyMergedCount[key]++;
    addExciterHit(key, offset, amp);
}

static void emitNoteEvent(int key, int channelIdx, int velocity, float gain, float endSec,
                          double offsetFloat, int mergedAdd, int *trigsLeft) {
    channelIdx &= 15;
    int offset;
    if (offsetFloat <= 0.0) {
        offset = 0;
    } else if (offsetFloat >= audioEngine.blockFrames) {
        offset = audioEngine.blockFrames - 1;
    } else {
        offset = (int)(offsetFloat + 0.5);
    }
    if (endSec > audioEngine.keyHeldUntilSec[key]) {
        audioEngine.keyHeldUntilSec[key] = endSec;
    }
    audioEngine.fallbackKeyChannel[key] = channelIdx;

    if (!audioEngine.soundFont) {
        int count = audioEngine.numKicks[key];
        NoteKick *kicks = audioEngine.kicks[key];
        float vn = velocityCurve(velocity);
        float amp = 0.18f * vn * vn * gain * audioEngine.channels[channelIdx].gain;
        if (amp <= 1e-6f) {
            return;
        }
        if (count > 0 && (offset - kicks[count - 1].offset < KMIN || count == KMAX)) {
            float prev = kicks[count - 1].amp;
            kicks[count - 1].amp = sqrtf(prev * prev + amp * amp);
        } else {
            kicks[count] = (NoteKick){ offset, amp };
            audioEngine.numKicks[key] = count + 1;
        }
        return;
    }

    long long absClock = audioEngine.sampleClock + offset;
    VoiceSlot *last = newestSlotOnKey(key);
    if (!EXACT && last && !last->isReleasing && absClock - last->startClock < last->mergeWindow && slotIsAlive(last)) {
        if (endSec > last->endSec) last->endSec = endSec;
        kickVoiceSlot(key, last, offset, velocityCurve(velocity) * gain);
        return;
    }
    if (*trigsLeft <= 0 && last && !last->isReleasing && slotIsAlive(last)) {
        if (endSec > last->endSec) last->endSec = endSec;
        kickVoiceSlot(key, last, offset, velocityCurve(velocity) * gain);
        return;
    }

    int delay = offsetFloat <= 0.0 ? 0 : (int)ceil(offsetFloat);
    if (delay > audioEngine.blockFrames - 1) {
        delay = audioEngine.blockFrames - 1;
    }
    double advance = delay - offsetFloat;
    if (advance < 0.0) {
        advance = 0.0;
    }
    (*trigsLeft)--;
    if (!triggerNoteVoice(key, channelIdx, velocity, endSec, gain, delay, advance,
                          audioEngine.sampleClock + delay, mergedAdd)) {
        last = newestSlotOnKey(key);
        if (last && !last->isReleasing && slotIsAlive(last)) {
            if (endSec > last->endSec) last->endSec = endSec;
            kickVoiceSlot(key, last, offset, velocityCurve(velocity) * gain);
        }
    }
}

static void recordFallbackDrumHit(int key, int velocity, float startSec) {
    if (audioEngine.soundFont) {
        return;
    }
    float amp = (float)velocity / 127.f * 0.1f * audioEngine.channels[9].gain;
    int offset = blockSampleOffset(startSec);
    if (amp > audioEngine.keyDrumPending[key]) {
        audioEngine.keyDrumPending[key] = amp;
    }
    if (offset < audioEngine.keyDrumAt[key]) {
        audioEngine.keyDrumAt[key] = offset;
    }
}

static void resetKeyBlockQueues(int key) {
    audioEngine.numKicks[key] = 0;
    audioEngine.numRetrigs[key] = 0;
    audioEngine.keyDrumPending[key] = 0.f;
    audioEngine.keyDrumAt[key] = BLOCK;
    audioEngine.keyMergedCount[key] = 0;
    audioEngine.numExciterHits[key] = 0;
}

/* Walk notes on `key` before blockEventLimit with bounded absolute-clock bucket coalescing. */
static void advanceKeyNotes(int key) {
    const KeyTrack *keyTrack = &audioEngine.song->keys[key];
    NoteCursor *cursor = &audioNoteCursors[key];
    double limitSec = audioEngine.blockEventLimit;
    uint32_t i = audioEngine.nextNoteIndex[key];

    resetKeyBlockQueues(key);
    if (audioEngine.soundFont && audioEngine.voicesPerKey) {
        if (audioEngine.dirtyChannelMask) {
            syncKeyChannelStates(key);
        }
        fuseQuietReleasedSlots(key, audioEngine.effLayers);
    }

    int trigsLeft = MAX_KEY_TRIGS;
    int coalW = audioEngine.effCoalesceWidth;
    double bucketSec = (double)(coalW > 0 ? coalW : BUCKET_SAMP) * audioEngine.blockSpeed / RATE;
    int useSfDrums = (audioEngine.soundFont && audioEngine.hasDrumKit);

    while (i < keyTrack->len && noteCursorAt(cursor, keyTrack, i)->startSec < limitSec) {
        const Note *firstNote = noteCursorAt(cursor, keyTrack, i);
        double firstOffset = (firstNote->startSec - audioEngine.blockStartPos) * RATE / audioEngine.blockSpeed;

        /* Fast path: when the next note is at least KMIN samples away, emit exact onset. */
        if (coalW == 0 && trigsLeft > 0) {
            const Note *nextNote = (i + 1 < keyTrack->len) ? noteCursorAt(cursor, keyTrack, i + 1) : NULL;
            int farEnough = !nextNote || nextNote->startSec >= limitSec ||
                            (nextNote->startSec - firstNote->startSec) * RATE / audioEngine.blockSpeed >= KMIN;
            if (farEnough) {
                i++;
                int vel = noteVelocity(firstNote);
                int ch = noteChannel(firstNote);
                if (vel <= audioSettings.minVelocity) {
                    continue;
                }
                if (ch == 9) {
                    if (!audioSettings.drumsEnabled) {
                        continue;
                    }
                    if (!useSfDrums) {
                        recordFallbackDrumHit(key, vel, firstNote->startSec);
                        continue;
                    }
                }
                emitNoteEvent(key, ch, vel, 1.f, noteEndSec(firstNote), firstOffset, 0, &trigsLeft);
                continue;
            }
        }

        /* Coalescing bucket aligned to the absolute sample clock. */
        long long abs0 = audioEngine.sampleClock + (firstOffset <= 0.0 ? 0 : (long long)firstOffset);
        int bucketWidth = coalW > 0 ? coalW : KMIN;
        long long bucketIdx = abs0 / bucketWidth;
        double bucketEnd = (double)((bucketIdx + 1) * bucketWidth - audioEngine.sampleClock)
                               * audioEngine.blockSpeed / RATE + audioEngine.blockStartPos;
        if (bucketEnd > limitSec) {
            bucketEnd = limitSec;
        }
        if (bucketEnd <= firstNote->startSec) {
            bucketEnd = firstNote->startSec + bucketSec * 0.1;
        }

        double sumSq = 0.0;
        int maxVel = 0;
        int maxCh = 0;
        int count = 0;
        int scanned = 0;
        float maxEnd = 0.f;
        double onsetOffset = firstOffset;
        int hasPitched = 0;

        for (; i < keyTrack->len && noteCursorAt(cursor, keyTrack, i)->startSec < bucketEnd; i++) {
            scanned++;
            const Note *note = noteCursorAt(cursor, keyTrack, i);
            int vel = noteVelocity(note);
            int ch = noteChannel(note);
            if (vel <= audioSettings.minVelocity) {
                if (scanned >= BUCKET_SCAN_CAP) { i++; break; }
                continue;
            }
            if (ch == 9) {
                if (!audioSettings.drumsEnabled) {
                    if (scanned >= BUCKET_SCAN_CAP) { i++; break; }
                    continue;
                }
                if (!useSfDrums) {
                    recordFallbackDrumHit(key, vel, note->startSec);
                    if (scanned >= BUCKET_SCAN_CAP) { i++; break; }
                    continue;
                }
            }

            float vn = velocityCurve(vel);
            float endSec = noteEndSec(note);
            if (!hasPitched) {
                onsetOffset = (note->startSec - audioEngine.blockStartPos) * RATE / audioEngine.blockSpeed;
                maxCh = ch;
                hasPitched = 1;
            }
            sumSq += (double)vn * vn;
            if (vel > maxVel) {
                maxVel = vel;
                maxCh = ch;
            }
            if (endSec > maxEnd) {
                maxEnd = endSec;
            }
            count++;

            if (sumSq >= GMAX2 || scanned >= BUCKET_SCAN_CAP) {
                uint32_t jumpIdx = findKeyStartIndex(cursor, keyTrack, (float)bucketEnd);
                if (jumpIdx > i + 1) {
                    uint32_t blkStart = (i + 1) / KEY_BLOCK_SIZE;
                    uint32_t blkEnd = (jumpIdx - 1) / KEY_BLOCK_SIZE;
                    for (uint32_t b = blkStart; b < blkEnd; b++) {
                        if (keyTrack->blockMaxEnd[b] > maxEnd) {
                            maxEnd = keyTrack->blockMaxEnd[b];
                        }
                    }
                    float lastEnd = noteEndSec(noteCursorAt(cursor, keyTrack, jumpIdx - 1));
                    if (lastEnd > maxEnd) {
                        maxEnd = lastEnd;
                    }
                    i = jumpIdx;
                } else {
                    i++;
                }
                break;
            }
        }

        if (hasPitched && maxVel > 0) {
            float maxVelAmp = velocityCurve(maxVel);
            float gain = (float)sqrt(sumSq) / maxVelAmp;
            if (gain > GMAX) {
                gain = GMAX;
            }
            emitNoteEvent(key, maxCh, maxVel, gain, maxEnd, onsetOffset, count > 1 ? count - 1 : 0, &trigsLeft);
        }
    }

    audioEngine.nextNoteIndex[key] = i;
    if (audioEngine.soundFont && audioEngine.voicesPerKey) {
        tendKeySlots(key, limitSec, 0);
    }
}

static void runParallelIngest(void) {
    for (;;) {
        int workIdx = atomic_fetch_add(&audioEngine.nextWorkIdx, 1);
        if (workIdx >= audioEngine.numIngestKeys) {
            break;
        }
        advanceKeyNotes(audioEngine.ingestKeys[workIdx]);
    }
}

static void advanceSongBlock(int frames) {
    audioEngine.blockStartPos = audioEngine.pos;
    audioEngine.blockSpeed = audioSettings.speed;
    audioEngine.drumPending = 0.f;
    audioEngine.drumPendingAt = BLOCK;
    audioEngine.blockSerial++;

    double endPos = audioEngine.pos + frames * audioEngine.blockSpeed / RATE;
    double eventLimit = audioEngine.blockStartPos + (frames - 1) * audioEngine.blockSpeed / RATE;
    audioEngine.blockEndPos = endPos;
    audioEngine.blockEventLimit = (float)eventLimit;

    applyMidiEventsUpTo(eventLimit);

    audioEngine.numIngestKeys = 0;
    int needParallel = 0;
    for (int key = 0; key < 128; key++) {
        const KeyTrack *kt = &audioEngine.song->keys[key];
        uint32_t nextIdx = audioEngine.nextNoteIndex[key];
        int hasEvents = (nextIdx < kt->len && noteCursorAt(&audioNoteCursors[key], kt, nextIdx)->startSec < audioEngine.blockEventLimit);
        if (hasEvents) {
            audioEngine.ingestKeys[audioEngine.numIngestKeys++] = key;
            if (nextIdx + 16 < kt->len && noteCursorAt(&audioNoteCursors[key], kt, nextIdx + 16)->startSec < audioEngine.blockEventLimit) {
                needParallel = 1;
            }
        } else {
            resetKeyBlockQueues(key);
            if (audioEngine.soundFont && audioEngine.voicesPerKey && audioEngine.keyRings[key].count > 0) {
                audioEngine.ingestKeys[audioEngine.numIngestKeys++] = key;
            }
        }
    }

    if (audioEngine.numIngestKeys > 0) {
        if (audioEngine.numWorkers > 0 && needParallel && audioEngine.numIngestKeys >= 4) {
            atomic_store(&audioEngine.workMode, 1);
            atomic_store(&audioEngine.nextWorkIdx, 0);
            for (int w = 0; w < audioEngine.numWorkers; w++) {
                SDL_SemPost(audioEngine.workerGo[w]);
            }
            runParallelIngest();
            for (int w = 0; w < audioEngine.numWorkers; w++) {
                SDL_SemWait(audioEngine.workerDone);
            }
            atomic_store(&audioEngine.workMode, 0);
        } else {
            for (int i = 0; i < audioEngine.numIngestKeys; i++) {
                advanceKeyNotes(audioEngine.ingestKeys[i]);
            }
        }

        for (int i = 0; i < audioEngine.numIngestKeys; i++) {
            int key = audioEngine.ingestKeys[i];
            if (audioEngine.keyDrumPending[key] > audioEngine.drumPending) {
                audioEngine.drumPending = audioEngine.keyDrumPending[key];
            }
            if (audioEngine.keyDrumAt[key] < audioEngine.drumPendingAt) {
                audioEngine.drumPendingAt = audioEngine.keyDrumAt[key];
            }
        }
    }

    audioEngine.pos = endPos;
    if (audioEngine.pos > audioEngine.song->lengthSec + 1.0) {
        audioEngine.playing = 0;
        atomic_store(&audioEngine.playingPublished, 0);
    }
}

#endif /* APLUS_AUDIO_STEAL_H */
