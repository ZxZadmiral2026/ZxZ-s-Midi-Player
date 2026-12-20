/* audio_pool.h - SoundFont preset cache, voice slot lifecycle, and voice pool setup. */
#ifndef APLUS_AUDIO_POOL_H
#define APLUS_AUDIO_POOL_H

#include "audio_config.h"
#include "audio_midi.h"

static inline int slotVoiceValid(const VoiceSlot *slot, int idx) {
    const struct tsf_voice *voice = &audioEngine.soundFont->voices[slot->voiceIndices[idx]];
    return voice->playingPreset != -1 && voice->playIndex == slot->tag;
}

static int slotIsAlive(const VoiceSlot *slot) {
    for (int i = 0; i < slot->numVoices; i++) {
        if (slotVoiceValid(slot, i)) {
            return 1;
        }
    }
    return 0;
}

static void slotReleaseAt(VoiceSlot *slot, int blockOffset) {
    if (slot->isReleasing) {
        return;
    }
    slot->isReleasing = 1;
    for (int i = 0; i < slot->numVoices; i++) {
        if (slotVoiceValid(slot, i)) {
            audioEngine.voiceTiming[slot->voiceIndices[i]].stopOffset = blockOffset;
        }
    }
}

static void slotQuickFadeAt(VoiceSlot *slot, int blockOffset, int fadeSamples) {
    slot->isReleasing = 1;
    for (int i = 0; i < slot->numVoices; i++) {
        if (!slotVoiceValid(slot, i)) {
            continue;
        }
        VoiceTiming *vt = &audioEngine.voiceTiming[slot->voiceIndices[i]];
        if (vt->stopOffset < 0 || blockOffset < vt->stopOffset) {
            vt->stopOffset = blockOffset;
            vt->quickFade = fadeSamples;
        } else if (!vt->quickFade || fadeSamples < vt->quickFade) {
            vt->quickFade = fadeSamples;
        }
    }
}

/* 10 ms fade; a voice that has never rendered a sample is killed immediately. */
static void slotQuickFadeNow(VoiceSlot *slot) {
    slot->isReleasing = 1;
    for (int i = 0; i < slot->numVoices; i++) {
        if (!slotVoiceValid(slot, i)) {
            continue;
        }
        int vi = slot->voiceIndices[i];
        struct tsf_voice *voice = &audioEngine.soundFont->voices[vi];
        if (audioEngine.voiceTiming[vi].fresh) {
            tsf_voice_kill(voice);
        } else {
            tsf_voice_endquick(audioEngine.soundFont, voice);
        }
    }
}

static void reclaimKeyVoices(int key) {
    struct tsf_voice *base = audioEngine.soundFont->voices + (size_t)key * audioEngine.voicesPerKey;
    int *active = audioEngine.activeVoiceList[key];
    int count = audioEngine.activeVoiceCount[key];
    int kept = 0;
    for (int i = 0; i < count; i++) {
        int localIdx = active[i];
        if (base[localIdx].playingPreset != -1) {
            active[kept++] = localIdx;
        } else {
            audioEngine.freeVoiceStack[key][audioEngine.freeVoiceTop[key]++] = localIdx;
        }
    }
    audioEngine.activeVoiceCount[key] = kept;
}

static void voiceInitFromRegion(struct tsf_voice *voice, int key, int channelIdx, int velocity,
                                float gain, double advanceSamples, unsigned tag,
                                const RegionInfo *info, VoiceTiming *vtOut) {
    tsf *sf = audioEngine.soundFont;
    const ChannelState *ch = &audioEngine.channels[channelIdx & 15];
    struct tsf_region *rg = (struct tsf_region *)info->region;

    float fv = velocityCurve(velocity);
    float velGainDB = tsf_gainToDecibels(gain) - tsf_gainToDecibels(1.0f / fv);
    float baseGainDB = info->baseGainDB + velGainDB;

    voice->region = rg;
    voice->playingPreset = info->presetIndex;
    voice->playingKey = key;
    voice->playingChannel = channelIdx & 15;
    voice->playIndex = tag;
    voice->heldSustain = 0;
    voice->fxPos = 0;
    voice->lpFres = -1e30f;
    voice->noteGainDB = baseGainDB + ch->gainDB;
    voice->noteGain = (ch->gain > 1e-6f) ? tsf_decibelsToGain(voice->noteGainDB) : 0.f;

    double note = key + rg->transpose + rg->tune / 100.0;
    double adjustedPitch = rg->pitch_keycenter + (note - rg->pitch_keycenter) * (rg->pitch_keytrack / 100.0);
    double basePitchTC = adjustedPitch * 100.0;

    voice->pitchInputTimecents = basePitchTC + ch->pitchSemis * 100.0;
    voice->pitchOutputFactor = info->pitchOutputFactor;
    voice->pitchRatio = tsf_timecents2Secsd(voice->pitchInputTimecents) * info->pitchOutputFactor;
    voice->sourceSamplePosition = rg->offset;
    if (advanceSamples > 0.0) {
        voice->sourceSamplePosition += advanceSamples * voice->pitchRatio;
    }
    voice->loopStart = info->loopStart;
    voice->loopEnd = info->loopEnd;

    tsf_voice_envelope_setup(&voice->ampenv, &rg->ampenv, key, (short)velocity, TSF_TRUE, sf->outSampleRate);
    tsf_voice_envelope_setup(&voice->modenv, &rg->modenv, key, (short)velocity, TSF_FALSE, sf->outSampleRate);
    voice->lowpass = info->lowpass;
    tsf_voice_lfo_setup(&voice->modlfo, rg->delayModLFO, rg->freqModLFO, sf->outSampleRate);
    tsf_voice_lfo_setup(&voice->viblfo, rg->delayVibLFO, rg->freqVibLFO, sf->outSampleRate);

    if (vtOut) {
        vtOut->baseGainDB = baseGainDB;
        vtOut->basePan = info->pan;
        vtOut->basePitchTC = basePitchTC;
        vtOut->baseFilterCutoff = info->baseFilterCutoff;
        vtOut->baseFilterQInv = info->baseFilterQInv;
        vtOut->baseLpActive = (uint8_t)(info->lowpass.active ? 1 : 0);
        if (ch->panOffset != 0.f) {
            applyChannelPanToVoice(voice, vtOut, ch);
        } else {
            voice->panFactorLeft = info->panLeft;
            voice->panFactorRight = info->panRight;
        }
        if (ch->cutoff != 64 || ch->resonance != 64) {
            applyChannelFilterToVoice(voice, vtOut, ch);
        }
    } else {
        voice->panFactorLeft = info->panLeft;
        voice->panFactorRight = info->panRight;
    }
}

static int startVoiceSlotOnChannel(int key, int channelIdx, int velocity, float gain,
                                   VoiceSlot *slot, int delaySamples, double advanceSamples) {
    tsf *sf = audioEngine.soundFont;
    slot->numVoices = 0;
    slot->isReleasing = 0;
    slot->channel = (uint8_t)(channelIdx & 15);
    slot->sustainHeld = 0;
    slot->sostenutoHeld = 0;
    slot->tag = ++audioEngine.keyTag[key];
    slot->levelBlock = -1;

    if (!sf || !audioEngine.presets || audioEngine.numPresets < 1 || !audioEngine.voicesPerKey) {
        return 0;
    }
    int presetIdx = audioEngine.channels[slot->channel].presetIndex;
    if (presetIdx < 0 || presetIdx >= audioEngine.numPresets) {
        return 0;
    }
    if (!audioEngine.freeVoiceTop[key]) {
        reclaimKeyVoices(key);
    }
    if (!audioEngine.freeVoiceTop[key]) {
        return 0;
    }

    const KeyRegionList *kr = &audioEngine.presets[presetIdx].keyRegions[key];
    struct tsf_voice *base = sf->voices + (size_t)key * audioEngine.voicesPerKey;
    float fv = velocityCurve(velocity);
    int maxR = (audioEngine.effMaxRegions > 0 && audioEngine.effMaxRegions < audioEngine.regionsPerSlot)
                   ? audioEngine.effMaxRegions
                   : audioEngine.regionsPerSlot;

    for (int i = 0; i < kr->count && slot->numVoices < maxR; i++) {
        const RegionInfo *info = kr->regions[i];
        const struct tsf_region *rg = info->region;
        if (velocity < rg->lovel || velocity > rg->hivel) {
            continue;
        }
        if (!audioEngine.freeVoiceTop[key]) {
            break;
        }
        int localIdx = audioEngine.freeVoiceStack[key][--audioEngine.freeVoiceTop[key]];
        struct tsf_voice *voice = base + localIdx;
        int voiceIdx = (int)(voice - sf->voices);
        audioEngine.activeVoiceList[key][audioEngine.activeVoiceCount[key]++] = localIdx;

        VoiceTiming *vt = &audioEngine.voiceTiming[voiceIdx];
        *vt = (VoiceTiming){
            .startOffset    = delaySamples,
            .stopOffset     = -1,
            .fresh          = 1,
            .scale          = fv * gain,
            .baseFilterCutoff = 13500.f,
            .baseFilterQInv = 1.f,
            .retrigHead     = -1,
            .retrigTail     = -1,
            .lastStartClock = audioEngine.sampleClock + delaySamples
        };
        voiceInitFromRegion(voice, key, slot->channel, velocity, gain, advanceSamples, slot->tag, info, vt);
        slot->voiceIndices[slot->numVoices++] = voiceIdx;
    }
    return slot->numVoices;
}

static int startVoiceSlot(int key, int velocity, float gain, VoiceSlot *slot,
                          int delaySamples, double advanceSamples) {
    return startVoiceSlotOnChannel(key, 0, velocity, gain, slot, delaySamples, advanceSamples);
}

static void buildRemainEnergyForRegion(PresetCache *cache, int regIdx, const struct tsf_region *rg) {
    unsigned len = rg->end > rg->offset ? rg->end - rg->offset : 0;
    if (len == 0) {
        return;
    }
    unsigned numChunks = len / REMAIN_CHUNK_SAMPLES + 2;
    float *energy = calloc(numChunks + 1, sizeof *energy);
    if (!energy) {
        return;
    }
    for (unsigned c = 0; c < numChunks - 1; c++) {
        double sum = 0.0;
        const float *samples = audioEngine.soundFont->fontSamples + rg->offset + (size_t)c * REMAIN_CHUNK_SAMPLES;
        unsigned count = (len - c * REMAIN_CHUNK_SAMPLES < REMAIN_CHUNK_SAMPLES)
                             ? (len - c * REMAIN_CHUNK_SAMPLES)
                             : REMAIN_CHUNK_SAMPLES;
        for (unsigned i = 0; i < count; i++) {
            sum += (double)samples[i] * samples[i];
        }
        energy[c] = (float)sum;
    }
    for (int c = (int)numChunks - 2; c >= 0; c--) {
        energy[c] += energy[c + 1];
    }
    float total = energy[0] > 0.f ? energy[0] : 1.f;
    for (unsigned c = 0; c < numChunks; c++) {
        energy[c] /= total;
    }
    cache->remainEnergy[regIdx] = energy;
}

static void freePresetCache(void) {
    if (!audioEngine.presets) {
        return;
    }
    for (int p = 0; p < audioEngine.numPresets; p++) {
        PresetCache *cache = &audioEngine.presets[p];
        for (int r = 0; r < cache->numRegions; r++) {
            free(cache->remainEnergy[r]);
        }
        free(cache->remainEnergy);
        free(cache->regionInfos);
        free(cache->keyRegionBuf);
    }
    free(audioEngine.presets);
    audioEngine.presets = NULL;
    audioEngine.numPresets = 0;
    audioEngine.hasDrumKit = 0;
}

static void addExciterHit(int key, int offset, float amount) {
    int count = audioEngine.numExciterHits[key];
    NoteKick *hits = audioEngine.exciterHits[key];
    if (count > 0 && (offset - hits[count - 1].offset < KMIN || count == XMAX)) {
        hits[count - 1].amp += amount;
    } else {
        hits[count] = (NoteKick){ offset, amount };
        audioEngine.numExciterHits[key] = count + 1;
    }
}

static void resetKeyDsp(int key) {
    memset(audioEngine.spreadBuf[key], 0, sizeof audioEngine.spreadBuf[key]);
    audioEngine.spreadIdx[key] = 0;
    audioEngine.keySpread[key] = 0.f;
    audioEngine.keySpreadLP[key] = 0.f;
    audioEngine.transEnv[key] = 0.f;
    audioEngine.transLP[key] = 0.f;
    audioEngine.keyMergedCount[key] = 0;
    audioEngine.numExciterHits[key] = 0;
    audioEngine.keySpreadTarget[key] = 0.f;
}

static int buildPresetCache(tsf *sf, int layers) {
    int maxR = 1;
    if (sf->presetNum <= 0) {
        return maxR;
    }
    audioEngine.presets = calloc((size_t)sf->presetNum, sizeof *audioEngine.presets);
    if (!audioEngine.presets) {
        return maxR;
    }
    audioEngine.numPresets = sf->presetNum;

    size_t totalRegSamples = 0;
    for (int p = 0; p < audioEngine.numPresets; p++) {
        const struct tsf_preset *pr = &sf->presets[p];
        for (int r = 0; r < pr->regionNum; r++) {
            const struct tsf_region *rg = &pr->regions[r];
            if (rg->end > rg->offset && (rg->loop_mode == TSF_LOOPMODE_NONE || rg->loop_start >= rg->loop_end)) {
                totalRegSamples += (size_t)(rg->end - rg->offset);
            }
        }
    }
    int precomputeAll = (totalRegSamples <= (64u << 20));
    static uint8_t keyVelCounts[128][128];

    for (int p = 0; p < audioEngine.numPresets; p++) {
        const struct tsf_preset *pr = &sf->presets[p];
        if (pr->bank == 128) {
            audioEngine.hasDrumKit = 1;
        }
        PresetCache *cache = &audioEngine.presets[p];
        int nr = pr->regionNum;
        cache->numRegions = nr;
        cache->remainEnergy = calloc(nr ? (size_t)nr : 1, sizeof *cache->remainEnergy);
        if (!cache->remainEnergy) {
            cache->numRegions = 0;
        }
        cache->regionInfos = malloc((nr ? (size_t)nr : 1) * sizeof *cache->regionInfos);

        int totalKeyRegEntries = 0;
        memset(keyVelCounts, 0, sizeof keyVelCounts);

        for (int r = 0; r < nr; r++) {
            const struct tsf_region *rg = &pr->regions[r];
            TSF_BOOL doLoop = (rg->loop_mode != TSF_LOOPMODE_NONE && rg->loop_start < rg->loop_end);
            if (cache->regionInfos) {
                RegionInfo *ri = &cache->regionInfos[r];
                ri->region = rg;
                ri->presetIndex = p;
                ri->regionIndex = r;
                ri->isLooped = (uint8_t)(doLoop ? 1 : 0);
                ri->pan = rg->pan;
                ri->panLeft = TSF_SQRTF(0.5f - rg->pan);
                ri->panRight = TSF_SQRTF(0.5f + rg->pan);
                ri->baseGainDB = sf->globalGainDB - rg->attenuation;
                ri->pitchOutputFactor = rg->sample_rate /
                    (tsf_timecents2Secsd(rg->pitch_keycenter * 100.0) * sf->outSampleRate);
                ri->loopStart = doLoop ? rg->loop_start : 0;
                ri->loopEnd = doLoop ? rg->loop_end : 0;
                ri->baseFilterCutoff = (float)rg->initialFilterFc;
                float fc = (rg->initialFilterFc <= 13500)
                               ? (tsf_cents2Hertz((float)rg->initialFilterFc) / sf->outSampleRate)
                               : 1.0f;
                ri->baseFilterQInv = (float)(1.0 / TSF_POW(10.0, (rg->initialFilterQ / 10.0f) / 20.0));
                ri->lowpass.QInv = ri->baseFilterQInv;
                ri->lowpass.z1 = ri->lowpass.z2 = 0.f;
                ri->lowpass.active = (fc < 0.499f);
                if (ri->lowpass.active) {
                    tsf_voice_lowpass_setup(&ri->lowpass, fc);
                } else {
                    ri->lowpass.a0 = ri->lowpass.a1 = ri->lowpass.b1 = ri->lowpass.b2 = 0.f;
                }
            }
            if (!doLoop && cache->remainEnergy && (precomputeAll || p == 0)) {
                buildRemainEnergyForRegion(cache, r, rg);
            }
            for (int k = rg->lokey; k <= rg->hikey && k < 128; k++) {
                cache->keyRegions[k].count++;
                totalKeyRegEntries++;
                for (int v = rg->lovel; v <= rg->hivel && v < 128; v++) {
                    keyVelCounts[k][v]++;
                }
            }
        }

        int presetMaxR = 1;
        for (int k = 0; k < 128; k++) {
            for (int v = 0; v < 128; v++) {
                if (keyVelCounts[k][v] > presetMaxR) {
                    presetMaxR = keyVelCounts[k][v];
                }
            }
        }
        if (presetMaxR > MAXR) {
            presetMaxR = MAXR;
        }
        cache->maxRegionsPerKeyVel = presetMaxR;
        if (presetMaxR > maxR) {
            maxR = presetMaxR;
        }

        cache->keyRegionBuf = malloc((totalKeyRegEntries ? (size_t)totalKeyRegEntries : 1) * sizeof *cache->keyRegionBuf);
        if (cache->regionInfos && cache->keyRegionBuf) {
            int offset = 0;
            for (int k = 0; k < 128; k++) {
                cache->keyRegions[k].regions = cache->keyRegionBuf + offset;
                offset += cache->keyRegions[k].count;
                cache->keyRegions[k].count = 0;
            }
            for (int r = 0; r < nr; r++) {
                const struct tsf_region *rg = &pr->regions[r];
                for (int k = rg->lokey; k <= rg->hikey && k < 128; k++) {
                    KeyRegionList *list = &cache->keyRegions[k];
                    list->regions[list->count++] = &cache->regionInfos[r];
                }
            }
        } else {
            for (int k = 0; k < 128; k++) {
                cache->keyRegions[k].count = 0;
            }
        }
    }

    /* Cap R gracefully for large multi-preset GM SoundFonts when Voices/key is very high. */
    if (audioEngine.numPresets > 1 && layers * maxR > 1024) {
        int cap = 1024 / layers;
        if (cap < 2) {
            cap = 2;
        }
        if (maxR > cap) {
            maxR = cap;
        }
    }
    return maxR > MAXR ? MAXR : maxR;
}

/* Rebuild the voice pool and multi-preset cache for the current SoundFont and Voices/key. */
static void setupVoicePool(void) {
    for (int i = 0; i < 128; i++) {
        KeyVoiceRing *kr = &audioEngine.keyRings[i];
        kr->count = kr->head = kr->heapLen = 0;
        kr->heapBlock = -1;
        kr->lastSlotIndex = -1;
        kr->lastStartClock = 0;
        audioEngine.liveKeyOn[i] = 0;
        audioEngine.freeVoiceTop[i] = 0;
        audioEngine.activeVoiceCount[i] = 0;
        resetKeyDsp(i);
    }
    memset(audioEngine.liveSlots, 0, sizeof audioEngine.liveSlots);
    freePresetCache();
    audioEngine.voicesPerKey = 0;

    if (!audioEngine.soundFont) {
        resetAllChannels();
        return;
    }

    tsf *sf = audioEngine.soundFont;
    int layers = audioEngine.layers;
    if (layers < 1) layers = 1;
    if (layers > MAXL) layers = MAXL;
    audioEngine.layers = layers;

    audioEngine.regionsPerSlot = buildPresetCache(sf, layers);
    audioEngine.effLayers = layers;
    audioEngine.effMaxRegions = audioEngine.regionsPerSlot;
    audioEngine.effTailMax = TAIL_MAX;
    audioEngine.effCoalesceWidth = 0;
    audioEngine.effRetrigMin = RMIN;
    audioEngine.effKeyDsp = 1;

    int V = audioEngine.voicesPerKeyOverride
                ? audioEngine.voicesPerKeyOverride
                : (layers + (EXACT ? XV : 0)) * audioEngine.regionsPerSlot;
    size_t totalVoices = 128 * (size_t)V;
    struct tsf_voice *grown = realloc(sf->voices, totalVoices * sizeof *grown);
    if (grown) {
        sf->voices = grown;
    }
    free(audioEngine.voiceTiming);
    audioEngine.voiceTiming = calloc(totalVoices, sizeof *audioEngine.voiceTiming);
    audioEngine.freeVoiceBuf = malloc(totalVoices * sizeof *audioEngine.freeVoiceBuf);
    audioEngine.activeVoiceBuf = malloc(totalVoices * sizeof *audioEngine.activeVoiceBuf);
    if (!grown || !audioEngine.voiceTiming || !audioEngine.freeVoiceBuf || !audioEngine.activeVoiceBuf) {
        sf->voiceNum = 0;
        return;
    }

    sf->voiceNum = (int)totalVoices;
    sf->maxVoiceNum = 0;
    audioEngine.voicesPerKey = V;
    for (size_t i = 0; i < totalVoices; i++) {
        grown[i].playingPreset = -1;
        audioEngine.voiceTiming[i].retrigHead = -1;
        audioEngine.voiceTiming[i].retrigTail = -1;
    }
    memset(audioEngine.tailLen, 0, sizeof audioEngine.tailLen);
    memset(audioEngine.tailL, 0, sizeof audioEngine.tailL);
    memset(audioEngine.tailR, 0, sizeof audioEngine.tailR);

    for (int k = 0; k < 128; k++) {
        audioEngine.freeVoiceStack[k] = audioEngine.freeVoiceBuf + (size_t)k * V;
        audioEngine.activeVoiceList[k] = audioEngine.activeVoiceBuf + (size_t)k * V;
        for (int i = 0; i < V; i++) {
            audioEngine.freeVoiceStack[k][i] = V - 1 - i;
        }
        audioEngine.freeVoiceTop[k] = V;
        audioEngine.activeVoiceCount[k] = 0;
    }

    for (int ch = 0; ch < 16; ch++) {
        audioEngine.channels[ch].presetIndex = resolvePresetForChannel(ch, &audioEngine.channels[ch]);
    }
}

#endif /* APLUS_AUDIO_POOL_H */
