/* audio_midi.h - MIDI channel controller state, preset resolution, and event dispatch. */
#ifndef APLUS_AUDIO_MIDI_H
#define APLUS_AUDIO_MIDI_H

#include "audio_config.h"

static void channelRecomputeGain(ChannelState *ch) {
    float norm = ((float)ch->volume / 16383.f) * ((float)ch->expression / 16383.f);
    ch->gain = norm * norm * norm;
    ch->gainDB = (ch->gain > 1e-6f) ? tsf_gainToDecibels(ch->gain) : -120.f;
}

static void channelRecomputePan(ChannelState *ch) {
    ch->panOffset = ((float)ch->pan / 16383.f) - 0.5f;
}

static void channelRecomputePitch(ChannelState *ch) {
    ch->pitchSemis = (((float)ch->pitchWheel - 8192.f) / 8192.f) * ch->pitchRange + ch->tuningSemis;
}

static int resolvePresetForChannel(int channelIdx, const ChannelState *ch) {
    if (!audioEngine.soundFont || audioEngine.numPresets <= 0) {
        return 0;
    }
    if (channelIdx == 9) {
        if (!audioEngine.hasDrumKit) {
            return -1;
        }
        int idx = tsf_get_presetindex(audioEngine.soundFont, 128, ch->program);
        if (idx < 0) {
            idx = tsf_get_presetindex(audioEngine.soundFont, 128, 0);
        }
        if (idx < 0) {
            for (int i = 0; i < audioEngine.numPresets; i++) {
                if (audioEngine.soundFont->presets[i].bank == 128) {
                    idx = i;
                    break;
                }
            }
        }
        return (idx >= 0 && idx < audioEngine.numPresets) ? idx : -1;
    }

    int bank = ch->bankSet ? (int)(ch->bank & 0x3FFF) : 0;
    int idx = tsf_get_presetindex(audioEngine.soundFont, bank, ch->program);
    if (idx < 0 && bank != 0) {
        idx = tsf_get_presetindex(audioEngine.soundFont, 0, ch->program);
    }
    if (idx < 0) {
        idx = tsf_get_presetindex(audioEngine.soundFont, 0, 0);
    }
    if (idx < 0) {
        idx = 0;
    }
    return idx < audioEngine.numPresets ? idx : 0;
}

static void channelResetControllers(int channelIdx, int resetPreset) {
    ChannelState *ch = &audioEngine.channels[channelIdx];
    int keepProg = ch->program;
    int keepBank = ch->bank;
    int keepBankSet = ch->bankSet;

    memset(ch, 0, sizeof *ch);
    ch->volume = 16383;
    ch->expression = 16383;
    ch->pan = 8192;
    ch->pitchWheel = 8192;
    ch->rpn = 0xFFFF;
    ch->cutoff = 64;
    ch->resonance = 64;
    ch->pitchRange = 2.f;

    if (!resetPreset) {
        ch->program = (uint8_t)keepProg;
        ch->bank = (uint16_t)keepBank;
        ch->bankSet = (uint8_t)keepBankSet;
    }
    channelRecomputeGain(ch);
    channelRecomputePan(ch);
    channelRecomputePitch(ch);
    ch->presetIndex = resolvePresetForChannel(channelIdx, ch);
}

static void resetAllChannels(void) {
    for (int ch = 0; ch < 16; ch++) {
        channelResetControllers(ch, 1);
    }
    audioEngine.dirtyChannelMask = 0;
}

static void clearAllChannelDirtyFlags(void) {
    for (int ch = 0; ch < 16; ch++) {
        ChannelState *c = &audioEngine.channels[ch];
        c->dirtyGain = c->dirtyPan = c->dirtyPitch = c->dirtyFilter = 0;
        c->dirtySustain = c->dirtySostenuto = 0;
        c->allNotesOff = c->allSoundOff = c->sostenutoLatch = 0;
    }
    audioEngine.dirtyChannelMask = 0;
}

static void applyRpnDataEntry(ChannelState *ch, int channelIdx, int cc, int val, int live) {
    if (cc == 6) {
        ch->dataEntry = (uint16_t)((ch->dataEntry & 0x7F) | (val << 7));
    } else {
        ch->dataEntry = (uint16_t)((ch->dataEntry & 0x3F80) | val);
    }

    if (ch->rpn == 0) {
        ch->pitchRange = (float)(ch->dataEntry >> 7) + 0.01f * (float)(ch->dataEntry & 0x7F);
        if (live) {
            ch->dirtyPitch = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
    } else if (ch->rpn == 1) {
        ch->tuningSemis = (float)(int)ch->tuningSemis + ((float)ch->dataEntry - 8192.f) / 8192.f;
        if (live) {
            ch->dirtyPitch = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
    } else if (ch->rpn == 2 && cc == 6) {
        ch->tuningSemis = ((float)val - 64.f) + (ch->tuningSemis - (float)(int)ch->tuningSemis);
        if (live) {
            ch->dirtyPitch = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
    }
}

static void applyChannelCC(ChannelState *ch, int channelIdx, int cc, int val, int live) {
    switch (cc) {
    case 0:
        ch->bank = (uint16_t)(0x8000 | val);
        ch->bankSet = 1;
        break;
    case 32:
        ch->bank = (uint16_t)((ch->bank & 0x8000 ? ((ch->bank & 0x7F) << 7) : 0) | val);
        ch->bankSet = 1;
        break;
    case 1:
        if (ch->modWheel != (uint8_t)val) {
            ch->modWheel = (uint8_t)val;
            if (live) {
                ch->dirtyPitch = 1;
                audioEngine.dirtyChannelMask |= (1 << channelIdx);
            }
        }
        break;
    case 7:
        ch->volume = (uint16_t)(val == 127 ? 16383 : ((ch->volume & 0x7F) | (val << 7)));
        if (live) {
            ch->dirtyGain = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 39:
        ch->volume = (uint16_t)((ch->volume & 0x3F80) | val);
        if (live) {
            ch->dirtyGain = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 11:
        ch->expression = (uint16_t)(val == 127 ? 16383 : ((ch->expression & 0x7F) | (val << 7)));
        if (live) {
            ch->dirtyGain = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 43:
        ch->expression = (uint16_t)((ch->expression & 0x3F80) | val);
        if (live) {
            ch->dirtyGain = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 10:
        ch->pan = (uint16_t)(val == 127 ? 16383 : ((ch->pan & 0x7F) | (val << 7)));
        if (live) {
            ch->dirtyPan = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 42:
        ch->pan = (uint16_t)((ch->pan & 0x3F80) | val);
        if (live) {
            ch->dirtyPan = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 101:
        ch->rpn = (uint16_t)(((ch->rpn == 0xFFFF ? 0 : ch->rpn) & 0x7F) | (val << 7));
        break;
    case 100:
        ch->rpn = (uint16_t)(((ch->rpn == 0xFFFF ? 0 : ch->rpn) & 0x3F80) | val);
        break;
    case 98:
    case 99:
        ch->rpn = 0xFFFF;
        break;
    case 6:
    case 38:
        applyRpnDataEntry(ch, channelIdx, cc, val, live);
        break;
    case 64: {
        uint8_t on = (uint8_t)(val >= 64);
        if (ch->sustain && !on && live) {
            ch->dirtySustain = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        ch->sustain = on;
        break;
    }
    case 66: {
        uint8_t on = (uint8_t)(val >= 64);
        if (!ch->sostenuto && on && live) {
            ch->sostenutoLatch = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        if (ch->sostenuto && !on && live) {
            ch->dirtySostenuto = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        ch->sostenuto = on;
        break;
    }
    case 71:
        if (ch->resonance != (uint8_t)val) {
            ch->resonance = (uint8_t)val;
            if (live) {
                ch->dirtyFilter = 1;
                audioEngine.dirtyChannelMask |= (1 << channelIdx);
            }
        }
        break;
    case 74:
        if (ch->cutoff != (uint8_t)val) {
            ch->cutoff = (uint8_t)val;
            if (live) {
                ch->dirtyFilter = 1;
                audioEngine.dirtyChannelMask |= (1 << channelIdx);
            }
        }
        break;
    case 120:
        if (live) {
            ch->allSoundOff = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 123:
        if (live) {
            ch->allNotesOff = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    case 121:
        channelResetControllers(channelIdx, 0);
        if (live) {
            ch->dirtyGain = ch->dirtyPan = ch->dirtyPitch = ch->dirtyFilter = 1;
            ch->dirtySustain = ch->dirtySostenuto = 1;
            audioEngine.dirtyChannelMask |= (1 << channelIdx);
        }
        break;
    }
}

static void applyChannelEvent(const MidiEvent *ev, int live) {
    int chIdx = ev->channel & 15;
    ChannelState *ch = &audioEngine.channels[chIdx];
    switch (ev->type) {
    case MIDI_EV_SYS_RESET:
        for (int k = 0; k < 16; k++) {
            channelResetControllers(k, 1);
            if (live) {
                audioEngine.channels[k].allSoundOff = 1;
                audioEngine.dirtyChannelMask |= (1 << k);
            }
        }
        break;
    case MIDI_EV_PROGRAM:
        ch->program = (uint8_t)(ev->value & 127);
        ch->presetIndex = resolvePresetForChannel(chIdx, ch);
        break;
    case MIDI_EV_PITCH: {
        uint16_t wheel = (uint16_t)(ev->value & 0x3FFF);
        if (ch->pitchWheel != wheel) {
            ch->pitchWheel = wheel;
            if (live) {
                ch->dirtyPitch = 1;
                audioEngine.dirtyChannelMask |= (1 << chIdx);
            }
        }
        break;
    }
    case MIDI_EV_CC:
        applyChannelCC(ch, chIdx, ev->cc, ev->value & 127, live);
        break;
    }
}

static int peekNextMidiEvent(void) {
    if (!audioEngine.hasNextMidiEvent) {
        audioEngine.hasNextMidiEvent = eventReaderNextMidi(
            &audioEngine.eventReader,
            audioEngine.song->segments,
            audioEngine.song->numSegments,
            &audioEngine.nextMidiEvent
        );
    }
    return audioEngine.hasNextMidiEvent;
}

/* Drop every event before targetSec unapplied (CC-spam safety), jumping via checkpoints. */
static void skipMidiEventsTo(float targetSec) {
    EventReader seeked = eventReaderSeekBefore(audioEngine.song, targetSec);
    if (seeked.index > audioEngine.eventReader.index) {
        audioEngine.eventReader = seeked;
        audioEngine.hasNextMidiEvent = 0;
    }
    while (peekNextMidiEvent() && audioEngine.nextMidiEvent.time.sec < targetSec) {
        audioEngine.hasNextMidiEvent = 0;
    }
}

static void applyMidiEventsUpTo(double limitSec) {
    clearAllChannelDirtyFlags();
    if (!audioEngine.song || !audioEngine.song->numEvents) {
        return;
    }
    int scanned = 0;
    while (peekNextMidiEvent() && audioEngine.nextMidiEvent.time.sec < limitSec) {
        audioEngine.hasNextMidiEvent = 0;
        applyChannelEvent(&audioEngine.nextMidiEvent, 1);
        if (++scanned >= EV_SCAN_CAP) {
            skipMidiEventsTo((float)limitSec);
            break;
        }
    }

    /* Recompute derived floats once per modified channel and apply gentle CC1 vibrato. */
    double tSec = (double)audioEngine.sampleClock / RATE;
    float vibratoLfo = sinf((float)(tSec * 6.283185307 * 5.5));
    for (int chIdx = 0; chIdx < 16; chIdx++) {
        ChannelState *ch = &audioEngine.channels[chIdx];
        if (ch->dirtyGain) {
            channelRecomputeGain(ch);
        }
        if (ch->dirtyPan) {
            channelRecomputePan(ch);
        }
        if (ch->dirtyPitch || ch->modWheel > 0) {
            channelRecomputePitch(ch);
            if (ch->modWheel > 0) {
                ch->pitchSemis += vibratoLfo * ((float)ch->modWheel / 127.f) * 0.5f;
                ch->dirtyPitch = 1;
                audioEngine.dirtyChannelMask |= (1 << chIdx);
            }
        }
    }
}

static inline void mixMonoPanned(const float *mono, float *outL, float *outR, int frames, float panL, float panR) {
    for (int i = 0; i < frames; i++) {
        float m = mono[i];
        outL[i] += m * panL;
        outR[i] += m * panR;
    }
}

static void applyChannelGainToVoice(struct tsf_voice *voice, float baseGainDB, const ChannelState *ch) {
    voice->noteGainDB = baseGainDB + ch->gainDB;
    voice->noteGain = (ch->gain > 1e-6f) ? tsf_decibelsToGain(voice->noteGainDB) : 0.f;
}

static void applyChannelPanToVoice(struct tsf_voice *voice, const VoiceTiming *vt, const ChannelState *ch) {
    float newPan = vt->basePan + ch->panOffset;
    if (newPan <= -0.5f) {
        voice->panFactorLeft = 1.f;
        voice->panFactorRight = 0.f;
    } else if (newPan >= 0.5f) {
        voice->panFactorLeft = 0.f;
        voice->panFactorRight = 1.f;
    } else {
        voice->panFactorLeft = TSF_SQRTF(0.5f - newPan);
        voice->panFactorRight = TSF_SQRTF(0.5f + newPan);
    }
}

/* Everything a channel may change while a voice stays merged with others (see audio_loops.h), so not the filter. */
static void applyChannelChangesToVoice(struct tsf_voice *voice, const VoiceTiming *vt, const ChannelState *ch) {
    if (ch->dirtyGain) {
        applyChannelGainToVoice(voice, vt->baseGainDB, ch);
    }
    if (ch->dirtyPan) {
        applyChannelPanToVoice(voice, vt, ch);
    }
    if (ch->dirtyPitch) {
        voice->pitchInputTimecents = vt->basePitchTC + ch->pitchSemis * 100.0;
        voice->pitchRatio = tsf_timecents2Secsd(voice->pitchInputTimecents) * voice->pitchOutputFactor;
    }
}

/* isNew: the voice has not sounded yet. */
static void applyChannelFilterToVoice(struct tsf_voice *voice, const VoiceTiming *vt, const ChannelState *ch, int isNew) {
    if (ch->cutoff == 64 && ch->resonance == 64 && !voice->lowpass.isControlled) {
        return;
    }
    const tsf *sf = audioEngine.soundFont;
    struct tsf_voice_lowpass old = voice->lowpass;
    float qMul = (ch->resonance != 64) ? TSF_POWF(2.f, (64.f - (float)ch->resonance) / 64.f) : 1.f;
    voice->lowpass.QInv = vt->baseFilterQInv * qMul;
    voice->lowpass.isControlled = 1;
    voice->lowpass.controlCents = (short)(((int)ch->cutoff - 64) * 80);

    float fcCents = tsf_voice_cutoff_cents(voice);
    tsf_voice_lowpass_cutoff(&voice->lowpass, fcCents, sf->outSampleRate);
    if (!voice->lowpass.active) {
        voice->lowpass.a0 = voice->lowpass.a1 = voice->lowpass.b1 = voice->lowpass.b2 = 0.f;
    }
    if (!isNew) {
        tsf_voice_lowpass_adapt(&voice->lowpass, &old, tsf_voice_current_sample(sf, voice));
        voice->lpFres = fcCents;
    }
}

#endif /* APLUS_AUDIO_MIDI_H */
