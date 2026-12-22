/* audio.h - A+ MIDI Player audio engine umbrella, command queue, ring buffer, and public API.
 *
 * Architecture:
 *   render thread  -->  lock-free ring (16384 frames)  -->  SDL audio callback (copy only)
 *
 * Key properties:
 *   - All synthesis runs on the audio thread and its parallel workers; the UI sends commands
 *     over a small mutex-protected queue so it never stalls on a busy render block.
 *   - Each MIDI key owns a disjoint range of SoundFont voices, allowing lock-free parallel
 *     note ingestion and voice rendering across worker threads.
 *   - High-NPS safety uses absolute-sample-clock bucket coalescing with bounded scanning.
 *   - Merged/kicked notes drive a per-key transient exciter and mid/side Haas decorrelator.
 *   - Output passes through a four band compressor (compressor.h) and a 1.3 ms lookahead peak limiter (limiter.h).
 */
#ifndef APLUS_AUDIO_H
#define APLUS_AUDIO_H

#if defined(__linux__)
#include <sched.h>
#endif
#include "audio_config.h"
#include "effects.h"
#include "audio_midi.h"
#include "audio_pool.h"
#include "stamp.h"
#include "audio_steal.h"
#include "audio_render.h"

/* ---------- song clock & live keyboard ---------- */
static void strikeKeyNow(int key, int pressed) {
    audioEngine.liveKeyOn[key] = pressed;
    if (pressed) {
        audioEngine.synthAmp[key] = 0.18f;
        if (audioEngine.soundFont) {
            if (audioEngine.liveSlots[key].numVoices > 0) {
                slotQuickFadeNow(&audioEngine.liveSlots[key]);
            }
            startVoiceSlot(key, 102, 1.f, &audioEngine.liveSlots[key], 0, 0.0);
        }
    } else if (audioEngine.soundFont && audioEngine.liveSlots[key].numVoices > 0) {
        slotReleaseAt(&audioEngine.liveSlots[key], 0);
    }
}

static void flushOutputRing(void) {
    if (!audioEngine.engineThread) {
        return;
    }
    atomic_store(&audioEngine.flushPos, atomic_load(&audioEngine.writePos));
    atomic_fetch_add(&audioEngine.flushGen, 1);
    audioEngine.primed = 0;
    audioEngine.playBlocks = 0;
}

static void seekAudioTo(double targetSec) {
    double maxSec = audioEngine.song ? audioEngine.song->lengthSec : 0.0;
    if (targetSec > maxSec) {
        targetSec = maxSec;
    } else if (targetSec < -1.0) {
        targetSec = -1.0;
    }
    audioEngine.pos = targetSec;
    stampStop();

    resetAllChannels();
    audioEngine.hasNextMidiEvent = 0;
    if (audioEngine.song) {
        audioEngine.eventReader = eventReaderOpen(audioEngine.song);
    }
    if (audioEngine.song && audioEngine.song->numEvents > 0) {
        while (peekNextMidiEvent() && audioEngine.nextMidiEvent.time.sec <= audioEngine.pos) {
            audioEngine.hasNextMidiEvent = 0;
            applyChannelEvent(&audioEngine.nextMidiEvent, 0);
        }
        for (int ch = 0; ch < 16; ch++) {
            ChannelState *c = &audioEngine.channels[ch];
            channelRecomputeGain(c);
            channelRecomputePan(c);
            channelRecomputePitch(c);
            c->presetIndex = resolvePresetForChannel(ch, c);
        }
    }

    for (int key = 0; key < 128; key++) {
        audioEngine.nextNoteIndex[key] = audioEngine.song
                                             ? findKeyStartIndex(&audioNoteCursors[key], &audioEngine.song->keys[key], (float)audioEngine.pos)
                                             : 0;
        audioEngine.keyHeldUntilSec[key] = 0.f;
        audioEngine.synthAmp[key] = 0.f;
        audioEngine.numKicks[key] = 0;
        audioEngine.numRetrigs[key] = 0;
        audioEngine.keyDrumPending[key] = 0.f;
        audioEngine.keyDrumAt[key] = BLOCK;
        audioEngine.fallbackKeyChannel[key] = 0;
        resetKeyDsp(key);
        if (audioEngine.soundFont && audioEngine.voicesPerKey) {
            tendKeySlots(key, 0.0, 1);
        }
    }

    memset(audioEngine.tailLen, 0, sizeof audioEngine.tailLen);
    memset(audioEngine.tailL, 0, sizeof audioEngine.tailL);
    memset(audioEngine.tailR, 0, sizeof audioEngine.tailR);
    memset(audioEngine.tailSends, 0, sizeof audioEngine.tailSends);
    flushOutputRing();
}

/* ---------- UI -> audio command queue ---------- */
static void executeAudioCommand(const AudioCommand *cmd) {
    switch (cmd->type) {
    case AUDIO_CMD_SEEK:
        seekAudioTo(cmd->argD > 1e18 ? audioEngine.pos : cmd->argD);
        break;
    case AUDIO_CMD_PLAY:
        audioEngine.playing = cmd->argA;
        atomic_store(&audioEngine.playingPublished, audioEngine.playing);
        break;
    case AUDIO_CMD_SONG:
        audioEngine.song = cmd->ptr;
        stampReset();
        seekAudioTo(-1.0);
        audioEngine.playing = (cmd->argA && cmd->ptr);
        atomic_store(&audioEngine.playingPublished, audioEngine.playing);
        break;
    case AUDIO_CMD_SF: {
        stampReset();
        tsf *oldSf = audioEngine.soundFont;
        audioEngine.soundFont = cmd->ptr;
        if (oldSf) {
            alignedFree(oldSf->voices); /* from setupVoicePool, so not for tsf_close */
            oldSf->voices = NULL;
            tsf_close(oldSf);
        }
        setupVoicePool();
        break;
    }
    case AUDIO_CMD_POOL:
        stampReset();
        audioEngine.layers = cmd->argA;
        setupVoicePool();
        break;
    case AUDIO_CMD_STRIKE:
        strikeKeyNow(cmd->argA, cmd->argB);
        break;
    }
    if (cmd->ack) {
        SDL_SemPost(cmd->ack);
    }
}

static void postAudioCommand(AudioCommand cmd, int waitForAck) {
    if (!audioEngine.engineThread) {
        executeAudioCommand(&cmd);
        return;
    }
    if (waitForAck) {
        cmd.ack = SDL_CreateSemaphore(0);
    }
    SDL_LockMutex(audioEngine.cmdMutex);
    if (audioEngine.cmdCount < 256) {
        audioEngine.cmdQueue[audioEngine.cmdCount++] = cmd;
    } else if (cmd.ack) {
        SDL_SemPost(cmd.ack);
    }
    SDL_UnlockMutex(audioEngine.cmdMutex);
    if (waitForAck) {
        SDL_SemWait(cmd.ack);
        SDL_DestroySemaphore(cmd.ack);
    }
}

static void processPendingAudioCommands(void) {
    AudioCommand local[256];
    SDL_LockMutex(audioEngine.cmdMutex);
    int count = audioEngine.cmdCount;
    memcpy(local, audioEngine.cmdQueue, (size_t)count * sizeof(AudioCommand));
    audioEngine.cmdCount = 0;
    SDL_UnlockMutex(audioEngine.cmdMutex);

    for (int i = 0; i < count; i++) {
        executeAudioCommand(&local[i]);
    }
}

static void audioSeek(double sec) {
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_SEEK, .argD = sec }, 0);
}

static void audioReseek(void) {
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_SEEK, .argD = 1e30 }, 0);
}

static void audioPlay(int playing) {
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_PLAY, .argA = playing }, 0);
}

static void audioSetSong(Song *song, int autoplay) {
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_SONG, .ptr = song, .argA = autoplay }, 1);
}

static void audioSetSoundFont(tsf *sf) {
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_SF, .ptr = sf }, 1);
}

static void audioSetLayers(int layers) {
    if (layers < 1) layers = 1;
    if (layers > MAXL) layers = MAXL;
    audioSettings.maxLayers = layers;
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_POOL, .argA = layers }, 0);
}

static void audioStrikeKey(int key, int pressed) {
    audioSettings.liveKeys[key] = pressed;
    postAudioCommand((AudioCommand){ .type = AUDIO_CMD_STRIKE, .argA = key, .argB = pressed }, 0);
}

static double audioGetPosition(void) {
    return atomic_load(&audioEngine.heardPosQ14) / 16384.0;
}

static int audioIsMoving(void) {
    return atomic_load(&audioEngine.heardMoving);
}

static int audioIsPlaying(void) {
    return atomic_load(&audioEngine.playingPublished);
}

/* ---------- ring buffer & engine thread ---------- */
static void pullAudioFromRing(float *dst, int frames) {
    unsigned gen = atomic_load(&audioEngine.flushGen);
    if (gen != audioEngine.cbFlushGen) {
        audioEngine.cbFlushGen = gen;
        unsigned flushP = atomic_load(&audioEngine.flushPos);
        if ((int)(flushP - audioEngine.localReadPos) > 0) {
            audioEngine.localReadPos = flushP;
        }
    }

    unsigned wr = atomic_load_explicit(&audioEngine.writePos, memory_order_acquire);
    unsigned avail = wr - audioEngine.localReadPos;
    int take = avail < (unsigned)frames ? (int)avail : frames;

    for (int done = 0; done < take;) {
        unsigned ringIdx = (audioEngine.localReadPos + done) & (RINGF - 1);
        int chunk = take - done;
        if (chunk > (int)(RINGF - ringIdx)) {
            chunk = (int)(RINGF - ringIdx);
        }
        memcpy(dst + done * 2, audioEngine.ring + ringIdx * 2, (size_t)chunk * 8);
        done += chunk;
    }

    if (take < frames) {
        memset(dst + take * 2, 0, (size_t)(frames - take) * 8);
        if (audioEngine.localReadPos != 0 || wr != 0) {
            atomic_fetch_add(&audioEngine.underruns, 1);
        }
    }
    if (take > 0) {
        unsigned lastFrame = audioEngine.localReadPos + take - 1;
        const PositionStamp *stamp = &audioEngine.stamps[(lastFrame / GRAIN) % NSTAMP];
        double heardSec = stamp->pos + (double)((lastFrame % GRAIN) + 1) * stamp->speed / RATE;
        atomic_store(&audioEngine.heardPosQ14, (int)lround(heardSec * 16384.0));
        atomic_store(&audioEngine.heardMoving, stamp->speed > 0.f);
    }

    audioEngine.localReadPos += (unsigned)take;
    atomic_store_explicit(&audioEngine.readPos, audioEngine.localReadPos, memory_order_release);
    if (audioEngine.needRenderSem) {
        SDL_SemPost(audioEngine.needRenderSem);
    }
}

static void audioDeviceCallback(void *userdata, Uint8 *stream, int lenBytes) {
    (void)userdata;
    pullAudioFromRing((float *)stream, lenBytes / 8);
}

static int audioEngineThread(void *arg) {
    (void)arg;
    Uint64 freq = SDL_GetPerformanceFrequency();
    Uint64 lastTick = SDL_GetPerformanceCounter();
    double owedFrames = 0.0;
    static float dummyScratch[1024 * 2];

    while (!atomic_load(&audioEngine.quitFlag)) {
        processPendingAudioCommands();

        unsigned wr = atomic_load(&audioEngine.writePos);
        unsigned rd = atomic_load(&audioEngine.readPos);
        unsigned fill = wr - rd;
        unsigned target = audioEngine.playing ? (unsigned)audioEngine.playTarget : IDLE_TARGET;

        if (!audioEngine.playing) {
            audioEngine.primed = 0;
            audioEngine.playBlocks = 0;
        } else if (fill >= target || audioEngine.playBlocks >= 48) {
            audioEngine.primed = 1;
        }

        unsigned underruns = atomic_load(&audioEngine.underruns);
        if (underruns != audioEngine.lastUnderrunSeen) {
            audioEngine.lastUnderrunSeen = underruns;
            audioEngine.calmBlocks = 0;
            if (audioEngine.primed) {
                audioEngine.playTarget += 2048;
                if (audioEngine.playTarget > 8192) {
                    audioEngine.playTarget = 8192;
                }
            }
        }

        if (!audioEngine.hasAudioDevice) {
            Uint64 now = SDL_GetPerformanceCounter();
            owedFrames += (double)(now - lastTick) / (double)freq * RATE;
            lastTick = now;
            int consume = (int)owedFrames;
            if (consume > 1024) {
                consume = 1024;
            }
            if (consume > 0) {
                pullAudioFromRing(dummyScratch, consume);
                owedFrames -= consume;
            }
        }

        unsigned ringIdx = wr & (RINGF - 1);
        int blockSize = (audioEngine.playing && audioEngine.song) ? BLOCK : GRAIN;
        if (blockSize == BLOCK && ringIdx % BLOCK) {
            blockSize = BLOCK - (int)(ringIdx % BLOCK); /* after an idle phase: back to whole blocks, which stamps need */
        }

        if (fill + (unsigned)blockSize <= RINGF && fill < target) {
            Uint64 renderStart = SDL_GetPerformanceCounter();
            if (audioEngine.primed && ++audioEngine.calmBlocks >= 512) {
                audioEngine.calmBlocks = 0;
                if (audioEngine.playTarget > 2048) {
                    audioEngine.playTarget -= 256;
                }
            }
            for (int c = 0; c < blockSize / GRAIN; c++) {
                PositionStamp *stamp = &audioEngine.stamps[(wr / GRAIN + c) % NSTAMP];
                stamp->pos = audioEngine.pos + c * GRAIN * audioSettings.speed / RATE;
                stamp->speed = audioEngine.playing ? (float)audioSettings.speed : 0.f;
            }

            renderAudioBlock(audioEngine.ring + ringIdx * 2, blockSize);
            if (audioEngine.playing) {
                audioEngine.playBlocks++;
            }
            atomic_store_explicit(&audioEngine.writePos, wr + (unsigned)blockSize, memory_order_release);

            double renderMs = (double)(SDL_GetPerformanceCounter() - renderStart) * 1000.0 / (double)freq;
            double blockBudgetMs = blockSize * 1000.0 / RATE;
            int prevLoad = atomic_load(&audioEngine.statCpuLoadPct);
            atomic_store(&audioEngine.statCpuLoadPct,
                         (int)(0.95 * prevLoad + 0.05 * (renderMs / blockBudgetMs) * 100.0));
        } else {
            SDL_SemWaitTimeout(audioEngine.needRenderSem, 2);
        }
    }
    return 0;
}

static void audioInitCore(int numWorkers) {
    tsf_releaseKill = powf(10.f, (float)APLUS_RELEASE_DB_THRESH / 20.f);
    audioEngine.cmdMutex = SDL_CreateMutex();
    audioEngine.workerDone = SDL_CreateSemaphore(0);
    resetAllChannels();

    audioEngine.synthDecayFast = powf(0.975f, 1.f / 8.f);
    for (int k = 0; k < 128; k++) {
        float hz = 440.f * powf(2.f, (float)(k - 69) / 12.f);
        audioEngine.synthPhaseStep[k] = hz * 2048.f / RATE;
        audioEngine.synthDecaySlow[k] = powf(0.9994f - k * 0.000004f, 1.f / 8.f);
        audioEngine.synthKeyGain[k] = (k < 48) ? 1.2f : (k > 84) ? 0.6f : 1.f;
    }

#if defined(TSF_HAVE_AVX2_DISPATCH)
    tsf_has_avx2 = __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma"); /* before several threads ask for it */
#endif
    if (numWorkers > MAXWORK) {
        numWorkers = MAXWORK;
    }
    for (int w = 0; w < numWorkers; w++) {
        audioEngine.workerGo[w] = SDL_CreateSemaphore(0);
        audioEngine.workerThreads[w] = SDL_CreateThread(audioWorkerThread, "audio-w", (void *)(intptr_t)w);
        if (!audioEngine.workerThreads[w]) {
            break;
        }
        audioEngine.numWorkers++;
    }

    stampInit();
    const char *effectsEnv = SDL_getenv("APLUS_EFFECTS");
    if (effectsEnv && !atoi(effectsEnv)) {
        effectsEnabled = 0;
    }
    for (unsigned i = 0; i < NSTAMP; i++) {
        audioEngine.stamps[i].pos = -1.0;
    }
    for (int i = 0; i <= LA; i++) {
        audioEngine.limNeed[i] = 1.f;
    }
    for (int i = 0; i < LA; i++) {
        audioEngine.limGainHist[i] = 1.f;
    }
    audioEngine.limGainSum = LA;
}

/* Cores this process may run on, like nproc. */
static int usableCpuCount(void) {
#if defined(__linux__) && defined(CPU_COUNT)
    cpu_set_t cpus;
    if (sched_getaffinity(0, sizeof cpus, &cpus) == 0) {
        return CPU_COUNT(&cpus);
    }
#endif
    return SDL_GetCPUCount();
}

static void audioStart(int hasDevice) {
    int workers = usableCpuCount() - 1; /* the audio thread renders as well */
    const char *env = SDL_getenv("APLUS_AUDIO_THREADS");
    if (env) {
        workers = atoi(env) - 1;
    }
    if (workers < 0) {
        workers = 0;
    }
    audioInitCore(workers);
    audioEngine.hasAudioDevice = hasDevice;
    audioEngine.needRenderSem = SDL_CreateSemaphore(0);
    audioEngine.engineThread = SDL_CreateThread(audioEngineThread, "audio", NULL);
}

static void audioStop(void) {
    if (!audioEngine.engineThread) {
        return;
    }
    atomic_store(&audioEngine.quitFlag, 1);
    SDL_SemPost(audioEngine.needRenderSem);
    SDL_WaitThread(audioEngine.engineThread, NULL);
    audioEngine.engineThread = NULL;
    for (int w = 0; w < audioEngine.numWorkers; w++) {
        SDL_SemPost(audioEngine.workerGo[w]);
        SDL_WaitThread(audioEngine.workerThreads[w], NULL);
    }
}

#endif /* APLUS_AUDIO_H */
