/* A+ MIDI Player - SDL2 + TinySoundFont MIDI player and black-MIDI visualizer. */
#include <SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Envelope/filter update granularity inside a voice (TinySoundFont default is 64).
 * Using 32 prevents a ~94 Hz block-locked staircase artifact on fast 5-12 kHz repeats. */
#define TSF_RENDER_EFFECTSAMPLEBLOCK 32
#define TSF_IMPLEMENTATION
#include "audio/tsf.h"

#include "midi/song.h"
#include "midi/events.h"
#include "midi/midi_load.h"
#include "audio/audio.h"
#include "render/draw_cpu.h"
#include "render/ui.h"

static int initWindowAndRenderer(AppState *app) {
    int winW = 1280;
    int winH = 720;
    const char *sizeEnv = SDL_getenv("APLUS_SIZE");
    if (sizeEnv) {
        sscanf(sizeEnv, "%dx%d", &winW, &winH);
    }

    app->window = SDL_CreateWindow(
        "A+ MIDI Player",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        winW, winH,
        SDL_WINDOW_RESIZABLE
    );
    if (app->window) {
        app->renderer = SDL_CreateRenderer(app->window, -1, SDL_RENDERER_PRESENTVSYNC);
        if (!app->renderer) {
            app->renderer = SDL_CreateRenderer(app->window, -1, SDL_RENDERER_SOFTWARE);
        }
    }
    if (!app->window || !app->renderer) {
        SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "Error", SDL_GetError(), NULL);
        return 0;
    }
    return 1;
}

static void renderFrame(AppState *app, int uiScale, int barH, int rollTop, int rollBot,
                        int kbHeight, double viewTime, int playing) {
    void *lockedPixels = NULL;
    int pitchBytes = 0;
    if (SDL_LockTexture(app->cpuTexture, NULL, &lockedPixels, &pitchBytes) != 0) {
        return;
    }

    canvas.pixels = lockedPixels;
    canvas.pitch = pitchBytes / 4;
    updateKeyLayout();
    drawRect(0, 0, canvas.width, rollTop, 0x0B0D12);
    drawRect(0, rollBot, canvas.width, canvas.height - rollBot, 0x0B0D12);

    if (app->song) {
        drawNotesCpu(app->song, rollTop, rollBot, viewTime, app->spanSec, app->colorByTrack);
    } else {
        drawRect(0, rollTop, canvas.width, rollBot - rollTop, 0x0B0D12);
        for (int k = 0; k < 128; k += 12) {
            drawRect(keyLayout.x[k], rollTop, 1, rollBot - rollTop, 0x1C2030);
        }
        memset(cpuDrawPool.activeKeys, 0, sizeof cpuDrawPool.activeKeys);
    }

    drawPianoKeyboard(rollBot, kbHeight, cpuDrawPool.activeKeys);
    drawHudOverlay(app, uiScale, barH, playing);

    SDL_UnlockTexture(app->cpuTexture);
    SDL_RenderCopy(app->renderer, app->cpuTexture, NULL, NULL);
    saveScreenshotIfRequested(app);
    SDL_RenderPresent(app->renderer);
}

int main(int argc, char **argv) {
    SDL_SetHint("SDL_WINDOWS_DPI_AWARENESS", "permonitorv2");
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "Error", SDL_GetError(), NULL);
        return 1;
    }

    AppState app = {
        .spanSec        = 2.0,
        .running        = 1,
        .mouseKey       = -1,
        .keyboardOctave = 60,
        .fps            = 60.0
    };
    if (!initWindowAndRenderer(&app)) {
        return 1;
    }

    const char *cpuScrollEnv = SDL_getenv("APLUS_CPU_SCROLL");
    cpuScrollCache.enabled = !(cpuScrollEnv && cpuScrollEnv[0] == '0');
    cpuScrollCache.verify = (SDL_getenv("APLUS_CPU_VERIFY") != NULL);

    initFallbackWaveTable();
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) == 0) {
        SDL_AudioSpec want = {
            .freq     = RATE,
            .format   = AUDIO_F32SYS,
            .channels = 2,
            .samples  = 1024,
            .callback = audioDeviceCallback
        };
        app.audioDevice = SDL_OpenAudioDevice(NULL, 0, &want, NULL, 0);
    }
    audioStart(app.audioDevice != 0); /* runs song clock even with no sound card */
    if (app.audioDevice) {
        SDL_PauseAudioDevice(app.audioDevice, 0);
    }
    startDrawWorkers();

    SDL_EventState(SDL_DROPFILE, SDL_ENABLE);
    if (argc > 1 && argv[1][0] != '-') {
        startSongLoad(&app, argv[1]);
    }

    app.perfFreq = SDL_GetPerformanceFrequency();
    app.prevCounter = SDL_GetPerformanceCounter();
    app.lastAudioChangeCounter = app.prevCounter;

    while (app.running) {
        if (!ensureWindowBuffers(&app)) {
            return 1;
        }
        int uiScale = (canvas.height >= 1300) ? 2 : 1;
        int barH = 30 * uiScale;
        int kbHeight = canvas.height / 8;
        int rollTop = barH;
        int rollBot = canvas.height - kbHeight;

        pollAppEvents(&app, uiScale, barH, rollBot);
        processPendingRequests(&app);

        int playing = 0;
        double viewTime = updateDisplayClock(&app, &playing);
        renderFrame(&app, uiScale, barH, rollTop, rollBot, kbHeight, viewTime, playing);
        SDL_Delay(1);
    }

    audioStop();
    if (cpuScrollCache.verify) {
        fprintf(stderr, "cpu verify: %lld differing pixels in total over the run (%lld scrolled frames)\n",
                cpuScrollCache.verifyMismatches, cpuScrollCache.scrolledFrames);
    }
    if (app.audioDevice) {
        SDL_CloseAudioDevice(app.audioDevice);
    }
    SDL_Quit();
    return 0;
}
