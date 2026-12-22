/* ui.h - File dialogs, input handling, clock smoothing, HUD rendering, and screenshot hook. */
#ifndef APLUS_UI_H
#define APLUS_UI_H

#include <SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#endif
#include "../midi/song.h"
#include "../midi/midi_load.h"
#include "../audio/audio.h"
#include "draw_cpu.h"

typedef struct {
    char buffer[8];
    int editing;
    int replaceOnNextDigit;
} VoicesInputBox;

/* Settings whose new value is shown briefly after a change. */
typedef enum {
    NOTICE_NONE,
    NOTICE_SILENT_NOTES,
    NOTICE_DIM,
    NOTICE_STAMPS,
    NOTICE_EFFECTS,
    NOTICE_DRUMS,
    NOTICE_COLOR
} Notice;

#define NOTICE_MS 1000

#define PANEL_FILL   0x0B0D12
#define PANEL_BORDER 0x2D3446

typedef struct {
    SDL_Window *window;
    SDL_Renderer *renderer;
    SDL_Texture *cpuTexture;
    SDL_AudioDeviceID audioDevice;

    Song *song;
    double spanSec;
    int colorMode;
    int running;
    int showHelp;
    int mouseKey;
    int barDragMode; /* 0 = none, 1 = seek bar, 2 = note size slider */
    int keyboardOctave;
    int openMidiRequested;
    int openSfRequested;

    /* Frame & clock smoothing */
    double fps;
    Uint64 perfFreq;
    Uint64 prevCounter;
    Uint64 lastAudioChangeCounter;
    double lastAudioPos;
    double audioRunFrom; /* audio position before the last change */
    double shownPos;
    long testFrame;
    int testQuitFrames;

    VoicesInputBox voicesBox;

    Notice notice;
    Uint32 noticeStart;
} AppState;

static void showNotice(AppState *app, Notice notice) {
    app->notice = notice;
    app->noticeStart = SDL_GetTicks();
}

static int openNativeFileDialog(int isSoundFont, char *outPath, int outSize) {
#ifdef _WIN32
    wchar_t widePath[4096] = {0};
    OPENFILENAMEW dialog = {0};
    dialog.lStructSize = sizeof dialog;
    dialog.lpstrFilter = isSoundFont
        ? L"SoundFont files\0*.sf2\0"
        : L"MIDI files\0*.mid;*.midi\0All files\0*.*\0";
    dialog.lpstrFile = widePath;
    dialog.nMaxFile = 4096;
    dialog.Flags = OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
    return GetOpenFileNameW(&dialog) &&
           WideCharToMultiByte(CP_UTF8, 0, widePath, -1, outPath, outSize, NULL, NULL);
#elif defined(__APPLE__)
    (void)isSoundFont;
    FILE *pipe = popen("osascript -e 'POSIX path of (choose file with prompt \"Open a MIDI file\")' 2>/dev/null", "r");
    if (!pipe) {
        return 0;
    }
    int ok = (fgets(outPath, outSize, pipe) != NULL);
    pclose(pipe);
    if (ok) {
        outPath[strcspn(outPath, "\n")] = '\0';
    }
    return ok && outPath[0] != '\0';
#else
    const char *cmd = NULL;
    if (system("command -v zenity >/dev/null 2>&1") == 0) {
        cmd = isSoundFont
            ? "zenity --file-selection --title='Open a SoundFont' --file-filter='SoundFont | *.sf2 *.SF2' 2>/dev/null"
            : "zenity --file-selection --title='Open a MIDI file' --file-filter='MIDI files | *.mid *.midi *.MID *.MIDI' --file-filter='All files | *' 2>/dev/null";
    } else if (system("command -v kdialog >/dev/null 2>&1") == 0) {
        cmd = isSoundFont
            ? "kdialog --getopenfilename . '*.sf2 *.SF2|SoundFont' 2>/dev/null"
            : "kdialog --getopenfilename . '*.mid *.midi *.MID *.MIDI|MIDI files' 2>/dev/null";
    }
    if (!cmd) {
        SDL_ShowSimpleMessageBox(
            SDL_MESSAGEBOX_INFORMATION,
            "No file picker found",
            "Install zenity or kdialog to use the Open button.\nYou can also drag a file onto the window or pass it on the command line.",
            NULL
        );
        return 0;
    }
    FILE *pipe = popen(cmd, "r");
    if (!pipe) {
        return 0;
    }
    int ok = (fgets(outPath, outSize, pipe) != NULL);
    pclose(pipe);
    if (ok) {
        outPath[strcspn(outPath, "\n")] = '\0';
    }
    return ok && outPath[0] != '\0';
#endif
}

/* File name without its directories. */
static const char *pathBasename(const char *path) {
    const char *name = path;
    for (const char *p = path; *p; p++) {
        if (*p == '/' || *p == '\\') {
            name = p + 1;
        }
    }
    return name;
}

static void startSongLoad(AppState *app, const char *path) {
    if (SDL_AtomicGet(&loadState) == 1) {
        return;
    }
    snprintf(loadFilePath, sizeof loadFilePath, "%s", path);

    /* Release the previous song first so two large files never overlap in memory. */
    Song *oldSong = app->song;
    app->song = NULL;
    audioSetSong(NULL, 0);
    songGeneration++;
    freeSong(oldSong);

    loadProgressReset();
    SDL_AtomicSet(&loadState, 1);
    SDL_Thread *thread = SDL_CreateThread(midiLoaderThread, "load", NULL);
    if (thread) {
        SDL_DetachThread(thread);
    } else {
        SDL_AtomicSet(&loadState, 0);
    }
}

static void voicesBoxBegin(VoicesInputBox *box) {
    snprintf(box->buffer, sizeof box->buffer, "%d", audioSettings.maxLayers);
    box->editing = 1;
    box->replaceOnNextDigit = 1;
    SDL_StartTextInput();
}

static void voicesBoxEnd(VoicesInputBox *box, int commit) {
    if (commit && box->buffer[0] != '\0') {
        int value = atoi(box->buffer);
        if (value < 1) value = 1;
        if (value > MAXL) value = MAXL;
        audioSetLayers(value);
    }
    box->editing = 0;
    SDL_StopTextInput();
}

static void voicesBoxType(VoicesInputBox *box, const char *text) {
    for (; *text; text++) {
        if (*text < '0' || *text > '9') {
            continue;
        }
        if (box->replaceOnNextDigit) {
            box->buffer[0] = '\0';
            box->replaceOnNextDigit = 0;
        }
        size_t len = strlen(box->buffer);
        if (len < 4) {
            box->buffer[len] = *text;
            box->buffer[len + 1] = '\0';
        }
    }
}

static void voicesBoxBackspace(VoicesInputBox *box) {
    if (box->replaceOnNextDigit) {
        box->buffer[0] = '\0';
        box->replaceOnNextDigit = 0;
    } else if (box->buffer[0] != '\0') {
        box->buffer[strlen(box->buffer) - 1] = '\0';
    }
}

static void initFallbackWaveTable(void) {
    for (int i = 0; i < 2048; i++) {
        double angle = i * 6.283185307 / 2048.0;
        double sample = sin(angle)
                      + 0.45 * sin(2.0 * angle)
                      + 0.22 * sin(3.0 * angle)
                      + 0.10 * sin(4.0 * angle)
                      + 0.05 * sin(6.0 * angle);
        fallbackWaveTable[i] = (float)(sample / 1.4);
    }
}

static int ensureWindowBuffers(AppState *app) {
    int winW, winH;
    SDL_GetRendererOutputSize(app->renderer, &winW, &winH);
    if (winW < 320) winW = 320;
    if (winH < 240) winH = 240;

    if (app->cpuTexture && winW == canvas.width && winH == canvas.height) {
        return 1;
    }

    canvas.width = winW;
    canvas.height = winH;
    if (app->cpuTexture) {
        SDL_DestroyTexture(app->cpuTexture);
    }
    app->cpuTexture = SDL_CreateTexture(
        app->renderer,
        SDL_PIXELFORMAT_ARGB8888,
        SDL_TEXTUREACCESS_STREAMING,
        winW, winH
    );
    return 1;
}

static void handleKeyEvent(AppState *app, const SDL_KeyboardEvent *ev) {
    static const SDL_Scancode PIANO_KEYS[13] = {
        SDL_SCANCODE_Z, SDL_SCANCODE_S, SDL_SCANCODE_X, SDL_SCANCODE_D,
        SDL_SCANCODE_C, SDL_SCANCODE_V, SDL_SCANCODE_G, SDL_SCANCODE_B,
        SDL_SCANCODE_H, SDL_SCANCODE_N, SDL_SCANCODE_J, SDL_SCANCODE_M,
        SDL_SCANCODE_COMMA
    };

    int isDown = (ev->type == SDL_KEYDOWN);
    SDL_Keycode key = ev->keysym.sym;

    if (app->voicesBox.editing) {
        if (isDown && (key == SDLK_RETURN || key == SDLK_KP_ENTER)) {
            voicesBoxEnd(&app->voicesBox, 1);
        } else if (isDown && key == SDLK_ESCAPE) {
            voicesBoxEnd(&app->voicesBox, 0);
        } else if (isDown && key == SDLK_BACKSPACE) {
            voicesBoxBackspace(&app->voicesBox);
        }
        return;
    }

    for (int i = 0; i < 13; i++) {
        if (ev->keysym.scancode == PIANO_KEYS[i] && !ev->repeat) {
            audioStrikeKey(app->keyboardOctave + i, isDown);
        }
    }
    if (!isDown) {
        return;
    }

    switch (key) {
    case SDLK_ESCAPE:
        app->running = 0;
        break;
    case SDLK_o:
        app->openMidiRequested = 1;
        break;
    case SDLK_SPACE:
        if (app->song) {
            if (!audioIsPlaying() && audioGetPosition() >= app->song->lengthSec) {
                audioSeek(-1.0);
            }
            audioPlay(!audioIsPlaying());
        }
        break;
    case SDLK_r:
        audioSeek(-1.0);
        break;
    case SDLK_LEFT:
        audioSeek(audioGetPosition() - 5.0);
        break;
    case SDLK_RIGHT:
        audioSeek(audioGetPosition() + 5.0);
        break;
    case SDLK_UP:
        app->spanSec /= 1.25;
        if (app->spanSec < 0.1) app->spanSec = 0.1;
        break;
    case SDLK_DOWN:
        app->spanSec *= 1.25;
        if (app->spanSec > 16.0) app->spanSec = 16.0;
        break;
    case SDLK_MINUS:
        if (audioSettings.speed > 0.15) audioSettings.speed -= 0.1;
        break;
    case SDLK_EQUALS:
        if (audioSettings.speed < 3.95) audioSettings.speed += 0.1;
        break;
    case SDLK_LEFTBRACKET:
        if (audioSettings.volume > 0.05f) audioSettings.volume -= 0.1f;
        break;
    case SDLK_RIGHTBRACKET:
        if (audioSettings.volume < 1.45f) audioSettings.volume += 0.1f;
        break;
    case SDLK_PAGEDOWN:
        if (app->keyboardOctave > 24) app->keyboardOctave -= 12;
        break;
    case SDLK_PAGEUP:
        if (app->keyboardOctave < 96) app->keyboardOctave += 12;
        break;
    case SDLK_SEMICOLON:
        if (audioSettings.minVelocity > 0) {
            audioSettings.minVelocity--;
            audioReseek();
            showNotice(app, NOTICE_SILENT_NOTES);
        }
        break;
    case SDLK_QUOTE:
        if (audioSettings.minVelocity < 126) {
            audioSettings.minVelocity++;
            audioReseek();
            showNotice(app, NOTICE_SILENT_NOTES);
        }
        break;
    case SDLK_k:
        stampsEnabled = !stampsEnabled;
        showNotice(app, NOTICE_STAMPS);
        break;
    case SDLK_e:
        effectsEnabled = !effectsEnabled;
        showNotice(app, NOTICE_EFFECTS);
        break;
    case SDLK_l:
        voicesBoxBegin(&app->voicesBox);
        break;
    case SDLK_p:
        audioSettings.drumsEnabled = !audioSettings.drumsEnabled;
        audioReseek();
        showNotice(app, NOTICE_DRUMS);
        break;
    case SDLK_i:
        dimSilentNotes = !dimSilentNotes;
        showNotice(app, NOTICE_DIM);
        break;
    case SDLK_t:
        app->colorMode = (app->colorMode + 1) % NUM_COLOR_MODES;
        showNotice(app, NOTICE_COLOR);
        break;
    case SDLK_F1:
        app->showHelp = !app->showHelp;
        break;
    case SDLK_F11:
    case SDLK_f: {
        Uint32 flags = SDL_GetWindowFlags(app->window);
        SDL_SetWindowFullscreen(app->window,
                                (flags & SDL_WINDOW_FULLSCREEN_DESKTOP) ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
        break;
    }
    default:
        break;
    }
}

static void handleMouseEvent(AppState *app, const SDL_Event *ev, int uiScale, int barH, int rollBot) {
    int mx, my, winW, winH;
    Uint32 buttons = SDL_GetMouseState(&mx, &my);
    SDL_GetWindowSize(app->window, &winW, &winH);
    mx = mx * canvas.width / (winW ? winW : 1);
    my = my * canvas.height / (winH ? winH : 1);

    if (ev->type == SDL_MOUSEBUTTONUP) {
        app->barDragMode = 0;
        if (app->mouseKey >= 0) {
            audioStrikeKey(app->mouseKey, 0);
            app->mouseKey = -1;
        }
    } else if (ev->type == SDL_MOUSEBUTTONDOWN) {
        int inVoicesBox = (mx >= canvas.width - 272 * uiScale &&
                           mx < canvas.width - 136 * uiScale &&
                           my >= barH + 4 * uiScale &&
                           my < barH + 26 * uiScale);
        if (app->voicesBox.editing && !inVoicesBox) {
            voicesBoxEnd(&app->voicesBox, 1);
        }
        if (inVoicesBox) {
            if (!app->voicesBox.editing) {
                voicesBoxBegin(&app->voicesBox);
            }
        } else if (my < barH) {
            if (mx < 70 * uiScale) {
                app->openMidiRequested = 1;
            } else {
                app->barDragMode = (mx >= canvas.width - SIZE_SLIDER_WIDTH * uiScale) ? 2 : 1;
            }
        } else if (mx > canvas.width - 130 * uiScale && my < barH + 30 * uiScale) {
            app->openSfRequested = 1;
        } else if (my >= rollBot) {
            int key = keyAtPoint(mx, my - rollBot, canvas.height - rollBot);
            app->mouseKey = key;
            audioStrikeKey(key, 1);
        }
    }

    if (app->barDragMode == 1 && (buttons & SDL_BUTTON_LMASK) && app->song) {
        double frac = (double)(mx - 70 * uiScale) / (canvas.width - (70 + SIZE_SLIDER_WIDTH) * uiScale);
        audioSeek(app->song->lengthSec * frac);
    }
    if (app->barDragMode == 2 && (buttons & SDL_BUTTON_LMASK)) {
        double norm = (double)(mx - (canvas.width - (SIZE_SLIDER_WIDTH - 62) * uiScale)) /
                      ((SIZE_SLIDER_WIDTH - 74) * uiScale);
        if (norm < 0.0) norm = 0.0;
        if (norm > 1.0) norm = 1.0;
        app->spanSec = 16.0 * pow(0.1 / 16.0, norm);
    }
}

static void pollAppEvents(AppState *app, int uiScale, int barH, int rollBot) {
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
        if (ev.type == SDL_QUIT) {
            app->running = 0;
        } else if (ev.type == SDL_TEXTINPUT) {
            if (app->voicesBox.editing) {
                voicesBoxType(&app->voicesBox, ev.text.text);
            }
        } else if (ev.type == SDL_DROPFILE) {
            startSongLoad(app, ev.drop.file);
            SDL_free(ev.drop.file);
        } else if (ev.type == SDL_KEYDOWN || ev.type == SDL_KEYUP) {
            handleKeyEvent(app, &ev.key);
        } else if (ev.type == SDL_MOUSEBUTTONDOWN ||
                   ev.type == SDL_MOUSEBUTTONUP ||
                   ev.type == SDL_MOUSEMOTION) {
            handleMouseEvent(app, &ev, uiScale, barH, rollBot);
        }
    }
}

static void processPendingRequests(AppState *app) {
    if (app->openSfRequested) {
        app->openSfRequested = 0;
        char path[4096];
        if (openNativeFileDialog(1, path, sizeof path)) {
            tsf *sf = tsf_load_filename(path);
            if (sf) {
                tsf_set_output(sf, TSF_STEREO_INTERLEAVED, RATE, -10.f);
                audioSetSoundFont(sf);
            } else {
                SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "SoundFont", "Could not load it", app->window);
            }
        }
    }

    if (app->openMidiRequested) {
        app->openMidiRequested = 0;
        char path[4096];
        if (openNativeFileDialog(0, path, sizeof path)) {
            startSongLoad(app, path);
        }
    }

    int state = SDL_AtomicGet(&loadState);
    if (state == 2) {
        songGeneration++;
        freeSong(app->song);
        app->song = pendingLoadedSong;
        pendingLoadedSong = NULL;
        audioSetSong(app->song, 1);

        snprintf(currentSongName, sizeof currentSongName, "%.120s", pathBasename(loadFilePath));
        loadError[0] = '\0';
        SDL_AtomicSet(&loadState, 0);
    } else if (state == 3) {
        SDL_AtomicSet(&loadState, 0);
    }
}

/* Smooth display clock. The audio position only moves once per device buffer, to where that buffer ends, so the position being
 * heard runs from the previous value to the current one in the meantime. A pause needs no special case: the last buffer plays
 * out and the position rests at its end; after a resume it starts to move with the first buffer that holds music again. */
static double updateDisplayClock(AppState *app, int *playingOut) {
    const double bufferSec = 1024.0 / RATE;
    Uint64 now = SDL_GetPerformanceCounter();
    double dt = (double)(now - app->prevCounter) / (double)app->perfFreq;
    app->prevCounter = now;
    if (dt > 0.0) {
        app->fps = app->fps * 0.95 + 0.05 / dt;
    }

    double speed = audioSettings.speed;
    double audioPos = audioGetPosition();
    int moving = audioIsMoving();
    if (audioPos != app->lastAudioPos) {
        double step = audioPos - app->lastAudioPos;
        /* after a seek there is no previous position to run from */
        int jumped = step < 0.0 || step > 5.0 * bufferSec * speed;
        app->audioRunFrom = !jumped ? app->lastAudioPos : moving ? audioPos - bufferSec * speed : audioPos;
        app->lastAudioPos = audioPos;
        app->lastAudioChangeCounter = now;
    }

    /* while the song runs, a late buffer may be bridged by one more buffer length, but never by more */
    double target = app->audioRunFrom + (double)(now - app->lastAudioChangeCounter) / (double)app->perfFreq * speed;
    double limit = audioPos + (moving ? bufferSec * speed : 0.0);
    if (target > limit) {
        target = limit;
    }

    if (fabs(target - app->shownPos) > 0.08 * (speed > 1.0 ? speed : 1.0)) {
        app->shownPos = target;
    } else if (moving) {
        app->shownPos += dt * speed;
        app->shownPos += (target - app->shownPos) * 0.05;
    } else if (app->shownPos < target) {
        /* play out the last buffer; being slightly ahead of it is left alone, so nothing runs backwards */
        app->shownPos += dt * speed;
        if (app->shownPos > target) {
            app->shownPos = target;
        }
    }

    double viewTime = app->shownPos;
    const char *viewEnv = SDL_getenv("APLUS_VIEW");
    if (viewEnv) {
        const char *stepEnv = SDL_getenv("APLUS_STEP");
        double step = stepEnv ? atof(stepEnv) : 0.0;
        long frameIdx = app->song ? app->testFrame++ : 0;
        viewTime = atof(viewEnv) + frameIdx * step;
    }

    const char *quitEnv = SDL_getenv("APLUS_QUIT");
    if (app->song && quitEnv && ++app->testQuitFrames == atoi(quitEnv)) {
        app->running = 0;
    }

    *playingOut = audioIsPlaying();
    return viewTime;
}

static void drawPianoKeyboard(int rollBot, int keyboardHeight, const uint32_t *activeKeys) {
    for (int black = 0; black < 2; black++) { /* white keys first, black keys on top */
        int h = black ? blackKeyHeight(keyboardHeight) : keyboardHeight;
        for (int k = 0; k < 128; k++) {
            if (isBlackKey(k) != black) {
                continue;
            }
            int x = keyLayout.x[k];
            int w = keyLayout.w[k];
            uint32_t color = black ? 0x20232B : 0xE8EAF0;
            if (activeKeys[k]) {
                color = activeKeys[k] & 0xFFFFFFu;
            } else if (audioSettings.liveKeys[k]) {
                color = 0x4DA3FF;
            }
            if (black) {
                drawRect(x, rollBot, w, h, 0x0B0D12); /* outline, keeps lit keys apart from lit neighbours */
                drawRect(x + (w > 3), rollBot, w > 3 ? w - 2 : w, h - 1, color);
            } else {
                drawRect(x, rollBot, w, h, color);
                drawRect(x, rollBot, 1, h, 0x9A9EA9); /* the joint with the key to the left */
            }
        }
    }
    drawRect(0, rollBot - 2, canvas.width, 2, 0xC8324B);
}

static int textWidth(const char *text, int scale) {
    int numChars = 0;
    for (; *text; text++) {
        numChars += ((unsigned char)*text & 0xC0) != 0x80; /* UTF-8 continuation bytes take no space */
    }
    return numChars * 8 * scale;
}

static void drawTextCentered(int y, const char *text, uint32_t color, int scale) {
    drawText((canvas.width - textWidth(text, scale)) / 2, y, text, color, scale);
}

/* Copies a name, cut to at most maxBytes with "..." at the end. */
static void shortenName(char *out, size_t size, const char *name, int maxBytes) {
    if ((int)strlen(name) <= maxBytes) {
        snprintf(out, size, "%s", name);
        return;
    }
    int keep = maxBytes > 3 ? maxBytes - 3 : 0;
    while (keep > 0 && ((unsigned char)name[keep] & 0xC0) == 0x80) {
        keep--; /* not inside a UTF-8 character */
    }
    snprintf(out, size, "%.*s...", keep, name);
}

/* The box behind text, so that it stays readable over the notes. */
static void drawPanel(int x, int y, int w, int h, uint32_t border, int uiScale) {
    drawRect(x, y, w, h, border);
    drawRect(x + uiScale, y + uiScale, w - 2 * uiScale, h - 2 * uiScale, PANEL_FILL);
}

static void drawNoteSizeSlider(int uiScale, int barH, double spanSec) {
    int x0 = canvas.width - SIZE_SLIDER_WIDTH * uiScale;
    int trackX = canvas.width - (SIZE_SLIDER_WIDTH - 62) * uiScale;
    int trackW = (SIZE_SLIDER_WIDTH - 74) * uiScale;
    double norm = log(spanSec / 16.0) / log(0.1 / 16.0);

    drawRect(x0, 0, SIZE_SLIDER_WIDTH * uiScale, barH, 0x171A23);
    drawText(x0 + 8 * uiScale, 7 * uiScale, "Notes:", 0xFFFFFF, uiScale);
    drawRect(trackX, 14 * uiScale, trackW, 3 * uiScale, 0x4A5268);
    drawRect(trackX + (int)(norm * trackW) - 4 * uiScale, 6 * uiScale, 8 * uiScale, 19 * uiScale, 0x4DA3FF);
}

static void drawVoicesPerKeyBox(const VoicesInputBox *box, int uiScale, int barH) {
    int x = canvas.width - 272 * uiScale;
    int y = barH + 4 * uiScale;
    drawPanel(x, y, 130 * uiScale, 22 * uiScale, box->editing ? 0x4DA3FF : PANEL_BORDER, uiScale);
    drawText(x + 6 * uiScale, y + 3 * uiScale, "Voices/key", 0xC9D1E0, uiScale);

    char valText[16];
    if (box->editing) {
        snprintf(valText, sizeof valText, "%s_", box->buffer);
    } else {
        snprintf(valText, sizeof valText, "%d", audioSettings.maxLayers);
    }
    drawText(x + 88 * uiScale, y + 3 * uiScale, valText, box->editing ? 0xFFFFFF : 0xFFC94D, uiScale);
}

/* The file from left to right in the colours of its tracks and channels (as COLOR_BY_PART): dark once read, bright once its notes are merged. */
static void drawLoadProgress(int x, int y, int w, int h) {
    int merged = SDL_AtomicGet(&loadSlicesMerged);
    int numRead = SDL_AtomicGet(&loadSlicesRead);
    for (int from = 0, to; from < numRead; from = to) {
        int part = loadSlicePart[from];
        int limit = from < merged ? merged : numRead;
        for (to = from + 1; to < limit && loadSlicePart[to] == part; to++) {
        }
        uint32_t color = partColor(part);
        int x0 = from * w / LOAD_SLICES;
        int x1 = to * w / LOAD_SLICES;
        drawRect(x + x0, y, x1 - x0, h, from < merged ? color : (color >> 1) & 0x7F7F7Fu);
    }
}

/* Name, status and progress bar of the file being loaded: in the middle of the window, but not above minY. */
static void drawLoadBox(int uiScale, int minY) {
    int w = 560 * uiScale;
    if (w > canvas.width - 16 * uiScale) {
        w = canvas.width - 16 * uiScale;
    }
    int h = 92 * uiScale;
    int x = (canvas.width - w) / 2;
    int y = (canvas.height - h) / 2;
    if (y < minY) y = minY;
    if (y > canvas.height - h) y = canvas.height - h;

    int inX = x + 12 * uiScale;
    int inW = w - 24 * uiScale;
    char name[256];
    char line[300];
    shortenName(name, sizeof name, pathBasename(loadFilePath), inW / (8 * uiScale) - 13); /* leaves room for "Loading " and the percentage */
    snprintf(line, sizeof line, "Loading %s", name);
    drawPanel(x, y, w, h, PANEL_BORDER, uiScale);
    drawText(inX, y + 10 * uiScale, line, 0xFFFFFF, uiScale);

    loadStatusText(line, sizeof line);
    drawText(inX, y + 32 * uiScale, line, 0xC9D1E0, uiScale);
    snprintf(line, sizeof line, "%d%%", loadProgressPercent());
    drawText(inX + inW - textWidth(line, uiScale), y + 10 * uiScale, line, 0xFFC94D, uiScale);

    drawPanel(inX, y + 56 * uiScale, inW, 24 * uiScale, PANEL_BORDER, uiScale);
    drawLoadProgress(inX + uiScale, y + 57 * uiScale, inW - 2 * uiScale, 22 * uiScale);
}

#define STAT_ROW_H 20

/* Lines of text in a box at the left. */
static void drawStatBox(int uiScale, int y, const char lines[][512], int numLines, uint32_t color) {
    int w = 0;
    for (int i = 0; i < numLines; i++) {
        int lineW = textWidth(lines[i], uiScale);
        w = lineW > w ? lineW : w;
    }
    drawPanel(4 * uiScale, y, w + 12 * uiScale, (numLines * STAT_ROW_H + 4) * uiScale, PANEL_BORDER, uiScale);
    for (int i = 0; i < numLines; i++) {
        drawText(10 * uiScale, y + (4 + i * STAT_ROW_H) * uiScale, lines[i], color, uiScale);
    }
}

/* The progress of the song as a fill of the top bar, with its name on top. */
static void drawPlaybackBar(const AppState *app, int uiScale, int barH, int playing) {
    int barW = canvas.width - (70 + SIZE_SLIDER_WIDTH) * uiScale;
    double frac = app->shownPos / app->song->lengthSec;
    if (frac < 0.0) frac = 0.0;
    if (frac > 1.0) frac = 1.0;
    drawRect(70 * uiScale, 0, (int)(frac * barW), barH, 0x2B3A5C);

    char line[512];
    char tracks[32];
    char name[256];
    snprintf(tracks, sizeof tracks, " | %d track%s", app->song->numTracks, app->song->numTracks == 1 ? "" : "s");
    /* long names are cut so that the track count stays left of the slider */
    int maxName = (barW - 16 * uiScale) / (8 * uiScale) - (int)strlen(tracks) - 3;
    shortenName(name, sizeof name, currentSongName, maxName < 8 ? 8 : maxName);
    snprintf(line, sizeof line, "%-2s %s%s", playing ? ">" : "||", name, tracks);
    drawText(78 * uiScale, 7 * uiScale, line, 0xFFFFFF, uiScale);
}

#define NUM_STAT_ROWS 5

static void drawStats(const AppState *app, int uiScale, int barH) {
    char lines[NUM_STAT_ROWS][512];
    int bucket = (int)(app->shownPos * 100.0);
    if (bucket < 0) bucket = 0;
    if (bucket >= app->song->numCumBuckets) bucket = app->song->numCumBuckets - 1;
    uint64_t passed = app->song->cumNotes[bucket];
    uint64_t nps = passed - app->song->cumNotes[bucket > 100 ? bucket - 100 : 0];

    char passedStr[32], totalStr[32], npsStr[32];
    formatWithCommas(passed, passedStr);
    formatWithCommas(app->song->totalNotes, totalStr);
    formatWithCommas(nps, npsStr);
    int curSec = app->shownPos < 0.0 ? 0 : (int)app->shownPos;
    int lenSec = (int)app->song->lengthSec;

    snprintf(lines[0], sizeof lines[0], "%d:%02d / %d:%02d", curSec / 60, curSec % 60, lenSec / 60, lenSec % 60);
    snprintf(lines[1], sizeof lines[1], "notes %s / %s", passedStr, totalStr);
    snprintf(lines[2], sizeof lines[2], "nps %s", npsStr);
    snprintf(lines[3], sizeof lines[3], "speed %.1fx | %.0f fps", audioSettings.speed, app->fps);
    int stamped = atomic_load(&audioEngine.statStampedNotes);
    if (stamped) {
        snprintf(lines[4], sizeof lines[4], "snd %d + %d stamped | load %d%%",
                 atomic_load(&audioEngine.statActiveVoices), stamped, atomic_load(&audioEngine.statCpuLoadPct));
    } else {
        snprintf(lines[4], sizeof lines[4], "snd %d | load %d%%",
                 atomic_load(&audioEngine.statActiveVoices), atomic_load(&audioEngine.statCpuLoadPct));
    }
    drawStatBox(uiScale, barH + 4 * uiScale, lines, NUM_STAT_ROWS, 0xC9D1E0);

    if (app->notice == NOTICE_NONE || SDL_GetTicks() - app->noticeStart >= NOTICE_MS) {
        return;
    }
    char *line = lines[0];
    size_t size = sizeof lines[0];
    switch (app->notice) {
    case NOTICE_SILENT_NOTES: {
        uint64_t silentCount = 0;
        for (int v = 0; v <= audioSettings.minVelocity; v++) {
            silentCount += app->song->velocityHist[v];
        }
        char countStr[32];
        formatWithCommas(silentCount, countStr);
        snprintf(line, size, "silent notes %s | velocity %d or lower", countStr, audioSettings.minVelocity);
        break;
    }
    case NOTICE_STAMPS:
        snprintf(line, size, "stamps %s", stampsEnabled ? "on" : "off");
        break;
    case NOTICE_EFFECTS:
        snprintf(line, size, "reverb and chorus %s", effectsEnabled ? "on" : "off");
        break;
    case NOTICE_DIM:
        snprintf(line, size, "dim silent notes %s", dimSilentNotes ? "on" : "off");
        break;
    case NOTICE_DRUMS:
        snprintf(line, size, "drums %s", audioSettings.drumsEnabled ? "on" : "off");
        break;
    default:
        snprintf(line, size, "colour by %s", COLOR_MODE_NAMES[app->colorMode]);
        break;
    }
    drawStatBox(uiScale, barH + (12 + NUM_STAT_ROWS * STAT_ROW_H) * uiScale, lines, 1, 0xFFC94D);
}

/* Name and invitation shown while no song is open. Returns the y below the box. */
static int drawTitleBox(int uiScale, int y) {
    const char *msg = "Runs about 1 billion notes! (this depends on ram), try a black mid file!";
    int msgScale = textWidth(msg, 2 * uiScale) + 24 * uiScale <= canvas.width ? 2 * uiScale : uiScale;
    int w = textWidth(msg, msgScale) + 24 * uiScale;
    drawPanel((canvas.width - w) / 2, y, w, 106 * uiScale, PANEL_BORDER, uiScale);
    drawTextCentered(y + 8 * uiScale, "A+ MIDI Player", 0xFFFFFF, 3 * uiScale);
    drawTextCentered(y + 64 * uiScale, msg, 0xFFC94D, msgScale);
    return y + 106 * uiScale;
}

/* Returns the y below the box. */
static int drawHelpBox(int uiScale, int y) {
    static const char *const HELP_LINES[] = {
        "Space  play / pause      R  restart",
        "Left/Right  skip 5s      Up/Down  note size",
        "- =  speed               [ ]  volume",
        "T  colour by channel / track / track+channel",
        "F or F11  fullscreen     F1  help     Esc  quit",
        "Play piano: Z S X D C V G B H N J M ,",
        "PageUp/PageDown  octave   or click keys",
        "; '  silent-note limit     P  drums",
        "I  dim silent notes     L  voices per key (pool = 128 x)     K  stamps on/off",
        "E  reverb and chorus on/off"
    };
    const int numLines = (int)(sizeof HELP_LINES / sizeof HELP_LINES[0]);
    int w = 0;
    for (int i = 0; i < numLines; i++) {
        int lineW = textWidth(HELP_LINES[i], uiScale);
        w = lineW > w ? lineW : w;
    }
    int x = (canvas.width - w) / 2;
    int h = (numLines * 22 + 14) * uiScale;
    drawPanel(x - 12 * uiScale, y, w + 24 * uiScale, h, PANEL_BORDER, uiScale);
    for (int i = 0; i < numLines; i++) {
        drawText(x, y + (10 + i * 22) * uiScale, HELP_LINES[i], 0xC9D1E0, uiScale);
    }
    return y + h;
}

static void drawHudOverlay(const AppState *app, int uiScale, int barH, int playing) {
    drawRect(0, 0, canvas.width, barH, 0x171A23);
    drawRect(4 * uiScale, 4 * uiScale, 62 * uiScale, 22 * uiScale, 0x2D3446);
    drawText(19 * uiScale, 7 * uiScale, "Open", 0xFFFFFF, uiScale);

    int state = SDL_AtomicGet(&loadState);
    if (app->song) {
        drawPlaybackBar(app, uiScale, barH, playing);
        drawStats(app, uiScale, barH);
    } else if (state != 1) {
        drawText(78 * uiScale, 7 * uiScale,
                 "Drop a .mid file on this window, or either press the letter o capital, try it for yourself :D",
                 0xFFFFFF, uiScale);
    }

    drawNoteSizeSlider(uiScale, barH, app->spanSec);
    drawVoicesPerKeyBox(&app->voicesBox, uiScale, barH);
    drawRect(canvas.width - 130 * uiScale, barH + 4 * uiScale, 124 * uiScale, 22 * uiScale, 0x2D3446);
    drawText(canvas.width - 120 * uiScale, barH + 7 * uiScale, "Add your SF!", 0xFFFFFF, uiScale);

    /* the boxes in the middle, stacked below the stats and buttons */
    int idle = !app->song && state != 1;
    int gap = 8 * uiScale;
    int y = barH + (idle ? 30 : 40 + NUM_STAT_ROWS * STAT_ROW_H) * uiScale;
    if (idle) {
        int titleY = canvas.height / 4 - 100 * uiScale;
        y = drawTitleBox(uiScale, titleY > y ? titleY : y) + gap;
    } else if (y < canvas.height / 4) {
        y = canvas.height / 4;
    }
    if (app->showHelp || idle) {
        y = drawHelpBox(uiScale, y) + gap;
    }
    if (state == 1) {
        drawLoadBox(uiScale, app->showHelp ? y : 0);
    } else if (loadError[0] != '\0') {
        int w = textWidth(loadError, 2 * uiScale) + 24 * uiScale;
        drawPanel((canvas.width - w) / 2, y, w, 48 * uiScale, 0xFF6B6B, uiScale);
        drawTextCentered(y + 8 * uiScale, loadError, 0xFF6B6B, 2 * uiScale);
    }
}

static void saveScreenshotIfRequested(AppState *app) {
    const char *shotPath = SDL_getenv("BMP_SHOT");
    if (!shotPath || !app->song) {
        return;
    }
    const char *viewEnv = SDL_getenv("APLUS_VIEW");
    const char *shotFrameEnv = SDL_getenv("APLUS_SHOT");
    int ready = viewEnv
        ? (app->testFrame >= (shotFrameEnv ? atol(shotFrameEnv) : 1))
        : (app->shownPos > 3.0);
    if (!ready) {
        return;
    }

    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, canvas.width, canvas.height, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) {
        return;
    }
    SDL_RenderReadPixels(app->renderer, NULL, SDL_PIXELFORMAT_ARGB8888, surface->pixels, surface->pitch);

    SDL_SaveBMP(surface, shotPath);
    SDL_FreeSurface(surface);
    printf("notes=%llu len=%.1f fps=%.0f\n",
           (unsigned long long)app->song->totalNotes,
           app->song->lengthSec,
           app->fps);
    app->running = 0;
}

#endif /* APLUS_UI_H */
