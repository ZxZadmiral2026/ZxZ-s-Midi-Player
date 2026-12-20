/* draw_cpu.h - Software pixel drawing primitives and multi-threaded note-roll rasterizer. */
#ifndef APLUS_DRAW_CPU_H
#define APLUS_DRAW_CPU_H

#include <SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "font.h"
#include "../midi/song.h"
#include "../audio/audio_config.h"

#define SIZE_SLIDER_WIDTH 210
#define MAX_DRAW_THREADS  16

typedef struct {
    uint32_t *pixels;
    int width;
    int height;
    int pitch; /* pixels per row */
} Canvas;

static Canvas canvas;
static int dimSilentNotes = 0;
static unsigned songGeneration = 0;
static const Song *currentRenderSong = NULL;

static const uint32_t NOTE_PALETTE[16] = {
    0xFF4D6D, 0x4DA3FF, 0x5CE67A, 0xFFC94D,
    0xB975FF, 0x3DE0D0, 0xFF8A3D, 0xFF6BD6,
    0xA8E63D, 0x6B7BFF, 0xFFE95C, 0x45C4FF,
    0xFF5C5C, 0x7DFFB8, 0xD98CFF, 0xC9D1E0
};

enum {
    COLOR_BY_CHANNEL,
    COLOR_BY_TRACK,
    COLOR_BY_PART, /* track + channel: tells the channels inside one track apart as well */
    NUM_COLOR_MODES
};
static const char *const COLOR_MODE_NAMES[NUM_COLOR_MODES] = { "channel", "track", "track+channel" };

/* The first 16 parts get the palette as it is, the next 16 a pale and the 16 after that a deeper version of it. */
static uint32_t partColor(int part) {
    uint32_t color = NOTE_PALETTE[part & 15];
    int shade = (part >> 4) % 3;
    if (shade == 1) {
        return ((color >> 1) & 0x7F7F7Fu) + 0x7F7F7Fu;
    }
    if (shade == 2) {
        return ((color >> 1) & 0x7F7F7Fu) + ((color >> 3) & 0x1F1F1Fu);
    }
    return color;
}

/* Colour of every track + channel pair, indexed like Song.partNumbers (the top byte of a note's meta). */
static uint32_t noteColors[256];

static void updateNoteColors(const Song *song, int colorMode) {
    for (int i = 0; i < 256; i++) {
        if (colorMode == COLOR_BY_PART) {
            noteColors[i] = partColor(song->partNumbers[i] ? song->partNumbers[i] - 1 : 0);
        } else {
            noteColors[i] = NOTE_PALETTE[colorMode == COLOR_BY_TRACK ? i >> 4 : i & 15];
        }
    }
}

static inline void drawRect(int x, int y, int w, int h, uint32_t color) {
    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x + w > canvas.width) {
        w = canvas.width - x;
    }
    if (y + h > canvas.height) {
        h = canvas.height - y;
    }
    uint32_t argb = 0xFF000000u | color;
    for (int row = 0; row < h; row++) {
        uint32_t *dst = canvas.pixels + (size_t)(y + row) * canvas.pitch + x;
        for (int col = 0; col < w; col++) {
            dst[col] = argb;
        }
    }
}

static inline void drawText(int x, int y, const char *str, uint32_t color, int scale) {
    for (; *str && x < canvas.width; str++, x += 8 * scale) {
        int ch = (unsigned char)*str;
        if (ch < 32 || ch > 126) {
            if ((ch & 0xC0) == 0x80) {
                x -= 8 * scale; /* skip UTF-8 continuation bytes */
                continue;
            }
            ch = '?';
        }
        for (int row = 0; row < 16; row++) {
            for (int bit = 0; bit < 8; bit++) {
                if ((FONT[ch - 32][row] >> bit) & 1) {
                    drawRect(x + bit * scale, y + row * scale, scale, scale, color);
                }
            }
        }
    }
}

static inline int isBlackKey(int midiKey) {
    int note = midiKey % 12;
    return note == 1 || note == 3 || note == 6 || note == 8 || note == 10;
}

/* Horizontal layout shared by the keyboard, the note lanes and the mouse: white keys split the width evenly and touch, each
 * black key sits centred on the joint of its two white neighbours. */
typedef struct {
    int width; /* canvas width the layout was made for */
    int x[128];
    int w[128];
} KeyLayout;

static KeyLayout keyLayout;

static void updateKeyLayout(void) {
    if (keyLayout.width == canvas.width) {
        return;
    }
    keyLayout.width = canvas.width;
    int numWhite = 0;
    for (int k = 0; k < 128; k++) {
        numWhite += !isBlackKey(k);
    }
    int blackW = (canvas.width * 6 + numWhite * 5) / (numWhite * 10); /* 0.6 white keys */
    if (blackW < 1) {
        blackW = 1;
    }
    for (int k = 0, white = 0; k < 128; k++) {
        int x = white * canvas.width / numWhite; /* left edge of white key `white`, also the joint before it */
        if (isBlackKey(k)) {
            keyLayout.x[k] = x - blackW / 2;
            keyLayout.w[k] = blackW;
        } else {
            white++;
            keyLayout.x[k] = x;
            keyLayout.w[k] = white * canvas.width / numWhite - x;
        }
    }
}

static inline int blackKeyHeight(int keyboardHeight) {
    return keyboardHeight * 5 / 8;
}

/* Key under a point of the keyboard; y counts from its top edge. */
static int keyAtPoint(int x, int y, int keyboardHeight) {
    updateKeyLayout();
    int hit = 0;
    for (int k = 0; k < 128; k++) {
        int inside = (x >= keyLayout.x[k] && x < keyLayout.x[k] + keyLayout.w[k]);
        if (inside && isBlackKey(k) && y < blackKeyHeight(keyboardHeight)) {
            return k;
        }
        if (inside && !isBlackKey(k)) {
            hit = k;
        }
    }
    return hit;
}

static inline int skipFind(int *skip, int idx) {
    while (skip[idx] != idx) {
        skip[idx] = skip[skip[idx]];
        idx = skip[idx];
    }
    return idx;
}

/* Ring-buffer scroll cache for the CPU note roll:
 * Rows are indexed as floor((start - originTime) * pixelsPerSec) - scrollRows,
 * so each note stays on the exact same row relative to others while scrolling. */
typedef struct {
    uint32_t *buffer;
    size_t capPixels;
    int valid;
    int width;
    int height;
    int top;
    int bot;
    int colorMode;
    int dimSilent;
    int minVelocity;
    double spanSec;
    double originTime;
    long long scrollRows;
    const Song *song;
    unsigned generation;
    int enabled;
    int verify;
    long long verifyMismatches;
    long long scrolledFrames;
} CpuScrollCache;

static CpuScrollCache cpuScrollCache;

/* Worker pool for drawing the note lanes in parallel. Black lanes overlap their white neighbours, so a work unit is a run of
 * keys between two white keys without a black one in between (C..E or F..B): units never touch the same pixels. */
#define KEY_GROUPS 22 /* 10 octaves and C..E, F..G of the eleventh */

static inline int keyGroupStart(int group) {
    int start = group / 2 * 12 + (group & 1) * 5;
    return start < 128 ? start : 128;
}

/* Blocks decoded for drawing. Each key looks at two places: the rows scrolling in and the play line. */
static NoteCursor drawNoteCursors[128][2];

typedef struct {
    SDL_sem *go[MAX_DRAW_THREADS];
    SDL_sem *done;
    SDL_atomic_t nextGroup;
    int numThreads;
    int height;
    int *skip[MAX_DRAW_THREADS];
    int skipCap;
    int numStrips;
    int stripLo[2];
    int stripHi[2];
    int ringOffset;
    double viewTime;
    double originTime;
    double pixelsPerSec;
    long long scrollRows;
    uint32_t *layer;
    uint32_t activeKeys[128];
} CpuDrawPool;

static CpuDrawPool cpuDrawPool;

static void drawKeyColumn(NoteCursor *cursor, const KeyTrack *key, int x, int width, int height,
                          int rowLo, int rowHi, double originTime, long long scrollRows,
                          double pixelsPerSec, int *skip,
                          uint32_t *layer, int ringOffset) {
    uint32_t loBlock = 0;
    uint32_t hiBlock = (key->len + KEY_BLOCK_SIZE - 1) / KEY_BLOCK_SIZE;
    double queryBase = originTime + scrollRows / pixelsPerSec;
    double aliveTime = queryBase + (double)rowLo / pixelsPerSec;

    while (loBlock < hiBlock) {
        uint32_t mid = loBlock + (hiBlock - loBlock) / 2;
        if (key->prefixMaxEnd[mid] <= aliveTime) {
            loBlock = mid + 1;
        } else {
            hiBlock = mid;
        }
    }

    uint32_t loIdx = loBlock * KEY_BLOCK_SIZE;
    uint32_t lastIdx = findKeyStartIndex(cursor, key, (float)(queryBase + (double)(rowHi + 3) / pixelsPerSec)); /* a bit above: outlines depend on the next note */

    for (int i = 0; i <= height; i++) {
        skip[i] = (i < rowLo) ? rowLo : i; /* rows outside strip count as already painted */
    }
    int rowsLeft = rowHi - rowLo;
    long long nextRow = height + 4LL; /* where the following note starts */

    for (uint32_t i = lastIdx; i > loIdx && rowsLeft > 0;) {
        if (i % KEY_BLOCK_SIZE == 0) {
            uint32_t blk = i / KEY_BLOCK_SIZE - 1;
            double blockEndRow = (key->blockMaxEnd[blk] - originTime) * pixelsPerSec;
            if (blockEndRow <= (double)scrollRows) {
                i -= KEY_BLOCK_SIZE;
                continue;
            }
            long long r0 = (long long)floor((key->blocks[blk].startSec - originTime) * pixelsPerSec) - scrollRows;
            long long r1 = (long long)floor(blockEndRow) - scrollRows + 1;
            long long blockRow = r0;
            if (r0 < 0) r0 = 0;
            if (r1 > rowHi) r1 = rowHi;
            if (r0 >= r1 || (int)r0 >= rowHi || skipFind(skip, (int)r0) >= (int)r1) {
                nextRow = blockRow;
                i -= KEY_BLOCK_SIZE;
                continue;
            }
        }

        const Note *note = noteCursorAt(cursor, key, --i);
        double endPos = (noteEndSec(note) - originTime) * pixelsPerSec;
        if (endPos <= (double)scrollRows) {
            continue;
        }

        uint32_t color = noteColors[note->meta >> 24];
        if (noteVelocity(note) <= audioSettings.minVelocity && dimSilentNotes) {
            color = (color >> 2) & 0x3F3F3Fu;
        }

        /* r counts rows upward from the keyboard line */
        long long q0 = (long long)floor((note->startSec - originTime) * pixelsPerSec) - scrollRows;
        long long q1 = (long long)floor(endPos) - scrollRows;
        int r0 = q0 < 0 ? 0 : (q0 > height ? height : (int)q0);
        int r1 = q1 > height ? height : (int)q1;
        if (r1 <= r0) {
            r1 = r0 + 1;
        }
        if (r1 > height) {
            r1 = height;
        }
        int r1Clip = r1 < rowHi ? r1 : rowHi;
        uint32_t edgeColor = (color >> 1) & 0x7F7F7Fu;
        /* Every note has a dark first row, except a tiny one standing free, which would vanish. Where tiny notes touch, the
         * outlines stay: they are all that tells the notes apart, and dense passages turn darker the denser they get. */
        int outlined = (r1 - r0 > 2 || nextRow <= r1);
        nextRow = q0;

        for (int r = skipFind(skip, r0); r < r1Clip; r = skipFind(skip, r + 1)) {
            int ringRow = ringOffset + r;
            if (ringRow >= height) {
                ringRow -= height;
            }
            uint32_t *dst = layer + (size_t)ringRow * canvas.width + x;
            uint32_t fill = 0xFF000000u | ((r == r0 && outlined) ? edgeColor : color);
            for (int col = 0; col < width; col++) {
                dst[col] = fill;
            }
            if (width > 3) {
                dst[0] = 0xFF000000u | edgeColor;
                dst[width - 1] = 0xFF000000u | edgeColor;
            }
            skip[r] = r + 1;
            rowsLeft--;
        }
    }
}

/* Color of a piano key if a note is active now; very short notes flash for 40 ms. */
static uint32_t getPressedKeyColor(NoteCursor *cursor, const KeyTrack *key, double timeSec) {
    uint32_t i = findKeyStartIndex(cursor, key, (float)timeSec + 1e-6f);
    while (i > 0) {
        uint32_t blk = (i - 1) / KEY_BLOCK_SIZE;
        if (key->prefixMaxEnd[blk] <= timeSec - 0.04) {
            break;
        }
        if (i % KEY_BLOCK_SIZE == 0 && key->blockMaxEnd[blk] <= timeSec - 0.04) {
            i -= KEY_BLOCK_SIZE;
            continue;
        }
        const Note *note = noteCursorAt(cursor, key, --i);
        if (noteEndSec(note) > timeSec || note->startSec > timeSec - 0.04) {
            return 0x1000000u | noteColors[note->meta >> 24];
        }
    }
    return 0;
}

static void drawLane(int workerId, int key) {
    for (int strip = 0; strip < cpuDrawPool.numStrips; strip++) {
        drawKeyColumn(
            &drawNoteCursors[key][cpuDrawPool.stripLo[strip] == 0],
            &currentRenderSong->keys[key],
            keyLayout.x[key], keyLayout.w[key],
            cpuDrawPool.height,
            cpuDrawPool.stripLo[strip],
            cpuDrawPool.stripHi[strip],
            cpuDrawPool.originTime,
            cpuDrawPool.scrollRows,
            cpuDrawPool.pixelsPerSec,
            cpuDrawPool.skip[workerId],
            cpuDrawPool.layer,
            cpuDrawPool.ringOffset
        );
    }
    cpuDrawPool.activeKeys[key] = getPressedKeyColor(
        &drawNoteCursors[key][1],
        &currentRenderSong->keys[key],
        cpuDrawPool.viewTime
    );
}

static void drawWorkerColumns(int workerId) {
    for (;;) {
        int group = SDL_AtomicAdd(&cpuDrawPool.nextGroup, 1);
        if (group >= KEY_GROUPS) {
            break;
        }
        int end = keyGroupStart(group + 1);
        for (int black = 0; black < 2; black++) { /* black lanes lie on top */
            for (int key = keyGroupStart(group); key < end; key++) {
                if (isBlackKey(key) == black) {
                    drawLane(workerId, key);
                }
            }
        }
    }
}

static int drawWorkerThread(void *arg) {
    int id = (int)(intptr_t)arg;
    for (;;) {
        SDL_SemWait(cpuDrawPool.go[id]);
        drawWorkerColumns(id);
        SDL_SemPost(cpuDrawPool.done);
    }
    return 0;
}

static void startDrawWorkers(void) {
    int want = SDL_GetCPUCount() - 1;
    if (want > MAX_DRAW_THREADS) want = MAX_DRAW_THREADS;
    if (want < 1) want = 1;

    cpuDrawPool.done = SDL_CreateSemaphore(0);
    cpuDrawPool.numThreads = 1; /* slot 0 is the main thread */
    while (cpuDrawPool.numThreads < want) {
        int id = cpuDrawPool.numThreads;
        cpuDrawPool.go[id] = SDL_CreateSemaphore(0);
        SDL_Thread *thread = SDL_CreateThread(drawWorkerThread, "draw", (void *)(intptr_t)id);
        if (!thread) {
            break;
        }
        SDL_DetachThread(thread);
        cpuDrawPool.numThreads++;
    }
}

static void paintLayerBackground(uint32_t *layer, int height, int ringOffset, int rowStart, int rowEnd) {
    for (int r = rowStart; r < rowEnd; r++) {
        int ringRow = ringOffset + r;
        if (ringRow >= height) {
            ringRow -= height;
        }
        uint32_t *dst = layer + (size_t)ringRow * canvas.width;
        for (int x = 0; x < canvas.width; x++) {
            dst[x] = 0xFF0B0D12u;
        }
        for (int k = 0; k < 128; k += 12) {
            dst[keyLayout.x[k]] = 0xFF1C2030u;
        }
    }
}

static void runColumnWorkers(int numStrips) {
    cpuDrawPool.numStrips = numStrips;
    SDL_AtomicSet(&cpuDrawPool.nextGroup, 0);
    for (int i = 1; i < cpuDrawPool.numThreads; i++) {
        SDL_SemPost(cpuDrawPool.go[i]);
    }
    drawWorkerColumns(0);
    for (int i = 1; i < cpuDrawPool.numThreads; i++) {
        SDL_SemWait(cpuDrawPool.done);
    }
}

static void drawNotesCpu(const Song *song, int rollTop, int rollBot, double viewTime,
                         double spanSec, int colorMode) {
    currentRenderSong = song;
    int height = rollBot - rollTop;
    if (height < 8) {
        memset(cpuDrawPool.activeKeys, 0, sizeof cpuDrawPool.activeKeys);
        return;
    }

    if (height + 1 > cpuDrawPool.skipCap) {
        cpuDrawPool.skipCap = height + 1;
        for (int i = 0; i < cpuDrawPool.numThreads; i++) {
            cpuDrawPool.skip[i] = realloc(cpuDrawPool.skip[i], sizeof(int) * (size_t)cpuDrawPool.skipCap);
        }
    }

    size_t neededPixels = (size_t)canvas.width * (size_t)height;
    if (neededPixels > cpuScrollCache.capPixels) {
        free(cpuScrollCache.buffer);
        cpuScrollCache.buffer = malloc(neededPixels * 4);
        cpuScrollCache.capPixels = cpuScrollCache.buffer ? neededPixels : 0;
        cpuScrollCache.valid = 0;
    }
    if (!cpuScrollCache.buffer) {
        return;
    }

    double pixelsPerSec = height / spanSec;
    int same = cpuScrollCache.valid &&
               cpuScrollCache.enabled &&
               cpuScrollCache.width == canvas.width &&
               cpuScrollCache.height == height &&
               cpuScrollCache.top == rollTop &&
               cpuScrollCache.bot == rollBot &&
               cpuScrollCache.spanSec == spanSec &&
               cpuScrollCache.colorMode == colorMode &&
               cpuScrollCache.dimSilent == dimSilentNotes &&
               cpuScrollCache.minVelocity == audioSettings.minVelocity &&
               cpuScrollCache.song == song &&
               cpuScrollCache.generation == songGeneration;

    long long scrollRows = same ? (long long)floor((viewTime - cpuScrollCache.originTime) * pixelsPerSec) : 0;
    long long deltaRows = scrollRows - cpuScrollCache.scrollRows;

    int mode; /* 0 = full redraw, 1 = scrolled, 2 = unchanged */
    if (same && deltaRows == 0) {
        mode = 2;
    } else if (same && deltaRows > 0 && deltaRows + 6 < height && scrollRows < 100000000) {
        mode = 1;
    } else {
        mode = 0;
    }

    updateNoteColors(song, colorMode);
    cpuDrawPool.height = height;
    cpuDrawPool.viewTime = viewTime;
    cpuDrawPool.pixelsPerSec = pixelsPerSec;
    cpuDrawPool.layer = cpuScrollCache.buffer;

    if (mode == 0) {
        cpuScrollCache.originTime = viewTime;
        scrollRows = 0;
        cpuScrollCache.width = canvas.width;
        cpuScrollCache.height = height;
        cpuScrollCache.top = rollTop;
        cpuScrollCache.bot = rollBot;
        cpuScrollCache.spanSec = spanSec;
        cpuScrollCache.colorMode = colorMode;
        cpuScrollCache.dimSilent = dimSilentNotes;
        cpuScrollCache.minVelocity = audioSettings.minVelocity;
        cpuScrollCache.song = song;
        cpuScrollCache.generation = songGeneration;
    }

    cpuDrawPool.originTime = cpuScrollCache.originTime;
    cpuDrawPool.scrollRows = scrollRows;
    cpuDrawPool.ringOffset = (int)(scrollRows % height);

    if (mode == 0) {
        paintLayerBackground(cpuScrollCache.buffer, height, cpuDrawPool.ringOffset, 0, height);
        cpuDrawPool.stripLo[0] = 0;
        cpuDrawPool.stripHi[0] = height;
        runColumnWorkers(1);
    } else if (mode == 1) {
        int topRows = (int)deltaRows + 4;
        if (topRows > height) {
            topRows = height;
        }
        paintLayerBackground(cpuScrollCache.buffer, height, cpuDrawPool.ringOffset, height - topRows, height);
        paintLayerBackground(cpuScrollCache.buffer, height, cpuDrawPool.ringOffset, 0, 1);
        cpuDrawPool.stripLo[0] = height - topRows;
        cpuDrawPool.stripHi[0] = height;
        cpuDrawPool.stripLo[1] = 0;
        cpuDrawPool.stripHi[1] = 1;
        runColumnWorkers(2);
    } else {
        runColumnWorkers(0); /* update keyboard highlights only */
    }

    cpuScrollCache.scrollRows = scrollRows;
    cpuScrollCache.valid = 1;
    if (mode == 1) {
        cpuScrollCache.scrolledFrames++;
    }

    if (cpuScrollCache.verify && mode == 1) {
        uint32_t *reference = malloc(neededPixels * 4);
        if (reference) {
            cpuDrawPool.layer = reference;
            paintLayerBackground(reference, height, cpuDrawPool.ringOffset, 0, height);
            cpuDrawPool.stripLo[0] = 0;
            cpuDrawPool.stripHi[0] = height;
            runColumnWorkers(1);
            cpuDrawPool.layer = cpuScrollCache.buffer;

            long long mismatches = 0;
            for (size_t i = 0; i < neededPixels; i++) {
                if (reference[i] != cpuScrollCache.buffer[i]) {
                    mismatches++;
                }
            }
            cpuScrollCache.verifyMismatches += mismatches;
            if (mismatches > 0 && cpuScrollCache.verifyMismatches < 4 * (long long)canvas.width) {
                fprintf(stderr, "cpu verify: frame N=%lld: %lld pixels differ from a full redraw\n",
                        scrollRows, mismatches);
            }
            free(reference);
        }
    }

    for (int r = 0; r < height; r++) {
        int ringRow = cpuDrawPool.ringOffset + r;
        if (ringRow >= height) {
            ringRow -= height;
        }
        memcpy(canvas.pixels + (size_t)(rollBot - 1 - r) * canvas.pitch,
               cpuScrollCache.buffer + (size_t)ringRow * canvas.width,
               (size_t)canvas.width * 4);
    }
}

#endif /* APLUS_DRAW_CPU_H */
