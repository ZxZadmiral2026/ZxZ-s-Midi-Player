/* midi_load.h - Standard MIDI File parser and background loader thread. */
#ifndef APLUS_MIDI_LOAD_H
#define APLUS_MIDI_LOAD_H

#include <SDL.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "song.h"
#include "events.h"

/* Background loader shared state (atomic flags coordinate with the UI thread). */
static SDL_atomic_t loadPercent;
static SDL_atomic_t loadState; /* 0 idle, 1 loading, 2 done, 3 failed */
static Song *pendingLoadedSong;
static char loadFilePath[4096];
static char loadError[128];
static char currentSongName[256];

static int isSupportedCC(int cc) {
    switch (cc) {
    case 0: case 1: case 6: case 7: case 10: case 11:
    case 32: case 38: case 39: case 42: case 43:
    case 64: case 66: case 71: case 74:
    case 98: case 99: case 100: case 101:
    case 120: case 121: case 123:
        return 1;
    default:
        return 0;
    }
}

static int isGmResetSysex(const uint8_t *data, uint32_t len) {
    if (len >= 5 && data[0] == 0x7E && data[1] == 0x7F && data[2] == 0x09 &&
        (data[3] == 0x01 || data[3] == 0x03)) {
        return 1; /* GM1 / GM2 On */
    }
    if (len >= 9 && data[0] == 0x41 && data[2] == 0x42 && data[3] == 0x12 &&
        data[4] == 0x40 && data[5] == 0x00 && data[6] == 0x7F && data[7] == 0x00) {
        return 1; /* Roland GS Reset */
    }
    if (len >= 8 && data[0] == 0x43 && data[2] == 0x4C && data[3] == 0x00 &&
        data[4] == 0x00 && data[5] == 0x7E && data[6] == 0x00) {
        return 1; /* Yamaha XG On */
    }
    return 0;
}

static uint32_t readBigEndian(const uint8_t *bytes, int count) {
    uint32_t value = 0;
    while (count-- > 0) {
        value = (value << 8) | *bytes++;
    }
    return value;
}

static uint32_t readMidiVlq(const uint8_t **ptr, const uint8_t *end) {
    uint32_t value = 0;
    for (int i = 0; i < 4 && *ptr < end; i++) {
        uint8_t byte = *(*ptr)++;
        value = (value << 7) | (byte & 127u);
        if (!(byte & 128u)) {
            break;
        }
    }
    return value;
}

static int readAllBytes(SDL_RWops *file, uint8_t *dst, size_t count) {
    const size_t maxChunk = 1u << 25;
    while (count > 0) {
        size_t want = count < maxChunk ? count : maxChunk;
        size_t got = SDL_RWread(file, dst, 1, want);
        if (got == 0) {
            break;
        }
        dst += got;
        count -= got;
    }
    return count == 0;
}

/* FIFO queue of open note indices waiting for their matching note-off. */
typedef struct {
    uint32_t *indices;
    uint32_t head;
    uint32_t len;
    uint32_t cap;
} OpenNoteQueue;

static int openNoteQueuePush(OpenNoteQueue *queue, uint32_t noteIndex) {
    if (queue->len == queue->cap) {
        uint32_t newCap = queue->cap ? queue->cap * 2 : 16;
        uint32_t *grown = malloc(sizeof *grown * (size_t)newCap);
        if (!grown) {
            return 0;
        }
        for (uint32_t i = 0; i < queue->len; i++) {
            grown[i] = queue->indices[(queue->head + i) & (queue->cap - 1)];
        }
        free(queue->indices);
        queue->indices = grown;
        queue->cap = newCap;
        queue->head = 0;
    }
    queue->indices[(queue->head + queue->len++) & (queue->cap - 1)] = noteIndex;
    return 1;
}

static void closeOldestNote(KeyTrack *key, OpenNoteQueue *queue, uint32_t endTick) {
    if (queue->len == 0) {
        return;
    }
    Note *note = keyNoteAt(key, queue->indices[queue->head]);
    queue->head = (queue->head + 1) & (queue->cap - 1);
    queue->len--;
    uint32_t duration = endTick - note->start.tick;
    note->meta |= duration < NOTE_DURATION_MAX ? duration : NOTE_DURATION_MAX;
}

static int compareTempoChange(const void *a, const void *b) {
    const TempoChange *x = a;
    const TempoChange *y = b;
    if (x->tick != y->tick) {
        return x->tick < y->tick ? -1 : 1;
    }
    if (x->order != y->order) {
        return x->order < y->order ? -1 : 1;
    }
    return 0;
}

/* Stable LSD radix sort of a key's notes by start tick. */
static int sortKeyNotes(KeyTrack *key) {
    uint32_t count = key->len;
    uint32_t prevTick = 0;
    uint32_t i;
    for (i = 0; i < count && keyNoteAt(key, i)->start.tick >= prevTick; i++) {
        prevTick = keyNoteAt(key, i)->start.tick;
    }
    if (i >= count) {
        return 1; /* already sorted */
    }

    Note *scratch = malloc(sizeof(Note) * (size_t)count);
    if (!scratch) {
        return 0;
    }

    for (int shift = 0; shift < 32; shift += 8) {
        size_t counts[256] = {0};
        for (i = 0; i < count; i++) {
            counts[(keyNoteAt(key, i)->start.tick >> shift) & 255]++;
        }
        if (counts[(keyNoteAt(key, 0)->start.tick >> shift) & 255] == count) {
            continue;
        }
        size_t pos = 0;
        for (int b = 0; b < 256; b++) {
            size_t c = counts[b];
            counts[b] = pos;
            pos += c;
        }
        for (i = 0; i < count; i++) {
            Note note = *keyNoteAt(key, i);
            scratch[counts[(note.start.tick >> shift) & 255]++] = note;
        }
        for (i = 0; i < count; i += KEY_CHUNK_SIZE) {
            size_t batch = (count - i < KEY_CHUNK_SIZE) ? (count - i) : KEY_CHUNK_SIZE;
            memcpy(key->chunks[i / KEY_CHUNK_SIZE], scratch + i, sizeof(Note) * batch);
        }
    }

    free(scratch);
    return 1;
}

static int appendNoteOn(Song *song, OpenNoteQueue *queue, int keyIndex, int channel,
                        int velocity, int trackIndex, uint32_t tick) {
    KeyTrack *key = &song->keys[keyIndex];
    if (key->len == key->numChunks * KEY_CHUNK_SIZE) {
        if (key->numChunks == key->chunkCap) {
            uint32_t newCap = key->chunkCap ? key->chunkCap * 2 : 16;
            Note **grown = realloc(key->chunks, newCap * sizeof *grown);
            if (!grown) {
                return 0;
            }
            key->chunks = grown;
            key->chunkCap = newCap;
        }
        key->chunks[key->numChunks] = malloc(sizeof(Note) * KEY_CHUNK_SIZE);
        if (!key->chunks[key->numChunks]) {
            return 0;
        }
        key->numChunks++;
    }
    if (!openNoteQueuePush(queue, key->len)) {
        return 0;
    }
    uint32_t meta = ((uint32_t)velocity << 17)
                  | ((uint32_t)channel << 24)
                  | ((uint32_t)(trackIndex & 15) << 28);
    *keyNoteAt(key, key->len++) = (Note){ .start = { .tick = tick }, .meta = meta };
    song->totalNotes++;
    return 1;
}

typedef struct {
    TempoChange *tempos;
    size_t numTempos;
    size_t tempoCap;
    OpenNoteQueue (*openNotes)[128];
    EventWriter currentTrackEvents;
    EventWriter *trackEventStreams;
    size_t numTrackStreams;
    size_t trackStreamCap;
} MidiParseState;

static int parseMidiHeader(SDL_RWops *file, Sint64 fileSize, Sint64 *trackPosOut, int *divisionOut) {
    uint8_t header[20];
    Sint64 pos = 0;
    if (fileSize < 14 || !readAllBytes(file, header, 14)) {
        strcpy(loadError, "Not a MIDI file");
        return 0;
    }
    if (!memcmp(header, "RIFF", 4)) {
        pos = 20;
        if (SDL_RWseek(file, pos, RW_SEEK_SET) < 0 || !readAllBytes(file, header, 14)) {
            strcpy(loadError, "Not a MIDI file");
            return 0;
        }
    }
    if (memcmp(header, "MThd", 4)) {
        strcpy(loadError, "Not a MIDI file");
        return 0;
    }
    int division = (int)readBigEndian(header + 12, 2);
    if (division == 0) {
        strcpy(loadError, "Bad MIDI header");
        return 0;
    }
    *trackPosOut = pos + 8 + (Sint64)readBigEndian(header + 4, 4);
    *divisionOut = division;
    return 1;
}

static int recordTempoMetaEvent(MidiParseState *state, uint32_t tick, const uint8_t *data) {
    if (state->numTempos == state->tempoCap) {
        size_t newCap = state->tempoCap ? state->tempoCap * 2 : 1024;
        TempoChange *grown = realloc(state->tempos, newCap * sizeof *grown);
        if (!grown) {
            return 0;
        }
        state->tempos = grown;
        state->tempoCap = newCap;
    }
    state->tempos[state->numTempos] = (TempoChange){
        .tick         = tick,
        .usPerQuarter = readBigEndian(data, 3),
        .order        = (uint32_t)state->numTempos
    };
    state->numTempos++;
    return 1;
}

static int parseMidiTrackBuffer(Song *song, MidiParseState *state, const uint8_t *buf, size_t len,
                                Sint64 trackOffset, Sint64 fileSize, int trackIndex) {
    const uint8_t *ptr = buf;
    const uint8_t *end = buf + len;
    uint32_t tick = 0;
    uint32_t eventCounter = 0;
    uint8_t runningStatus = 0;

    while (ptr < end) {
        if (!(++eventCounter & 0xFFFFFu)) {
            SDL_AtomicSet(&loadPercent, (int)(80.0 * (double)(trackOffset + (ptr - buf)) / (double)fileSize));
        }
        tick += readMidiVlq(&ptr, end);
        if (ptr >= end) {
            break;
        }

        uint8_t status = *ptr;
        if (status & 128u) {
            ptr++;
        } else {
            status = runningStatus;
        }

        if (status == 0xFF) {
            if (ptr >= end) {
                break;
            }
            uint8_t metaType = *ptr++;
            uint32_t metaLen = readMidiVlq(&ptr, end);
            if (metaLen > (uint32_t)(end - ptr)) {
                break;
            }
            if (metaType == 0x51 && metaLen == 3) {
                if (!recordTempoMetaEvent(state, tick, ptr)) {
                    return 0;
                }
            }
            ptr += metaLen;
            if (metaType == 0x2F) {
                break;
            }
            continue;
        }

        if (status == 0xF0 || status == 0xF7) {
            uint32_t sysexLen = readMidiVlq(&ptr, end);
            if (sysexLen > (uint32_t)(end - ptr)) {
                break;
            }
            if (status == 0xF0 && isGmResetSysex(ptr, sysexLen)) {
                eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_SYS_RESET, 0, 0, 0);
            }
            ptr += sysexLen;
            continue;
        }

        if (status < 0x80 || status >= 0xF0) {
            break;
        }
        runningStatus = status;

        int kind = status & 0xF0;
        int channel = status & 15;
        int dataLen = (kind == 0xC0 || kind == 0xD0) ? 1 : 2;
        if (end - ptr < dataLen) {
            break;
        }
        int d1 = ptr[0] & 127;
        int d2 = (dataLen == 2) ? (ptr[1] & 127) : 0;
        ptr += dataLen;

        if (kind == 0xB0 && isSupportedCC(d1)) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_CC, channel, d1, d2);
        } else if (kind == 0xC0) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_PROGRAM, channel, 0, d1);
        } else if (kind == 0xE0) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_PITCH, channel, 0, d1 | (d2 << 7));
        }

        if (kind == 0x90 && d2 > 0) {
            if (!appendNoteOn(song, &state->openNotes[channel][d1], d1, channel, d2, trackIndex, tick)) {
                return 0;
            }
        } else if (kind == 0x80 || kind == 0x90) {
            closeOldestNote(&song->keys[d1], &state->openNotes[channel][d1], tick);
        }
    }

    for (int ch = 0; ch < 16; ch++) {
        for (int key = 0; key < 128; key++) {
            while (state->openNotes[ch][key].len > 0) {
                closeOldestNote(&song->keys[key], &state->openNotes[ch][key], tick);
            }
        }
    }

    if (state->currentTrackEvents.failed) {
        return 0;
    }
    if (state->currentTrackEvents.pendingActive || state->currentTrackEvents.count > 0) {
        if (!eventWriterFinish(&state->currentTrackEvents)) {
            return 0;
        }
        if (state->numTrackStreams == state->trackStreamCap) {
            size_t newCap = state->trackStreamCap ? state->trackStreamCap * 2 : 8;
            EventWriter *grown = realloc(state->trackEventStreams, newCap * sizeof *grown);
            if (!grown) {
                return 0;
            }
            state->trackEventStreams = grown;
            state->trackStreamCap = newCap;
        }
        state->trackEventStreams[state->numTrackStreams++] = state->currentTrackEvents;
        state->currentTrackEvents = (EventWriter){0};
    }
    return 1;
}

static TempoSegment *buildTempoMap(TempoChange *tempos, size_t numTempos, int division, int *numSegmentsOut) {
    if (numTempos > 0) {
        qsort(tempos, numTempos, sizeof *tempos, compareTempoChange);
    }
    TempoSegment *segments = malloc((numTempos + 1) * sizeof *segments);
    if (!segments) {
        return NULL;
    }

    int count = 1;
    if (division & 0x8000) {
        int fps = 256 - (division >> 8);
        int ticksPerFrame = division & 255;
        double realFps = (fps == 29) ? 29.97 : (double)fps;
        double divisor = realFps * (ticksPerFrame ? ticksPerFrame : 1);
        segments[0] = (TempoSegment){ .tick = 0, .sec = 0.0, .secPerTick = 1.0 / divisor };
    } else {
        segments[0] = (TempoSegment){ .tick = 0, .sec = 0.0, .secPerTick = 0.5 / (double)division };
        for (size_t i = 0; i < numTempos; i++) {
            TempoSegment *prev = &segments[count - 1];
            double sec = prev->sec + (double)(tempos[i].tick - prev->tick) * prev->secPerTick;
            double spt = (double)tempos[i].usPerQuarter * 1e-6 / (double)division;
            if (tempos[i].tick == prev->tick) {
                prev->secPerTick = spt;
            } else {
                segments[count++] = (TempoSegment){ .tick = tempos[i].tick, .sec = sec, .secPerTick = spt };
            }
        }
    }

    *numSegmentsOut = count;
    return segments;
}

static int finalizeKeyNotes(Song *song, const TempoSegment *segments, int numSegments) {
    for (int keyIdx = 0; keyIdx < 128; keyIdx++) {
        KeyTrack *key = &song->keys[keyIdx];
        SDL_AtomicSet(&loadPercent, 80 + keyIdx * 20 / 128);
        if (key->len == 0) {
            continue;
        }
        uint32_t numBlocks = (key->len + KEY_BLOCK_SIZE - 1) / KEY_BLOCK_SIZE;
        if (!sortKeyNotes(key)) {
            return 0;
        }
        key->blockMaxEnd = calloc(numBlocks, sizeof(float));
        key->prefixMaxEnd = malloc(numBlocks * sizeof(float));
        if (!key->blockMaxEnd || !key->prefixMaxEnd) {
            return 0;
        }

        float runningMax = 0.0f;
        for (uint32_t i = 0; i < key->len; i++) {
            Note *note = keyNoteAt(key, i);
            uint32_t tick = note->start.tick;
            uint32_t durTicks = note->meta & NOTE_DURATION_MAX;
            int vel = noteVelocity(note);
            song->velocityHist[vel]++;

            double startSec = tempoTicksToSec(segments, numSegments, tick);
            double durMs = (tempoTicksToSec(segments, numSegments, tick + durTicks) - startSec) * 1000.0;
            uint32_t quantizedMs = (durMs >= NOTE_DURATION_MAX) ? NOTE_DURATION_MAX : (uint32_t)(durMs + 0.5);
            if (quantizedMs == 0 && durTicks > 0) {
                quantizedMs = 1;
            }

            note->start.sec = (float)startSec;
            note->meta = (note->meta & 0xFF000000u) | ((uint32_t)vel << 17) | quantizedMs;

            float endSec = noteEndSec(note);
            if (endSec > runningMax) {
                runningMax = endSec;
            }
            uint32_t blk = i / KEY_BLOCK_SIZE;
            if (endSec > key->blockMaxEnd[blk]) {
                key->blockMaxEnd[blk] = endSec;
            }
            key->prefixMaxEnd[blk] = runningMax;
        }
        if (runningMax > song->lengthSec) {
            song->lengthSec = runningMax;
        }
    }
    return 1;
}

static int buildCumulativeNoteCounts(Song *song) {
    song->numCumBuckets = (int)(song->lengthSec * 100.0f) + 2;
    song->cumNotes = calloc((size_t)song->numCumBuckets, sizeof *song->cumNotes);
    if (!song->cumNotes) {
        return 0;
    }
    for (int keyIdx = 0; keyIdx < 128; keyIdx++) {
        const KeyTrack *key = &song->keys[keyIdx];
        for (uint32_t i = 0; i < key->len; i++) {
            int bucket = (int)(keyNoteAt(key, i)->start.sec * 100.0f) + 1;
            if (bucket >= song->numCumBuckets) {
                bucket = song->numCumBuckets - 1;
            }
            song->cumNotes[bucket]++;
        }
    }
    for (int i = 1; i < song->numCumBuckets; i++) {
        song->cumNotes[i] += song->cumNotes[i - 1];
    }
    return 1;
}

static int parseMidiFile(SDL_RWops *file, Song *song) {
    Sint64 fileSize = SDL_RWsize(file);
    Sint64 pos = 0;
    int division = 0;
    if (!parseMidiHeader(file, fileSize, &pos, &division)) {
        return 0;
    }

    MidiParseState state = {0};
    state.openNotes = calloc(16, sizeof *state.openNotes);
    uint8_t *trackBuf = NULL;
    TempoSegment *segments = NULL;
    int ok = 0;
    int trackIndex = 0;

    if (!state.openNotes) {
        goto outOfMemory;
    }

    while (pos + 8 <= fileSize) {
        uint8_t chunkHeader[8];
        if (SDL_RWseek(file, pos, RW_SEEK_SET) < 0 || !readAllBytes(file, chunkHeader, 8)) {
            break;
        }
        size_t chunkLen = readBigEndian(chunkHeader + 4, 4);
        int isTrack = (memcmp(chunkHeader, "MTrk", 4) == 0);
        pos += 8;
        if ((Sint64)chunkLen > fileSize - pos) {
            chunkLen = (size_t)(fileSize - pos);
        }
        Sint64 trackOffset = pos;
        pos += (Sint64)chunkLen;

        if (!isTrack || chunkLen == 0) {
            continue;
        }
        free(trackBuf);
        trackBuf = malloc(chunkLen);
        if (!trackBuf) {
            goto outOfMemory;
        }
        if (!readAllBytes(file, trackBuf, chunkLen)) {
            strcpy(loadError, "Could not read file");
            goto cleanup;
        }
        if (!parseMidiTrackBuffer(song, &state, trackBuf, chunkLen, trackOffset, fileSize, trackIndex)) {
            goto outOfMemory;
        }
        trackIndex++;
    }

    song->numTracks = trackIndex;
    if (song->totalNotes == 0) {
        strcpy(loadError, "No notes in this file");
        goto cleanup;
    }

    int numSegments = 0;
    segments = buildTempoMap(state.tempos, state.numTempos, division, &numSegments);
    if (!segments) {
        goto outOfMemory;
    }
    if (!eventStreamsFinalize(song, state.trackEventStreams, state.numTrackStreams, segments, numSegments)) {
        free(segments);
        goto outOfMemory;
    }
    free(state.trackEventStreams);
    state.trackEventStreams = NULL;
    state.numTrackStreams = 0;

    if (!finalizeKeyNotes(song, segments, numSegments)) {
        free(segments);
        goto outOfMemory;
    }
    song->segments = segments;
    song->numSegments = numSegments;

    if (!buildCumulativeNoteCounts(song)) {
        goto outOfMemory;
    }
    ok = 1;
    goto cleanup;

outOfMemory:
    strcpy(loadError, "Out of memory");
cleanup:
    free(trackBuf);
    eventWriterFree(&state.currentTrackEvents);
    for (size_t i = 0; i < state.numTrackStreams; i++) {
        free(state.trackEventStreams[i].bytes);
        free(state.trackEventStreams[i].checkpoints);
    }
    free(state.trackEventStreams);
    free(state.tempos);
    if (state.openNotes) {
        for (int i = 0; i < 16 * 128; i++) {
            free(((OpenNoteQueue *)state.openNotes)[i].indices);
        }
        free(state.openNotes);
    }
    return ok;
}

static int midiLoaderThread(void *arg) {
    (void)arg;
    SDL_RWops *file = SDL_RWFromFile(loadFilePath, "rb"); /* UTF-8 paths on all platforms */
    Song *song = calloc(1, sizeof *song);
    int ok = 0;
    if (!file) {
        strcpy(loadError, "Could not open file");
    } else {
        if (song) {
            ok = parseMidiFile(file, song);
        } else {
            strcpy(loadError, "Out of memory");
        }
        SDL_RWclose(file);
    }
    if (ok) {
        pendingLoadedSong = song;
    } else {
        freeSong(song);
    }
    SDL_AtomicSet(&loadState, ok ? 2 : 3);
    return 0;
}

#endif /* APLUS_MIDI_LOAD_H */
