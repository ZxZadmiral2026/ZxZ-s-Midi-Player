/* midi_load.h - Standard MIDI File parser and background loader thread.
 *
 * Single pass over the file through a small window. Notes are encoded (notes.h) into one run per track and key as soon as they
 * end, then each key's runs are merged into its final stream. Peak memory is about the size of the compressed notes. */
#ifndef APLUS_MIDI_LOAD_H
#define APLUS_MIDI_LOAD_H

#include <SDL.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(__GLIBC__)
#include <malloc.h>
#endif
#include "song.h"
#include "events.h"

/* Background loader shared state (atomic flags coordinate with the UI thread). */
static SDL_atomic_t loadState; /* 0 idle, 1 loading, 2 done, 3 failed */
static Song *pendingLoadedSong;
static char loadFilePath[4096];
static char loadError[128];
static char currentSongName[256];

/* Loading progress, as a map of the file cut into equal slices. Reading fills it with the part (see Song) each slice belongs to, merging
 * the notes goes over it a second time; both take about equally long. The loader only writes slices at or after loadSlicesRead,
 * the UI only looks at those before it. */
#define LOAD_SLICES 2048
static uint8_t loadSlicePart[LOAD_SLICES];
static SDL_atomic_t loadSlicesRead;
static SDL_atomic_t loadSlicesMerged;

/* What the loader is doing, for the status line. */
typedef enum {
    LOAD_OPENING,
    LOAD_READING_HEADER,
    LOAD_FINDING_TRACK,
    LOAD_PARSING_TRACK,
    LOAD_TEMPO_MAP,
    LOAD_MERGING_EVENTS,
    LOAD_MERGING_NOTES,
    LOAD_FINISHING
} LoadStage;

static SDL_atomic_t loadStage;
static SDL_atomic_t loadTrackNumber;    /* being parsed, from 1 */
static SDL_atomic_t loadTracksDeclared; /* by the MThd chunk; may be wrong */
static SDL_atomic_t loadKeyNumber;      /* whose notes are being merged, from 1 */

static void loadProgressReset(void) {
    SDL_AtomicSet(&loadStage, LOAD_OPENING);
    SDL_AtomicSet(&loadTrackNumber, 0);
    SDL_AtomicSet(&loadTracksDeclared, 0);
    SDL_AtomicSet(&loadKeyNumber, 0);
    SDL_AtomicSet(&loadSlicesRead, 0);
    SDL_AtomicSet(&loadSlicesMerged, 0);
}

static void loadProgressRead(Sint64 filePos, Sint64 fileSize, int part) {
    int from = SDL_AtomicGet(&loadSlicesRead);
    int to = (int)((double)filePos / (double)fileSize * LOAD_SLICES);
    if (to > LOAD_SLICES) {
        to = LOAD_SLICES;
    }
    if (to > from) {
        memset(loadSlicePart + from, part, (size_t)(to - from));
        SDL_AtomicSet(&loadSlicesRead, to);
    }
}

static int loadProgressPercent(void) {
    return (SDL_AtomicGet(&loadSlicesRead) + SDL_AtomicGet(&loadSlicesMerged)) * 100 / (2 * LOAD_SLICES);
}

static void loadStatusText(char *out, size_t size) {
    int track = SDL_AtomicGet(&loadTrackNumber);
    int declared = SDL_AtomicGet(&loadTracksDeclared);
    switch ((LoadStage)SDL_AtomicGet(&loadStage)) {
    case LOAD_OPENING:
        snprintf(out, size, "Opening file");
        break;
    case LOAD_READING_HEADER:
        snprintf(out, size, "Reading MThd");
        break;
    case LOAD_FINDING_TRACK:
        snprintf(out, size, "Finding MTrk");
        break;
    case LOAD_PARSING_TRACK:
        if (track <= declared) {
            snprintf(out, size, "Parsing track %d / %d", track, declared);
        } else {
            snprintf(out, size, "Parsing track %d", track);
        }
        break;
    case LOAD_TEMPO_MAP:
        snprintf(out, size, "Post-processing: tempo map");
        break;
    case LOAD_MERGING_EVENTS:
        snprintf(out, size, "Post-processing: merging controller events");
        break;
    case LOAD_MERGING_NOTES:
        snprintf(out, size, "Post-processing: merging notes, key %d / 128", SDL_AtomicGet(&loadKeyNumber));
        break;
    case LOAD_FINISHING:
        snprintf(out, size, "Post-processing: finishing up");
        break;
    }
}

static int isSupportedCC(int cc) {
    switch (cc) {
    case 0: case 1: case 6: case 7: case 10: case 11:
    case 32: case 38: case 39: case 42: case 43:
    case 64: case 66: case 71: case 74: case 91: case 93:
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

/* Sliding window over a track chunk, so a track is never in memory as a whole. */
#define TRACK_WINDOW_BYTES (256u << 10)
#define TRACK_WINDOW_MIN   32 /* enough for any event without its meta / sysex payload */

typedef struct {
    SDL_RWops *file;
    uint8_t *buffer;
    const uint8_t *ptr;
    const uint8_t *end;
    size_t unread; /* bytes of the track after `end` */
    int failed;
    int trackIndex;
    int part;        /* of the latest note */
    size_t readStep; /* bytes per refill: about one progress slice */
    Sint64 trackEnd; /* file position */
    Sint64 fileSize;
} TrackReader;

static void trackReaderRefill(TrackReader *reader) {
    size_t kept = (size_t)(reader->end - reader->ptr);
    loadProgressRead(reader->trackEnd - (Sint64)(kept + reader->unread), reader->fileSize, reader->part);
    memmove(reader->buffer, reader->ptr, kept);
    size_t want = TRACK_WINDOW_BYTES - kept;
    if (want > reader->readStep) {
        want = reader->readStep;
    }
    if (want > reader->unread) {
        want = reader->unread;
    }
    if (!readAllBytes(reader->file, reader->buffer + kept, want)) {
        reader->failed = 1;
        reader->unread = want = 0;
    }
    reader->unread -= want;
    reader->ptr = reader->buffer;
    reader->end = reader->buffer + kept + want;
}

static inline void trackReaderEnsure(TrackReader *reader) {
    if (reader->end - reader->ptr < TRACK_WINDOW_MIN && reader->unread > 0) {
        trackReaderRefill(reader);
    }
}

static inline size_t trackReaderLeft(const TrackReader *reader) {
    return (size_t)(reader->end - reader->ptr) + reader->unread;
}

static void trackReaderSkip(TrackReader *reader, size_t count) {
    while (count > (size_t)(reader->end - reader->ptr) && !reader->failed) {
        count -= (size_t)(reader->end - reader->ptr);
        reader->ptr = reader->end;
        trackReaderRefill(reader);
    }
    if (!reader->failed) {
        reader->ptr += count;
    }
}

static inline uint32_t readMidiVlq(TrackReader *reader) {
    uint32_t value = 0;
    for (int i = 0; i < 4 && reader->ptr < reader->end; i++) {
        uint8_t byte = *reader->ptr++;
        value = (value << 7) | (byte & 127u);
        if (!(byte & 128u)) {
            break;
        }
    }
    return value;
}

/* FIFO queue of open notes (sequence numbers within the key's current track) waiting for their matching note-off. */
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

/* One track's notes on one key, ascending in time. */
typedef struct {
    uint64_t offset;
    uint32_t count;
} NoteRun;

/* A note is encoded as soon as it and every earlier one on its key have ended; until then it waits here. */
typedef struct {
    uint32_t tick;
    uint32_t meta; /* duration | velocity << 17 | channel << 24 | PENDING_OPEN */
} PendingNote;

#define PENDING_OPEN (1u << 28) /* the track number is the same for all waiting notes, so its bits are free */

typedef struct {
    NoteStream stream;
    NoteCodec codec;
    PendingNote *pending; /* ring buffer */
    uint32_t pendingHead;
    uint32_t pendingLen;
    uint32_t pendingCap;
    uint32_t firstSeq;    /* sequence number of pending[pendingHead] */
    NoteRun *runs;
    uint32_t numRuns;
    uint32_t runCap;
    uint32_t runCount;    /* notes encoded in the current run */
} KeyLoader;

static int keyLoaderPush(KeyLoader *loader, uint32_t tick, uint32_t meta) {
    if (loader->pendingLen == loader->pendingCap) {
        uint32_t newCap = loader->pendingCap ? loader->pendingCap * 2 : 16;
        PendingNote *grown = malloc(sizeof *grown * (size_t)newCap);
        if (!grown) {
            return 0;
        }
        for (uint32_t i = 0; i < loader->pendingLen; i++) {
            grown[i] = loader->pending[(loader->pendingHead + i) & (loader->pendingCap - 1)];
        }
        free(loader->pending);
        loader->pending = grown;
        loader->pendingCap = newCap;
        loader->pendingHead = 0;
    }
    loader->pending[(loader->pendingHead + loader->pendingLen++) & (loader->pendingCap - 1)] = (PendingNote){ tick, meta };
    return 1;
}

static int keyLoaderDrain(KeyLoader *loader, NotePool *pool, uint32_t trackAttr) {
    while (loader->pendingLen > 0) {
        const PendingNote *note = &loader->pending[loader->pendingHead];
        if (note->meta & PENDING_OPEN) {
            break;
        }
        if (loader->runCount == 0) {
            if (loader->numRuns == loader->runCap) {
                uint32_t newCap = loader->runCap ? loader->runCap * 2 : 8;
                NoteRun *grown = realloc(loader->runs, newCap * sizeof *grown);
                if (!grown) {
                    return 0;
                }
                loader->runs = grown;
                loader->runCap = newCap;
            }
            if (!noteStreamReserve(&loader->stream, pool)) {
                return 0;
            }
            loader->runs[loader->numRuns].offset = noteStreamTell(&loader->stream);
            noteCodecReset(&loader->codec, 0);
        }
        if (!noteEncode(&loader->codec, &loader->stream, pool, note->tick,
                        note->meta & NOTE_DURATION_MAX, (note->meta & NOTE_ATTR_MASK) | trackAttr)) {
            return 0;
        }
        loader->runCount++;
        loader->pendingHead = (loader->pendingHead + 1) & (loader->pendingCap - 1);
        loader->pendingLen--;
        loader->firstSeq++;
    }
    return 1;
}

static int closeOldestNote(KeyLoader *loader, NotePool *pool, OpenNoteQueue *queue, uint32_t endTick, uint32_t trackAttr) {
    if (queue->len == 0) {
        return 1;
    }
    uint32_t place = queue->indices[queue->head] - loader->firstSeq;
    queue->head = (queue->head + 1) & (queue->cap - 1);
    queue->len--;
    PendingNote *note = &loader->pending[(loader->pendingHead + place) & (loader->pendingCap - 1)];
    uint32_t duration = endTick - note->tick;
    note->meta = (note->meta & ~PENDING_OPEN) | (duration < NOTE_DURATION_MAX ? duration : NOTE_DURATION_MAX);
    return place > 0 || keyLoaderDrain(loader, pool, trackAttr);
}

static int keyLoaderEndTrack(KeyLoader *loader, NotePool *pool) {
    if (loader->runCount > 0) {
        if (!noteEncodeFlush(&loader->codec, &loader->stream, pool)) {
            return 0;
        }
        loader->runs[loader->numRuns++].count = loader->runCount;
        loader->runCount = 0;
    }
    return 1;
}

static void keyLoaderFree(KeyLoader *loader, NotePool *pool) {
    noteStreamFree(&loader->stream, pool);
    free(loader->pending);
    free(loader->runs);
    memset(loader, 0, sizeof *loader);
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

static int appendNoteOn(Song *song, KeyLoader *loader, OpenNoteQueue *queue, int keyIndex, int channel,
                        int velocity, uint32_t tick) {
    if (!openNoteQueuePush(queue, loader->firstSeq + loader->pendingLen) ||
        !keyLoaderPush(loader, tick, ((uint32_t)velocity << 17) | ((uint32_t)channel << 24) | PENDING_OPEN)) {
        return 0;
    }
    song->keys[keyIndex].len++;
    song->velocityHist[velocity]++;
    song->totalNotes++;
    return 1;
}

typedef struct {
    TempoChange *tempos;
    size_t numTempos;
    size_t tempoCap;
    OpenNoteQueue (*openNotes)[128];
    KeyLoader *keys; /* 128 */
    NotePool pool;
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
    SDL_AtomicSet(&loadTracksDeclared, (int)readBigEndian(header + 10, 2));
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

static int parseMidiTrack(Song *song, MidiParseState *state, TrackReader *reader) {
    const uint32_t trackAttr = (uint32_t)(reader->trackIndex & 15) << 28;
    uint32_t tick = 0;
    uint8_t runningStatus = 0;

    for (;;) {
        trackReaderEnsure(reader);
        if (reader->ptr >= reader->end) {
            break;
        }
        tick += readMidiVlq(reader);
        if (reader->ptr >= reader->end) {
            break;
        }

        uint8_t status = *reader->ptr;
        if (status & 128u) {
            reader->ptr++;
        } else {
            status = runningStatus;
        }

        if (status == 0xFF) {
            if (reader->ptr >= reader->end) {
                break;
            }
            uint8_t metaType = *reader->ptr++;
            uint32_t metaLen = readMidiVlq(reader);
            trackReaderEnsure(reader);
            if (metaLen > trackReaderLeft(reader)) {
                break;
            }
            if (metaType == 0x51 && metaLen == 3) {
                if (!recordTempoMetaEvent(state, tick, reader->ptr)) {
                    return 0;
                }
            }
            trackReaderSkip(reader, metaLen);
            if (metaType == 0x2F) {
                break;
            }
            continue;
        }

        if (status == 0xF0 || status == 0xF7) {
            uint32_t sysexLen = readMidiVlq(reader);
            trackReaderEnsure(reader);
            if (sysexLen > trackReaderLeft(reader)) {
                break;
            }
            if (status == 0xF0 && isGmResetSysex(reader->ptr, sysexLen)) {
                eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_SYS_RESET, 0, 0, 0);
            }
            trackReaderSkip(reader, sysexLen);
            continue;
        }

        if (status < 0x80 || status >= 0xF0) {
            break;
        }
        runningStatus = status;

        int kind = status & 0xF0;
        int channel = status & 15;
        int dataLen = (kind == 0xC0 || kind == 0xD0) ? 1 : 2;
        if (reader->end - reader->ptr < dataLen) {
            break;
        }
        int d1 = reader->ptr[0] & 127;
        int d2 = (dataLen == 2) ? (reader->ptr[1] & 127) : 0;
        reader->ptr += dataLen;

        if (kind == 0xB0 && isSupportedCC(d1)) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_CC, channel, d1, d2);
        } else if (kind == 0xC0) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_PROGRAM, channel, 0, d1);
        } else if (kind == 0xD0) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_PRESSURE, channel, 0, d1);
        } else if (kind == 0xE0) {
            eventWriterAdd(&state->currentTrackEvents, tick, MIDI_EV_PITCH, channel, 0, d1 | (d2 << 7));
        }

        if (kind == 0x90 && d2 > 0) {
            if (!appendNoteOn(song, &state->keys[d1], &state->openNotes[channel][d1], d1, channel, d2, tick)) {
                return 0;
            }
            uint16_t *partNumber = &song->partNumbers[(trackAttr >> 24) | (uint32_t)channel];
            if (*partNumber == 0) {
                *partNumber = (uint16_t)++song->numParts;
            }
            reader->part = *partNumber - 1;
        } else if (kind == 0x80 || kind == 0x90) {
            if (!closeOldestNote(&state->keys[d1], &state->pool, &state->openNotes[channel][d1], tick, trackAttr)) {
                return 0;
            }
        }
    }

    for (int ch = 0; ch < 16; ch++) {
        for (int key = 0; key < 128; key++) {
            while (state->openNotes[ch][key].len > 0) {
                if (!closeOldestNote(&state->keys[key], &state->pool, &state->openNotes[ch][key], tick, trackAttr)) {
                    return 0;
                }
            }
        }
    }

    for (int key = 0; key < 128; key++) {
        if (!keyLoaderEndTrack(&state->keys[key], &state->pool)) {
            return 0;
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

/* Notes started per 10 ms; bucket i + 1 counts those in [i, i + 1) so that the running sum reads "before". */
typedef struct {
    uint64_t *counts;
    uint32_t cap;
} NoteHistogram;

static int noteHistogramReach(NoteHistogram *hist, uint32_t size) {
    if (size <= hist->cap) {
        return 1;
    }
    uint32_t newCap = size + size / 2 + 1024;
    uint64_t *grown = realloc(hist->counts, newCap * sizeof *grown);
    if (!grown) {
        return 0;
    }
    memset(grown + hist->cap, 0, (newCap - hist->cap) * sizeof *grown);
    hist->counts = grown;
    hist->cap = newCap;
    return 1;
}

/* Merge input: the next note of one track's run. */
typedef struct {
    NoteDecoder dec;
    uint32_t left;
} NoteRunSource;

static inline int noteRunLess(const NoteRunSource *sources, uint32_t a, uint32_t b) {
    uint32_t ta = sources[a].dec.codec.tick;
    uint32_t tb = sources[b].dec.codec.tick;
    return ta != tb ? ta < tb : a < b; /* equal ticks keep file order */
}

static void noteRunSiftDown(const NoteRunSource *sources, uint32_t *heap, uint32_t size, uint32_t i) {
    uint32_t item = heap[i];
    for (;;) {
        uint32_t child = 2 * i + 1;
        if (child >= size) {
            break;
        }
        if (child + 1 < size && noteRunLess(sources, heap[child + 1], heap[child])) {
            child++;
        }
        if (!noteRunLess(sources, heap[child], item)) {
            break;
        }
        heap[i] = heap[child];
        i = child;
    }
    heap[i] = item;
}

/* Merges the key's runs into its final, block-structured stream. */
static int finalizeKeyNotes(Song *song, KeyTrack *key, KeyLoader *loader, NotePool *pool, NoteHistogram *hist) {
    uint32_t numBlocks = keyBlockCount(key);
    key->blocks = malloc(numBlocks * sizeof *key->blocks);
    key->blockMaxEnd = malloc(numBlocks * sizeof(float));
    key->prefixMaxEnd = malloc(numBlocks * sizeof(float));
    NoteRunSource *sources = malloc(loader->numRuns * sizeof *sources);
    uint32_t *heap = malloc(loader->numRuns * sizeof *heap);
    int ok = 0;
    if (!key->blocks || !key->blockMaxEnd || !key->prefixMaxEnd || !sources || !heap) {
        goto done;
    }

    uint32_t heapSize = loader->numRuns;
    for (uint32_t r = 0; r < heapSize; r++) {
        noteDecoderInit(&sources[r].dec, &loader->stream, loader->runs[r].offset, 0);
        sources[r].left = loader->runs[r].count;
        noteDecode(&sources[r].dec);
        heap[r] = r;
    }
    for (uint32_t i = heapSize / 2; i-- > 0;) {
        noteRunSiftDown(sources, heap, heapSize, i);
    }

    NoteCodec codec;
    float blockMax = 0.0f;
    float runningMax = 0.0f;
    int segIdx = 0;
    for (uint32_t i = 0; i < key->len; i++) {
        NoteRunSource *src = &sources[heap[0]];
        const NoteCodec *in = &src->dec.codec;
        Note note = noteFromTicks(song->segments, song->numSegments, &segIdx, in->tick, in->duration, in->attr);

        uint32_t blk = i / KEY_BLOCK_SIZE;
        if (i % KEY_BLOCK_SIZE == 0) {
            if ((i > 0 && !noteEncodeFlush(&codec, &key->stream, pool)) || !noteStreamReserve(&key->stream, pool)) {
                goto done;
            }
            key->blocks[blk] = (NoteBlock){ noteStreamTell(&key->stream), in->tick, note.startSec };
            noteCodecReset(&codec, in->tick);
            blockMax = 0.0f;
        }
        if (!noteEncode(&codec, &key->stream, pool, in->tick, in->duration, in->attr)) {
            goto done;
        }

        float endSec = noteEndSec(&note);
        if (endSec > blockMax) {
            blockMax = endSec;
        }
        if (endSec > runningMax) {
            runningMax = endSec;
        }
        key->blockMaxEnd[blk] = blockMax;
        key->prefixMaxEnd[blk] = runningMax;

        uint32_t bucket = (uint32_t)(int)(note.startSec * 100.0f) + 1;
        if (bucket >= hist->cap && !noteHistogramReach(hist, bucket + 1)) {
            goto done;
        }
        hist->counts[bucket]++;

        if (--src->left > 0) {
            noteDecode(&src->dec);
        } else {
            heap[0] = heap[--heapSize];
        }
        if (heapSize > 1) {
            noteRunSiftDown(sources, heap, heapSize, 0);
        }
    }
    if (!noteEncodeFlush(&codec, &key->stream, pool)) {
        goto done;
    }
    if (runningMax > song->lengthSec) {
        song->lengthSec = runningMax;
    }
    ok = 1;
done:
    free(sources);
    free(heap);
    return ok;
}

/* Gives back what the last chunk does not use. The decoder never reads past the last code. */
static void keyTrackTrim(KeyTrack *key) {
    NoteStream *stream = &key->stream;
    uint8_t *shrunk = realloc(stream->chunks[stream->numChunks - 1], stream->used);
    if (shrunk) {
        stream->chunks[stream->numChunks - 1] = shrunk;
    }
}

static int finalizeNotes(Song *song, MidiParseState *state) {
    static uint32_t nextSerial = 0; /* only one loader runs at a time */
    NoteHistogram hist = {0};
    uint64_t mergedNotes = 0;
    for (int k = 0; k < 128; k++) {
        KeyTrack *key = &song->keys[k];
        KeyLoader *loader = &state->keys[k];
        SDL_AtomicSet(&loadKeyNumber, k + 1);
        if (key->len > 0) {
            if (++nextSerial == 0) {
                nextSerial = 1;
            }
            key->serial = nextSerial;
            key->segments = song->segments;
            key->numSegments = song->numSegments;
            if (!finalizeKeyNotes(song, key, loader, &state->pool, &hist)) {
                free(hist.counts);
                return 0;
            }
            keyTrackTrim(key);
        }
        keyLoaderFree(loader, &state->pool); /* its chunks take the next key's output */
        mergedNotes += key->len;
        SDL_AtomicSet(&loadSlicesMerged, (int)((double)mergedNotes / (double)song->totalNotes * LOAD_SLICES));
    }

    SDL_AtomicSet(&loadStage, LOAD_FINISHING);
    song->numCumBuckets = (int)(song->lengthSec * 100.0f) + 2;
    if (!noteHistogramReach(&hist, (uint32_t)song->numCumBuckets)) {
        free(hist.counts);
        return 0;
    }
    for (uint32_t i = (uint32_t)song->numCumBuckets; i < hist.cap; i++) {
        hist.counts[song->numCumBuckets - 1] += hist.counts[i];
    }
    for (int i = 1; i < song->numCumBuckets; i++) {
        hist.counts[i] += hist.counts[i - 1];
    }
    uint64_t *shrunk = realloc(hist.counts, (size_t)song->numCumBuckets * sizeof *shrunk);
    song->cumNotes = shrunk ? shrunk : hist.counts;
    return 1;
}

static int parseMidiFile(SDL_RWops *file, Song *song) {
    Sint64 fileSize = SDL_RWsize(file);
    Sint64 pos = 0;
    int division = 0;
    SDL_AtomicSet(&loadStage, LOAD_READING_HEADER);
    if (!parseMidiHeader(file, fileSize, &pos, &division)) {
        return 0;
    }

    MidiParseState state = {0};
    state.openNotes = calloc(16, sizeof *state.openNotes);
    state.keys = calloc(128, sizeof *state.keys);
    TrackReader reader = { .file = file, .buffer = malloc(TRACK_WINDOW_BYTES), .fileSize = fileSize };
    reader.readStep = (size_t)(fileSize / LOAD_SLICES);
    if (reader.readStep < 4096) {
        reader.readStep = 4096;
    }
    int ok = 0;
    int trackIndex = 0;

    if (!state.openNotes || !state.keys || !reader.buffer) {
        goto outOfMemory;
    }

    SDL_AtomicSet(&loadStage, LOAD_FINDING_TRACK);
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
        pos += (Sint64)chunkLen;

        if (!isTrack || chunkLen == 0) {
            SDL_AtomicSet(&loadStage, LOAD_FINDING_TRACK);
            continue;
        }
        SDL_AtomicSet(&loadTrackNumber, trackIndex + 1);
        SDL_AtomicSet(&loadStage, LOAD_PARSING_TRACK);
        reader.ptr = reader.end = reader.buffer;
        reader.unread = chunkLen;
        reader.trackIndex = trackIndex;
        reader.trackEnd = pos;
        if (!parseMidiTrack(song, &state, &reader)) {
            goto outOfMemory;
        }
        if (reader.failed) {
            strcpy(loadError, "Could not read file");
            goto cleanup;
        }
        loadProgressRead(pos, fileSize, reader.part);
        trackIndex++;
    }

    song->numTracks = trackIndex;
    if (song->totalNotes == 0) {
        strcpy(loadError, "No notes in this file");
        goto cleanup;
    }

    loadProgressRead(fileSize, fileSize, reader.part);

    /* parsing is over: nothing but the encoded notes has to stay around for the merge */
    free(reader.buffer);
    reader.buffer = NULL;
    for (int i = 0; i < 16 * 128; i++) {
        free(((OpenNoteQueue *)state.openNotes)[i].indices);
    }
    free(state.openNotes);
    state.openNotes = NULL;

    SDL_AtomicSet(&loadStage, LOAD_TEMPO_MAP);
    song->segments = buildTempoMap(state.tempos, state.numTempos, division, &song->numSegments);
    if (!song->segments) {
        goto outOfMemory;
    }
    SDL_AtomicSet(&loadStage, LOAD_MERGING_EVENTS);
    int streamsOk = eventStreamsFinalize(song, state.trackEventStreams, state.numTrackStreams, song->segments, song->numSegments);
    free(state.trackEventStreams);
    state.trackEventStreams = NULL;
    state.numTrackStreams = 0;
    SDL_AtomicSet(&loadStage, LOAD_MERGING_NOTES);
    if (!streamsOk || !finalizeNotes(song, &state)) {
        goto outOfMemory;
    }
    ok = 1;
    goto cleanup;

outOfMemory:
    strcpy(loadError, "Out of memory");
cleanup:
    free(reader.buffer);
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
    if (state.keys) {
        for (int k = 0; k < 128; k++) {
            keyLoaderFree(&state.keys[k], NULL);
        }
        free(state.keys);
    }
    notePoolFree(&state.pool);
#if defined(__GLIBC__)
    malloc_trim(0); /* hand the loader's working memory back to the system */
#endif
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
