/* song.h - Song, Note, Key, TempoSegment, and event checkpoint data structures. */
#ifndef APLUS_SONG_H
#define APLUS_SONG_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef union {
    uint32_t tick;
    float sec;
} NoteTime;

/* 8 bytes per note: 1 billion notes is about 8 GB.
 * meta = duration (17 bits: ticks while loading, then milliseconds)
 *      | velocity (7 bits) << 17
 *      | channel  (4 bits) << 24
 *      | (track & 15)      << 28
 */
typedef struct {
    NoteTime start;
    uint32_t meta;
} Note;

_Static_assert(sizeof(Note) == 8, "Note must be exactly 8 bytes");

#define NOTE_DURATION_MAX 0x1FFFFu
#define KEY_CHUNK_SIZE    32768u /* notes are stored in chunks so growing never copies them */
#define KEY_BLOCK_SIZE    256u   /* block summaries for searching and skipping */
#define EVENT_CHECKPOINT_INTERVAL 1024

static inline int noteVelocity(const Note *note) {
    return (int)((note->meta >> 17) & 127u);
}

static inline int noteChannel(const Note *note) {
    return (int)((note->meta >> 24) & 15u);
}

static inline int noteTrack(const Note *note) {
    return (int)(note->meta >> 28);
}

static inline float noteEndSec(const Note *note) {
    return note->start.sec + (float)(note->meta & NOTE_DURATION_MAX) * 0.001f;
}

typedef struct {
    Note **chunks;
    float *blockMaxEnd;
    float *prefixMaxEnd;
    uint32_t len;
    uint32_t numChunks;
    uint32_t chunkCap;
} KeyTrack;

static inline Note *keyNoteAt(const KeyTrack *key, uint32_t index) {
    return &key->chunks[index / KEY_CHUNK_SIZE][index % KEY_CHUNK_SIZE];
}

typedef struct {
    uint32_t tick;
    uint32_t usPerQuarter;
    uint32_t order;
} TempoChange;

enum MidiEventType {
    MIDI_EV_CC        = 1,
    MIDI_EV_PROGRAM   = 2,
    MIDI_EV_PITCH     = 3,
    MIDI_EV_SYS_RESET = 4
};

/* One decoded channel event (the compact stream stores these as bytes). */
typedef struct {
    union {
        uint32_t tick;
        float sec;
    } time;
    uint32_t order;
    uint16_t value;
    uint8_t type;
    uint8_t channel;
    uint8_t cc;
    uint8_t pad;
} MidiEvent;

/* Tempo map segment converting MIDI ticks to seconds. */
typedef struct {
    uint32_t tick;
    double sec;
    double secPerTick;
} TempoSegment;

/* Seek checkpoint in the compact event stream, one per EVENT_CHECKPOINT_INTERVAL events,
 * always positioned at the start of a same-tick run. */
typedef struct {
    size_t offset;
    uint32_t prevTick;
    uint32_t tick;
    uint32_t index;
    float sec;
    uint8_t runningStatus;
} EventCheckpoint;

typedef struct {
    KeyTrack keys[128];
    uint64_t totalNotes;
    int numTracks;
    float lengthSec;
    uint64_t velocityHist[128]; /* note count per MIDI velocity */
    uint64_t *cumNotes;         /* notes started before each 10 ms bucket */
    int numCumBuckets;

    /* Sorted channel/GM events stored as a compact byte stream of tick runs with running status. */
    uint8_t *eventBytes;
    size_t eventByteLen;
    size_t numEvents;
    EventCheckpoint *checkpoints;
    size_t numCheckpoints;

    /* Tempo map retained so event-stream ticks can be converted to seconds on the fly. */
    TempoSegment *segments;
    int numSegments;
} Song;

static inline uint32_t findKeyStartIndex(const KeyTrack *key, float targetSec) {
    uint32_t lo = 0;
    uint32_t hi = key->len;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (keyNoteAt(key, mid)->start.sec < targetSec) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return lo;
}

static inline int tempoSegmentForTick(const TempoSegment *segments, int count, uint32_t tick) {
    int lo = 0;
    int hi = count - 1;
    while (lo < hi) {
        int mid = (lo + hi + 1) / 2;
        if (segments[mid].tick <= tick) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    return lo;
}

static inline double tempoTicksToSec(const TempoSegment *segments, int count, uint32_t tick) {
    int segIdx = tempoSegmentForTick(segments, count, tick);
    const TempoSegment *seg = &segments[segIdx];
    return seg->sec + (double)(tick - seg->tick) * seg->secPerTick;
}

static inline void freeSong(Song *song) {
    if (!song) {
        return;
    }
    for (int k = 0; k < 128; k++) {
        KeyTrack *key = &song->keys[k];
        for (uint32_t c = 0; c < key->numChunks; c++) {
            free(key->chunks[c]);
        }
        free(key->chunks);
        free(key->blockMaxEnd);
        free(key->prefixMaxEnd);
    }
    free(song->cumNotes);
    free(song->eventBytes);
    free(song->checkpoints);
    free(song->segments);
    free(song);
}

static inline void formatWithCommas(uint64_t value, char *out) {
    char digits[32];
    int len = snprintf(digits, sizeof digits, "%llu", (unsigned long long)value);
    int pos = 0;
    for (int i = 0; i < len; i++) {
        if (i > 0 && (len - i) % 3 == 0) {
            out[pos++] = ',';
        }
        out[pos++] = digits[i];
    }
    out[pos] = '\0';
}

#endif /* APLUS_SONG_H */
