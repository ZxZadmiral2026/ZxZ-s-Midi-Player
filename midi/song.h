/* song.h - Song, tempo change, and event checkpoint data structures. */
#ifndef APLUS_SONG_H
#define APLUS_SONG_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "notes.h"

#define EVENT_CHECKPOINT_INTERVAL 1024

typedef struct {
    uint32_t tick;
    uint32_t usPerQuarter;
    uint32_t order;
} TempoChange;

enum MidiEventType {
    MIDI_EV_CC        = 1,
    MIDI_EV_PROGRAM   = 2,
    MIDI_EV_PITCH     = 3,
    MIDI_EV_SYS_RESET = 4,
    MIDI_EV_PRESSURE  = 5  /* channel pressure */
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

    /* Parts: the track + channel pairs that have notes, numbered in file order. Indexed by a note's
     * (track & 15) << 4 | channel; 0 = no notes, otherwise part number + 1. */
    uint16_t partNumbers[256];
    int numParts;
    uint64_t *cumNotes;         /* notes started before each 10 ms bucket */
    int numCumBuckets;

    /* Sorted channel/GM events stored as a compact byte stream of tick runs with running status. */
    uint8_t *eventBytes;
    size_t eventByteLen;
    size_t numEvents;
    EventCheckpoint *checkpoints;
    size_t numCheckpoints;

    /* Tempo map retained so note and event ticks can be converted to seconds on the fly. */
    TempoSegment *segments;
    int numSegments;
} Song;

static inline void freeSong(Song *song) {
    if (!song) {
        return;
    }
    for (int k = 0; k < 128; k++) {
        keyTrackFree(&song->keys[k]);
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
