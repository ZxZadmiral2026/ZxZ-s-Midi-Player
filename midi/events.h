/* events.h - Compact delta-encoded MIDI channel event stream.
 *
 * A stream consists of runs, where each run holds all events sharing a single tick:
 *   run   = varint(dt << 1 | multi)  [varint(count - 2) if multi]  event * count
 *   dt    = ticks since the previous run (first run: since tick 0)
 *   event = MIDI channel message with running status:
 *             0xB0|ch cc val       (Control Change)
 *             0xC0|ch prog         (Program Change)
 *             0xE0|ch lsb msb      (Pitch Bend)
 *           or a single 0xFF byte for a GM/GS/XG Reset.
 * Tracks are written sequentially (their ticks already ascend), then k-way merged
 * by (tick, trackIndex).
 */
#ifndef APLUS_EVENTS_H
#define APLUS_EVENTS_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "song.h"

typedef struct {
    uint8_t *bytes;
    size_t len;
    size_t cap;
    uint32_t count;
    uint32_t lastTick;
    uint8_t runningStatus;

    /* Current same-tick run waiting to be flushed */
    uint8_t *pendingBytes;
    size_t pendingLen;
    size_t pendingCap;
    uint32_t pendingCount;
    uint32_t pendingTick;
    uint8_t pendingActive;
    uint8_t pendingRunStartStatus;

    /* Periodic seek checkpoints */
    EventCheckpoint *checkpoints;
    size_t numCheckpoints;
    size_t checkpointCap;

    int failed;
} EventWriter;

typedef struct {
    const uint8_t *ptr;
    const uint8_t *end;
    uint32_t tick;
    uint32_t remainingInRun;
    uint32_t index;
    uint8_t runningStatus;
    int segmentIndex;
} EventReader;

typedef struct {
    EventReader reader;
    uint32_t tick;
    int type;
    int channel;
    int cc;
    int value;
} EventMergeSource;

static inline void writeVarint(uint8_t **dst, uint64_t value) {
    while (value >= 128) {
        *(*dst)++ = (uint8_t)(value | 128u);
        value >>= 7;
    }
    *(*dst)++ = (uint8_t)value;
}

static inline uint64_t readVarint(const uint8_t **src, const uint8_t *end) {
    uint64_t value = 0;
    int shift = 0;
    while (*src < end) {
        uint8_t byte = *(*src)++;
        value |= (uint64_t)(byte & 127u) << shift;
        if (!(byte & 128u)) {
            break;
        }
        shift += 7;
        if (shift > 63) {
            break;
        }
    }
    return value;
}

static inline int eventBufferGrow(uint8_t **buf, size_t *cap, size_t needed) {
    if (needed <= *cap) {
        return 1;
    }
    size_t newCap = *cap ? *cap : 256;
    while (newCap < needed) {
        newCap *= 2;
    }
    uint8_t *grown = realloc(*buf, newCap);
    if (!grown) {
        return 0;
    }
    *buf = grown;
    *cap = newCap;
    return 1;
}

static void eventWriterRecordCheckpoint(EventWriter *writer) {
    uint32_t threshold = (uint32_t)(writer->numCheckpoints + 1) * EVENT_CHECKPOINT_INTERVAL;
    if (writer->count < threshold) {
        return;
    }
    if (writer->numCheckpoints == writer->checkpointCap) {
        size_t newCap = writer->checkpointCap ? writer->checkpointCap * 2 : 64;
        EventCheckpoint *grown = realloc(writer->checkpoints, newCap * sizeof *grown);
        if (!grown) {
            writer->failed = 1;
            return;
        }
        writer->checkpoints = grown;
        writer->checkpointCap = newCap;
    }
    writer->checkpoints[writer->numCheckpoints++] = (EventCheckpoint){
        .offset        = writer->len,
        .prevTick      = writer->lastTick,
        .tick          = writer->pendingTick,
        .index         = writer->count,
        .sec           = 0.0f,
        .runningStatus = writer->pendingRunStartStatus
    };
}

static void eventWriterFlush(EventWriter *writer) {
    if (!writer->pendingActive) {
        return;
    }
    writer->pendingActive = 0;

    eventWriterRecordCheckpoint(writer);
    if (writer->failed) {
        return;
    }
    if (!eventBufferGrow(&writer->bytes, &writer->cap, writer->len + writer->pendingLen + 16)) {
        writer->failed = 1;
        return;
    }

    uint8_t *dst = writer->bytes + writer->len;
    int isMulti = writer->pendingCount > 1;
    uint64_t deltaHeader = ((uint64_t)(writer->pendingTick - writer->lastTick) << 1) | (uint64_t)isMulti;
    writeVarint(&dst, deltaHeader);
    if (isMulti) {
        writeVarint(&dst, writer->pendingCount - 2);
    }
    memcpy(dst, writer->pendingBytes, writer->pendingLen);
    dst += writer->pendingLen;

    writer->len = (size_t)(dst - writer->bytes);
    writer->lastTick = writer->pendingTick;
    writer->count += writer->pendingCount;
}

static void eventWriterAdd(EventWriter *writer, uint32_t tick, int type, int channel, int cc, int value) {
    if (writer->failed) {
        return;
    }
    if (writer->pendingActive && tick != writer->pendingTick) {
        eventWriterFlush(writer);
        if (writer->failed) {
            return;
        }
    }
    if (!writer->pendingActive) {
        writer->pendingActive = 1;
        writer->pendingTick = tick;
        writer->pendingCount = 0;
        writer->pendingLen = 0;
        writer->pendingRunStartStatus = writer->runningStatus;
    }
    if (!eventBufferGrow(&writer->pendingBytes, &writer->pendingCap, writer->pendingLen + 4)) {
        writer->failed = 1;
        return;
    }

    uint8_t *dst = writer->pendingBytes + writer->pendingLen;
    if (type == MIDI_EV_SYS_RESET) {
        *dst++ = 0xFF;
    } else {
        uint8_t status;
        if (type == MIDI_EV_CC) {
            status = (uint8_t)(0xB0 | channel);
        } else if (type == MIDI_EV_PROGRAM) {
            status = (uint8_t)(0xC0 | channel);
        } else if (type == MIDI_EV_PRESSURE) {
            status = (uint8_t)(0xD0 | channel);
        } else {
            status = (uint8_t)(0xE0 | channel);
        }
        if (status != writer->runningStatus) {
            *dst++ = status;
            writer->runningStatus = status;
        }
        if (type == MIDI_EV_CC) {
            *dst++ = (uint8_t)cc;
            *dst++ = (uint8_t)(value & 127);
        } else if (type == MIDI_EV_PROGRAM || type == MIDI_EV_PRESSURE) {
            *dst++ = (uint8_t)(value & 127);
        } else {
            *dst++ = (uint8_t)(value & 127);
            *dst++ = (uint8_t)((value >> 7) & 127);
        }
    }

    writer->pendingLen = (size_t)(dst - writer->pendingBytes);
    writer->pendingCount++;
}

static int eventWriterFinish(EventWriter *writer) {
    eventWriterFlush(writer);
    free(writer->pendingBytes);
    writer->pendingBytes = NULL;
    writer->pendingCap = 0;
    if (writer->failed) {
        return 0;
    }
    if (writer->len > 0 && writer->len < writer->cap) {
        uint8_t *shrunk = realloc(writer->bytes, writer->len);
        if (shrunk) {
            writer->bytes = shrunk;
            writer->cap = writer->len;
        }
    }
    return 1;
}

static inline void eventWriterFree(EventWriter *writer) {
    free(writer->bytes);
    free(writer->pendingBytes);
    free(writer->checkpoints);
    memset(writer, 0, sizeof *writer);
}

static int eventReaderNext(EventReader *reader, uint32_t *tick, int *type, int *channel, int *cc, int *value) {
    if (!reader->remainingInRun) {
        if (reader->ptr >= reader->end) {
            return 0;
        }
        uint64_t header = readVarint(&reader->ptr, reader->end);
        reader->tick += (uint32_t)(header >> 1);
        if (header & 1u) {
            reader->remainingInRun = (uint32_t)readVarint(&reader->ptr, reader->end) + 2;
        } else {
            reader->remainingInRun = 1;
        }
    }
    reader->remainingInRun--;
    reader->index++;
    *tick = reader->tick;

    if (reader->ptr >= reader->end) {
        return 0;
    }
    uint8_t byte = *reader->ptr;
    if (byte == 0xFF) {
        reader->ptr++;
        *type = MIDI_EV_SYS_RESET;
        *channel = 0;
        *cc = 0;
        *value = 0;
        return 1;
    }
    if (byte & 128u) {
        reader->ptr++;
        reader->runningStatus = byte;
    }

    int status = reader->runningStatus;
    int kind = status & 0xF0;
    *channel = status & 15;
    *cc = 0;

    int neededBytes = (kind == 0xC0 || kind == 0xD0) ? 1 : 2;
    if (reader->end - reader->ptr < neededBytes) {
        return 0;
    }

    switch (kind) {
    case 0xB0:
        *type = MIDI_EV_CC;
        *cc = reader->ptr[0];
        *value = reader->ptr[1];
        reader->ptr += 2;
        break;
    case 0xC0:
        *type = MIDI_EV_PROGRAM;
        *value = reader->ptr[0];
        reader->ptr += 1;
        break;
    case 0xD0:
        *type = MIDI_EV_PRESSURE;
        *value = reader->ptr[0];
        reader->ptr += 1;
        break;
    default:
        *type = MIDI_EV_PITCH;
        *value = reader->ptr[0] | (reader->ptr[1] << 7);
        reader->ptr += 2;
        break;
    }
    return 1;
}

static int eventReaderNextMidi(EventReader *reader, const TempoSegment *segments, int numSegments, MidiEvent *out) {
    uint32_t tick;
    int type, channel, cc, value;
    if (!eventReaderNext(reader, &tick, &type, &channel, &cc, &value)) {
        return 0;
    }
    while (reader->segmentIndex + 1 < numSegments && segments[reader->segmentIndex + 1].tick <= tick) {
        reader->segmentIndex++;
    }
    const TempoSegment *seg = &segments[reader->segmentIndex];
    out->time.sec = (float)(seg->sec + (double)(tick - seg->tick) * seg->secPerTick);
    out->order    = reader->index - 1;
    out->value    = (uint16_t)value;
    out->type     = (uint8_t)type;
    out->channel  = (uint8_t)channel;
    out->cc       = (uint8_t)cc;
    out->pad      = 0;
    return 1;
}

static inline EventReader eventReaderOpen(const Song *song) {
    return (EventReader){
        .ptr           = song->eventBytes,
        .end           = song->eventBytes + song->eventByteLen,
        .tick          = 0,
        .remainingInRun = 0,
        .index         = 0,
        .runningStatus = 0,
        .segmentIndex  = 0
    };
}

/* Return a reader positioned at the last checkpoint whose time is strictly before targetSec. */
static EventReader eventReaderSeekBefore(const Song *song, float targetSec) {
    size_t lo = 0;
    size_t hi = song->numCheckpoints;
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2;
        if (song->checkpoints[mid].sec < targetSec) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if (lo == 0) {
        return eventReaderOpen(song);
    }
    const EventCheckpoint *cp = &song->checkpoints[lo - 1];
    return (EventReader){
        .ptr           = song->eventBytes + cp->offset,
        .end           = song->eventBytes + song->eventByteLen,
        .tick          = cp->prevTick,
        .remainingInRun = 0,
        .index         = cp->index,
        .runningStatus = cp->runningStatus,
        .segmentIndex  = tempoSegmentForTick(song->segments, song->numSegments, cp->prevTick)
    };
}

static inline int eventMergeSourceLess(const EventMergeSource *sources, int a, int b) {
    if (sources[a].tick != sources[b].tick) {
        return sources[a].tick < sources[b].tick;
    }
    return a < b;
}

static void eventHeapSiftDown(const EventMergeSource *sources, int *heap, size_t heapSize, size_t start) {
    size_t i = start;
    for (;;) {
        size_t child = 2 * i + 1;
        if (child >= heapSize) {
            break;
        }
        if (child + 1 < heapSize && eventMergeSourceLess(sources, heap[child + 1], heap[child])) {
            child++;
        }
        if (!eventMergeSourceLess(sources, heap[child], heap[i])) {
            break;
        }
        int tmp = heap[child];
        heap[child] = heap[i];
        heap[i] = tmp;
        i = child;
    }
}

static int eventMergeTracks(EventWriter *out, EventWriter *trackStreams, size_t numTracks) {
    EventMergeSource *sources = calloc(numTracks, sizeof *sources);
    int *heap = malloc(numTracks * sizeof *heap);
    size_t heapSize = 0;
    if (!sources || !heap) {
        free(sources);
        free(heap);
        return 0;
    }

    for (size_t i = 0; i < numTracks; i++) {
        sources[i].reader = (EventReader){
            .ptr = trackStreams[i].bytes,
            .end = trackStreams[i].bytes + trackStreams[i].len
        };
        if (eventReaderNext(&sources[i].reader, &sources[i].tick, &sources[i].type,
                            &sources[i].channel, &sources[i].cc, &sources[i].value)) {
            heap[heapSize++] = (int)i;
        }
    }

    for (size_t i = heapSize / 2; i-- > 0;) {
        eventHeapSiftDown(sources, heap, heapSize, i);
    }

    while (heapSize > 0) {
        int idx = heap[0];
        EventMergeSource *src = &sources[idx];
        eventWriterAdd(out, src->tick, src->type, src->channel, src->cc, src->value);
        if (!eventReaderNext(&src->reader, &src->tick, &src->type, &src->channel, &src->cc, &src->value)) {
            heap[0] = heap[--heapSize];
        }
        eventHeapSiftDown(sources, heap, heapSize, 0);
        if (out->failed) {
            break;
        }
    }

    free(sources);
    free(heap);
    return !out->failed;
}

static int eventStreamsFinalize(Song *song, EventWriter *trackStreams, size_t numTracks,
                                const TempoSegment *segments, int numSegments) {
    EventWriter merged = {0};
    if (numTracks == 1) {
        merged = trackStreams[0];
    } else if (numTracks > 1) {
        int ok = eventMergeTracks(&merged, trackStreams, numTracks) && eventWriterFinish(&merged);
        for (size_t i = 0; i < numTracks; i++) {
            free(trackStreams[i].bytes);
            free(trackStreams[i].checkpoints);
        }
        if (!ok) {
            eventWriterFree(&merged);
            return 0;
        }
    }

    if (numTracks > 0) {
        song->eventBytes     = merged.bytes;
        song->eventByteLen   = merged.len;
        song->numEvents      = merged.count;
        song->checkpoints    = merged.checkpoints;
        song->numCheckpoints = merged.numCheckpoints;
        for (size_t i = 0; i < merged.numCheckpoints; i++) {
            song->checkpoints[i].sec = (float)tempoTicksToSec(segments, numSegments, song->checkpoints[i].tick);
        }
        if (merged.numCheckpoints > 0 && merged.numCheckpoints < merged.checkpointCap) {
            EventCheckpoint *shrunk = realloc(song->checkpoints, merged.numCheckpoints * sizeof *shrunk);
            if (shrunk) {
                song->checkpoints = shrunk;
            }
        }
        if (merged.numCheckpoints == 0) {
            free(song->checkpoints);
            song->checkpoints = NULL;
        }
    }
    return 1;
}

#endif /* APLUS_EVENTS_H */
