/* notes.h - Compressed per-key note storage.
 *
 * Every key owns one byte stream of its notes in start order. The key, the tick and the attributes (velocity, channel, track)
 * are never spelled out when they can be derived:
 *
 *   0nnnnnnn                 the previous note again, n + 1 times (same tick distance, duration and attributes)
 *   1ddLssss [dt] [attr] [duration]
 *     dd    tick distance to the previous note: 0 = none, 1 = the last non-zero distance again, 2 = varint follows
 *     ssss  attributes: 0..13 = one of the 14 most recent sets, which also remembers its duration (stacked tracks take turns),
 *           14 = previous set with a new velocity (1 byte follows), 15 = new set (velocity byte, channel << 4 | track byte)
 *     L     duration varint follows; otherwise the set's remembered duration (14/15: the previous note's)
 *
 * Final streams restart this state every KEY_BLOCK_SIZE notes, so any block decodes on its own. Ticks and durations stay in
 * MIDI ticks; decoding a block converts them to seconds / milliseconds. Streams live in fixed-size chunks that are recycled
 * through a pool while loading: growing never copies, and a merged key's chunks become the next key's output.
 */
#ifndef APLUS_NOTES_H
#define APLUS_NOTES_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define NOTE_DURATION_MAX 0x1FFFFu
#define NOTE_ATTR_MASK    0xFFFE0000u
#define KEY_BLOCK_SIZE    256u /* notes per independently decodable block */
#define NOTE_CHUNK_BYTES  16384u
#define NOTE_CODE_MAX     12u  /* no note takes more bytes; nothing is started closer than this to a chunk's end */
#define NOTE_RING         14

/* A decoded note.
 * meta = duration (17 bits, milliseconds) | velocity (7 bits) << 17 | channel (4 bits) << 24 | (track & 15) << 28 */
typedef struct {
    float startSec;
    uint32_t meta;
} Note;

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
    return note->startSec + (float)(note->meta & NOTE_DURATION_MAX) * 0.001f;
}

/* Tempo map segment converting MIDI ticks to seconds. */
typedef struct {
    uint32_t tick;
    double sec;
    double secPerTick;
} TempoSegment;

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

/* The same for a tick in or after segment `from`, fast if it is not far after it: songs may have hundreds of thousands of tempo changes. */
static inline int tempoSegmentAhead(const TempoSegment *segments, int count, int from, uint32_t tick) {
    int step = 1;
    while (from + step < count && segments[from + step].tick <= tick) {
        from += step;
        step *= 2;
    }
    int end = from + step < count ? from + step : count;
    return from + tempoSegmentForTick(segments + from, end - from, tick);
}

static inline double tempoTicksToSec(const TempoSegment *segments, int count, uint32_t tick) {
    int segIdx = tempoSegmentForTick(segments, count, tick);
    const TempoSegment *seg = &segments[segIdx];
    return seg->sec + (double)(tick - seg->tick) * seg->secPerTick;
}

/* ---------- chunked byte streams ---------- */
typedef struct NotePoolChunk {
    struct NotePoolChunk *next;
} NotePoolChunk;

typedef struct {
    NotePoolChunk *freeList;
} NotePool;

typedef struct {
    uint8_t **chunks;
    uint32_t numChunks;
    uint32_t chunkCap;
    uint32_t used; /* bytes written to the last chunk */
} NoteStream;

static int noteStreamGrow(NoteStream *stream, NotePool *pool) {
    if (stream->numChunks == stream->chunkCap) {
        uint32_t newCap = stream->chunkCap ? stream->chunkCap * 2 : 4;
        uint8_t **grown = realloc(stream->chunks, newCap * sizeof *grown);
        if (!grown) {
            return 0;
        }
        stream->chunks = grown;
        stream->chunkCap = newCap;
    }
    uint8_t *chunk = (uint8_t *)pool->freeList;
    if (chunk) {
        pool->freeList = pool->freeList->next;
    } else if (!(chunk = malloc(NOTE_CHUNK_BYTES))) {
        return 0;
    }
    stream->chunks[stream->numChunks++] = chunk;
    stream->used = 0;
    return 1;
}

/* Gives the chunks to the pool (pool != NULL) or back to the system. */
static void noteStreamFree(NoteStream *stream, NotePool *pool) {
    for (uint32_t i = 0; i < stream->numChunks; i++) {
        if (pool) {
            NotePoolChunk *chunk = (NotePoolChunk *)stream->chunks[i];
            chunk->next = pool->freeList;
            pool->freeList = chunk;
        } else {
            free(stream->chunks[i]);
        }
    }
    free(stream->chunks);
    *stream = (NoteStream){0};
}

static void notePoolFree(NotePool *pool) {
    while (pool->freeList) {
        NotePoolChunk *next = pool->freeList->next;
        free(pool->freeList);
        pool->freeList = next;
    }
}

static inline uint64_t noteStreamTell(const NoteStream *stream) {
    return stream->numChunks ? (uint64_t)(stream->numChunks - 1) * NOTE_CHUNK_BYTES + stream->used : 0;
}

/* ---------- codec ---------- */
typedef struct {
    uint32_t tick;
    uint32_t dt;       /* distance of the last note */
    uint32_t stepDt;   /* last non-zero distance */
    uint32_t attr;
    uint32_t duration;
    uint32_t repeats;  /* encoder: not written yet; decoder: still to deliver */
    uint32_t slot;
    uint32_t nextSlot;
    uint32_t ringAttr[NOTE_RING];
    uint32_t ringDuration[NOTE_RING];
} NoteCodec;

static inline void noteCodecReset(NoteCodec *codec, uint32_t tick) {
    memset(codec, 0, sizeof *codec);
    codec->tick = tick;
    /* attribute sets never have their low bits set, so this matches nothing */
    memset(codec->ringAttr, 0xFF, sizeof codec->ringAttr);
}

static inline uint8_t *noteStreamReserve(NoteStream *stream, NotePool *pool) {
    if ((stream->numChunks == 0 || stream->used > NOTE_CHUNK_BYTES - NOTE_CODE_MAX) && !noteStreamGrow(stream, pool)) {
        return NULL;
    }
    return stream->chunks[stream->numChunks - 1] + stream->used;
}

static inline void notePutVarint(uint8_t **dst, uint32_t value) {
    while (value >= 128) {
        *(*dst)++ = (uint8_t)(value | 128u);
        value >>= 7;
    }
    *(*dst)++ = (uint8_t)value;
}

static inline uint32_t noteGetVarint(const uint8_t **src) {
    uint32_t value = *(*src)++;
    if (value & 128u) {
        value &= 127u;
        for (int shift = 7; shift < 35; shift += 7) {
            uint32_t byte = *(*src)++;
            value |= (byte & 127u) << shift;
            if (!(byte & 128u)) {
                break;
            }
        }
    }
    return value;
}

static int noteEncodeFlush(NoteCodec *codec, NoteStream *stream, NotePool *pool) {
    while (codec->repeats > 0) {
        uint32_t count = codec->repeats < 128 ? codec->repeats : 128;
        uint8_t *dst = noteStreamReserve(stream, pool);
        if (!dst) {
            return 0;
        }
        *dst = (uint8_t)(count - 1);
        stream->used++;
        codec->repeats -= count;
    }
    return 1;
}

/* Appends a note; ticks must not decrease. */
static inline int noteEncode(NoteCodec *codec, NoteStream *stream, NotePool *pool,
                             uint32_t tick, uint32_t duration, uint32_t attr) {
    uint32_t dt = tick - codec->tick;
    codec->tick = tick;
    if (dt == codec->dt && duration == codec->duration && attr == codec->attr) {
        codec->repeats++;
        return 1;
    }
    if (codec->repeats && !noteEncodeFlush(codec, stream, pool)) {
        return 0;
    }
    uint8_t *start = noteStreamReserve(stream, pool);
    if (!start) {
        return 0;
    }

    uint8_t *dst = start + 1;
    uint32_t head = 0x80u;
    if (dt == 0) {
        /* mode 0 */
    } else if (dt == codec->stepDt) {
        head |= 1u << 5;
    } else {
        head |= 2u << 5;
        notePutVarint(&dst, dt);
        codec->stepDt = dt;
    }

    uint32_t slot = codec->slot;
    if (codec->ringAttr[slot] != attr) {
        for (slot = 0; slot < NOTE_RING && codec->ringAttr[slot] != attr; slot++) {
        }
    }
    uint32_t expected;
    if (slot < NOTE_RING) {
        head |= slot;
        expected = codec->ringDuration[slot];
    } else {
        if (((attr ^ codec->attr) & 0xFF000000u) == 0) {
            head |= 14u;
            *dst++ = (uint8_t)((attr >> 17) & 127u);
        } else {
            head |= 15u;
            *dst++ = (uint8_t)((attr >> 17) & 127u);
            *dst++ = (uint8_t)(attr >> 24);
        }
        slot = codec->nextSlot;
        codec->nextSlot = (slot + 1 == NOTE_RING) ? 0 : slot + 1;
        codec->ringAttr[slot] = attr;
        expected = codec->duration;
    }
    if (duration != expected) {
        head |= 1u << 4;
        notePutVarint(&dst, duration);
    }
    codec->ringDuration[slot] = duration;
    *start = (uint8_t)head;
    stream->used += (uint32_t)(dst - start);

    codec->slot = slot;
    codec->dt = dt;
    codec->duration = duration;
    codec->attr = attr;
    return 1;
}

typedef struct {
    const NoteStream *stream;
    const uint8_t *ptr;
    const uint8_t *limit; /* last position a code may start at in this chunk */
    uint32_t chunk;
    NoteCodec codec;
} NoteDecoder;

static inline void noteDecoderEnter(NoteDecoder *dec, uint32_t chunk, uint32_t pos) {
    dec->chunk = chunk;
    dec->ptr = dec->stream->chunks[chunk] + pos;
    dec->limit = dec->stream->chunks[chunk] + NOTE_CHUNK_BYTES - NOTE_CODE_MAX;
}

static inline void noteDecoderInit(NoteDecoder *dec, const NoteStream *stream, uint64_t offset, uint32_t tick) {
    dec->stream = stream;
    noteDecoderEnter(dec, (uint32_t)(offset / NOTE_CHUNK_BYTES), (uint32_t)(offset % NOTE_CHUNK_BYTES));
    noteCodecReset(&dec->codec, tick);
}

/* Steps to the next note: codec.tick / duration / attr describe it. The caller knows how many there are. */
static inline void noteDecode(NoteDecoder *dec) {
    NoteCodec *codec = &dec->codec;
    if (codec->repeats) {
        codec->repeats--;
        codec->tick += codec->dt;
        return;
    }
    if (dec->ptr > dec->limit) {
        noteDecoderEnter(dec, dec->chunk + 1, 0);
    }
    uint32_t head = *dec->ptr++;
    if (!(head & 128u)) {
        codec->repeats = head;
        codec->tick += codec->dt;
        return;
    }

    uint32_t mode = (head >> 5) & 3u;
    if (mode == 2) {
        codec->stepDt = noteGetVarint(&dec->ptr);
    }
    codec->dt = mode ? codec->stepDt : 0;
    codec->tick += codec->dt;

    uint32_t slot = head & 15u;
    uint32_t duration;
    if (slot < NOTE_RING) {
        codec->attr = codec->ringAttr[slot];
        duration = codec->ringDuration[slot];
    } else {
        uint32_t velocity = (uint32_t)*dec->ptr++ << 17;
        codec->attr = (slot == 14) ? ((codec->attr & 0xFF000000u) | velocity)
                                   : (velocity | (uint32_t)*dec->ptr++ << 24);
        slot = codec->nextSlot;
        codec->nextSlot = (slot + 1 == NOTE_RING) ? 0 : slot + 1;
        codec->ringAttr[slot] = codec->attr;
        duration = codec->duration;
    }
    if (head & 16u) {
        duration = noteGetVarint(&dec->ptr);
    }
    codec->ringDuration[slot] = duration;
    codec->duration = duration;
}

/* ---------- per-key tracks ---------- */
typedef struct {
    uint64_t offset;   /* position in the key's stream */
    uint32_t tick;     /* start of the first note */
    float startSec;    /* the same in seconds */
} NoteBlock;

typedef struct {
    NoteStream stream;
    NoteBlock *blocks;
    float *blockMaxEnd;  /* latest note end inside each block */
    float *prefixMaxEnd; /* latest note end up to and including each block */
    uint32_t len;
    uint32_t serial;     /* unique per loaded key, never 0: identifies decoded blocks in NoteCursor */
    const TempoSegment *segments;
    int numSegments;
} KeyTrack;

static inline uint32_t keyBlockCount(const KeyTrack *key) {
    return (key->len + KEY_BLOCK_SIZE - 1) / KEY_BLOCK_SIZE;
}

/* Ticks to seconds. *segIdx must not be past the tick's segment and moves along with ascending ticks. */
static inline Note noteFromTicks(const TempoSegment *segments, int numSegments, int *segIdx,
                                 uint32_t tick, uint32_t durTicks, uint32_t attr) {
    int s = tempoSegmentAhead(segments, numSegments, *segIdx, tick);
    *segIdx = s;

    const TempoSegment *seg = &segments[s];
    double startSec = seg->sec + (double)(tick - seg->tick) * seg->secPerTick;
    uint32_t endTick = tick + durTicks;
    if (endTick >= tick) {
        seg = &segments[tempoSegmentAhead(segments, numSegments, s, endTick)];
    } else { /* wrapped around */
        seg = &segments[tempoSegmentForTick(segments, numSegments, endTick)];
    }
    double endSec = seg->sec + (double)(endTick - seg->tick) * seg->secPerTick;
    double durMs = (endSec - startSec) * 1000.0;
    uint32_t quantizedMs = (durMs >= NOTE_DURATION_MAX) ? NOTE_DURATION_MAX : (uint32_t)(durMs + 0.5);
    if (quantizedMs == 0 && durTicks > 0) {
        quantizedMs = 1;
    }
    return (Note){ .startSec = (float)startSec, .meta = attr | quantizedMs };
}

static void keyDecodeBlock(const KeyTrack *key, uint32_t block, Note *out) {
    uint32_t count = key->len - block * KEY_BLOCK_SIZE;
    if (count > KEY_BLOCK_SIZE) {
        count = KEY_BLOCK_SIZE;
    }
    NoteDecoder dec;
    noteDecoderInit(&dec, &key->stream, key->blocks[block].offset, key->blocks[block].tick);
    int segIdx = tempoSegmentForTick(key->segments, key->numSegments, key->blocks[block].tick);
    /* dense songs stack many notes on one tick: those share the start, and mostly the duration */
    uint32_t tick = 0, duration = 0, durationMs = 0;
    float startSec = 0.f;
    for (uint32_t i = 0; i < count; i++) {
        noteDecode(&dec);
        if (i == 0 || dec.codec.tick != tick || dec.codec.duration != duration) {
            tick = dec.codec.tick;
            duration = dec.codec.duration;
            Note note = noteFromTicks(key->segments, key->numSegments, &segIdx, tick, duration, 0);
            startSec = note.startSec;
            durationMs = note.meta;
        }
        out[i] = (Note){ .startSec = startSec, .meta = dec.codec.attr | durationMs };
        if (dec.codec.repeats && dec.codec.dt == 0) { /* the same note many times */
            uint32_t run = dec.codec.repeats < count - i - 1 ? dec.codec.repeats : count - i - 1;
            for (uint32_t k = 1; k <= run; k++) {
                out[i + k] = out[i];
            }
            dec.codec.repeats -= run;
            i += run;
        }
    }
}

/* Holds the two most recently used blocks (an even and an odd one) of whatever keys it is used with, so neighbouring notes
 * stay valid together: a pointer survives lookups up to KEY_BLOCK_SIZE notes away. Not shared between threads. */
typedef struct {
    uint64_t tag[2];
    Note notes[2][KEY_BLOCK_SIZE];
} NoteCursor;

static inline const Note *noteCursorAt(NoteCursor *cursor, const KeyTrack *key, uint32_t index) {
    uint32_t block = index / KEY_BLOCK_SIZE;
    uint64_t tag = (uint64_t)key->serial << 32 | block;
    uint32_t way = block & 1u;
    if (cursor->tag[way] != tag) {
        keyDecodeBlock(key, block, cursor->notes[way]);
        cursor->tag[way] = tag;
    }
    return &cursor->notes[way][index % KEY_BLOCK_SIZE];
}

/* Index of the first note starting at or after targetSec. */
static inline uint32_t findKeyStartIndex(NoteCursor *cursor, const KeyTrack *key, float targetSec) {
    uint32_t lo = 0;
    uint32_t hi = keyBlockCount(key);
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (key->blocks[mid].startSec < targetSec) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if (lo == 0) {
        return 0;
    }
    /* block lo - 1 starts before the target, block lo does not */
    uint32_t last = lo * KEY_BLOCK_SIZE;
    uint32_t from = last - KEY_BLOCK_SIZE + 1;
    uint32_t to = last < key->len ? last : key->len;
    while (from < to) {
        uint32_t mid = from + (to - from) / 2;
        if (noteCursorAt(cursor, key, mid)->startSec < targetSec) {
            from = mid + 1;
        } else {
            to = mid;
        }
    }
    return from;
}

static void keyTrackFree(KeyTrack *key) {
    noteStreamFree(&key->stream, NULL);
    free(key->blocks);
    free(key->blockMaxEnd);
    free(key->prefixMaxEnd);
}

#endif /* APLUS_NOTES_H */
