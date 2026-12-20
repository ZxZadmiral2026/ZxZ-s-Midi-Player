/* ---- offline render harness: --wav out.wav secs song.mid sf2|- layers [ref] [nolimit] [f32] [start=S] ---- */
typedef struct {
    float end;
    int key;
    VoiceSlot slot;
} RefEvent;

static RefEvent *refHeap;
static int refHeapLen;

static void refHeapPush(RefEvent ev) {
    int i = refHeapLen++;
    refHeap = realloc(refHeap, (size_t)refHeapLen * sizeof *refHeap);
    while (i > 0 && refHeap[(i - 1) / 2].end > ev.end) {
        refHeap[i] = refHeap[(i - 1) / 2];
        i = (i - 1) / 2;
    }
    refHeap[i] = ev;
}

static RefEvent refHeapPop(void) {
    RefEvent top = refHeap[0];
    RefEvent last = refHeap[--refHeapLen];
    int i = 0;
    for (;;) {
        int c = 2 * i + 1;
        if (c >= refHeapLen) break;
        if (c + 1 < refHeapLen && refHeap[c + 1].end < refHeap[c].end) c++;
        if (refHeap[c].end >= last.end) break;
        refHeap[i] = refHeap[c];
        i = c;
    }
    if (refHeapLen > 0) refHeap[i] = last;
    return top;
}

static int offline(int argc, char **argv) {
    if (argc < 7) {
        fprintf(stderr, "usage: --wav out.wav secs song.mid sf2|- layers [ref] [nolimit] [f32] [start=S]\n");
        return 2;
    }
    int ref = 0;
    int f32 = 0;
    double start = -1;
    for (int i = 7; i < argc; i++) {
        if (!strcmp(argv[i], "ref")) ref = 1;
        else if (!strcmp(argv[i], "nolimit")) audioEngine.bypassLimiter = 1;
        else if (!strcmp(argv[i], "f32")) f32 = 1;
        else if (!strncmp(argv[i], "start=", 6)) start = atof(argv[i] + 6);
    }

    initFallbackWaveTable();
    const char *te = SDL_getenv("APLUS_AUDIO_THREADS");
    int thr = te ? atoi(te) : 1;
    audioSettings.maxLayers = audioEngine.layers = atoi(argv[6]);
    audioInitCore(thr > 1 ? thr - 1 : 0);

    if (strcmp(argv[5], "-")) {
        tsf *sf = tsf_load_filename(argv[5]);
        if (!sf) {
            fprintf(stderr, "bad sf2\n");
            return 2;
        }
        tsf_set_output(sf, TSF_STEREO_INTERLEAVED, RATE, -10);
        if (ref) audioEngine.voicesPerKeyOverride = 1500;
        audioSetSoundFont(sf);
    }

    SDL_RWops *file = SDL_RWFromFile(argv[4], "rb");
    Song *s = calloc(1, sizeof *s);
    Uint64 fq = SDL_GetPerformanceFrequency();
    Uint64 t0 = SDL_GetPerformanceCounter();
    if (!file || !parseMidiFile(file, s)) {
        fprintf(stderr, "parse failed: %s\n", loadError);
        return 2;
    }
    fprintf(stderr, "parsed %llu notes, %.1fs in %.3fs\n",
            (unsigned long long)s->totalNotes, s->lengthSec,
            (double)(SDL_GetPerformanceCounter() - t0) / fq);

    audioSetSong(s, 1);
    if (start >= 0) seekAudioTo(start);

    double secs = atof(argv[3]);
    long total = (long)(secs * RATE);
    long done = 0;
    float *buf = malloc(BLOCK * 8);
    float *pcmf = malloc((size_t)total * 8 + BLOCK * 8);
    double worst = 0, sum = 0, acc8 = 0;
    float peak = 0;
    long over = 0;
    int nb = 0;

    while (done < total) {
        Uint64 a = SDL_GetPerformanceCounter();
        if (!ref) {
            renderAudioBlock(buf, BLOCK);
        } else {
            double t1 = audioEngine.pos + BLOCK * audioSettings.speed / RATE;
            for (int key = 0; key < 128; key++) {
                KeyTrack *k = &audioEngine.song->keys[key];
                for (uint32_t i = audioEngine.nextNoteIndex[key];
                     i < k->len && noteCursorAt(&audioNoteCursors[key], k, i)->startSec < t1;
                     i++, audioEngine.nextNoteIndex[key]++) {
                    const Note *q = noteCursorAt(&audioNoteCursors[key], k, i);
                    int v = noteVelocity(q);
                    if (v <= audioSettings.minVelocity || noteChannel(q) == 9) continue;
                    RefEvent ev = { noteEndSec(q), key };
                    if (startVoiceSlot(key, v, 1.f, &ev.slot, 0, 0)) refHeapPush(ev);
                }
            }
            while (refHeapLen > 0 && refHeap[0].end <= t1) {
                RefEvent ev = refHeapPop();
                slotReleaseAt(&ev.slot, 0);
            }
            audioEngine.pos = t1;
            renderAllVoices(buf, BLOCK);
            applyOutputLimiter(buf, BLOCK);
        }

        double ms = (double)(SDL_GetPerformanceCounter() - a) * 1000 / fq;
        sum += ms;
        acc8 += ms;
        if (ms > worst) worst = ms;
        if (++nb == 8) {
            if (acc8 > 21.33) over++;
            nb = 0;
            acc8 = 0;
        }
        for (int i = 0; i < BLOCK * 2; i++) {
            float x = buf[i];
            if (fabsf(x) > peak) peak = fabsf(x);
            pcmf[done * 2 + i] = x;
        }
        done += BLOCK;
        if (audioEngine.soundFont && (done % RATE) < BLOCK) {
            fprintf(stderr, "t=%2lds  sounding voices %d\n",
                    done / RATE, atomic_load(&audioEngine.statActiveVoices));
        }
    }

    double cpu = sum / 1000;
    fprintf(stderr, "render %.2fs of audio in %.3fs cpu (%.1f%% of 1 core), worst block %.2f ms, over-budget 1024-frame callbacks %ld, peak %.3f\n",
            secs, cpu, 100 * cpu / secs, worst, over, peak);

    FILE *o = fopen(argv[2], "wb");
    int bps = f32 ? 32 : 16;
    uint32_t dl = (uint32_t)(done * 2 * (bps / 8));
    uint32_t rl = 36 + dl;
    uint32_t sr = RATE;
    uint32_t br = RATE * 2 * (bps / 8);
    uint16_t fmt = f32 ? 3 : 1;
    uint16_t ch = 2;
    uint16_t ba = (uint16_t)(2 * (bps / 8));
    uint16_t bp = (uint16_t)bps;
    uint32_t fl = 16;
    fwrite("RIFF", 1, 4, o); fwrite(&rl, 4, 1, o); fwrite("WAVEfmt ", 1, 8, o); fwrite(&fl, 4, 1, o);
    fwrite(&fmt, 2, 1, o); fwrite(&ch, 2, 1, o); fwrite(&sr, 4, 1, o); fwrite(&br, 4, 1, o);
    fwrite(&ba, 2, 1, o); fwrite(&bp, 2, 1, o); fwrite("data", 1, 4, o); fwrite(&dl, 4, 1, o);
    if (f32) {
        fwrite(pcmf, 4, (size_t)done * 2, o);
    } else {
        for (long i = 0; i < done * 2; i++) {
            float x = pcmf[i];
            if (x > 1.f) x = 1.f;
            if (x < -1.f) x = -1.f;
            short v = (short)(x * 32767);
            fwrite(&v, 2, 1, o);
        }
    }
    fclose(o);
    return 0;
}
