/* ---- offline render harness: --wav out.wav secs song.mid sf2|- layers [ref] [nolimit] [f32] [start=S] ---- */
typedef struct { float end; int key; Slot s; } RefEv;
static RefEv *rh; static int nrh;
static void rpush(RefEv e) { int i = nrh++; rh = realloc(rh, nrh * sizeof *rh); while (i && rh[(i - 1) / 2].end > e.end) { rh[i] = rh[(i - 1) / 2]; i = (i - 1) / 2; } rh[i] = e; }
static RefEv rpop(void) { RefEv top = rh[0], x = rh[--nrh]; int i = 0; for (;;) { int c = 2 * i + 1; if (c >= nrh) break; if (c + 1 < nrh && rh[c + 1].end < rh[c].end) c++; if (rh[c].end >= x.end) break; rh[i] = rh[c]; i = c; } if (nrh) rh[i] = x; return top; }
static int offline(int argc, char **argv) {
    if (argc < 7) { fprintf(stderr, "usage: --wav out.wav secs song.mid sf2|- layers [ref] [nolimit] [f32] [start=S]\n"); return 2; }
    int ref = 0, f32 = 0; double start = -1;
    for (int i = 7; i < argc; i++) { if (!strcmp(argv[i], "ref")) ref = 1; else if (!strcmp(argv[i], "nolimit")) E.nolimit = 1; else if (!strcmp(argv[i], "f32")) f32 = 1; else if (!strncmp(argv[i], "start=", 6)) start = atof(argv[i] + 6); }
    for (int i = 0; i < 2048; i++) { double a = i * 6.283185307 / 2048; wave[i] = (float)((sin(a) + .45 * sin(2 * a) + .22 * sin(3 * a) + .1 * sin(4 * a) + .05 * sin(6 * a)) / 1.4); }
    const char *te = SDL_getenv("APLUS_AUDIO_THREADS"); int thr = te ? atoi(te) : 1;
    A.maxLayers = E.layers = atoi(argv[6]); audioInitCore(thr > 1 ? thr - 1 : 0);
    if (strcmp(argv[5], "-")) { tsf *f = tsf_load_filename(argv[5]); if (!f) { fprintf(stderr, "bad sf2\n"); return 2; }
        tsf_set_output(f, TSF_STEREO_INTERLEAVED, RATE, -10); if (ref) E.vOverride = 1500; audioSetSF(f); }
    SDL_RWops *f = SDL_RWFromFile(argv[4], "rb"); Song *s = calloc(1, sizeof *s);
    Uint64 fq = SDL_GetPerformanceFrequency(), t0 = SDL_GetPerformanceCounter();
    if (!f || !parse(f, s)) { fprintf(stderr, "parse failed: %s\n", loadErr); return 2; }
    fprintf(stderr, "parsed %llu notes, %.1fs in %.3fs\n", (unsigned long long)s->total, s->length, (double)(SDL_GetPerformanceCounter() - t0) / fq);
    audioSetSong(s, 1); if (start >= 0) doSeek(start);
    double secs = atof(argv[3]); long total = (long)(secs * RATE), done = 0; float *buf = malloc(BLOCK * 8);
    float *pcmf = malloc((size_t)total * 8 + BLOCK * 8); double worst = 0, sum = 0, acc8 = 0; float peak = 0; long over = 0; int nb = 0;
    while (done < total) {
        Uint64 a = SDL_GetPerformanceCounter();
        if (!ref) { renderBlock(buf, BLOCK); }
        else { /* exact: one voice per note, released at its own end */
            double t1 = E.pos + BLOCK * A.speed / RATE;
            for (int key = 0; key < 128; key++) { Key *k = &E.song->k[key];
                for (uint32_t i = E.next[key]; i < k->len && at(k, i)->s.sec < t1; i++, E.next[key]++) { Note *q = at(k, i); int v = VEL(q);
                    if (v <= A.minVel || CH(q) == 9) continue; RefEv e = {END(q), key}; if (voiceOn(key, v, 1.f, &e.s, 0, 0)) rpush(e); } }
            while (nrh && rh[0].end <= t1) { RefEv e = rpop(); slotRelease(&e.s, 0); }
            E.pos = t1; renderVoices(buf, BLOCK); finish(buf, BLOCK);
        }
        double ms = (double)(SDL_GetPerformanceCounter() - a) * 1000 / fq; sum += ms; acc8 += ms; if (ms > worst) worst = ms;
        if (++nb == 8) { if (acc8 > 21.33) over++; nb = 0; acc8 = 0; }
        for (int i = 0; i < BLOCK * 2; i++) { float x = buf[i]; if (fabsf(x) > peak) peak = fabsf(x); pcmf[done * 2 + i] = x; }
        done += BLOCK;
        if (E.sf && (done % RATE) < BLOCK) fprintf(stderr, "t=%2lds  sounding voices %d\n", done / RATE, atomic_load(&E.statVoices));
    }
    double cpu = sum / 1000; fprintf(stderr, "render %.2fs of audio in %.3fs cpu (%.1f%% of 1 core), worst block %.2f ms, over-budget 1024-frame callbacks %ld, peak %.3f\n", secs, cpu, 100 * cpu / secs, worst, over, peak);
    FILE *o = fopen(argv[2], "wb"); int bps = f32 ? 32 : 16; uint32_t dl = done * 2 * (bps / 8), rl = 36 + dl, sr = RATE, br = RATE * 2 * (bps / 8); uint16_t fmt = f32 ? 3 : 1, ch = 2, ba = 2 * (bps / 8), bp = bps; uint32_t fl = 16;
    fwrite("RIFF", 1, 4, o); fwrite(&rl, 4, 1, o); fwrite("WAVEfmt ", 1, 8, o); fwrite(&fl, 4, 1, o); fwrite(&fmt, 2, 1, o); fwrite(&ch, 2, 1, o); fwrite(&sr, 4, 1, o);
    fwrite(&br, 4, 1, o); fwrite(&ba, 2, 1, o); fwrite(&bp, 2, 1, o); fwrite("data", 1, 4, o); fwrite(&dl, 4, 1, o);
    if (f32) fwrite(pcmf, 4, done * 2, o); else for (long i = 0; i < done * 2; i++) { float x = pcmf[i]; x = x > 1 ? 1 : x < -1 ? -1 : x; short v = (short)(x * 32767); fwrite(&v, 2, 1, o); }
    fclose(o); return 0;
}
