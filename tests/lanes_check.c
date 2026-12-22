/* Renders random voices block by block through the lane renderer and through the one-voice renderer and compares the mixes.
   Covers looped / one-shot, filtered / open / resonant, all modulation routes, late starts, releases and voices that die mid-block.
   build: gcc -O2 tests/lanes_check.c -o lanes_check -lm && ./lanes_check */
#define TSF_RENDER_EFFECTSAMPLEBLOCK 32
#define TSF_IMPLEMENTATION
#include "../audio/tsf.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#if defined(TSF_HAVE_LANES)
enum { NS = 40000, BLK = 512, NB = 24, NV = 40 };
static double rnd(double a, double b) { return a + (b - a) * rand() / (double)RAND_MAX; }
static int chance(int pct) { return rand() % 100 < pct; }
static struct tsf_lanes lanes;
static short inputs[NS + TSF_SAMPLE_PADDING];
static void env(struct tsf_envelope* e)
{
	memset(e, 0, sizeof *e);
	e->delay = chance(20) ? (float)rnd(0, 0.02) : 0; e->attack = chance(50) ? (float)rnd(0, 0.05) : 0; e->hold = chance(30) ? (float)rnd(0, 0.05) : 0;
	e->decay = chance(70) ? (float)rnd(0, 0.5) : 0; e->sustain = (float)rnd(0, 1); e->release = (float)rnd(0, 0.3);
}
int main(void)
{
	if (!(__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma"))) { puts("no AVX2+FMA on this CPU: nothing to compare"); return 0; }
	static struct tsf_region rg[NV]; static struct tsf_voice A[NV], B[NV]; static float mixA[TSF_MIX_SIZE], mixB[TSF_MIX_SIZE], mono[BLK]; float *const aL = mixA, *const aR = mixA + TSF_MIX_STRIDE, *const bL = mixB, *const bR = mixB + TSF_MIX_STRIDE;
	tsf f; memset(&f, 0, sizeof f); f.fontSamples = inputs; f.outSampleRate = 48000; f.outputmode = TSF_STEREO_INTERLEAVED; srand(5);
	long long taken[2][2] = {{0}}, refused = 0, died = 0, dieMismatch = 0; double worst = -999, worstStop = -999; int rc = 0;
	for (int trial = 0; trial < 1800; trial++)
	{
		const int stops = trial >= 1500; /* the last ones: releases at any sample of a block (tsf_lanes_add_until) */
		for (int i = 0; i < NS; i++) inputs[i] = (short)(32767 * (sin(i * 0.05) * 0.5 + sin(i * 0.31) * 0.3 + rnd(-0.1, 0.1)));
		/* kind: one modulation route family per trial, so that a failure names its cause */
		int kind = trial % 6, start[NV];
		for (int k = 0; k < NV; k++)
		{
			struct tsf_region* r = &rg[k]; struct tsf_voice* v = &A[k]; memset(r, 0, sizeof *r); memset(v, 0, sizeof *v);
			r->end = chance(80) ? NS - 10 : (unsigned)rnd(2000, NS); r->offset = (unsigned)rnd(0, 500); env(&r->ampenv); env(&r->modenv);
			r->initialFilterFc = chance(30) ? 13500 + rand() % 2000 : 5000 + rand() % 8500;
			if (kind == 1 || kind == 5) r->modEnvToFilterFc = rand() % 6000 - 3000;
			if (kind == 2 || kind == 5) { r->modLfoToFilterFc = rand() % 1000; r->modLfoToVolume = rand() % 60; }
			if (kind == 3 || kind == 5) { r->vibLfoToPitch = rand() % 50; r->modLfoToPitch = rand() % 30; }
			if (kind == 4 || kind == 5) r->modEnvToPitch = rand() % 1200 - 600;
			int loop = chance(60); unsigned ls = r->offset + rand() % 800;
			v->region = r; v->playingPreset = 0; v->sourceSamplePosition = r->offset + rnd(0, 1); v->lpFres = -1e30f;
			v->loopStart = loop ? ls : 0; v->loopEnd = loop ? ls + 1 + rand() % (chance(20) ? 60 : 900) : 0;
			v->pitchOutputFactor = 1.0 / 440; v->pitchInputTimecents = 1200 * log2(440 * (chance(5) ? 1.0 : chance(30) ? rnd(2, 9) : rnd(0.05, 2.2))); v->pitchRatio = tsf_timecents2Secsd(v->pitchInputTimecents) * v->pitchOutputFactor;
			v->noteGainDB = (float)rnd(-30, 0); v->noteGain = tsf_decibelsToGain(v->noteGainDB); if (trial % 4 == 3 && chance(20)) { v->noteGainDB = -120; v->noteGain = 0; } /* too quiet: silent */ float pan = chance(50) ? 0 : (float)rnd(-0.5, 0.5);
			v->panFactorLeft = sqrtf(0.5f - pan); v->panFactorRight = sqrtf(0.5f + pan);
			tsf_voice_envelope_setup(&v->ampenv, &r->ampenv, 60, TSF_TRUE, 48000); tsf_voice_envelope_setup(&v->modenv, &r->modenv, 60, TSF_FALSE, 48000);
			v->lowpass.QInv = (float)(1.0 / pow(10.0, rnd(0, 20) / 20)); float fc = r->initialFilterFc <= 13500 ? tsf_cents2Hertz((float)r->initialFilterFc) / 48000 : 1.0f;
			v->lowpass.active = fc < 0.499f; if (v->lowpass.active) tsf_voice_lowpass_setup(&v->lowpass, fc);
			tsf_voice_lfo_setup(&v->modlfo, (float)rnd(0, 0.02), rand() % 2000 - 1000, 48000); tsf_voice_lfo_setup(&v->viblfo, (float)rnd(0, 0.02), rand() % 2000 - 1000, 48000);
			B[k] = *v; start[k] = chance(40) ? rand() % BLK : 0;
		}
		double es = 0, rs = 0;
		for (int b = 0; b < NB; b++)
		{
			memset(mixA, 0, sizeof mixA); memset(mixB, 0, sizeof mixB);
			for (int k = 0; k < NV; k++)
			{
				if (b && chance(5) && A[k].playingPreset != -1 && A[k].ampenv.segment < TSF_SEGMENT_RELEASE) { tsf_voice_end(&f, &A[k]); tsf_voice_end(&f, &B[k]); }
				int s = b ? 0 : start[k], stop = (stops && chance(10) && A[k].playingPreset != -1 && A[k].ampenv.segment < TSF_SEGMENT_RELEASE ? s + rand() % (BLK - s) : -1);
				for (int pass = 0; pass < 2; pass++)
				{
					struct tsf_voice* v = pass ? &B[k] : &A[k]; float *oL = pass ? bL : aL, *oR = oL + TSF_MIX_STRIDE;
					if (v->playingPreset == -1) continue;
					if (pass)
					{
						if (tsf_lanes_add_until(&f, &lanes, v, s, stop, BLK, oL)) { taken[v->lowpass.active != 0][v->loopEnd != 0]++; continue; }
						refused++;
					}
					memset(mono, 0, sizeof mono); if (stop < 0) tsf_voice_render_mono(&f, v, mono + s, BLK - s);
					else { tsf_voice_render_mono(&f, v, mono + s, stop - s); if (v->playingPreset != -1) { tsf_voice_end(&f, v); tsf_voice_render_mono(&f, v, mono + stop, BLK - stop); } }
					for (int i = 0; i < BLK; i++) { oL[i] += mono[i] * v->panFactorLeft; oR[i] += mono[i] * v->panFactorRight; }
				}
			}
			tsf_lanes_flush(&lanes, bL);
			for (int k = 0; k < NV; k++) { died += A[k].playingPreset == -1; dieMismatch += (A[k].playingPreset == -1) != (B[k].playingPreset == -1); }
			for (int i = 0; i < BLK; i++) { es += pow(aL[i] - bL[i], 2) + pow(aR[i] - bR[i], 2); rs += (double)aL[i] * aL[i] + (double)aR[i] * aR[i]; }
		}
		double db = 10 * log10((es + 1e-30) / (rs + 1e-20)); if (stops) { if (db > worstStop) worstStop = db; } else if (db > worst) worst = db;
		/* usually below -100 dB; cutoffs of a few ten Hz with high Q amplify float rounding in both renderers, hence the margin */
		/* releases: the cutoff of the 32 samples around one is the one before it, which shows with fast filter sweeps */
		if (!(db < (stops ? -20 : -60))) { printf("trial %d (modulation kind %d): difference %.1f dB\n", trial, kind, db); if (++rc > 10) return 1; }
	}
	printf("voice-blocks in lanes: filtered one-shot %lld, looped %lld | open one-shot %lld, looped %lld | refused %lld\n", taken[1][0], taken[1][1], taken[0][0], taken[0][1], refused);
	printf("worst trial with releases inside blocks: difference %.1f dB\n", worstStop);
	printf("worst trial: difference %.1f dB; voices that ended in different blocks: %lld of %lld voice-blocks\n", worst, dieMismatch, died);
	return rc != 0;
}
#else
int main(void) { puts("lane renderer not compiled on this target"); return 0; }
#endif
