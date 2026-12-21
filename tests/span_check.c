/* Compares the AVX2 block kernel against the scalar reference over random lowpass settings, pitches and lengths.
   build: gcc -O2 -I. tests/span_check.c -o span_check -lm && ./span_check */
#define TSF_IMPLEMENTATION
#include "tsf.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
int main(void)
{
#if defined(TSF_HAVE_AVX2_DISPATCH)
	if (!(__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma"))) { puts("no AVX2+FMA on this CPU: nothing to compare"); return 0; }
	enum { N = 200000 };
	short* in = malloc(N * sizeof(short)); srand(7);
	for (int i = 0; i < N; i++) in[i] = (short)(32767 * (sin(i * 0.05) * 0.5 + sin(i * 0.31) * 0.3 + ((rand() / (double)RAND_MAX) - 0.5) * 0.2));
	double worst = 0, worstRel = 0, wRef = 0, wAvx = 0; double bkA[10] = {0}, bkR[10] = {0}; long long runs = 0;
	for (int t = 0; t < 4000; t++)
	{
		struct tsf_voice_lowpass lp = { .QInv = 1.0f / (0.5f + (rand() % 300) / 100.0f) };
		float fc = (0.004f + (rand() % 480) / 1000.0f); tsf_voice_lowpass_setup(&lp, fc); lp.active = (rand() % 5) != 0;
		lp.z1 = ((rand() / (float)RAND_MAX) - 0.5f) * 0.2f; lp.z2 = ((rand() / (float)RAND_MAX) - 0.5f) * 0.2f;
		struct tsf_voice_lowpass lq = lp;
		tsf_u64 inc = (tsf_u64)((0.2 + (rand() % 2000) / 1000.0) * 4294967296.0), ph0 = (tsf_u64)(rand() % 1000) << 32 | (unsigned)rand(), phA = ph0, phB = ph0;
		int cnt = 16 + rand() % 100; float gain = 0.1f + (rand() % 100) / 50.0f;
		float a[256] = {0}, b[256] = {0};
		for (int i = 0; i < cnt; i++) a[i] = b[i] = ((rand() / (float)RAND_MAX) - 0.5f) * 0.1f;
		float r[256]; for (int i = 0; i < cnt; i++) r[i] = a[i];
		{ /* double-precision truth */
			double d[256], z1 = lp.z1, z2 = lp.z2; tsf_u64 pp = ph0; for (int i = 0; i < cnt; i++) d[i] = a[i];
			for (int i = 0; i < cnt; i++) { unsigned pos = (unsigned)(pp >> 32); double al = (double)(int)((unsigned)pp >> 1) / 2147483648.0; double x = (in[pos] + ((double)in[pos + 1] - in[pos]) * al) / 32767.0;
				if (lp.active) { double y = x * lp.a0 + z1; z1 = x * lp.a1 + z2 - lp.b1 * y; z2 = x * lp.a0 - lp.b2 * y; x = y; } d[i] += x * gain; pp += inc; }
			for (int i = 0; i < cnt; i++) r[i] = (float)d[i];
		}
		tsf_render_span_mono_ref(in, 0, &phA, inc, a, cnt, gain, &lp, lp.active);
		tsf_render_span_mono(in, 0, &phB, inc, b, cnt, gain, &lq, lq.active);
		if (phA != phB) { printf("PHASE MISMATCH run %d\n", t); return 1; }
		double peak = 0; for (int i = 0; i < cnt; i++) if (fabs(a[i]) > peak) peak = fabs(a[i]);
		for (int i = 0; i < cnt; i++) { double eref = fabs(a[i] - r[i]) / (peak > 1e-3 ? peak : 1), eavx = fabs(b[i] - r[i]) / (peak > 1e-3 ? peak : 1); if (eref > wRef) wRef = eref; if (eavx > wAvx) wAvx = eavx; { int bi = (int)(lp.b2 * 10); if (bi < 0) bi = 0; if (bi > 9) bi = 9; if (eavx > bkA[bi]) bkA[bi] = eavx; if (eref > bkR[bi]) bkR[bi] = eref; } double e = fabs(a[i] - b[i]); if (e > worst) worst = e; if (peak > 1e-3 && e / peak > worstRel) worstRel = e / peak; }
		double es = fabs(lp.z1 - lq.z1) + fabs(lp.z2 - lq.z2); if (es > 1e-3 * (1 + fabs(lp.z1) + fabs(lp.z2))) { printf("STATE MISMATCH run %d: %g %g vs %g %g\n", t, lp.z1, lp.z2, lq.z1, lq.z2); return 1; }
		runs++;
	}
	printf("%lld runs: scalar-vs-AVX2 %.3g | vs double truth: scalar %.3g, AVX2 %.3g (relative to block peak; float eps 1.2e-7)\n", runs, worstRel, wRef, wAvx);
	for (int i = 0; i < 10; i++) printf("  b2 in [%.1f,%.1f): scalar %.2g  AVX2 %.2g\n", i / 10.0, (i + 1) / 10.0, bkR[i], bkA[i]);
	return wAvx < 4.0 * wRef + 1e-6 ? 0 : 2;
#else
	puts("AVX2 path not compiled on this target"); return 0;
#endif
}
