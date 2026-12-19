#!/bin/sh
# Block-size independence test: renders the same song at several BLOCK sizes and prints how far each differs from BLOCK=128
# (relative RMS, dB; about -65 or lower means the same sound down to float rounding).
# usage: tests/block_null.sh path/to/font.sf2     (needs gcc, SDL2 dev files, python3 + numpy)
set -e; here=$(cd "$(dirname "$0")/.." && pwd); tmp=$(mktemp -d); sf=${1:?usage: block_null.sh font.sf2}
cd "$tmp" && python3 "$here/tests/mk_small.py" >/dev/null
for b in 128 512 1024; do
  printf '#define main app_main\n#include "%s/main.c"\n#undef main\n#include "%s/tests/offline_new.inc"\nint main(int c,char**v){SDL_Init(0);return offline(c,v);}\n' "$here" "$here" > o.c
  gcc -O2 -DBLOCK=$b -I"$here" o.c -o off$b $(pkg-config --cflags --libs sdl2) -lm -pthread
  for m in m_sparse m_two_keys; do SDL_AUDIODRIVER=dummy APLUS_AUDIO_THREADS=1 ./off$b --wav $m.$b.wav 9 $m.mid "$sf" 64 f32 nolimit 2>/dev/null; done
done
python3 - <<'PY'
import numpy as np, struct
def rd(p):
    b=open(p,'rb').read(); i=b.index(b'data'); n=struct.unpack('<I',b[i+4:i+8])[0]
    return np.frombuffer(b[i+8:i+8+n],dtype=np.float32).astype(np.float64)
for m in ('m_sparse','m_two_keys'):
    r=rd(f'{m}.128.wav')
    for b in (512,1024):
        x=rd(f'{m}.{b}.wav'); n=min(len(r),len(x)); d=r[:n]-x[:n]
        print('%-11s 128 vs %-4d %6.1f dB'%(m,b,20*np.log10(np.sqrt((d**2).mean()/(r[:n]**2).mean())+1e-12)))
PY
rm -rf "$tmp"
