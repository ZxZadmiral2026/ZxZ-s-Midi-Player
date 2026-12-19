import numpy as np, sys, struct
def rd(p):
    b=open(p,'rb').read(); i=b.index(b'data'); n=struct.unpack('<I',b[i+4:i+8])[0]
    fmt=struct.unpack('<H',b[20:22])[0]
    x=np.frombuffer(b[i+8:i+8+n],dtype=np.float32 if fmt==3 else np.int16).astype(np.float64)
    if fmt!=3: x/=32768
    return x.reshape(-1,2).mean(1)
def bands(x,sr=48000):
    # long-term spectrum in octave bands (dB), Welch-like
    N=8192; w=np.hanning(N); acc=np.zeros(N//2+1)
    for s in range(0,len(x)-N,N//2): acc+=np.abs(np.fft.rfft(x[s:s+N]*w))**2
    f=np.fft.rfftfreq(N,1/sr); out=[]
    for lo in [62,125,250,500,1000,2000,4000,8000]:
        m=(f>=lo)&(f<lo*2); out.append(10*np.log10(acc[m].sum()+1e-20))
    return np.array(out)
def env(x,sr=48000,fr=0.25):
    n=int(sr*fr); k=len(x)//n; return 20*np.log10(np.sqrt((x[:k*n].reshape(k,n)**2).mean(1))+1e-9)
ref=rd(sys.argv[1]); 
rb=bands(ref); re=env(ref)
print("ref overall RMS %.1f dBFS"%(20*np.log10(np.sqrt((ref**2).mean()))))
for p in sys.argv[2:]:
    x=rd(p); b=bands(x); e=env(x)
    n=min(len(e),len(re))
    # skip first 1 s (ramp-in)
    d=(e[4:n]-re[4:n])
    print("%-26s level err mean %+5.1f dB (abs %.1f)  | band err (62..8k Hz): %s  | mean|band err| %.1f dB"%(p.split('/')[-1],d.mean(),np.abs(d).mean()," ".join("%+.0f"%v for v in (b-rb)),np.abs(b-rb).mean()))
