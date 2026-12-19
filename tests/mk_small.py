import struct, random, sys
def vlq(n):
    b=[n&127]; n>>=7
    while n: b.append((n&127)|128); n>>=7
    return bytes(reversed(b))
def write(path, events, div=480, tempo=500000):
    events.sort(key=lambda e:(e[0], 0 if (e[1]&0xF0)==0x80 else 1))
    tr=bytearray(); tr+=vlq(0)+b'\xFF\x51\x03'+tempo.to_bytes(3,'big'); t=0
    for tick,st,a,b in events: tr+=vlq(tick-t)+bytes([st,a,b]); t=tick
    tr+=vlq(0)+b'\xFF\x2F\x00'
    open(path,'wb').write(b'MThd'+struct.pack('>IHHH',6,0,1,div)+b'MTrk'+struct.pack('>I',len(tr))+bytes(tr))
write('m_one.mid',[(123,0x90,60,100),(523,0x80,60,0)])
write('m_two_keys.mid',[(123,0x90,60,100),(523,0x80,60,0),(300,0x90,64,90),(900,0x80,64,0)])
write('m_two_same.mid',[(123,0x90,60,100),(1523,0x80,60,0),(160,0x90,60,90),(900,0x80,60,0)])
random.seed(3); ev=[]
for i in range(60):
    t=random.randint(0,6000); k=random.randint(40,80); ev+=[(t,0x90,k,random.randint(50,110)),(t+random.randint(100,900),0x80,k,0)]
write('m_sparse.mid',ev)
write('m_k64.mid',[(300,0x90,64,90),(900,0x80,64,0)])
write('m_k64_at123.mid',[(123,0x90,64,90),(523,0x80,64,0)])
write('m_k60_at300.mid',[(300,0x90,60,90),(900,0x80,60,0)])
