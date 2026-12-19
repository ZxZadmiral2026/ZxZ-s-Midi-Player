import struct, random, sys
def vlq(n):
    b=[n&127]; n>>=7
    while n: b.append((n&127)|128); n>>=7
    return bytes(reversed(b))
def write(path, events, div=480, tempo=500000):
    # events: list of (tick, status, d1, d2)
    events.sort(key=lambda e:(e[0], 0 if (e[1]&0xF0)==0x80 else 1))
    tr=bytearray(); tr+=vlq(0)+b'\xFF\x51\x03'+tempo.to_bytes(3,'big')
    t=0
    for tick,st,a,b in events:
        tr+=vlq(tick-t)+bytes([st,a,b]); t=tick
    tr+=vlq(0)+b'\xFF\x2F\x00'
    open(path,'wb').write(b'MThd'+struct.pack('>IHHH',6,0,1,div)+b'MTrk'+struct.pack('>I',len(tr))+bytes(tr))
random.seed(7)
# T1: ordinary polyphonic piece, 30 s @ 120bpm (960 ticks/s)
ev=[]
for i in range(6000):
    t=int(random.random()*28*960); k=random.choice(range(36,96)); d=int(random.uniform(0.1,2.0)*960); v=random.randint(40,110)
    ev+= [(t,0x90,k,v),(t+d,0x80,k,0)]
write('t1_normal.mid',ev)
# T2: dense black-ish, 10 s, 20k NPS over keys 30..100, short durations
ev=[]
for i in range(200000):
    t=int(random.random()*10*960); k=int(random.gauss(66,14)); k=min(110,max(20,k)); d=int(random.choice([0.01,0.05,0.2,1.0])*960*random.uniform(.5,1.5)); v=random.randint(30,127)
    ev+= [(t,0x90,k,v),(t+d,0x80,k,0)]
write('t2_dense.mid',ev)
# T3: single key hammered 100 onsets/s, 8 s, key 60, durations 0.3-1s
ev=[]
for i in range(800):
    t=int(i*9.6+random.uniform(0,4)); d=int(random.uniform(.3,1.0)*960); ev+=[(t,0x90,60,random.randint(60,110)),(t+d,0x80,60,0)]
write('t3_stack.mid',ev)
# T4: 200 NPS on each of 30 keys (stacks everywhere), 8 s
ev=[]
for k in range(48,78):
    for i in range(200*8//1):
        t=int(random.random()*8*960); d=int(random.uniform(.05,.8)*960); ev+=[(t,0x90,k,random.randint(50,120)),(t+d,0x80,k,0)]
write('t4_wall.mid',ev)
print('ok')
