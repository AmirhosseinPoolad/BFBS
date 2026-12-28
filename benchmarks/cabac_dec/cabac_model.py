"""Reference model of H.264 CABAC (ITU-T H.264 clause 9.3): arithmetic decoder and encoder, plus the binarization of
every slice_data syntax element.  Works bin by bin on Python integers."""
import os,re
_h=''.join(re.findall(r"256'h([0-9a-f_]+)",open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'cabac_init.svh')).read())).replace('_','')
_b=[x-256 if x>127 else x for x in bytes.fromhex(_h)]
MN=[[(_b[2048*t+2*i],_b[2048*t+2*i+1]) for i in range(1024)] for t in range(4)]
RT="""128 176 208 240 128 167 197 227 128 158 187 216 123 150 178 205 116 142 169 195 111 135 160 185 105 128 152 175 100 122 144 166
95 116 137 158 90 110 130 150 85 104 123 142 81 99 117 135 77 94 111 128 73 89 105 122 69 85 100 116 66 80 95 110
62 76 90 104 59 72 86 99 56 69 81 94 53 65 77 89 51 62 73 85 48 59 69 80 46 56 66 76 43 53 63 72 41 50 59 69 39 48 56 65
37 45 54 62 35 43 51 59 33 41 48 56 32 39 46 53 30 37 43 50 29 35 41 48 27 33 39 45 26 31 37 43 24 30 35 41 23 28 33 39
22 27 32 37 21 26 30 35 20 24 29 33 19 23 27 31 18 22 26 30 17 21 25 28 16 20 23 27 15 19 22 25 14 18 21 24 14 17 20 23
13 16 19 22 12 15 18 21 12 14 17 20 11 14 16 19 11 13 15 18 10 12 15 17 10 12 14 16 9 11 13 15 9 11 12 14 8 10 12 14
8 9 11 13 7 9 11 12 7 9 10 12 7 8 10 11 6 8 9 11 6 7 9 10 6 7 8 9 2 2 2 2"""
RT=[int(x) for x in RT.split()]; assert len(RT)==256
TL=[0,0,1,2,2,4,4,5,6,7,8,9,9,11,11,12,13,13,15,15,16,16,18,18,19,19,21,21,22,22,23,24,24,25,26,26,27,27,28,29,29,30,30,30,31,32,32,33,33,33,34,34,35,35,35,36,36,36,37,37,37,38,38,63]
SIG8F=[0,1,2,3,4,5,5,4,4,3,3,4,4,4,5,5,4,4,4,4,3,3,6,7,7,7,8,9,10,9,8,7,7,6,11,12,13,11,6,7,8,9,14,10,9,8,6,11,12,13,11,6,9,14,10,9,11,12,13,11,14,10,12]
SIG8I=[0,1,1,2,2,3,3,4,5,6,7,7,7,8,4,5,6,9,10,10,8,11,12,11,9,9,10,10,8,11,12,11,9,9,10,10,8,11,12,11,9,9,10,10,8,13,13,9,9,10,10,8,13,13,9,9,10,10,14,14,14,14,14]
LAST8=[0]+[1]*15+[2]*16+[3]*8+[4]*8+[5]*4+[6]*4+[7]*4+[8]*3
assert len(SIG8F)==len(SIG8I)==len(LAST8)==63
clip=lambda a,b,x:max(a,min(b,x))
def init_ctx(qp,idc):
    s=[]
    for i in range(1024):
        m,n=MN[idc][i]; p=clip(1,126,((m*clip(0,51,qp))>>4)+n)
        s.append([63-p,0] if p<=63 else [p-64,1])
    return s
class Desync(Exception): pass
class Dec:
    def __init__(s,data): s.d=data; s.p=0; s.used=set(); s.bins=0
    def bit(s):
        if s.p>=8*len(s.d): s.p+=1; s.over=True; s.lastb=0; return 0
        b=s.d[s.p>>3]>>(7-(s.p&7))&1; s.p+=1; s.lastb=b; return b
    over=False; stopbad=False; ended=False
    def start(s,qp,idc): s.idc=idc; s.c=init_ctx(qp,idc); s.engine()
    def engine(s):
        s.p=(s.p+7)&~7; s.r=510; s.o=0; s.ended=False
        for _ in range(9): s.o=s.o*2+s.bit()
        return s.o>=510
    def pcm(s):
        s.p=(s.p+7)&~7; v=0
        for _ in range(8): v=v*2+s.bit()
        return v
    def ren(s):
        s.o&=511                      # a 9-bit register; only matters after an illegal start offset (510, 511)
        while s.r<256: s.r*=2; s.o=(s.o*2+s.bit())&511
    def reg(s,i):
        s.used.add((s.idc,i)); s.bins+=1; c=s.c[i]; l=RT[4*c[0]+((s.r>>6)&3)]; s.r-=l
        if s.o>=s.r:
            b=1-c[1]; s.o-=s.r; s.r=l
            if c[0]==0: c[1]^=1
            c[0]=TL[c[0]]
        else: b=c[1]; c[0]=min(62,c[0]+1)
        s.ren(); return b
    def byp(s):
        s.bins+=1
        s.o=s.o*2+s.bit()
        if s.o>=s.r: s.o=(s.o-s.r)&511; return 1
        s.o&=511; return 0
    def term(s):
        s.bins+=1; s.r-=2
        if s.o>=s.r: s.stopbad=not s.lastb; s.ended=True; return 1
        s.ren(); return 0
class Enc:
    """Clause 9.3.4.x encoder; bins are appended to a bit list."""
    def __init__(s): s.bits=[]; s.used=set()
    def start(s,qp,idc): s.idc=idc; s.c=init_ctx(qp,idc); s.engine()
    def engine(s):
        while len(s.bits)&7: s.bits.append(0)
        s.r=510; s.l=0; s.first=1; s.out=0
    def pcm(s,v):
        while len(s.bits)&7: s.bits.append(0)
        s.bits+=[v>>k&1 for k in range(7,-1,-1)]
    def put(s,b):
        if s.first: s.first=0
        else: s.bits.append(b)
        s.bits+=[1-b]*s.out; s.out=0
    def ren(s):
        while s.r<256:
            if s.l<256: s.put(0)
            elif s.l>=512: s.l-=512; s.put(1)
            else: s.l-=256; s.out+=1
            s.r*=2; s.l*=2
    def reg(s,i,b):
        s.used.add((s.idc,i)); c=s.c[i]; l=RT[4*c[0]+((s.r>>6)&3)]; s.r-=l
        if b!=c[1]:
            s.l+=s.r; s.r=l
            if c[0]==0: c[1]^=1
            c[0]=TL[c[0]]
        else: c[0]=min(62,c[0]+1)
        s.ren(); return b
    def byp(s,b):
        s.l*=2
        if b: s.l+=s.r
        if s.l>=1024: s.put(1); s.l-=1024
        elif s.l<512: s.put(0)
        else: s.l-=512; s.out+=1
        return b
    def term(s,b):
        s.r-=2
        if b:
            s.l+=s.r; s.r=2; s.ren(); s.put(s.l>>9&1); s.bits+=[s.l>>8&1,1]
        else: s.ren()
        return b
# ---- operations ----
OPS="START ENGINE PCM SKIP_P SKIP_B FIELD MB_SI MB_I MB_P MB_B SUB_P SUB_B REF MVDX MVDY QPD IPRED ICHROMA CBP T8 EOS RESID".split()
OP={n:i for i,n in enumerate(OPS)}
CBF=[85,89,93,97,101,1012,460,464,468,1016,472,476,480,1020]
SIG=[105,120,134,149,152,402,484,499,513,660,528,543,557,718]; SIGF=[277,292,306,321,324,436,776,791,805,675,820,835,849,733]
LAS=[166,181,195,210,213,417,572,587,601,690,616,631,645,748]; LASF=[338,353,367,382,385,451,864,879,893,699,908,923,937,757]
ABS=[227,237,247,257,266,426,952,962,972,708,982,992,1002,766]
NC=[16,15,16,4,15,64]+[16,15,16,64]*2
class Limit(Exception):
    "a value outside the range the decoder supports; carries the value reached"
class SE:
    """Decoding side: each method returns the value."""
    def __init__(s,data): s.e=Dec(data)
    def itype(s,b0,b2,b3,b4,b5,b6,b7):
        e=s.e
        if not e.reg(b0): return 0
        if e.term(): return 25
        v=1+12*e.reg(b2)
        if e.reg(b3): v+=4+4*e.reg(b4); v+=2*e.reg(b6); return v+e.reg(b7)
        v+=2*e.reg(b5); return v+e.reg(b7)
    def i_suffix(s,o): return s.itype(o,o+1,o+2,o+2,o+3,o+3,o+3)
    def mb_i(s,inc): return s.itype(3+inc,6,7,8,9,9,10)
    def mb_si(s,inc,inci): return 1+s.mb_i(inci) if s.e.reg(inc) else 0
    def mb_p(s):
        e=s.e
        if e.reg(14): return 5+s.i_suffix(17)
        if e.reg(15): return 1 if e.reg(17) else 2
        return 3 if e.reg(16) else 0
    def mb_b(s,inc):
        r=s.e.reg
        if not r(27+inc): return 0
        if not r(30): return 1+r(32)
        x=r(31)*8; x+=r(32)*4; x+=r(32)*2; x+=r(32)
        if x<8: return 3+x
        if x==13: return 23+s.i_suffix(32)
        if x==14: return 11
        if x==15: return 22
        return 2*x-4+r(32)
    def sub_p(s):
        r=s.e.reg
        if r(21): return 0
        if not r(22): return 1
        return 2 if r(23) else 3
    def sub_b(s):
        r=s.e.reg
        if not r(36): return 0
        if not r(37): return 1+r(39)
        if r(38):
            if r(39): return 11+r(39)
            v=7
        else: v=3
        v+=2*r(39); return v+r(39)
    def ref(s,inc):
        r=s.e.reg
        if not r(54+inc): return 0
        n=1; c=58
        while r(c):
            n+=1; c=59
            if n==32: raise Limit(n)
        return n
    def qpd(s,inc):
        r=s.e.reg
        if not r(60+inc): return 0
        n=1; c=62
        while r(c):
            n+=1; c=63
            if n==89: raise Limit(n)
        return (n+1)//2 if n&1 else -(n//2)
    def eg(s,k,base):
        v=0
        while s.e.byp():
            v+=1<<k; k+=1
            if k==22: raise Limit(base+v)
        while k: k-=1; v+=s.e.byp()<<k
        return v
    def mvd(s,o,sm):
        r=s.e.reg
        if not r(o+(0 if sm<3 else 1 if sm<=32 else 2)): return 0
        n=1
        while n<9 and r(o+min(6,2+n)): n+=1
        if n==9: n+=s.eg(3,9)
        return -n if s.e.byp() else n
    def ipred(s):
        if s.e.reg(68): return 8
        return s.e.reg(69)+2*s.e.reg(69)+4*s.e.reg(69)
    def ichroma(s,inc):
        r=s.e.reg
        if not r(64+inc): return 0
        if not r(67): return 1
        return 2+r(67)
    def cbp(s,a1,a3,b2,b3,ca,cb,ca2,cb2,has):  # neighbours given as condTerm flags
        r=s.e.reg
        b0=r(73+a1+2*b2); v1=r(73+(1-b0)+2*b3); v2=r(73+a3+2*(1-b0)); v3=r(73+(1-v2)+2*(1-v1))
        v=b0+2*v1+4*v2+8*v3
        if has and r(77+ca+2*cb): v+=16+16*r(81+ca2+2*cb2)
        return v
    def resid(s,cat,field,inc,coded,c422):
        """returns None for an empty block, else [(pos,level)] in decoding order; s.res holds them with the overrun flag"""
        r=s.e.reg; s.res=[]
        if coded and not r(CBF[cat]+inc): return None
        n=8 if cat==3 and c422 else NC[cat]; so=(SIGF if field else SIG)[cat]; lo=(LASF if field else LAS)[cat]; pos=[]
        for i in range(n-1):
            if cat==3: a=b=min(i//(n//4),2)
            elif n==64: a=(SIG8I if field else SIG8F)[i]; b=LAST8[i]
            else: a=b=i
            if r(so+a):
                pos.append(i)
                if r(lo+b): break
        else: pos.append(n-1)
        g=q=0; out=[]
        for p in reversed(pos):
            v=0
            if r(ABS[cat]+(0 if g else min(4,1+q))):
                v=1
                while v<14 and r(ABS[cat]+5+min(4-(cat==3),g)): v+=1
                if v==14: v+=s.eg(0,15)
            if v: g+=1
            else: q+=1
            out.append((p,-(v+1) if s.e.byp() else v+1)); s.res.append(out[-1]+(s.e.over,))
        return out
