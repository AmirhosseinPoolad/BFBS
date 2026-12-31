"""Slice-data parser on top of cabac_model: walks a real Annex B stream, derives every neighbour-dependent context
increment (6.4.12, 9.3.3.1.1.x, MBAFF included) and records the command list with its results."""
import sys,collections
from cabac_model import *
class R:
    def __init__(s,d): s.d=d; s.p=0
    def u(s,n):
        v=0
        for _ in range(n): v=v*2+(s.d[s.p>>3]>>(7-(s.p&7))&1); s.p+=1
        return v
    def ue(s):
        z=0
        while not s.u(1): z+=1
        return (1<<z)-1+s.u(z)
    def se(s): k=s.ue(); return (k+1)//2 if k&1 else -(k//2)
def nals(b):
    p=[];i=b.find(b'\0\0\1')
    while i>=0: p.append(i+3); i=b.find(b'\0\0\1',i+3)
    for k,a in enumerate(p):
        e=p[k+1]-3 if k+1<len(p) else len(b); n=b[a:e].rstrip(b'\0'); o=bytearray(); z=0
        for x in n:
            if z>=2 and x==3: z=0; continue
            o.append(x); z=z+1 if x==0 else 0
        yield bytes(o)
def sps(r):
    S={}; prof=r.u(8); r.u(16); r.ue(); S['cfi']=1
    if prof in(100,110,122,244,44):
        S['cfi']=r.ue(); 
        if S['cfi']==3: assert r.u(1)==0
        assert r.ue()==0 and r.ue()==0; r.u(1); assert r.u(1)==0
    S['fn']=r.ue()+4; S['poc']=r.ue(); assert S['poc'] in(0,2)
    if S['poc']==0: S['lsb']=r.ue()+4
    r.ue(); r.u(1); S['w']=r.ue()+1; S['h']=r.ue()+1; S['fmo']=r.u(1); S['mbaff']=0 if S['fmo'] else r.u(1); S['d8']=r.u(1); return S
def pps(r,n):
    P={}; r.ue(); r.ue(); assert r.u(1)==1; P['bot']=r.u(1); assert r.ue()==0
    P['n0']=r.ue()+1; P['n1']=r.ue()+1; P['wp']=r.u(1); P['wb']=r.u(2); P['qp']=26+r.se(); r.se(); r.se(); P['dbf']=r.u(1); r.u(1); P['red']=r.u(1); P['t8']=0
    last=8*n; 
    while not (r.d[(last-1)>>3]>>(7-((last-1)&7))&1): last-=1
    if r.p<last-1: P['t8']=r.u(1)
    return P
PB=[None,(1,),(2,),(3,)]+[None]*19
B2=[(1,1),(2,2),(1,2),(2,1),(1,3),(2,3),(3,1),(3,2),(3,3)]
SUBB=[None,(1,0),(2,0),(3,0),(1,1),(1,2),(2,1),(2,2),(3,1),(3,2),(1,3),(2,3),(3,3)] # (lists, shape 0=8x8 1=8x4 2=4x8 3=4x4)
XY=[(0,0),(4,0),(0,4),(4,4),(8,0),(12,0),(8,4),(12,4),(0,8),(4,8),(0,12),(4,12),(8,8),(12,8),(8,12),(12,12)]
class MB:
    def __init__(s,sl,fld): s.sl=sl;s.field=fld;s.skip=0;s.kind='P';s.inxn=0;s.direct=0;s.luma=0;s.chroma=0;s.ich=0;s.t8=0;s.dc=[0]*3;s.y=[[0]*16 for _ in range(3)];s.cdc=[0,0];s.cac=[[0]*8 for _ in range(2)];s.ref=[[0]*4,[0]*4];s.mvd=[[[0,0] for _ in range(16)] for _ in range(2)]
    intra=property(lambda s:s.kind in('I','I16','PCM'))
class Slice:
    def __init__(s,S,P,nt,ref,r,mbs,sid,full):
        first=r.ue(); s.type=r.ue()%5; r.ue(); r.u(S['fn']); s.S=S; s.P=P; assert S['fmo'] or r.u(1)==0; s.mbaff=S['mbaff']
        if nt==5: r.ue()
        if S['poc']==0:
            r.u(S['lsb'])
            if P['bot']: r.se()
        if P['red']: r.ue()
        n=[P['n0'],P['n1']]
        if s.type==1: r.u(1)
        if s.type in(0,1):
            if r.u(1):
                n[0]=r.ue()+1
                if s.type==1: n[1]=r.ue()+1
            for l in range(1+(s.type==1)):
                if r.u(1):
                    while r.ue()!=3: r.ue()
        if (P['wp'] and s.type==0) or (P['wb']==1 and s.type==1):
            r.ue(); 
            if S['cfi']: r.ue()
            for l in range(1+(s.type==1)):
                for i in range(n[l]):
                    if r.u(1): r.se(); r.se()
                    if S['cfi'] and r.u(1): [r.se() for _ in range(4)]
        if ref:
            if nt==5: r.u(2)
            elif r.u(1):
                while 1:
                    o=r.ue()
                    if o==0: break
                    if o in(1,3): r.ue()
                    if o==2: r.ue()
                    if o in(3,6): r.ue()
                    if o==4: r.ue()
        s.idc=3 if s.type==2 else r.ue(); s.qp=P['qp']+r.se()
        if P['dbf'] and r.ue()!=1: r.se(); r.se()
        s.data=r.d[(r.p+7)>>3:]; s.n=n; s.mbs=mbs; s.sid=sid; s.log=[]; s.se=SE(s.data); s.W=S['w']; s.a=first*(1+s.mbaff); s.total=full
    def op(s,name,arg,res): s.log.append((OP[name],arg,res)); return res
    def get(s,a): m=s.mbs.get(a); return a if m is not None and m.sl==s.sid else None
    def nb(s,x,y,W,H):  # 6.4.12: neighbouring location of the current macroblock
        a=s.a; w=s.W
        if x>=0 and y>=0: return a,x,y
        if not s.mbaff:
            t=(a-1 if a%w else None) if x<0 else a-w
            t=s.get(t) if t is not None else None
            return t,x%W,y%H
        p=a>>1; bot=a&1; cf=not s.mbs[a].field
        if x<0:
            X=s.get(2*(p-1)) if p%w else None
            if X is None: return None,0,0
            xf=not s.mbs[X].field
            if cf:
                if xf: r=X+bot,y
                else: Y=(y+(H if bot else 0)); r=X+(y&1),Y>>1
            else:
                if xf: Y=2*y+bot; r=(X,Y) if y<H//2 else (X+1,Y-H)
                else: r=X+bot,y
            return r[0],x%W,r[1]
        if cf and bot: return a-1,x,H-1
        X=s.get(2*(p-w))
        if X is None: return None,0,0
        if cf or bot: return X+1,x,H-1
        if s.mbs[X].field: return X,x,H-1
        return X+1,x,H-2
    def AB(s): return [s.mbs.get(s.nb(x,y,16,16)[0]) for x,y in((-1,0),(0,-1))]
    def cond(s,f): return sum(1 for m in s.AB() if m is not None and f(m))
    def infer(s):
        if not s.mbaff: return 0
        p=s.a>>1
        for X in ((2*(p-1) if p%s.W else None),2*(p-s.W)):
            if X is not None and s.get(X) is not None: return s.mbs[X].field
        return 0
    def run(s):
        q=s.se; s.op('START',(s.qp&63)|s.idc<<6,0); q.e.start(s.qp,s.idc); s.pqd=0; prevskip=0; k=0
        while 1:
            a=s.a; bot=s.mbaff and a&1
            m=MB(s.sid,s.mbs[a-1].field if bot else s.infer()); s.mbs[a]=m; k+=1; skip=0
            if s.type!=2:
                c=s.cond(lambda n:not n.skip); skip=s.op('SKIP_B' if s.type else 'SKIP_P',c,q.e.reg((24 if s.type else 11)+c))
            if skip: m.skip=1; m.direct=s.type==1; s.pqd=0
            else:
                if s.mbaff and (not bot or prevskip):
                    p=a>>1; c=sum(1 for X in((2*(p-1) if p%s.W else -1),2*(p-s.W)) if X>=0 and s.get(X) is not None and s.mbs[X].field)
                    m.field=s.op('FIELD',c,q.e.reg(70+c))
                    if bot: s.mbs[a-1].field=m.field
                s.macroblock(m)
            prevskip=skip
            if not(s.mbaff and not bot):
                if s.op('EOS',0,q.e.term()): break
            s.a+=1
        e=q.e
        if e.over or not(e.d[(e.p-1)>>3]>>(7-((e.p-1)&7))&1) or (e.p+7)>>3 !=len(e.d): raise Desync('end %d of %d'%(e.p,8*len(e.d)))
        return k
    def macroblock(s,m):
        q=s.se; S=s.S; cfi=S['cfi']; sub=None
        if s.type==2: inc=s.cond(lambda n:not n.inxn); t=s.op('MB_I',inc,q.mb_i(inc))
        elif s.type==0:
            t=s.op('MB_P',0,q.mb_p()); t=t-5 if t>=5 else ('P',t)
        else:
            inc=s.cond(lambda n:not n.direct); t=s.op('MB_B',inc,q.mb_b(inc)); t=t-23 if t>=23 else ('B',t)
        if t==25:
            m.kind='PCM'; m.luma=15; m.chroma=2; m.dc=[1]*3; m.y=[[1]*16]*3; m.cdc=[1,1]; m.cac=[[1]*8]*2; s.pqd=0
            for _ in range(256+(0,128,256,512)[cfi]): s.op('PCM',0,q.e.pcm())
            s.op('ENGINE',0,0); assert not q.e.engine(); return
        parts=None
        if not isinstance(t,tuple):
            if t==0:
                m.kind='I'; m.inxn=1
                if s.P['t8']: s.t8flag(m)
                for _ in range(4 if m.t8 else 16): s.op('IPRED',0,q.ipred())
            else: m.kind='I16'; t-=1; ipm=t&3; m.chroma=(t>>2)%3; m.luma=15*(t>=12)
            if cfi in(1,2): c=s.cond(lambda n:n.intra and n.kind!='PCM' and n.ich!=0); m.ich=s.op('ICHROMA',c,q.ichroma(c))
        else:
            m.kind='P'; ty,v=t; small=0
            if ty=='B' and v==0: m.direct=1; small=not S['d8']
            else:
                if ty=='P': parts=[[(1,0,0,16,16)],[(1,0,0,16,8),(1,0,8,16,8)],[(1,0,0,8,16),(1,8,0,8,16)],8][v]
                elif v<4: parts=[(v,0,0,16,16)]
                elif v==22: parts=8
                else:
                    l=B2[(v-4)>>1]; parts=[(l[0],0,0,16,8),(l[1],0,8,16,8)] if not v&1 else [(l[0],0,0,8,16),(l[1],8,0,8,16)]
                if parts==8:
                    st=[s.op('SUB_P',0,q.sub_p()) if ty=='P' else s.op('SUB_B',0,q.sub_b()) for _ in range(4)]
                    rp=[];mp=[]
                    for i,x in enumerate(st):
                        ox,oy=8*(i&1),8*(i>>1); d=(1,x) if ty=='P' else SUBB[x]
                        if d is None: small|=not S['d8']; continue
                        l,sh=d; small|=sh!=0; rp.append((l,ox,oy,8,8)); w,h=[(8,8),(8,4),(4,8),(4,4)][sh]
                        for yy in range(0,8,h):
                            for xx in range(0,8,w): mp.append((l,ox+xx,oy+yy,w,h))
                else: rp=mp=parts
                for l in(0,1):
                    for (pl,x,y,w,h) in rp:
                        if not pl>>l&1: continue
                        if s.n[l]>1 or m.field:
                            c=0
                            for g,(xx,yy) in enumerate(((x-1,y),(x,y-1))):
                                A,X,Y=s.nb(xx,yy,16,16)
                                if A is not None:
                                    n=s.mbs[A]; c|=(n.ref[l][(Y>>3)*2+(X>>3)]>(1 if s.mbaff and not m.field and n.field else 0))<<g
                            v=s.op('REF',c,q.ref(c))
                            for yy in range(y,y+h,8):
                                for xx in range(x,x+w,8): m.ref[l][(yy>>3)*2+(xx>>3)]=v
                for l in(0,1):
                    for (pl,x,y,w,h) in mp:
                        if not pl>>l&1: continue
                        v=[0,0]
                        for cc in(0,1):
                            sm=0
                            for xx,yy in((x-1,y),(x,y-1)):
                                A,X,Y=s.nb(xx,yy,16,16)
                                if A is not None:
                                    n=s.mbs[A]; z=abs(n.mvd[l][(Y>>2)*4+(X>>2)][cc])
                                    if cc and s.mbaff and n.field and not m.field: z*=2
                                    if cc and s.mbaff and m.field and not n.field: z//=2
                                    sm+=z
                            sm=min(sm,127); v[cc]=s.op('MVDY' if cc else 'MVDX',sm,q.mvd(47 if cc else 40,sm))
                        for yy in range(y,y+h,4):
                            for xx in range(x,x+w,4): m.mvd[l][(yy>>2)*4+(xx>>2)]=v
        if m.kind!='I16':
            f=[]
            for i,(x,y) in enumerate(((-1,0),(-1,8),(0,-1),(8,-1))):
                A,X,Y=s.nb(x,y,16,16); n=s.mbs.get(A) if A is not None else None
                f.append(int(n is not None and n.kind!='PCM' and (n.skip or not n.luma>>((Y>>3)*2+(X>>3))&1)))
            A,B=s.AB(); g=lambda n,v:int(n is not None and n.chroma>=v)
            f+=[g(A,1),g(B,1),g(A,2),g(B,2),int(cfi in(1,2))]
            v=s.op('CBP',sum(b<<i for i,b in enumerate(f)),q.cbp(*f)); m.luma=v&15; m.chroma=v>>4
            if m.luma and s.P['t8'] and not m.inxn and not small: s.t8flag(m)
        if m.luma or m.chroma or m.kind=='I16':
            v=s.op('QPD',int(s.pqd!=0),q.qpd(int(s.pqd!=0))); s.pqd=v
            for c in range(3 if cfi==3 else 1): s.luma(m,c)
            if cfi in(1,2) and m.chroma:
                for c in(0,1): m.cdc[c]=s.block(m,3,lambda n,X,Y:n.cdc[c],-1,0,0,-1,16,16,cfi==2)
                if m.chroma&2:
                    H=8*cfi
                    for c in(0,1):
                        for i in range(4*cfi):
                            x,y=XY[i][0],XY[i][1]
                            if i>=4: x,y=XY[i-4][0],XY[i-4][1]+8
                            m.cac[c][(y>>2)*2+(x>>2)]=s.block(m,4,lambda n,X,Y:n.cac[c][(Y>>2)*2+(X>>2)],x-1,y,x,y-1,8,H)
        else: s.pqd=0
    def t8flag(s,m): c=s.cond(lambda n:n.t8); m.t8=s.op('T8',c,s.se.e.reg(399+c))
    def block(s,m,cat,f,ax,ay,bx,by,W,H,c422=0,coded=1):
        inc=0
        if coded:
            for g,(x,y) in enumerate(((ax,ay),(bx,by))):
                A,X,Y=s.nb(x,y,W,H); inc|=(int(m.intra) if A is None else int(bool(f(s.mbs[A],X,Y))))<<g
        v=s.op('RESID',cat|m.field<<4|inc<<5|coded<<7|int(c422)<<8,s.se.resid(cat,m.field,inc,coded,c422)); return int(v is not None)
    def luma(s,m,c):
        o=[0,6,10][c]; Yb=lambda n,X,Y:n.y[c][(Y>>2)*4+(X>>2)]
        if m.kind=='I16': m.dc[c]=s.block(m,o,lambda n,X,Y:n.dc[c],-1,0,0,-1,16,16)
        for b8 in range(4):
            if not m.luma>>b8&1: continue
            if m.t8:
                x,y=8*(b8&1),8*(b8>>1)
                v=s.block(m,[5,9,13][c],lambda n,X,Y:Yb(n,X,Y) if n.t8 or n.kind=='PCM' else 0,x-1,y,x,y-1,16,16,0,int(s.S['cfi']==3))
                for k in(0,1,4,5): m.y[c][(y>>2)*4+(x>>2)+k]=v
            else:
                for i in range(4*b8,4*b8+4):
                    x,y=XY[i]; m.y[c][(y>>2)*4+(x>>2)]=s.block(m,o+(1 if m.kind=='I16' else 2),Yb,x-1,y,x,y-1,16,16)
def parse(fn):
    S=P=None; out=[]; mbs={}; sid=0; n=0
    for x in nals(open(fn,'rb').read()):
        t=x[0]&31; r=R(x); r.p=8
        if t==7: S=sps(r)
        elif t==8: P=pps(r,len(x))
        elif t in(1,5):
            tot=S['w']*S['h']*(1+(not S['fmo']))
            if n==0: mbs={}
            sl=Slice(S,P,t,x[0]>>5&3,r,mbs,sid,tot); sid+=1; k=sl.run(); n+=k; out.append(sl)
            if n>=tot: assert n==tot; n=0
    assert n==0; return out
if __name__=='__main__':
    alls=set()
    for f in sys.argv[1:]:
        if 1:
            o=parse(f); u=set().union(*[s.se.e.used for s in o]); alls|=u
            h=collections.Counter(OPS[c[0]] for s in o for c in s.log)
            print(f,'slices',''.join('PBI'[s.type] for s in o),'ses',sum(len(s.log) for s in o),'bytes',sum(len(s.data) for s in o),'ctx',len({c for _,c in u}),dict(h))
    print('contexts covered',len({c for _,c in alls}))
