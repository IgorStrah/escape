import json,math,random,sys
N=64
L=[json.load(open(f'templates/1_{i}.json')) for i in range(8) if i!=1]   # #2 = копия #1
S2=[json.load(open(f'templates/2_{i}.json')) for i in range(8)]
def to_raw(t,speed=1.0):
    d=t['dur']*speed; P=t['pts']; n=int(d/10)+1; out=[]
    for k in range(n):
        pos=k*10/d*63; i=min(int(pos),62); f=pos-i
        out.append([P[i][c]+(P[i+1][c]-P[i][c])*f for c in range(7)])
    return out
def nrm(v):
    l=math.sqrt(sum(x*x for x in v)) or 1; return [x/l for x in v]
def cross(a,b): return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def rot(v,ax,ang):  # Rodrigues
    c,s=math.cos(ang),math.sin(ang); d=sum(v[i]*ax[i] for i in range(3)); cr=cross(ax,v)
    return [v[i]*c+cr[i]*s+ax[i]*d*(1-c) for i in range(3)]
def amp(raw,k):   # угол от старта * k (меньший/больший размах), ускорение * k
    d0=nrm(raw[0][:3]); out=[]
    for p in raw:
        d=nrm(p[:3]); a=math.acos(max(-1,min(1,sum(d[i]*d0[i] for i in range(3)))))
        ax=cross(d0,d); 
        nd=d if a<1e-3 else rot(d0,nrm(ax),a*k)
        out.append([x*1000 for x in nd]+[v*k for v in p[3:6]]+[p[6]*k])
    return out
def yawdrift(raw,deg): # к концу жеста увёл вбок на deg
    n=len(raw); out=[]
    for i,p in enumerate(raw):
        a=math.radians(deg)*i/(n-1); c,s=math.cos(a),math.sin(a)
        out.append([p[0]*c-p[1]*s,p[0]*s+p[1]*c,p[2]]+p[3:])
    return out
def tail(raw,ms=500):
    e=raw[-1]; n=ms//10; out=list(raw)
    for k in range(1,n+1):
        f=k/n; dz=e[2]*(1-f)+(-900)*f; h=math.sqrt(max(0,1e6-dz*dz)); hn=math.hypot(e[0],e[1]) or 1
        out.append([e[0]/hn*h,e[1]/hn*h,dz,0,0,300*math.sin(f*math.pi),e[6]])
    return out
def resample(raw,dur,mx=128):
    step=dur/63; m=min(int((len(raw)-1)*10/step)+1,mx); out=[]
    for k in range(m):
        pos=k*step/10; i=min(int(pos),len(raw)-2); f=min(pos-i,1)
        out.append([raw[i][c]+(raw[i+1][c]-raw[i][c])*f for c in range(len(raw[0]))])
    return out
def dtw_open(t,a,chs,W,band,jlo,jhi):
    m=len(a);INF=1e18;prev=[0]+[INF]*m
    for i in range(1,N+1):
        cur=[INF]*(m+1)
        for j in range(max(1,i-band),min(m,i+band)+1):
            c=sum(W[k]*abs(t[i-1][k]-a[j-1][k]) for k in chs)
            cur[j]=c+min(prev[j-1],prev[j],cur[j-1])
        prev=cur
    lo=max(1,min(jlo,m)); hi=min(jhi,m)
    return min(prev[lo:hi+1])/N
# ---------- схема A: как сейчас ----------
def normAcc(x):
    m=max(max(abs(v) for v in p[3:6]) for p in x); f=2000/max(m,1000)
    return [p[:3]+[v*f for v in p[3:6]]+p[6:] for p in x]
def scoreA(t,raw):
    a=normAcc(resample(raw,t['dur'])); tt=normAcc(t['pts']); W=[1,1,1,.125,.125,.125,.5]
    return sum(dtw_open(tt,a,[k],W,16,N-16,N+16) for k in range(7))
# ---------- схема B: форма пути ----------
# каналы: смещение кончика от старта, приведённое к размаху (3) + направление движения кончика (3) + ускорение по форме (3) + проворот
def featB(x, dur):
    d0=x[0][:3]; dd=[[p[c]-d0[c] for c in range(3)] for p in x]
    ext=max(math.sqrt(sum(v*v for v in q)) for q in dd) or 1
    pos=[[v*1000/ext for v in q] for q in dd]
    vel=[[x[min(i+1,len(x)-1)][c]-x[max(i-1,0)][c] for c in range(3)] for i in range(len(x))]
    vp=max(math.sqrt(sum(v*v for v in q)) for q in vel) or 1
    vel=[[v*1000/vp for v in q] for q in vel]
    ap=max(math.sqrt(sum(v*v for v in p[3:6])) for p in x) or 1
    acc=[[v*1000/ap for v in p[3:6]] for p in x]
    return [pos[i]+vel[i]+acc[i]+[x[i][6]] for i in range(len(x))]
def extent(raw):
    d0=nrm(raw[0][:3]); return max(math.degrees(math.acos(max(-1,min(1,sum(nrm(p[:3])[i]*d0[i] for i in range(3)))))) for p in raw)
WB=[1,1,1, .7,.7,.7, .3,.3,.3, .3]
def scoreB(t,raw,W=WB,band=40):
    # попытка на сетке эталона; широкая полоса = прощает скорость x0.5..x2
    a=resample(raw,t['dur'],160)
    # приводим к размаху по той части, что эталон может покрыть (до 2x длительности)
    fa=featB(a,t['dur']); ft=featB(t['pts'],t['dur'])
    return sum(dtw_open(ft,fa,[k],W,band,N//2,2*N) for k in range(10))
import ctypes,os
_lib=ctypes.CDLL(os.path.abspath('dtwc.so')); _lib.dtw_sum.restype=ctypes.c_double
def _arr(x): 
    flat=[float(v) for p in x for v in p]; return (ctypes.c_double*len(flat))(*flat)
def dtw_sum(t,a,W,band,jlo,jhi):
    nc=len(t[0]); return _lib.dtw_sum(_arr(t),len(t),_arr(a),len(a),nc,(ctypes.c_double*nc)(*W),band,jlo,jhi)
def scoreA(t,raw):
    a=normAcc(resample(raw,t['dur'])); tt=normAcc(t['pts'])
    return dtw_sum(tt,a,[1,1,1,.125,.125,.125,.5],16,N-16,N+16)
def scoreB(t,raw,W=WB,band=40):
    a=resample(raw,t['dur'],160)
    return dtw_sum(featB(t['pts'],t['dur']),featB(a,t['dur']),W,band,N//2,2*N)
