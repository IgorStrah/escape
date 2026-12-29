exec(open('ev10.py').read().split('VARS2=')[0])
el=lambda p: math.degrees(math.asin(max(-1,min(1,p[2]/(math.sqrt(p[0]**2+p[1]**2+p[2]**2) or 1)))))
print('наклон в начале Л:',[round(el(t['pts'][0])) for t in L],' З2:',[round(el(t['pts'][0])) for t in S2])
print('наклон в конце  Л:',[round(el(t['pts'][-1])) for t in L],' З2:',[round(el(t['pts'][-1])) for t in S2])
own=[min(scoreP(u,to_raw(t)) for u in c if u is not t) for c in (L,S2) for t in c]
print('свои (без хвоста):',sorted(map(int,own)))
def move(e0,e1,yaw,ms,hold=0,peak=1500):
    n=ms//10; r=[]
    for k in range(n+1):
        f=k/n; s=f*f*(3-2*f); e=math.radians(e0+(e1-e0)*s); y=math.radians(yaw*s); a=peak*math.sin(2*math.pi*f)
        r.append([1000*math.cos(e)*math.cos(y),1000*math.cos(e)*math.sin(y),1000*math.sin(e),0,0,a*(1 if e1>e0 else -1),0])
    return r+[r[-1][:3]+[0,0,0,0]]*(hold//10)
for nm,a in (('опустил руку',(0,-80,0)),('поднял вверх',(0,80,0)),('повёл вправо',(0,0,-80)),('повёл влево',(0,0,80)),('опустил+вбок',(0,-60,60)),('поднял из низа',(-70,0,0))):
    for ms in (500,900,1500):
        raw=move(*a,ms); l=min(scoreP(u,raw) for u in L); s=min(scoreP(u,raw) for u in S2)
        f=lambda v:'недост.' if v>1e8 else str(int(v))
        print(f'{nm:15s} {ms:4d} мс размах {extent(raw):3.0f}°  люмос {f(l):8s} закл2 {f(s)}')
