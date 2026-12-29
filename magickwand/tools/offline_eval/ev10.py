exec(open('ev6.py').read().split('def run')[0])
def scoreP(t,raw):
    a=normAcc(resample(raw,t['dur'])); tt=normAcc(t['pts'])
    return dtw_sum(tt,a,[1,1,1,.125,.125,.125,.5],0,N//2,2*N)
VARS2=dict(VARS); 
def mk2(t,v):
    if v.startswith('x'): return tail(to_raw(t,float(v[1:])))
    return mk(t,v)
for name,sc in (('сейчас',scoreA),('x0.5..x2',scoreP)):
    print('==',name); wo=0
    for v in list(VARS)+['x0.5','x0.6','x2.0']:
        ok=n=inf=0;rat=[]
        for cls,other in ((L,S2),(S2,L)):
            for i,t in enumerate(cls):
                raw=mk2(t,v); own=min(sc(u,raw) for j,u in enumerate(cls) if j!=i); oth=min(sc(u,raw) for u in other)
                n+=1; ok+=own<oth; inf+=own>1e8; rat.append(oth/own if own<1e8 else 0)
                if v=='как записан': wo=max(wo,own)
        print(f'  {v:16s} верно {ok}/{n} недоступно {inf}  худший x{min(rat):.2f} средний x{sum(rat)/len(rat):.2f}')
    print('  худший свой',int(wo))
