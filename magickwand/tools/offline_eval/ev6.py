exec(open('ev5.py').read())
VARS={'как записан':lambda r:r,'размах 60%':lambda r:amp(r,0.6),'быстрее x0.7':None,'медленнее x1.5':None,
      'увёл вбок 25°':lambda r:yawdrift(r,25),'60%+медл.+вбок':None}
def mk(t,v):
    if v=='быстрее x0.7': return tail(to_raw(t,0.7))
    if v=='медленнее x1.5': return tail(to_raw(t,1.5))
    if v=='60%+медл.+вбок': return tail(yawdrift(amp(to_raw(t,1.4),0.6),-20))
    return tail(VARS[v](to_raw(t)))
still=[[1000,0,0,0,0,0,0] for _ in range(250)]
random.seed(1)
def twitch(deg):  # мелкий дёрг на deg и замер
    r=[[1000,0,0,0,0,0,0] for _ in range(50)]
    for k in range(30):
        a=math.radians(deg)*math.sin(k/29*math.pi); r.append([1000*math.cos(a),300*math.sin(a),950*math.sin(a),800*math.sin(k/3),600*math.sin(k/4),900*math.sin(k/3.5),0])
    return r+[[1000,0,0,0,0,0,0] for _ in range(170)]
def run(name,sc):
    print('==',name)
    worst_own=0
    for v in VARS:
        ok=0;n=0;rat=[]
        for cls,other in ((L,S2),(S2,L)):
            for i,t in enumerate(cls):
                raw=mk(t,v); own=min(sc(u,raw) for j,u in enumerate(cls) if j!=i); oth=min(sc(u,raw) for u in other)
                n+=1; ok+=own<oth; rat.append(oth/own); worst_own=max(worst_own,own) if v=='как записан' else worst_own
        print(f'  {v:16s} верно {ok}/{n}  запас(чужое/своё) худший x{min(rat):.2f} средний x{sum(rat)/len(rat):.2f}')
    for nm,raw in (('лежит',still),('дёрг 15°',twitch(15)),('дёрг 30°',twitch(30))):
        b=min(sc(u,raw) for u in L+S2)
        print(f'  {nm:16s} лучший счёт {int(b)} = x{b/worst_own:.2f} от худшего своего ({int(worst_own)}), размах {extent(raw):.0f}°')
run('A сейчас',scoreA)
run('B форма пути',scoreB)
