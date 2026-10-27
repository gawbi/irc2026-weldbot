import sys, json, random
sys.path.insert(0,'.'); sys.path.insert(0, sys.argv[1])
from layout_search import overlap, test
from multiprocessing import Pool
if __name__=='__main__':
    ok=json.load(open(sys.argv[2])); ok=[o for o in ok if len(o[0])==int(sys.argv[4])-1] if len(sys.argv)>4 else ok
    pos=[(x,y,yw) for x in (0.20,0.24,0.28,0.32,0.35) for y in (-0.10,-0.04,0.0,0.04,0.10) for yw in (-30,0,30,90)]
    cands=[]
    for items,_,_,_ in ok:
        used={i['kind'] for i in items}
        for k in ['fillet','lap','butt','circle']:
            if k in used: continue
            for p in pos:
                c={'kind':k,'x0':p[0],'y0':p[1],'yaw_deg':0 if k=='circle' else p[2]}
                if not any(overlap(c,i) for i in items): cands.append(items+[c])
    random.seed(1); random.shuffle(cands); cands=cands[:240]
    print('cands',len(cands),flush=True)
    with Pool(12) as pool: res=pool.map(test,cands)
    good=[r for r in res if r[1]]
    print('ok triples',len(good))
    json.dump(sorted(good,key=lambda r:r[3]),open(sys.argv[3],'w'),indent=1)
    for r in sorted(good,key=lambda r:r[3])[:5]: print(r[3], [(i['kind'],i['x0'],i['y0'],i['yaw_deg']) for i in r[0]])
