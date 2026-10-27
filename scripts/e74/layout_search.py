import sys, itertools, json
sys.path.insert(0,'.')
import weldbot, numpy as np
from multiprocessing import Pool
from weldbot.scene import build_model, HOME_Q, make_workpiece
from weldbot.layout import make_layout
from weldbot.weld_planner import WeldPlanner, WeldParams

def boxes_xy(it):
    wp=make_workpiece(it['kind'],it['x0'],it['y0'],it['yaw_deg']); out=[]
    for b in wp.boxes:
        yaw=getattr(b,'yaw',0.0); c=np.array(b.center[:2]); h=np.array(b.half[:2])
        R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
        corners=np.array([[sx*h[0],sy*h[1]] for sx in(-1,1) for sy in(-1,1)])@R.T+c
        out.append(corners)
    for cy in wp.cyls:
        c=np.array(cy.center[:2]); r=cy.radius; out.append(np.array([c+[r,r],c+[-r,r],c+[r,-r],c+[-r,-r]]))
    return out
def overlap(a,b,margin=0.004):
    # SAT 대신 AABB(보수적)
    for A in boxes_xy(a):
        for B in boxes_xy(b):
            if (A[:,0].min()-margin < B[:,0].max() and B[:,0].min()-margin < A[:,0].max() and
                A[:,1].min()-margin < B[:,1].max() and B[:,1].min()-margin < A[:,1].max()): return True
    return False
def test(items):
    wp=make_layout(items); m=build_model(wp,save=False)
    p=WeldPlanner(m,HOME_Q).plan(wp.seams, WeldParams(sequence="nearest"))
    return items, bool(p.report['ok']), len(p.report['issues']), p.report['duration_s']
if __name__=='__main__':
    kinds=['fillet','lap','butt','circle']
    pos=[(x,y,yw) for x in (0.24,0.28,0.32) for y in (-0.10,-0.07,0.07,0.10) for yw in (-30,0,30,90)]
    cands=[]
    for k1,k2 in [('fillet','lap'),('fillet','butt'),('lap','butt'),('fillet','circle'),('lap','circle'),('butt','circle')]:
        for p1 in pos:
            if p1[1]>0: continue
            for p2 in pos:
                if p2[1]<0: continue
                a={'kind':k1,'x0':p1[0],'y0':p1[1],'yaw_deg':p1[2]}; b={'kind':k2,'x0':p2[0],'y0':p2[1],'yaw_deg':p2[2] if k2!='circle' else 0}
                if not overlap(a,b): cands.append([a,b])
    import random; random.seed(0); random.shuffle(cands); cands=cands[:240]
    print('candidates',len(cands),flush=True)
    with Pool(12) as pool:
        res=pool.map(test,cands)
    ok=[r for r in res if r[1]]
    print('ok pairs',len(ok))
    json.dump(ok,open(sys.argv[1],'w'),indent=1)
    from collections import Counter
    print(Counter(tuple(i['kind'] for i in r[0]) for r in ok))
