"""corner3 라벨 초안 확대 확인: 사진마다 전체 + 4배 확대(왼쪽 끝, 왼쪽 선 가운데, 모서리, 오른쪽 선 가운데, 오른쪽 끝).
  .venv/bin/python seamdet/c3photo_zoomcheck.py corner3 out.jpg 0,1,2
하늘색 = 직선에 쓴 경계점, 빨강 = RANSAC 이 버린 점, 노랑 = 라벨 선."""
import sys,cv2,json,numpy as np; sys.path.insert(0,'.')
from seamdet.c3photo_data import index, PHOTOS, autolabel
tag=sys.argv[1]; out=sys.argv[2]; which=[int(x) for x in sys.argv[3].split(',')]
rows=index(tag); Z=4; R=18
def zoom(im,c,pts,P):
    x,y=int(round(c[0])),int(round(c[1])); x0,y0=max(0,x-R),max(0,y-R); crop=im[y0:y0+2*R,x0:x0+2*R]
    big=cv2.resize(crop,(crop.shape[1]*Z,crop.shape[0]*Z),interpolation=cv2.INTER_NEAREST)
    tr=lambda p:(int(round((p[0]-x0+0.5)*Z)),int(round((p[1]-y0+0.5)*Z)))
    for (Q,inl) in P:
        for q,ok in zip(Q,inl): cv2.circle(big,tr(q),2,(255,255,0) if ok else (0,0,255),-1)
    cv2.polylines(big,[np.array([tr(p) for p in pts])],False,(0,255,255),1,cv2.LINE_AA)
    out=np.zeros((2*R*Z,2*R*Z,3),np.uint8); out[:big.shape[0],:big.shape[1]]=big; return out
lines=[]
for i in which:
    r=rows[i]; im=cv2.imread(str(PHOTOS/tag/r['files']['top']['file'])); h,w=im.shape[:2]
    lab,dbg=autolabel(im,debug=True)
    pts=[np.array([u*w,v*h]) for u,v in lab]
    ov=im.copy(); cv2.polylines(ov,[np.array([p.round().astype(int) for p in pts])],False,(0,255,255),1,cv2.LINE_AA)
    cx=int(np.clip(np.mean([p[0] for p in pts])-110,0,w-220)); cy=int(np.clip(np.mean([p[1] for p in pts])-90,0,h-144))
    ov=cv2.resize(ov[cy:cy+144,cx:cx+220],(2*R*Z*220//144,2*R*Z)); cv2.putText(ov,f"{i} {dbg['kinds']}",(4,18),0,0.5,(0,255,0),1)
    L,C,Rr=pts; tiles=[ov,zoom(im,L,pts,dbg['points']),zoom(im,(L+C)/2,pts,dbg['points']),zoom(im,C,pts,dbg['points']),zoom(im,(C+Rr)/2,pts,dbg['points']),zoom(im,Rr,pts,dbg['points'])]
    lines.append(np.hstack(tiles))
cv2.imwrite(out,np.vstack(lines))
