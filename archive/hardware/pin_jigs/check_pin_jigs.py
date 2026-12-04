"""Check pin_jigs fasteners against the real pegboard STL holes (run from the repo root)."""
import json, sys, numpy as np, trimesh
sys.path.insert(0, 'hardware/pin_jigs'); sys.path.insert(0, '.')
import make_pin_jigs as J
board = trimesh.load('assets/pac_board/pegboard.stl')
BOARD_T = 14.3
holes = []
for d in board.section([0, 0, 1], [0, 0, 7]).discrete:
    w = d.max(0) - d.min(0)
    if w[0] < 5: holes.append((d.mean(0)[:2], w[0]))
H = np.array([h[0] for h in holes]); HD = np.array([h[1] for h in holes])
print(f"타공판 구멍 {len(H)}개, 지름 {HD.min():.2f}~{HD.max():.2f}, 판 두께 {BOARD_T}")

def pins_of(m, z):
    return [d.mean(0)[:2] for d in m.section([0, 0, 1], [0, 0, z]).discrete], \
           [float((d.max(0) - d.min(0))[0]) for d in m.section([0, 0, 1], [0, 0, z]).discrete]

def check(name, m, pin_len, place_xy, angle, wall_test):
    P, D = pins_of(m, -pin_len / 2)
    print(f"\n[{name}] 핀 {len(P)}개 Ø{min(D):.2f}~{max(D):.2f}, 길이 {-m.bounds[0][2]:.1f} (판 두께 {BOARD_T} 안), "
          f"반지름 틈 {(HD.min() - max(D)) / 2:.2f} mm")
    a = np.radians(angle); R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    for label, off in place_xy:
        Q = [R @ p + off for p in P]
        err = [np.linalg.norm(H - q, axis=1).min() for q in Q]
        fp = (R @ m.vertices[:, :2].T).T + off
        inside = fp[:, 0].min() >= -150 and fp[:, 0].max() <= 150 and fp[:, 1].min() >= -156.7 and fp[:, 1].max() <= 143.3
        ok = max(err) <= (HD.min() - max(D)) / 2 and inside
        print(f"  {label}: 구멍 중심 오차 최대 {max(err):.3f} mm, 판이 타공판 안 {inside}, 뒷벽까지 {143.3 - fp[:, 1].max():.1f} mm → {'OK' if ok else 'NG'}")
    wall_test(P)

# T plate: put pin 0 on every hole, keep placements where all pins hit holes and the plate stays on the board
t = trimesh.load('hardware/pin_jigs/t_plate_8x3.stl')
P, D = pins_of(t, -2)
cand = []
for h in H:
    off = h - P[0]
    err = max(np.linalg.norm(H - (p + off), axis=1).min() for p in P)
    fp = t.vertices[:, :2] + off
    if err <= (HD.min() - max(D)) / 2 and fp[:, 1].max() <= 143.3 and fp[:, 0].min() >= -150 \
            and fp[:, 0].max() <= 150 and fp[:, 1].min() >= -156.7:
        cand.append((round(float(off[0]), 1), round(float(off[1]), 1), round(float(err), 3)))
print(f"\n[T판] 핀 {len(P)}개 Ø{min(D):.2f}~{max(D):.2f}, 길이 {-t.bounds[0][2]:.1f} (판 두께 {BOARD_T} 안), "
      f"반지름 틈 {(HD.min() - max(D)) / 2:.2f} mm")
print(f"[T판] 꽂히는 놓임 {len(cand)}곳, 최대 오차 {max(c[2] for c in cand):.3f} mm, 판 가운데 x {sorted(set(c[0] for c in cand))}, "
      f"y {sorted(set(c[1] for c in cand))}")
def t_wall(P):
    r = 1.5
    print(f"  핀↔바닥판 끝 최소 {min(min(J.TP_L / 2 - abs(p[0]), J.TP_W / 2 - abs(p[1])) for p in P) - r:.1f} mm, "
          f"핀↔세로판(두께 {J.TP_TW}) 최소 {min(abs(p[1]) for p in P) - r - J.TP_TW / 2:.1f} mm (핀은 바닥판 밑, 겹쳐도 문제 없음)")
t_wall(pins_of(t, -2)[0])

c = trimesh.load('hardware/pin_jigs/corner3_45.stl')
dims = J.c_dims(); d, w, th = dims['depth_mm'], dims['width_mm'], dims['wall_mm']
pl = J.corner_placements()
_, ex, ey = J.corner_layout()
ang = np.degrees(np.arctan2(ey[1], ey[0])) - 90   # part +y -> board ey : rotation of part frame
places = [(f"{p['shift']:+d}줄", p['center'] - (d / 2) * ex - (w / 2) * ey) for p in pl]
# build rotation matrix mapping part (x,y) to board: x*ex + y*ey  => R = [ex ey]
R = np.column_stack([ex, ey]); ang = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
def c_wall(P):
    print(f"  핀↔벽 안쪽 면(두께 {th}) 최소 {min(min(d - th - p[0], w - th - p[1]) for p in P) - 1.5:.1f} mm, "
          f"핀↔바닥판 끝 최소 {min(min(p[0], p[1], d - p[0], w - p[1]) for p in P) - 1.5:.1f} mm")
check('corner3_45', c, 3.0, places, ang, c_wall)
for m, n in [(t, 'T판'), (c, '코너판')]:
    print(f"{n}: 닫힌 입체 {m.is_watertight}, 한 덩어리 {len(m.split()) == 1}, 부피 {m.volume / 1000:.1f} cm³, 크기 {np.round(m.extents, 1).tolist()}")
