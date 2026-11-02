"""3면 코너 용접 시연판(바닥·뒷면·오른쪽 면, X/Y/Z 필릿 3개) STL/3MF 생성 — PAC 타공판 구멍에 꽂는 밑면 핀 2개.

gawbi 브랜치의 corner_3face_xyz(핀 없음, weldbot/corner3.py)와 같은 형상·좌표에 T판(hardware/t_plate)과 같은 핀을 붙인다.
치수(mm): 바깥 W(y) 90.6 × D(x) 74.8 × H 45, 바닥판 5, 벽 6. 원점 = 바깥 최소 모서리 바닥면, +X 깊이(뒷면 x = D),
+Y 폭(오른쪽 면 y = W), 앞(x = 0)·왼쪽(y = 0)·위 개방. 바닥은 타공판 구멍 칸 단위 3칸(x 25.0) × 4칸(y 22.7), 틈 0.2.
핀 Ø3.0(구멍 Ø3.5) × 3 mm(끝 모따기 0.4): 바닥 가운데 x = D/2, y 간격 22.7 의 이웃 구멍 2개(T판과 같은 위치 규칙).
메시는 불리언 없이 격자 칸의 바깥면 + 핀 둘레 사각 링으로 직접 짠 한 덩어리 닫힌 다양체.

    python hardware/corner3/make_corner3.py      → corner3_xyz.stl, corner3_xyz.3mf (같은 폴더)
"""
from __future__ import annotations

import os
import struct
import zipfile

import numpy as np
import trimesh

PX, PY, GAP = 22.7, 25.0, 0.2           # 타공판 구멍 간격(IRC y·x 방향), 블록 틈 (pac_board.py)
W, D = 4 * PX - GAP, 3 * PY - GAP       # 90.6 × 74.8
H, B, T = 45.0, 5.0, 6.0
PIN_D, PIN_LEN, PIN_CHAMFER = 3.0, 3.0, 0.4
PINS = [(D / 2, W / 2 - PX / 2), (D / 2, W / 2 + PX / 2)]
SQ = 4.0                                # 핀 둘레 사각 반폭(바닥면 삼각화용)
N = 64                                  # 원 분할(8의 배수 → 45°·90° 점이 있음)
COLOR = (110, 115, 125)                 # 3MF 표시 색(회색) — 실제 색은 필라멘트
NAME = "corner3_xyz"
OUT = os.path.dirname(os.path.abspath(__file__))


def build() -> trimesh.Trimesh:
    tris = []
    xs = [0, PINS[0][0] - SQ, PINS[0][0] + SQ, D - T, D]
    ys = [0, PINS[0][1] - SQ, PINS[0][1] + SQ, PINS[1][1] - SQ, PINS[1][1] + SQ, W - T, W]
    zs = [0, B, H]
    axes = (xs, ys, zs)
    nx, ny = len(xs) - 1, len(ys) - 1
    occ = {(i, j, k) for i in range(nx) for j in range(ny) for k in range(2) if k == 0 or i == nx - 1 or j == ny - 1}
    pin_cells = {(1, 1), (1, 3)}
    dirs = [((-1, 0, 0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
            ((1, 0, 0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]),
            ((0, -1, 0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
            ((0, 1, 0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]),
            ((0, 0, -1), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)]),
            ((0, 0, 1), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])]
    for c in occ:                       # 칸 바깥면(이웃이 빈 쪽) — 칸 경계가 같은 점이라 T자 이음 없음
        for dlt, quad in dirs:
            if tuple(a + b for a, b in zip(c, dlt)) in occ:
                continue
            if dlt == (0, 0, -1) and (c[0], c[1]) in pin_cells:
                continue                # 핀 칸 밑면은 아래 링으로
            p = [[axes[a][c[a] + o[a]] for a in range(3)] for o in quad]
            tris += [[p[0], p[1], p[2]], [p[0], p[2], p[3]]]

    ang = np.arange(N) * 2 * np.pi / N
    r, q = PIN_D / 2, N // 8
    for cx, cy in PINS:
        circ = [(cx + r * np.cos(a), cy + r * np.sin(a), 0.0) for a in ang]
        corner = {k: (cx + SQ * np.sign(np.cos(ang[k])), cy + SQ * np.sign(np.sin(ang[k])), 0.0) for k in (q, 3 * q, 5 * q, 7 * q)}
        for s in range(4):              # 사각 변 하나(모서리 a → b)와 마주한 원호: 가운데 점 m 으로 나눠 부채꼴 2개 + 삼각형 1개
            ka, kb = q + 2 * q * s, q + 2 * q * (s + 1)
            km = (ka + kb) // 2
            A, Bc = corner[ka], corner[kb % N]
            arc = [circ[k % N] for k in range(ka, kb + 1)]
            mid = km - ka
            tris.append([A, Bc, arc[mid]])
            tris += [[A, arc[i], arc[i + 1]] for i in range(mid)]
            tris += [[Bc, arc[i], arc[i + 1]] for i in range(mid, len(arc) - 1)]
        z1, z2 = -(PIN_LEN - PIN_CHAMFER), -PIN_LEN
        mid_r = [(x, y, z1) for x, y, _ in circ]
        tip = [(cx + (r - PIN_CHAMFER) * np.cos(a), cy + (r - PIN_CHAMFER) * np.sin(a), z2) for a in ang]
        for k in range(N):
            k1 = (k + 1) % N
            tris += [[circ[k], circ[k1], mid_r[k1]], [circ[k], mid_r[k1], mid_r[k]],
                     [mid_r[k], mid_r[k1], tip[k1]], [mid_r[k], tip[k1], tip[k]], [tip[k], tip[k1], (cx, cy, z2)]]

    m = trimesh.Trimesh(vertices=np.array(tris, float).reshape(-1, 3), faces=np.arange(3 * len(tris)).reshape(-1, 3),
                        process=True)
    m.merge_vertices(digits_vertex=6)
    trimesh.repair.fix_normals(m)
    assert m.is_watertight and m.is_winding_consistent and m.is_volume and len(m.split()) == 1, "메시가 닫히지 않음"
    return m


def write_stl(m, path):
    head = (b"COLOR=" + bytes([*COLOR, 255]) + b" " + NAME.encode()).ljust(80, b" ")
    with open(path, "wb") as f:
        f.write(head + struct.pack("<I", len(m.faces)))
        for n, tri in zip(m.face_normals, m.triangles):
            f.write(struct.pack("<12fH", *n, *tri.ravel(), 0))


def write_3mf(m, path):
    """빌드 판 위로 z 를 PIN_LEN 올려 둔다. 출력은 바닥판을 아래로(핀만 서포트) — 뒤집으면 바닥판 74.8 mm 가 허공 브리지가 된다."""
    hexc = "#%02X%02X%02XFF" % COLOR
    verts = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in m.vertices)
    tris = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
    model = ('<?xml version="1.0" encoding="UTF-8"?>'
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<metadata name="Title">{NAME}</metadata><resources>'
             f'<basematerials id="1"><base name="Gray" displaycolor="{hexc}"/></basematerials>'
             f'<object id="2" type="model" pid="1" pindex="0" name="{NAME}"><mesh><vertices>{verts}</vertices>'
             f'<triangles>{tris}</triangles></mesh></object></resources>'
             f'<build><item objectid="2" transform="1 0 0 0 1 0 0 0 1 0 0 {PIN_LEN:.4f}"/></build></model>')
    ctypes = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
              '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
              '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ctypes); z.writestr("_rels/.rels", rels); z.writestr("3D/3dmodel.model", model)


if __name__ == "__main__":
    m = build()
    write_stl(m, os.path.join(OUT, f"{NAME}.stl"))
    write_3mf(m, os.path.join(OUT, f"{NAME}.3mf"))
    lo, hi = m.bounds
    print(f"faces {len(m.faces)}, volume {m.volume / 1000:.1f} cm³, bbox {np.round(hi - lo, 2)} mm "
          f"(min {np.round(lo, 2)}), watertight {m.is_watertight}, 핀 {[tuple(np.round(p, 2)) for p in PINS]}")
