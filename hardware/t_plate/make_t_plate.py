"""역 T자 필릿 용접 시연판(검정) STL/3MF 생성 — PAC 타공판 구멍에 꽂는 밑면 핀 2개.

치수(mm): 바닥판 L×W×T, 세로판 두께 TW × 높이 H(바닥판 길이 방향 가운데). 용접선 = 세로판 양쪽 밑동 필릿.
바닥판은 타공판 구멍 칸 단위(4칸 × 3칸, 이웃과 0.2 mm 틈 — weldbot/pac_board.py 블록과 같은 규칙):
  L = 4·22.7 − 0.2, W = 3·25.0 − 0.2. 핀 Ø3.0(구멍 Ø3.5)은 바닥 가운데 이웃 구멍 2개(x 간격 22.7, 세로판 바로 밑).
메시는 불리언 라이브러리 없이 한 덩어리 닫힌 다양체로 직접 짠다(바닥면을 핀 둘레 사각 링 + 띠로 나눠 삼각화).

    python hardware/t_plate/make_t_plate.py      → t_plate_black.stl, t_plate_black.3mf (같은 폴더)
"""
from __future__ import annotations

import os
import struct
import zipfile

import numpy as np
import trimesh

PX, PY, GAP = 22.7, 25.0, 0.2          # 타공판 구멍 간격 x·y, 블록 틈 (pac_board.py)
L, W, T = 4 * PX - GAP, 3 * PY - GAP, 5.0
TW, H = 6.0, 40.0
PIN_D, PIN_LEN, PIN_CHAMFER = 3.0, 8.0, 0.4   # 타공판 두께 14.3 → 8 mm 꽂힘
PIN_X = (L / 2 - PX / 2, L / 2 + PX / 2)
SQ = 4.0                                # 핀 둘레 사각 링 반폭(바닥면 삼각화용)
N = 64                                  # 원 분할(8의 배수 → 45° 가 사각 꼭짓점과 맞음)
COLOR = (0, 0, 0)                       # 검정
OUT = os.path.dirname(os.path.abspath(__file__))


def build() -> trimesh.Trimesh:
    V, F = [], []

    def v(p):
        V.append(p); return len(V) - 1

    def quad(a, b, c, d):
        F.extend([(a, b, c), (a, c, d)])

    # ── 역 T 단면(y, z)을 x = 0 … L 로 압출. 바닥 변에 ±SQ 점을 넣어 바닥면 삼각화와 꼭짓점을 맞춘다
    prof = [(-W / 2, 0), (-SQ, 0), (SQ, 0), (W / 2, 0), (W / 2, T), (TW / 2, T),
            (TW / 2, T + H), (-TW / 2, T + H), (-TW / 2, T), (-W / 2, T)]
    end = {x: [v((x, y, z)) for y, z in prof] for x in (0.0, L)}
    for x in (0.0, L):                  # 끝 단면: 바닥판 사다리꼴 3개 + 세로판 사각
        e = end[x]
        quad(e[0], e[1], e[8], e[9]); quad(e[1], e[2], e[5], e[8]); quad(e[2], e[3], e[4], e[5])
        quad(e[8], e[5], e[6], e[7])
    for i in range(3, len(prof)):       # 옆·윗면(바닥 변 0-1-2-3 제외)
        j = (i + 1) % len(prof)
        quad(end[0.0][i], end[L][i], end[L][j], end[0.0][j])

    # ── 바닥면 z = 0: 핀 둘레 사각 링(원 ↔ 사각), 사이·좌우 조각, 위아래 띠
    ang = np.arange(N) * 2 * np.pi / N
    r = PIN_D / 2
    sides = []                          # 핀마다 사각 왼쪽·오른쪽 변의 꼭짓점(아래→위)
    for cx in PIN_X:
        circ = [v((cx + r * np.cos(a), r * np.sin(a), 0)) for a in ang]
        s = SQ / np.maximum(np.abs(np.cos(ang)), np.abs(np.sin(ang)))
        sq = [v((cx + s[k] * np.cos(a), s[k] * np.sin(a), 0)) for k, a in enumerate(ang)]
        for k in range(N):
            quad(circ[k], sq[k], sq[(k + 1) % N], circ[(k + 1) % N])
        q = N // 8                      # 사각 꼭짓점 인덱스: 45°=q, 135°=3q, 225°=5q, 315°=7q
        right = [sq[k % N] for k in range(-q, q + 1)]          # 315° → 45°
        left = [sq[k] for k in range(5 * q, 3 * q - 1, -1)]    # 225° → 135°
        top = [sq[k] for k in range(3 * q, q - 1, -1)]         # 135° → 45° (왼→오)
        bot = [sq[k] for k in range(5 * q, 7 * q + 1)]         # 225° → 315° (왼→오)
        # 핀: 옆면 → 모따기 → 끝면
        z1, z2 = -(PIN_LEN - PIN_CHAMFER), -PIN_LEN
        mid = [v((cx + r * np.cos(a), r * np.sin(a), z1)) for a in ang]
        tip = [v((cx + (r - PIN_CHAMFER) * np.cos(a), (r - PIN_CHAMFER) * np.sin(a), z2)) for a in ang]
        c = v((cx, 0, z2))
        for k in range(N):
            k1 = (k + 1) % N
            quad(circ[k], circ[k1], mid[k1], mid[k]); quad(mid[k], mid[k1], tip[k1], tip[k])
            F.append((tip[k], tip[k1], c))
        sides.append(dict(left=left, right=right, top=top, bot=bot))

    def strip(a, b):                    # 같은 개수의 두 꼭짓점 열 사이 사각 띠
        for k in range(len(a) - 1):
            quad(a[k], a[k + 1], b[k + 1], b[k])

    def fan(apex, chain):
        for k in range(len(chain) - 1):
            F.append((apex, chain[k], chain[k + 1]))

    e0, e1 = end[0.0], end[L]
    strip(sides[0]["right"], sides[1]["left"])                                 # 두 사각 사이
    fan(e0[1], sides[0]["left"] + [e0[2]])                                     # 왼쪽 조각 (0,-SQ)…(0,SQ)
    fan(e1[2], sides[1]["right"][::-1] + [e1[1]])                              # 오른쪽 조각
    top_chain = [e0[2]] + sides[0]["top"] + sides[1]["top"] + [e1[2]]          # y = +SQ, x 0 → L
    bot_chain = [e0[1]] + sides[0]["bot"] + sides[1]["bot"] + [e1[1]]          # y = −SQ
    fan(e0[3], top_chain + [e1[3]])                                            # 위 띠(꼭짓점 (0, W/2))
    fan(e0[0], bot_chain + [e1[0]])                                            # 아래 띠

    m = trimesh.Trimesh(np.array(V, float), np.array(F), process=True)
    trimesh.repair.fix_normals(m)
    m.apply_translation([-L / 2, 0, 0])     # 원점 = 바닥판 밑면 가운데(두 핀 사이)
    assert m.is_watertight and m.is_winding_consistent and m.is_volume, "메시가 닫히지 않음"
    return m


def write_stl(m, path):
    """이진 STL + Materialise 색 헤더(COLOR=RGBA) — STL 표준엔 색이 없어 대부분 슬라이서는 무시, 필라멘트 색이 곧 색."""
    head = (b"COLOR=" + bytes([*COLOR, 255]) + b" t_plate_black").ljust(80, b" ")
    with open(path, "wb") as f:
        f.write(head + struct.pack("<I", len(m.faces)))
        for n, tri in zip(m.face_normals, m.triangles):
            f.write(struct.pack("<12fH", *n, *tri.ravel(), 0))


def write_3mf(m, path):
    """3MF(색 지정 가능) — Bambu/Prusa/Cura 가 검정 재질로 읽는다."""
    hexc = "#%02X%02X%02XFF" % COLOR
    verts = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in m.vertices)
    tris = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
    model = ('<?xml version="1.0" encoding="UTF-8"?>'
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             '<metadata name="Title">t_plate_black</metadata><resources>'
             f'<basematerials id="1"><base name="Black" displaycolor="{hexc}"/></basematerials>'
             f'<object id="2" type="model" pid="1" pindex="0" name="t_plate_black"><mesh><vertices>{verts}</vertices>'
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
    write_stl(m, os.path.join(OUT, "t_plate_black.stl"))
    write_3mf(m, os.path.join(OUT, "t_plate_black.3mf"))
    lo, hi = m.bounds
    print(f"faces {len(m.faces)}, volume {m.volume / 1000:.1f} cm³, bbox {np.round(hi - lo, 2)} mm, watertight {m.is_watertight}")
