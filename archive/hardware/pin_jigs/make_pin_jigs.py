"""PAC 타공판에 핀으로 꽂는 용접 시연 지그 2종 STL/3MF 생성 (11-10 요청).

  1. t_plate_8x3 역 T자: 바닥판 8 × 3 칸(가로 x 22.7 mm 간격 8구멍, 세로 y 25.0 mm 간격 3구멍; 11-10 9 → 8칸),
               바닥판 두께 5, 세로판(튀어나온 부분)만 두께 8 로 가운데(y = 0) 정렬,
               세로판은 가운데 구멍 줄(y = 0) 위로 가로 전체 길이, 높이 TP_H(처음 L/2 = 102 → 11-10 95 → 65 → 55 → 65).
               핀 4개 = 바닥판 네 모서리 구멍(x = ±3.5·22.7, y = ±25.0). Ø3.0 × 4 mm, 끝 모따기 0.4
               (처음 hardware/t_plate 와 같은 8 mm → 11-10 절반, 구멍 Ø3.5).
  2. corner3_45 3면 코너판(weldbot/corner3.py 모양: 바닥·뒷면·오른쪽 면)을 깊이 C_DEPTH × 폭 C_WIDTH(11-10 140 × 160
               → 100 × 110으로 줄임), 판 두께 5 mm(원래 1 mm), 높이 TP_H(65, T판과 같게)로 바꿔 타공판 위에 45° 돌려
               꽂는 판. 원래 놓임(벽: 뒤·오른쪽)에서 45° 돌려 두 벽이 만나는 모서리가 로봇 반대쪽(타공판 +y)을 향하고 열린
               쪽이 로봇을 본다. 핀 4개는 판 위쪽(벽 쪽) 삼각형 안, 판 가운데 기준 (0,+2), (−1,+1), (0,+1), (+1,+1)
               — 사용자 스케치(위 1개 + 아래 줄 3개)를 판이 작아진 만큼 한 줄 당겼다. 긴 대각선과 판 앞쪽은 비운다.
               핀 = hardware/corner3 와 같은 Ø3.0 × 3 mm. 판은 정확히 45°, 핀은 그 자세에서 구멍 중심에 오도록 판 좌표로
               계산(구멍 대각선은 47.8°). 기준 놓임은 판 가운데가 (5열, 6행) 자리(구멍 없는 줄 y = 23.3 — 판 가운데에는
               핀이 없어 상관없음), 핀은 7·8행. 한 칸 위(핀 8·9행)도 꽂힌다. 판 가운데 2·3행(앞쪽)도 꽂힌다. 한 칸 아래(5행)는 핀 줄이 구멍 없는 6행에 걸려
               안 된다 — 두 줄짜리 핀 무늬로는 위·아래 둘 다는 불가능.

좌표(mm): 타공판(pac) 위에서 본 x = 22.7 mm 간격(12열), y = 25.0 mm 간격(11행, y = 23.3 행 없음).
불리언은 manifold3d (venv 에 없으면 `pip install --target <dir> manifold3d` 후 PYTHONPATH=<dir>; numpy 는 venv 것 사용).

    .venv/bin/python hardware/pin_jigs/make_pin_jigs.py      → 같은 폴더에 *.stl, *.3mf, *.json, preview_*.png
"""
from __future__ import annotations

import json
import math
import os
import sys
import zipfile

import numpy as np
import trimesh

OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(OUT)))

PX, PY, GAP = 22.7, 25.0, 0.2          # 타공판 구멍 간격 x·y, 이웃 블록 틈 (weldbot/pac_board.py)
HOLE_D = 3.5
SEG = 96                               # 원 분할


def pin(cx, cy, d, length, chamfer=0.0, into=0.5):
    """밑면(z = 0) 아래로 length 만큼 나온 원기둥 핀. into 만큼 위로 겹쳐 합집합이 깔끔하게 붙는다."""
    r = d / 2
    prof = [(0, into), (r, into), (r, -(length - chamfer))]
    if chamfer:
        prof.append((r - chamfer, -length))
    prof.append((0, -length))
    m = trimesh.creation.revolve(np.array(prof), sections=SEG)
    m.merge_vertices()
    if m.volume < 0:
        m.invert()
    assert m.is_volume, "핀 메시가 닫힌 입체가 아님"
    m.apply_translation([cx, cy, 0])
    return m


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    m = trimesh.creation.box(hi - lo)
    m.apply_translation((lo + hi) / 2)
    return m


def union(parts):
    m = trimesh.boolean.union(parts, engine="manifold")
    assert m.is_watertight and m.is_winding_consistent and m.is_volume and len(m.split()) == 1, "메시가 한 덩어리 닫힌 입체가 아님"
    return m


# ── 1. 역 T (8 × 3 칸) ────────────────────────────────────────────────────────────────
TP_N, TP_M = 8, 3
TP_L, TP_W = TP_N * PX - GAP, TP_M * PY - GAP       # 204.1 × 74.8
TP_T, TP_TW = 5.0, 8.0                              # 바닥판 두께, 세로판 두께 (11-10: 8/8 → 5/5 → 5/8)
TP_H = 65.0                                         # 밑면 → 세로판 윗면 (처음 L/2 = 102.05 → 95 → 65 → 55 → 65)
TP_PIN = dict(d=3.0, length=4.0, chamfer=0.4)
TP_PINS = [(sx * (TP_N - 1) / 2 * PX, sy * (TP_M - 1) / 2 * PY) for sx in (-1, 1) for sy in (-1, 1)]   # 네 모서리 구멍


def build_tplate():
    parts = [box([-TP_L / 2, -TP_W / 2, 0], [TP_L / 2, TP_W / 2, TP_T]),
             box([-TP_L / 2, -TP_TW / 2, TP_T - 0.5], [TP_L / 2, TP_TW / 2, TP_H])]
    parts += [pin(x, y, **TP_PIN) for x, y in TP_PINS]
    return union(parts)            # 원점 = 바닥판 밑면 가운데


# ── 2. 3면 코너판 45° ────────────────────────────────────────────────────────────────────────
C_PIN = dict(d=3.0, length=3.0)
C_THICK = 5.0                                      # 바닥판·벽 두께 (T판 TP_T·TP_TW 와 같게)
C_DEPTH, C_WIDTH = 100.0, 110.0                    # 바깥 깊이(x, 뒷벽 방향) × 폭(y, 오른쪽 벽 방향), 원래 140 × 160


def c_dims():
    from weldbot.corner3 import DIMS
    return {**DIMS, "depth_mm": C_DEPTH, "width_mm": C_WIDTH, "base_mm": C_THICK, "wall_mm": C_THICK,
            "height_mm": TP_H}   # 높이도 T판과 같게(원래 140 × 160 × 140)
C_ANGLE = 135.0                                    # 판 +y(폭) 방향, 타공판 +x 에서 반시계(위에서 봄). 원래 놓임 = 180°
C_GRID = [(0, 2), (-1, 1), (0, 1), (1, 1)]         # 판 가운데 기준 (칸, 줄): 벽 쪽 삼각형 안
C_CENTER = (5, 6)                                  # 기준 놓임에서 판 가운데 자리 (열 0…11, 행 0…10), 핀 없음
C_SHIFTS = (-1, 0, 1)                              # 검사할 위아래 이동(줄)
BOARD = dict(x=(-150.0, 150.0), y=(-156.7, 143.3), wall_y=(143.3, 156.6))   # 타공판 윗면, 뒷벽(assets/pac_board/pegboard.stl)


def corner_layout():
    """판 좌표(x 깊이 0…140, y 폭 0…160)의 핀 위치. 판 밑면 가운데가 타공판 구멍 하나 위에 오고,
    판 y 축(폭)이 타공판 +x 에서 반시계 C_ANGLE 방향으로 놓인다(위에서 볼 때)."""
    DIMS = c_dims()
    d, w = DIMS["depth_mm"], DIMS["width_mm"]
    a = math.radians(C_ANGLE)
    ey = np.array([math.cos(a), math.sin(a)])                 # 판 +y 의 타공판 방향
    ex = np.array([math.sin(a), -math.cos(a)])                # 판 +x (ey 에서 시계 90°, 위에서 봄)
    pins = []
    for i, j in C_GRID:
        p = np.array([i * PX, j * PY])
        pins.append((d / 2 + p @ ex, w / 2 + p @ ey))
    return pins, ex, ey


def build_corner3_45():
    from weldbot.corner3 import corner_mesh
    DIMS = c_dims()
    body = corner_mesh(**DIMS)
    pins, *_ = corner_layout()
    d, w = DIMS["depth_mm"], DIMS["width_mm"]
    for x, y in pins:
        r = C_PIN["d"] / 2
        assert r + 2 <= x <= d - r - 2 and r + 2 <= y <= w - r - 2, f"핀 ({x:.1f}, {y:.1f})이 바닥판 가장자리에 너무 가깝다"
        assert x <= d - DIMS["wall_mm"] - 5 and y <= w - DIMS["wall_mm"] - 5, f"핀 ({x:.1f}, {y:.1f})이 벽 밑에 너무 가깝다"
    return union([body] + [pin(x, y, into=min(0.5, DIMS["base_mm"] / 2), **C_PIN) for x, y in pins])


# ── 출력 ─────────────────────────────────────────────────────────────────────────────────────
def write_3mf(m, path, name, rgb):
    hexc = "#%02X%02X%02XFF" % rgb
    verts = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in m.vertices)
    tris = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
    zoff = -m.bounds[0][2]
    model = ('<?xml version="1.0" encoding="UTF-8"?>'
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<metadata name="Title">{name}</metadata><resources>'
             f'<basematerials id="1"><base name="Black" displaycolor="{hexc}"/></basematerials>'
             f'<object id="2" type="model" pid="1" pindex="0" name="{name}"><mesh><vertices>{verts}</vertices>'
             f'<triangles>{tris}</triangles></mesh></object></resources>'
             f'<build><item objectid="2" transform="1 0 0 0 1 0 0 0 1 0 0 {zoff:.4f}"/></build></model>')
    ctypes = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
              '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
              '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ctypes); z.writestr("_rels/.rels", rels); z.writestr("3D/3dmodel.model", model)


def report(m, name, extra):
    lo, hi = m.bounds
    info = {"units": "mm", "bounds_mm": [lo.round(3).tolist(), hi.round(3).tolist()],
            "size_mm": (hi - lo).round(2).tolist(), "volume_cm3": round(m.volume / 1000, 2),
            "watertight": bool(m.is_watertight), "solids": len(m.split()), "triangles": len(m.faces), **extra}
    with open(os.path.join(OUT, f"{name}.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=2)
    print(name, json.dumps(info, ensure_ascii=False))


def preview_t8x3(m):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(12, 5))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    ax.add_collection3d(Poly3DCollection(m.triangles, facecolor="#666", edgecolor="#333", linewidth=0.1))
    lo, hi = m.bounds; c = (lo + hi) / 2; s = (hi - lo).max() / 2
    ax.set_xlim(c[0] - s, c[0] + s); ax.set_ylim(c[1] - s, c[1] + s); ax.set_zlim(c[2] - s, c[2] + s)
    ax.view_init(22, -60); ax.set_title("t_plate_8x3 (iso)")
    ax2 = fig.add_subplot(1, 2, 2)
    ax2.add_patch(plt.Rectangle((-TP_L / 2, 0), TP_L, TP_T, color="#555"))
    ax2.add_patch(plt.Rectangle((-TP_L / 2, TP_T), TP_L, TP_H - TP_T, color="#888"))
    for x, _ in TP_PINS:
        ax2.add_patch(plt.Rectangle((x - 1.5, -TP_PIN["length"]), 3, TP_PIN["length"], color="#c33"))
    for x in np.arange(-(TP_N - 1) / 2, (TP_N - 1) / 2 + 1) * PX:
        ax2.plot([x, x], [-12, -9], color="#36c", lw=1)
    ax2.annotate("", (-TP_L / 2, -16), (TP_L / 2, -16), arrowprops=dict(arrowstyle="<->"))
    ax2.text(0, -22, f"L = {TP_L:.1f}  ({TP_N} holes x 22.7)", ha="center")
    ax2.text(TP_L / 2 + 4, TP_H / 2, f"H = {TP_H:.1f}", rotation=90, va="center")
    ax2.set_aspect("equal"); ax2.set_xlim(-120, 120); ax2.set_ylim(-30, 115); ax2.set_title("front view (x-z), pins red, hole columns blue")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "preview_t8x3.png"), dpi=110); plt.close(fig)


def corner_placements():
    """C_SHIFTS 줄만큼 옮긴 놓임마다 (이동, 판 가운데, 꼭짓점, 핀 구멍, 꽂힘 여부, 이유)."""
    DIMS = c_dims()
    from weldbot.pac_board import NCOL, NROW, MISSING_ROWS, X0, Y0
    d, w = DIMS["depth_mm"], DIMS["width_mm"]
    _, ex, ey = corner_layout()
    ci, cj = C_CENTER
    out = []
    for sh in C_SHIFTS:
        c = np.array([X0 + ci * PX, Y0 + (cj + sh) * PY])
        corners = np.array([c + (x - d / 2) * ex + (y - w / 2) * ey for x, y in [(0, 0), (d, 0), (d, w), (0, w)]])
        holes = [(ci + i, cj + sh + j) for i, j in C_GRID]
        why = []
        bad = [h for h in holes if not (0 <= h[0] < NCOL and 0 <= h[1] < NROW) or h[1] in MISSING_ROWS]
        if bad:
            why.append(f"핀 구멍 없음 {bad}")
        if corners[:, 1].max() > BOARD["y"][1] or corners[:, 1].min() < BOARD["y"][0] or \
                corners[:, 0].min() < BOARD["x"][0] or corners[:, 0].max() > BOARD["x"][1]:
            why.append("타공판 밖/뒷벽에 걸림")
        out.append(dict(shift=sh, center=c, corners=corners, holes=holes, ok=not why, why=why,
                        wall_gap=float(BOARD["y"][1] - corners[:, 1].max())))
    return out


def preview_corner3_45(m):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    DIMS = c_dims()
    from weldbot.pac_board import NCOL, NROW, MISSING_ROWS, X0, Y0
    d, w, t = DIMS["depth_mm"], DIMS["width_mm"], DIMS["wall_mm"]
    pins, ex, ey = corner_layout()
    places = corner_placements()
    fig = plt.figure(figsize=(6 + 6 * len(places), 6.5))
    ax = fig.add_subplot(1, 1 + len(places), 1, projection="3d")
    ax.add_collection3d(Poly3DCollection(m.triangles, facecolor="#888", edgecolor="#444", linewidth=0.1, alpha=0.9))
    ax.set_xlim(0, w); ax.set_ylim(0, w); ax.set_zlim(-10, w - 10); ax.view_init(25, -130); ax.set_title("corner3_45 (part coords)")
    for n, pl in enumerate(places):
        ax2 = fig.add_subplot(1, 1 + len(places), 2 + n)
        ax2.add_patch(plt.Rectangle((BOARD["x"][0], BOARD["y"][0]), BOARD["x"][1] - BOARD["x"][0],
                                    BOARD["y"][1] - BOARD["y"][0], fill=False, color="#999"))
        ax2.add_patch(plt.Rectangle((BOARD["x"][0], BOARD["wall_y"][0]), BOARD["x"][1] - BOARD["x"][0],
                                    BOARD["wall_y"][1] - BOARD["wall_y"][0], color="#bbb"))
        ax2.text(0, 148, "pegboard back wall", ha="center", fontsize=8)
        for i in range(NCOL):
            for j in range(NROW):
                if j not in MISSING_ROWS:
                    ax2.add_patch(plt.Circle((X0 + i * PX, Y0 + j * PY), HOLE_D / 2, fill=False, color="#36c", lw=0.8))
        to_board = lambda x, y: pl["center"] + (x - d / 2) * ex + (y - w / 2) * ey
        outline = np.array([to_board(*p) for p in [(0, 0), (d, 0), (d, w), (0, w), (0, 0)]])
        ax2.plot(*outline.T, color="#333" if pl["ok"] else "#c33", lw=1.5, ls="-" if pl["ok"] else "--")
        for (x0, y0), (x1, y1) in [((d - t, 0), (d - t, w)), ((0, w - t), (d, w - t))]:
            seg = np.array([to_board(x0, y0), to_board(x1, y1)])
            ax2.plot(*seg.T, color="#c80", lw=3)
        for k, (x, y) in enumerate(pins):
            p = to_board(x, y)
            ax2.add_patch(plt.Circle(p, C_PIN["d"] / 2, color="#c33"))
        ax2.plot(*pl["center"], "kx")
        ax2.annotate("robot", (0, -152), (0, -170), ha="center", arrowprops=dict(arrowstyle="->"))
        ax2.set_aspect("equal"); ax2.set_xlim(-155, 155); ax2.set_ylim(-175, 160)
        state = f"OK, wall gap {pl['wall_gap']:.1f} mm" if pl["ok"] else "NO: " + ("; ".join(pl["why"]).replace("핀 구멍 없음", "no hole").replace("타공판 밖/뒷벽에 걸림", "off board"))
        ax2.set_title(f"shift {pl['shift']:+d} row (center y {pl['center'][1]:.1f}): {state}", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "preview_corner3_45.png"), dpi=100); plt.close(fig)


def write_stl(m, path):
    m.export(path)


if __name__ == "__main__":
    t9 = build_tplate()
    write_stl(t9, os.path.join(OUT, "t_plate_8x3.stl")); write_3mf(t9, os.path.join(OUT, "t_plate_8x3.3mf"), "t_plate_8x3", (0, 0, 0))
    report(t9, "t_plate_8x3", {"base_mm": [TP_L, TP_W, TP_T], "web_thickness_mm": TP_TW, "height_mm": TP_H,
                                     "pins_xy_mm": TP_PINS, "pin": TP_PIN, "origin": "바닥판 밑면 가운데",
                                     "seams": "세로판 양쪽 밑동 필릿 2줄, 각 길이 L", "pin_holes": "네 모서리"})
    preview_t8x3(t9)
    c3 = build_corner3_45()
    pins, *_ = corner_layout()
    write_stl(c3, os.path.join(OUT, "corner3_45.stl")); write_3mf(c3, os.path.join(OUT, "corner3_45.3mf"), "corner3_45", (0, 0, 0))
    report(c3, "corner3_45", {"angle_deg": C_ANGLE, "pins_part_xy_mm": [[round(x, 3), round(y, 3)] for x, y in pins],
                              "thickness_mm": C_THICK, "outer_mm": [c_dims()[k] for k in ("depth_mm", "width_mm", "height_mm")],
                              "pins_board_col_row": C_GRID, "center_hole_col_row": C_CENTER, "pin": C_PIN,
                              "placements": [{"shift_rows": p["shift"], "ok": p["ok"], "why": p["why"],
                                              "pin_holes_col_row": p["holes"], "back_wall_gap_mm": round(p["wall_gap"], 1)}
                                             for p in corner_placements()],
                              "origin": "weldbot/corner3.py 와 같음(바깥 최소 꼭짓점, x 깊이·y 폭·z 높이)"})
    preview_corner3_45(c3)
