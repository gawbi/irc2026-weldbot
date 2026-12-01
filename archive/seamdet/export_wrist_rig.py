"""손목 카메라 시점의 그리퍼·토치(실물 장착 그대로)를 카메라 좌표계로 내보낸다 → seamdet/assets/wrist_rig/.

합성 장면에서 '손목 카메라 화면 아래쪽을 가리는 보라색 그리퍼 + 토치'를 실제 배치대로 재현하려고(10-28).
카메라 좌표계 = MuJoCo 카메라(x 오른쪽, y 위, 시선 -z). 그리퍼 시각 메쉬(group 1)만 — 충돌용 사본·카메라 브래킷은 제외.

  python -m seamdet.export_wrist_rig          # weldbot 모델에서 한 번 실행(Windows/Thor 어디서나)
"""
import json
import os
import struct
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from weldbot.scene import HOME_Q, build_model  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "wrist_rig")


def write_stl(path, V, F):
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(F)))
        rec = np.zeros(len(F), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        rec["n"], rec["v"] = n, tri
        f.write(rec.tobytes())


def main():
    m = build_model(save=False)
    d = mujoco.MjData(m)
    d.qpos[:7] = HOME_Q
    mujoco.mj_forward(m, d)
    cid = m.camera("wrist_cam_real").id
    Rc, pc = d.cam_xmat[cid].reshape(3, 3), d.cam_xpos[cid]
    to_cam = lambda P: (np.asarray(P) - pc) @ Rc                              # 월드 → 카메라
    os.makedirs(OUT, exist_ok=True)
    gb = m.body("gripper_link").id
    sub = {gb} | {b for b in range(m.nbody) if m.body_parentid[b] == gb}
    meshes = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] in sub and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[g] == 1:
            mi = m.geom_dataid[g]
            V = m.mesh_vert[m.mesh_vertadr[mi]:m.mesh_vertadr[mi] + m.mesh_vertnum[mi]]
            F = m.mesh_face[m.mesh_faceadr[mi]:m.mesh_faceadr[mi] + m.mesh_facenum[mi]]
            Vw = d.geom_xpos[g] + V @ d.geom_xmat[g].reshape(3, 3).T
            name = f"{m.body(m.geom_bodyid[g]).name}_{g}.stl"
            write_stl(os.path.join(OUT, name), to_cam(Vw).astype(np.float32), F)
            meshes.append(name)
    torch = {}
    for nm in ("torch_body", "torch_nozzle"):
        g = m.geom(nm).id
        torch[nm] = {"type": int(m.geom_type[g]), "size": m.geom_size[g].tolist(),
                     "pos": to_cam(d.geom_xpos[g]).tolist(), "mat": (Rc.T @ d.geom_xmat[g].reshape(3, 3)).tolist()}
    # 토치 끝 = 노즐 축 양 끝 중 몸통에서 먼 쪽, 축 = 몸통 → 끝
    nz, bd = d.geom_xpos[m.geom("torch_nozzle").id], d.geom_xpos[m.geom("torch_body").id]
    ax = d.geom_xmat[m.geom("torch_nozzle").id].reshape(3, 3)[:, 2] * m.geom_size[m.geom("torch_nozzle").id][1]
    tip = max((nz + ax, nz - ax), key=lambda p: np.linalg.norm(p - bd))
    rig = {"meshes": meshes, "torch": torch, "tip": to_cam(tip).tolist(),
           "axis": (Rc.T @ ((tip - bd) / np.linalg.norm(tip - bd))).tolist(), "fovy": float(m.cam_fovy[cid])}
    json.dump(rig, open(os.path.join(OUT, "rig.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in rig.items() if k != "torch"}, indent=1))


if __name__ == "__main__":
    main()
