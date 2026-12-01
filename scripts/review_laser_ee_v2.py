"""Load the actual v2 assembly STL in MuJoCo for visual review.

This is a fixed visual fixture, not a collision or load validation model.
Run: python scripts/review_laser_ee_v2.py
"""
from pathlib import Path
import json
import struct
import zlib

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "hardware/laser_ee_v2/mujoco_review"


def png(path, pixels):
    h, w, _ = pixels.shape
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))
    raw = b"".join(b"\x00" + row.tobytes() for row in pixels)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    xml = '''<mujoco model="v2_visual_review">
  <compiler angle="degree"/>
  <visual><global offwidth="1000" offheight="760"/><map znear="0.001"/></visual>
  <asset><mesh name="assembly" file="../90_preview_do_not_print.stl" scale="0.001 0.001 0.001"/></asset>
  <worldbody>
    <light pos="0.1 -0.2 0.3" diffuse="0.8 0.8 0.8"/>
    <geom name="actual_v2_assembly" type="mesh" mesh="assembly" rgba="0.7 0.73 0.78 1" contype="0" conaffinity="0"/>
    <site name="laser_front" pos="0.0975 -0.0015 0" size="0.0015" rgba="1 0.15 0.05 1"/>
    <geom name="beam_reference_20mm" type="capsule" fromto="0.0975 -0.0015 0 0.11368034 0.01025571 0" size="0.00035" rgba="1 0.1 0.05 1" contype="0" conaffinity="0"/>
  </worldbody>
</mujoco>'''
    path = OUT / "scene.xml"
    path.write_text(xml, encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for _ in range(100):
        mujoco.mj_step(m, d)
    with mujoco.Renderer(m, height=760, width=1000) as renderer:
        for name, az, el in [("side", 90, -89), ("oblique", 135, -30), ("front", 0, -15)]:
            camera = mujoco.MjvCamera()
            camera.lookat[:] = [0.045, -0.01, 0]
            camera.distance = 0.25
            camera.azimuth, camera.elevation = az, el
            renderer.update_scene(d, camera=camera)
            png(OUT / f"{name}.png", renderer.render())
    report = {
        "mujoco_version": mujoco.__version__,
        "source": "90_preview_do_not_print.stl",
        "scale_mm_to_m": 0.001,
        "mesh_vertices": int(m.nmeshvert),
        "mesh_faces": int(m.nmeshface),
        "steps": 100,
        "finite_geom_positions": bool(np.isfinite(d.geom_xpos).all()),
        "laser_front_m": d.site_xpos[m.site("laser_front").id].tolist(),
        "scope": "Actual assembly mesh import and three-view rendering only. Fixed fixture; collisions disabled. Does not validate articulation, strength, camera visibility or robot reach.",
    }
    (OUT / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
