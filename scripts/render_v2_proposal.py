"""Five consistent views of a short mock nozzle proposal on the actual v2 STL."""
from pathlib import Path
import struct
import json
import numpy as np
import mujoco
from review_laser_ee_v2 import png

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'hardware/laser_ee_v2/proposal_views'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    a = np.array([np.cos(np.deg2rad(36)), np.sin(np.deg2rad(36)), 0])
    u = np.array([-a[1], a[0], 0])
    v = np.array([0, 0, 1])
    origin = np.array([.0975, -.0015, 0])
    # Hollow sleeve: 4 mm overlap, 10 mm forward extension, 6 mm clear bore.
    profile = [(-.004, .008), (.002, .008), (.010, .0055), (.010, .003), (-.004, .003)]
    rings = [[origin + t*a + r*(np.cos(q)*u + np.sin(q)*v)
              for q in np.linspace(0, 2*np.pi, 97)[:-1]] for t, r in profile]
    faces = []
    for i in range(len(rings)):
        k = (i+1) % len(rings)
        for j in range(96):
            n = (j+1) % 96
            faces.extend([[rings[i][j], rings[i][n], rings[k][n]], [rings[i][j], rings[k][n], rings[k][j]]])
    with (OUT / 'mock_nozzle_concept.stl').open('wb') as f:
        f.write(b'Visual concept only'.ljust(80, b'\0'))
        f.write(struct.pack('<I', len(faces)))
        for tri in np.array(faces):
            normal = np.cross(tri[1]-tri[0], tri[2]-tri[0])
            normal /= np.linalg.norm(normal)
            f.write(struct.pack('<12fH', *normal, *tri.flatten(), 0))
    target = np.array([.045, -.012, .02])
    views = [('top', [0,0,1], [0,1,0]), ('front', [1,0,0], [0,0,1]),
             ('right', [0,-1,0], [0,0,1]), ('left', [0,1,0], [0,0,1]),
             ('bottom', [0,0,-1], [0,-1,0])]
    cameras = []
    for name, direction, up in views:
        z = np.array(direction, float)
        x = np.cross(up, z); x /= np.linalg.norm(x)
        y = np.cross(z, x)
        fmt = lambda value: ' '.join(map(str, value))
        cameras.append(f'<camera name="{name}" pos="{fmt(target+.4*z)}" xyaxes="{fmt(x)} {fmt(y)}" projection="orthographic" fovy="0.19"/>')
    xml = '''<mujoco model="v2_nozzle_concept">
    <visual><global offwidth="1100" offheight="1000"/><headlight ambient="0.5 0.5 0.5" diffuse="0.7 0.7 0.7"/></visual>
    <asset>
      <texture type="skybox" builtin="flat" rgb1="0.94 0.95 0.97" rgb2="0.94 0.95 0.97" width="32" height="192"/>
      <mesh name="assembly" file="../90_preview_do_not_print.stl" scale=".001 .001 .001"/>
      <mesh name="nozzle" file="mock_nozzle_concept.stl"/>
    </asset><worldbody>
    <geom type="mesh" mesh="assembly" rgba=".49 .53 .59 1" contype="0" conaffinity="0"/>
    <geom type="mesh" mesh="nozzle" rgba=".8 .39 .16 1" contype="0" conaffinity="0"/>
    ''' + ''.join(cameras) + '</worldbody></mujoco>'
    (OUT / 'scene.xml').write_text(xml, encoding='utf-8')
    m = mujoco.MjModel.from_xml_path(str(OUT / 'scene.xml'))
    d = mujoco.MjData(m); mujoco.mj_forward(m,d)
    with mujoco.Renderer(m, height=1000, width=1100) as renderer:
        for name, _, _ in views:
            renderer.update_scene(d, camera=name)
            png(OUT / f'{name}.png', renderer.render())
    (OUT / 'README.md').write_text('''# v2 모의 노즐 외형 제안

기존 조립 STL에 구리색 짧은 중공 모의 노즐만 추가한 MuJoCo 렌더링입니다.
버튼 레버와 카메라 등 기존 구조는 유지했습니다. 치수·체결·간섭 검증 전의 외형 제안입니다.
노즐 가정: 앞쪽 돌출 10 mm, 뒤쪽 겹침 4 mm, 내경 6 mm. 실제 장착부 설계는 별도입니다.
정면은 그리퍼 +X에서 손목을 보는 방향, 상단은 +Z, 우측은 -Y, 좌측은 +Y, 하단은 -Z입니다.
모든 뷰는 동일 모델의 정투영입니다. 이미지 생성 도구가 차단되어 코드 기반 MuJoCo 렌더링으로 생성했습니다.
실행: `python scripts/render_v2_proposal.py`
''', encoding='utf-8')
    print(OUT)


if __name__ == '__main__':
    main()

