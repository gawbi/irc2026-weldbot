# 손목 카메라 마운트 (그리퍼 모터 아래 구멍 2개)

| 파일 | 내용 |
|---|---|
| `SO-ARM101_camera_wrist_mount.stl` (= `wrist_camera_mount_so101_v1.stl`) | 공식 SO-101 Hex-Nut Recess 32×32 UVC 마운트 원본 — 카메라 구멍 27 × 27 mm |
| `wrist_cam_mount_p28(main).stl` | 위 파일에서 카메라 판 구멍만 28 × 28 mm 로 옮긴 변형(`scripts/make_wrist_cam_mount.py --pitch 28`) |
| `wrist_camera_so101_v1.stl` | 32×32 카메라 모듈 형상(시뮬 충돌 검사용) |
| `wrist_roll_follower_so101_v1.stl`, `so101_new_calib*.xml`, `README_official.md` | 배치 대조용 공식 파일 |
| `official_mount_in_gripper_link.json` | 우리 모델 gripper_link 좌표의 마운트·카메라 변환(공식 시뮬 배치를 같은 그리퍼 메시 기준으로 옮김) |

출처: https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module ,
`Simulation/SO101/` — TheRobotStudio SO-ARM100, Apache License 2.0. 변형 파일(`wrist_cam_mount_p*.stl`)은 원본을 수정한 것.

## 부품
- 3D 프린트 마운트 1개(원본 권장: STL 방향 그대로, 트리 서포트, 채움 40 %)
- M3×8 나사 2개 + M3 육각 너트 2개(그리퍼 쪽)
- M2 자가 태핑 나사 4개(카메라 기판, 서보 동봉 나사; 판 약 4 mm + 기판 1.6 mm → M2×6)
- 32×32 mm USB(UVC) 카메라 모듈 — 공식 권장 **Innomaker U20CAM-1080P(-S1)**(M12 f2.8, 대각 130°). 이 기판의 M2 구멍(Ø2.1~2.2)은 **28 × 28 mm** 간격이라 **`wrist_cam_mount_p28(main).stl` 을 출력**(원본 STL 은 27 mm 라 구멍마다 0.5 mm 어긋남). 다른 기판이면 구멍 간격을 재서 `make_wrist_cam_mount.py --pitch-x X --pitch-y Y`.
  판 폭 35 mm 라 구멍 간격은 최대 약 30 mm(38×38 기판은 커뮤니티 마운트 ANHOYA/SO-ARM101_CAM_holder_38X38mm 참고).

## 조립
1. 그리퍼 모터(6번)를 뗀다(움직이는 턱은 달아둬도 됨).
2. 그리퍼 몸체의 육각 홈 2개에 M3 너트를 넣고 모터를 다시 단다.
3. 마운트를 M3×8 나사 2개로 고정.
4. 카메라 기판을 M2 나사 4개로 고정(렌즈가 Ø21 mm 구멍으로).
5. USB 케이블은 손목 롤 회전(±150° 이상)에 걸리지 않게 여유를 두고 묶는다 — 이 마운트는 그리퍼와 함께 돈다.
6. `scripts/wrist_intrinsics.py` 로 렌즈 왜곡 보정 → `scripts/handeye_real.py` 로 손-눈 보정(둘 다 필수, `docs/HARDWARE_BRINGUP.md` 2-5).
