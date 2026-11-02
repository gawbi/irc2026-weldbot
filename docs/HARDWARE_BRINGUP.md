# 실기 투입 가이드 (7축 SO-ARM101 WeldBot)

> 대상: 실물 팔을 처음 연결하는 팀원. 순서대로 하면 **시뮬에서 검증된 계획만 실물로 움직이는** 상태가 된다.
> 모든 명령은 프로젝트 루트(`~/project/IRC2026`)에서 `.venv` 활성화 후 실행.

## 0. 준비물
| 항목 | 내용 |
|---|---|
| 서보 | Feetech STS3215 × 7 (12 V), ID 1~7 |
| 버스 | Feetech USB-TTL 보드(1 Mbps), 12 V 5 A 이상 전원 |
| 토치(모의) | 그리퍼에 물리는 135 mm 막대 + 끝단 LED/레이저 포인터. **축이 wrist_roll 축과 일치**해야 함(3D 프린트 홀더 권장) |
| 카메라 | USB 웹캠 1대, 테이블 위 0.7 m 이상 높이에서 아래로 |
| 마커 | ArUco DICT_4X4_50 ID 0~3, 한 변 5 cm, 테이블 좌표 (0.15,±0.12), (0.40,±0.12) m |

## 1. 서보 ID 설정 (서보마다 1회)
서보를 **하나씩만** 버스에 연결하고:
```bash
python scripts/setup_arm.py scan                 # 공장 출하 ID 는 보통 1
python scripts/setup_arm.py set-id --old 1 --new 5   # 예: wrist_yaw = 5
```
ID 규약: 1 shoulder_pan · 2 shoulder_lift · 3 elbow_flex · 4 wrist_flex · **5 wrist_yaw(추가 축)** · 6 wrist_roll · 7 gripper.
조립 후 `python scripts/setup_arm.py scan` → `누락: 없음` 확인.

## 2. 영점·방향 캘리브레이션
1. `python scripts/setup_arm.py zero` → 토크가 풀리면 팔을 **URDF q=0 자세**(상완이 뒤로 수평, 전완이 앞으로 접힘, 손목 일자, 그리퍼 닫힘)로 맞추고 Enter. → `config/arm_calibration.json` 의 `zero_tick` 저장.
2. 관절마다 방향 확인:
   ```bash
   python scripts/setup_arm.py jog --joint shoulder_lift --deg 10
   ```
   URDF 기준 +방향: shoulder_pan = 위에서 볼 때 반시계, shoulder_lift/elbow_flex/wrist_flex = **축이 −y** 이므로 +q 가 '팔이 내려가는/앞으로 숙이는' 쪽, wrist_yaw = 손목 기준 반시계, wrist_roll = 토치 축 기준 오른손 회전.
   반대로 움직이면 `config/arm_calibration.json` 해당 관절 `"sign": -1`.
3. `python scripts/setup_arm.py read` 로 시뮬 자세와 비교(웹 UI 의 실기/시뮬 고스트가 겹쳐야 함).

## 0. SO-102(로보시지) 플러그인과의 관계 — https://github.com/roboseasy/so-102
- **같은 로봇**: SO-102 의 `soarm101_7dof_description/urdf/soarm101_7dof.urdf` 는 우리 URDF 와 메시 경로 말고는 완전히 같다(diff 확인). 관절 이름·순서와 모터 ID(1 shoulder_pan … 5 wrist_yaw, 6 wrist_roll, 7 gripper)도 같다.
- SO-102 는 LeRobot v0.6.0 플러그인(`so102_follower`/`so102_leader`): 리더–팔로워 텔레오퍼레이션, `lerobot-calibrate`, USB 포트 고정(udev). 저장소 스스로 "가상 버스 검증 완료, 실장비 구동 검증 대기".
- **포트**: SO-102 기본 연결은 리더 `/dev/ttyACM0`, 팔로워 `/dev/ttyACM1`. 우리 서버는 `/dev/so102_follower`(→ `/dev/weldbot_arm`, `/dev/so101_follower_1`) 별칭을 먼저 쓰고, 별칭이 없는데 시리얼 장치가 여러 개면 **고르지 않고 거부**한다(전에는 첫 장치 = 리더암에 연결될 수 있었음). SO-102 `docs/2. ports.md` 대로 udev 별칭을 만들면 그대로 인식된다.
- **캘리브레이션 순서**: `lerobot-calibrate`(SO-102)는 서보 EEPROM 의 Homing_Offset 을 다시 써서 Present_Position 원값이 바뀐다. SO-102 캘리브레이션을 하면 그 **뒤에** 우리 영점(`config/arm_calibration.json` zero_tick·sign, `scripts/setup_arm.py`)과 기구 보정(`kincal_real.py`)을 해야 한다. 순서가 바뀌면 우리 영점이 틀어진다.
- **리더암 텔레오퍼레이션**: 학습 데이터(ACT 시연) 수집에는 쓸 수 있지만, 대회 시연 중에는 리모컨·텔레옵 금지(규정) — 시연은 자율 모드로.

## 2-1. 서보 강성 식별 (권장, 3분)
```bash
python scripts/sysid_servo.py --bus feetech
```
작업공간 안 정지 자세 8곳을 천천히 돌며 처짐을 재 `config/servo_id.json`(관절별 실효 강성)을 만든다. 이후 드라이버가 자동으로 사용(중력 보상 정확도↑). 가상 서보 검증에서 강성 오차 −8~+3%, 외부 루프 없이도 비드 편차 2.57→0.35 mm (E22).

## 2-2. 기어 유격(백래시) 측정 (권장, 2분)
```bash
python scripts/measure_backlash.py --bus feetech
```
관절마다 ±1.5° 삼각파(1°/s)를 주고 명령↔엔코더 이력 폭을 잰 뒤, 같은 절차를 유격 0 디지털 트윈에서 돌린 폭을 빼서 유격을 추정 → `config/backlash.json`. 서버의 계획 검증 시뮬이 이 값을 넣고 돌린다(`sim_backlash_deg`). 시뮬 분석(E56): 유격 1° 까지는 외부 적분 루프 덕에 평균 증착 오차 ≤0.6 mm, 2° 이상이면 반원 p95 4 mm → 서보 교체 검토. **외부 적분 이득(ki=3)을 올리지 말 것**(ki=15 발산).

## 2-3. 기구학 캘리브레이션 (권장, 5분, 카메라 설치 후)
```bash
python scripts/kincal_real.py --bus feetech
```
토치 위 깃발에 ArUco ID 10(25 mm)을 붙이고, 상단 카메라가 보는 자세 20여 곳에서 토치 마커를 측정해 관절 영점 잔여 오차 + 토치 장착 위치·각을 추정 → `config/tool_calibration.json`(드라이버·장면이 자동 반영). 시뮬 검증(E54): 토치 끝 오차 7~27 mm → 0.6~1.1 mm.

## 2-4. 용접봉/토치 선택 (봉을 바꿀 때마다)
- 프로파일: `config/tools.json`(모의 토치 135 mm, 소형 MIG 150, 피복봉 Ø2.6 170 / Ø3.2 200 / Ø4.0 240, TIG 필러 180 mm — 길이 = 그리퍼 원점(손목 롤 축 위)에서 봉 끝까지). 새 봉은 **UI `계획·검증` 탭의 '새 용접봉 등록(실측)'**(또는 `POST /api/tools/add {name, label, type: smaw|tig|mig, length_mm, diameter_mm}`)으로 등록 — 길이는 그리퍼 원점(손목 롤 축 위, 그리퍼 서보 쪽 원통 중심)에서 봉 끝까지 자로 잰 값. 종류·지름으로 기본 공정 조건이 자동(피복봉: 후진법 15°, 아크 길이≈지름×1.1), 질량은 강봉+피복 근사, 길이에 따라 권장/경고 표시.
- 장착 후 웹 UI `계획·검증` 탭의 **용접봉/토치** 선택(또는 `POST /api/tool {"name": ...}`, ROS `/weldbot/set_tool`). IK·충돌·시뮬 검증·중력 보상이 즉시 새 치수로 바뀌고 이전 계획은 무효가 된다. **재학습 불필요**(계획기 경로). ACT 정책을 쓸 경우에만 `TOOL=<이름> scripts/retrain_for_tool.sh`(약 40분, 자동).
- 봉마다 장착 오차 보정(권장): 그 봉을 단 상태로 `python scripts/kincal_real.py --bus feetech --tool <이름>` (생략 시 웹 UI 에서 선택한 활성 공구) → `config/tool_calibration_<이름>.json`.
- **봉 길이 권장(E60): 그리퍼 원점 기준 ≤ 170 mm(집게 밖 돌출 약 70~80 mm 이하)**. 200 mm 이상을 쓰려면 **로봇 받침대**로 봉이 길어진 만큼 올린다(E68: 200 mm 봉은 받침 60~90 mm 에서 85~89/90, 240 mm 는 90 mm 에서 66/90) — 받침을 쓰면 `config/robot_mount.json` 에 `{"base_raise_m": 0.06}` 처럼 같은 높이를 적고 서버를 재시작(장면·계획·검증이 자동 반영). 짧은 공구(≤170 mm)에는 받침을 쓰지 않는다(오히려 낮은 곳에 못 닿음).

## 2-5. 손목 카메라 장착·손-눈 보정
- 장착 위치: **그리퍼 모터 아래의 구멍 2개**(그리퍼 몸체 `Wrist_Roll_Follower_SO101` 의 모터 끝면, Ø3.2 mm 2개·간격 8.1 mm, 안쪽에 M3 육각 너트 홈). 그림 `docs/figures/gripper_motor_holes.png`(빨강 점).
- 마운트: **공식 SO-101 "Hex-Nut Recess" 32×32 UVC 카메라 마운트**(TheRobotStudio, Apache-2.0) — 이 구멍 쌍에 맞게 만든 부품(구멍 위치를 메시로 대조: 두 구멍 모두 동축). 파일·부품표·조립 순서는 `hardware/wrist_cam_mount/README.md`.
  - 그리퍼 쪽: 그리퍼 모터(6번)를 잠시 떼고 M3 육각 너트 2개를 홈에 넣은 뒤 모터를 다시 달고, 마운트를 **M3×8 나사 2개**로 고정.
  - 카메라: 공식 문서 권장 **Innomaker U20CAM-1080P(-S1)**(32×32 mm UVC, 1/3" 센서, MJPG 1080p/720p 30 fps, M12 f2.8 렌즈, 대각 130°·가로 103°). Seeed SO-ARM101 Pro 키트의 '32×32 USB 카메라'도 같은 계열로 보임(모델명 미표기).
  - **카메라 나사 주의**: 이 기판의 M2 구멍(Ø2.1~2.2)은 **28 × 28 mm** 간격(같은 계열 U20CAM-9281M 공식 도면 28.00 mm, 사진 실측 27.8~27.9 mm)인데, 공식 마운트 STL 의 카메라 판 구멍은 **27 × 27 mm**(직접 측정) — 구멍마다 0.5 mm 어긋나 그대로는 4개가 다 안 들어간다. → **`hardware/wrist_cam_mount/wrist_cam_mount_p28(main).stl`(판 구멍만 28 mm 로 옮긴 변형)을 출력**. 다른 기판이면 구멍 간격을 재서 `python scripts/make_wrist_cam_mount.py --pitch <mm>`(또는 `--pitch-x/--pitch-y`). 나사: M2 자가 태핑 4개(서보 동봉, 판 약 4 mm + 기판 1.6 mm → M2×6).
  - 시뮬 배치는 공식 시뮬(`so101_new_calib_camera.xml`)의 값을 같은 그리퍼 메시 기준으로 옮긴 것: 렌즈가 롤 축 위 약 62 mm, 토치 쪽으로 25° 내려다봄, 토치 끝이 광축에서 1~6°(봉 135~200 mm). 작업 영역 30 계획(E62d): 충돌 0, 용접점 가시 100 %, 앞쪽 99 %.
  - 이 링크는 **손목 롤과 함께 돈다** — 카메라도 토치 축을 중심으로 돈다(토치 끝은 롤 축 위라 항상 화면 중앙 근처).
- 장치 지정: `export WELDBOT_WRIST_CAMERA=/dev/videoN`(상단 카메라와 다른 번호).
- **렌즈 보정(손-눈 보정보다 먼저)**: 광각(대각 130°) 렌즈라 왜곡이 크다. `python scripts/wrist_intrinsics.py --make-board` → `docs/figures/charuco_board.png` 를 100 % 배율로 인쇄(한 칸 길이 측정) → `python scripts/wrist_intrinsics.py --device /dev/videoN --square-mm <측정값> --apply` — 보드를 화면 곳곳, **특히 네 모서리까지** 기울여 비춘다(25장 자동 수집). 결과 `config/wrist_camera_intrinsics.json`, 이후 모든 실물 손목 영상은 들어오는 즉시 트윈과 같은 핀홀로 왜곡 보정된다. 합성 시험: 중심 250 px 안 재투영 0.3 px, 보드를 비추지 않은 맨 모서리는 15 px — 모서리까지 비출 것. 서버는 렌즈 보정·손-눈 보정 둘 다 있어야 실물 손목 스캔을 허용.
- 손-눈 보정: `python scripts/handeye_real.py --bus feetech --device /dev/videoN` — 테이블 ArUco 가 보이는 20 자세를 저속으로 돌며 촬영 → `config/wrist_camera_calibration.json`. 시뮬 검증(E63): 제작 오차 3.9 mm·2.7° → 0.5 mm·0.14°. MockBus 리허설: 0.78 mm·0.18°.
- **손-눈 보정은 필수**(E72): 보정 없이 설계 장착값을 쓰면 장착 오차 3.9 mm·2.7° 에서 용접선 위치 오차 평균 8 mm·최대 18 mm, 보정 후 0.7 mm. 정합 점수로는 구별되지 않으므로 서버가 실물 손목 스캔을 보정 파일이 없으면 거부(409)한다(시험용 해제: `WELDBOT_ALLOW_UNCALIBRATED_WRIST=1`). 마운트를 풀었다 다시 달면 보정도 다시(보정 파일에 장착 링크가 기록되고, 장착 링크가 바뀌면 옛 보정은 무효).
- 실물 영상 분할 문턱: 서버를 `WELDBOT_DEBUG_DIR=logs/wrist` 로 띄우고 손목 스캔 1회 → `python scripts/wrist_seg_check.py logs/wrist/wrist_<t>` → 색 차이·밝기 문턱 15 조합의 정합 점수와 겹침 그림(`_seg.png`: 초록 = 관측 마스크, 빨강 = 정합 CAD 윤곽). 그림이 맞으면 `--apply` 로 `config/wrist_camera.json` 의 `segmentation` 에 기록 → 서버 재시작. 상위 해 위치 퍼짐이 2 mm 를 넘으면 문턱보다 조명·노출을 먼저 고친다.
- 사용: UI `손목 스캔` 또는 에이전트 `detect_seams(source=wrist)` — 로봇이 스캔 자세로 이동 → 이음 종류(VLM + 모델 정합 판별, 16/16) → 위치(모델 정합, 평균 0.73 mm) → 트윈 동기화.
- **손목 카메라만 있는 구성**: `export WELDBOT_SCAN=wrist` → 자율 모드가 임무 사이에 팔을 지그 위 감시 자세에 두고 손목 영상으로 새 공작물을 감지, 임무마다 계획 전에 반드시 손목 스캔(서버가 보장), 공작물을 확인하지 못하면 용접하지 않는다(E67). 감시 중에는 팔이 지그 위에 머무므로 공작물을 놓을 때 손이 닿지 않게 지그 앞쪽에서 놓는다.

## 3. 카메라 캘리브레이션
1. **설치 위치**: 상단 카메라를 공작물 위 약 55 cm, **필릿 수직판보다 로봇 쪽**에 둔다(루트가 보여야 함. 판 뒤쪽이면 루트가 가려져 약 3.6 mm 오차, E51).
   노출·초점은 **수동 고정**(자동 노출은 금속 반사로 과노출 → 오검출, E49).
2. 테이블에 ArUco 마커 4장(DICT_4X4_50 ID 0~3, 한 변 5 cm, 흰 여백 포함 인쇄)을 (0.15, −0.12), (0.15, 0.12), (0.40, −0.12), (0.40, 0.12) m 에 **평평하게** 붙인다(방향은 아무거나 — 자동 추정).
3. `python scripts/calibrate_camera.py --device /dev/video0 --K '<체커보드로 구한 3x3>'` (K 를 모르면 `--hfov` 로 근사) → `config/camera_calibration.json`.
   재투영 오차 < 1 px 이면 정상(시뮬 검증 0.22 px, 위치 1.04 mm·회전 0.15°).
4. 이후에는 **스캔할 때마다 같은 영상의 마커로 외부보정을 자동 재추정**한다(카메라가 1 cm·2.5° 밀려도 횡오차 1 mm 내, E49b/E51).
   스캔 결과 `info.extrinsics`(재추정 이동량), `info.image_quality.warnings`(잡음·과노출·흐림)를 확인.
5. 경사 카메라가 없으면 이음 종류는 지정한 공작물 종류(`/api/workpiece`)를 따르고 위치만 영상에서 구한다.

## 3-1. 자동 사전 점검 (연결 직후 매번, 30초)
```bash
python scripts/preflight.py --bus feetech          # 하드웨어 없이 리허설: --bus mock
```
서보 7개 응답 → 전압 11~13 V·온도 < 55 °C → 위치 판독·소프트 리밋 → **관절별 +3° 저속 조그로 방향(sign) 확인** → 비상정지/해제.
하나라도 FAIL 이면 결과(`experiments/preflight_feetech.json`)의 항목부터 해결. 조그 방향이 반대면 `config/arm_calibration.json` 의 해당 관절 `sign` 을 뒤집는다.

## 4. 실기 연결 → 시뮬 우선 게이트
1. 서버 실행 후 웹 UI(`http://<thor>:8765`) 또는 API:
   ```bash
   curl -X POST localhost:8765/api/real/connect -H 'Content-Type: application/json' -d '{"bus":"feetech"}'
   # LeRobot 모터 버스를 쓰려면 {"bus":"lerobot"}, 하드웨어 없이 리허설은 {"bus":"mock"}
   ```
   연결 시 현재 자세를 목표로 먼저 쓰고 토크 ON(튐 방지), P=16/D=32/I=0/Acc=254(LeRobot SO-101 값).
2. `POST /api/home?target=real` 로 홈 자세.
3. `POST /api/scan?source=camera` → `POST /api/plan` → 리포트 `sim_verified: true` 확인 → `POST /api/execute {"target":"sim"}` 로 화면에서 미리 보기 → `{"target":"real"}`.
   - **시뮬 검증 미통과 계획은 서버가 실기 실행을 거부(403)**. 실기 자세가 계획 시작과 0.10 rad 이상 다르거나 위치 판독이 NaN 이면 거부(409).
   - `target:"real"` 은 그 계획을 아직 시뮬로 재생하지 않았으면 **서버가 먼저 시뮬 미리보기를 재생한 뒤 실기를 자동 시작**한다.
4. **첫 실물 실행은 저속으로**: `{"plan_id":…, "target":"real", "speed":0.25}` → 0.5 → 1.0 순서(웹 UI 실기 속도 선택, 기본 50%).
   경로·아크 구간은 같고 시간축만 늘어난다(관절 속도·가속 ↓). 매 단계 `/api/inspect` 로 비드 판정 확인.

## 5. 안전
- `POST /api/stop` = 즉시 정지(현재 위치 유지, 토크 유지해 낙하 방지). 해제는 `/api/real/reset_estop`.
- 드라이버 안전장치: 소프트 리밋(URDF 한계 −2°), 스텝당 이동량 제한(관절당 2.4 rad/s), 위치 판독 NaN 무시·연속 10회 실패 시 비상정지, 통신 오류 시 실기 실행 중단 + 비상정지.
- 비상정지 중에는 홈 이동 거부, 실행 중에는 비상정지 해제·실기 재연결 거부(급동작 방지). 해제 시 실측 자세로 재동기화.
- 처짐 보상: 중력 feed-forward + 엔코더 외부 적분 루프(ki=3). 시뮬(E7)·가상 서보(E10)에서 서보 강성 ±25% 불일치에도 비드 편차 0.3 mm대.

## 6. ROS 2 (선택)
```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ros2 launch weldbot_ros weldbot.launch.py server:=http://127.0.0.1:8765 rviz:=true
ros2 service call /weldbot/scan std_srvs/srv/Trigger
ros2 topic pub --once /weldbot/instruction std_msgs/msg/String "{data: 'T 필릿 지그재그로 용접해줘'}"
```

## 7. 문제 해결
| 증상 | 원인/조치 |
|---|---|
| `응답 없는 서보 ID` | 전원·데이지체인 케이블, ID 중복(scan) |
| 토크 ON 순간 튐 | 캘리브 zero/sign 오류 → `read` 로 시뮬과 비교 |
| 팔이 처져 비드가 아래로 | outer_ki 확인(기본 3), 전원 전압 강하(서보 토크 10~15 % 감소) |
| 진동 | P 계수 낮추기(16→12), outer_ki ≤ 5 (E7: 10 에서 진동) |
| 카메라 검출 실패 | 마커가 화면 경계에 걸림 → 카메라를 더 높게 |
