# 현재 상태와 재시작 방법 (2026-11-02)

- 사용자 요청으로 Flask(5000)와 백엔드(8765)를 종료했다. 실물 팔은 구동하지 않는다.
- 모델: `/home/hsgawbi/Downloads/ACT_sim_xyz_smoke_model_20261101` 및 같은 이름의 `.zip`. 결과 요약은 `experiments/E117_act_sim_smoke.json`. 짧은 스모크 테스트용 초기 모델이다.
- Isaac Sim 5.1 RTX는 NVIDIA 580.178.04에서 정상 녹화했다. 아래 E91~E102의 R595 실패·제어 페이지 관련 설명은 당시 기록이다. 현재 `/`는 `/isaac`로 이동하고, 로봇 제어 페이지는 삭제했다.
- 상단·손목·고정 대각 세 화면으로 X→Y→Z를 한 번에 수행한 영상: `/home/hsgawbi/Downloads/isaac_xyz_three_cameras_20261101.mp4` (1920×600, H.264, 시뮬 시각 20fps, 56.5초). 큰 영상·시연 데이터·생성 장면은 Git에 넣지 않는다.
- 웹 `/isaac`: 시뮬 전용 3개 카메라 및 완성 녹화 재생. `/cameras`: 실물 USB 전용. `/setup`: 실제 수집 준비.
- **전체 XYZ 시뮬 시연 50회(56,500프레임) 수집·검증과 ACT 200스텝 학습·재로딩·미학습 시연 전체 1,130프레임 오프라인 추론을 완료했다.** 실물 시연 수집·학습, 폐루프 및 실물 성공률 평가는 남아 있다. SmolVLA 작업 학습은 아직 하지 않았다.

서로 다른 터미널에서 실행한다:

```bash
bash scripts/run_server.sh
bash scripts/run_flask.sh
bash scripts/run_isaacsim.sh
```

Isaac 트윈은 시작과 장면 변경 시 `outputs/isaacsim/model.json` 및 `weldbot_scene.usda`를 생성한다. 수집기·손목 시야 검사는 이 생성물을 사용하며 실험용 `build/E107_base_model.json`에 의존하지 않는다. `.venv`는 Python 3.12, `.venv-isaacsim`은 별도 Python 3.11 환경이다. 기존 설치/의존성 명령은 아래를 참고한다.

전체 XYZ 수집을 재개할 때는 먼저 설정·손목 시야를 확인한다. 다음 출력 경로가 이미 있다면 새 이름을 지정한다:

```bash
.venv/bin/python scripts/check_sim_gripper_view.py --output build/gripper_view.json
.venv/bin/python scripts/prepare_xyz_demonstrations.py --output build/xyz_plans --episodes 50
OMNI_KIT_ACCEPT_EULA=YES .venv-isaacsim/bin/python scripts/collect_sim_demonstrations.py \
  --plans build/xyz_plans --output datasets/sim_xyz_laser_50 --episodes 50 \
  --observer-camera config/sim_observer_camera.json
.venv/bin/python scripts/validate_sim_demonstrations.py \
  --raw datasets/sim_xyz_laser_50 --expected-episodes 50 --approve-for-sim-training
```

고정 대각 카메라는 관찰·녹화용이며 ACT 입력은 상단·손목 두 개를 유지한다. 생성 시연은 CAD/IK 전문가 경로이며, 카메라 기반으로 학습된 정책의 성공 사례가 아니다. 수집 전 실물 초점·장착 고정 확인과 실제 작업물 일치는 따로 확인해야 한다.

# 현재 렌더링·수집 설정 (2026-11-01, E115)

- Isaac Sim 5.1 RTX는 NVIDIA 580.178.04에서 실행된다. `/isaac`는 시뮬 전용, `/cameras`는 실물 USB 전용이다.
- 상단 센서는 바닥 법선 방향으로 내려다본다. 렌즈 위에 잘못 놓였던 카메라 몸체가 용접판을 가리던 문제를 수정했다. 몸체는 렌즈 뒤에 놓인다.
- 손목 센서는 `config/sim_cameras.json`의 임시 외부 파라미터를 사용한다. 실물 USB 영상을 참고했지만 수치 보정은 하지 않았다. `scripts/check_sim_gripper_view.py`가 집게의 2~30% 개폐 전 구간에서 시야 내 집게·모터·카메라 마운트 삼각형이 없음을 보수적으로 확인한다. 로봇 형상을 숨기거나 영상 마스킹하지 않는다.
- 천장 LED 상대 세기 25,000→150,000, 개방면 실내광 4,000→10,000, Dome 800→2,400. 같은 자세의 RTX 전후 영상 밝기는 `experiments/E111_brightness_comparison.json`에 기록했다. 실측 lux는 아니다.
- 레이저는 `config/laser_pointer.json`에서 점 지름 4mm, 빔 지름 0.7mm로 설정한다. 사용자 요청에 따라 빔도 저장되는 RTX RGB에 포함된다. 광학 산란의 실측 재현은 아니다. 회색 포인터 몸통은 capsule 표시 지원 누락을 수정했다.
- ON은 **용접 구간 AND 실측 집게 ≤5%**일 때만 허용한다. 목표 개도는 용접 2%, 이동·복귀 30%. 각 이음 전후 팔을 정지한 상태에서 닫고/열고, 개폐 속도는 40%/s이다. 집게 값과 제어 조건은 시뮬 가정이며 실물 스위치 검증을 대신하지 않는다.
- 전체 X→Y→Z 계획은 25mm 간격에서 충돌 없이 생성된다. 관절 명령은 최대 10°/s, 시뮬 시간 20Hz. 렌더 속도와 벽시계 시간은 별도로 표시한다. 이전 부분 경로/고정 집게 배치는 학습에서 제외했다. 최종 50회 완료 여부는 웹 수집 상태와 해당 배치 품질 보고서로 확인한다.



---

# 이전 진행 기록

# Isaac Sim 5.1과 SO-102 텔레오퍼레이션

## E91 최신 상태 — T형 판·포토부스·Isaac 웹 연결

**Isaac Sim 5.1 설치 및 PhysX 실행 검증 완료.** R595에서 실패하는 RTX 렌더러 대신 헤드리스 PhysX를 실행하고 실제 PhysX 링크 변환을 브라우저 Three.js로 그린다. `/isaac`는 MuJoCo 포즈를 Isaac 결과로 표시하지 않는다. CUDA/드라이버 변경·재부팅 없음. RTX 카메라/데스크톱 GUI는 여전히 미검증/실패 경로이며 `--rtx` 또는 `--gui`로 구분한다.

- 웹: http://localhost:8765/isaac (회전·확대, 전체/상단/용접선, 부스 표시). 제어: http://localhost:8765/ . 실행 명령은 아래와 같다.
- 로봇: 기존 SO-102/SO-ARM101 URDF의 **팔 6관절 + 그리퍼 1 = 모터 7개**. 여분의 일곱 번째 팔 관절이 있다고 가정하지 않는다. 실제 팔/포트를 열지 않는 관측 프로세스다.
- 첨부 STL: `assets/workpieces/t_plate_black.stl`, 단위 mm로 추정. 90.6×74.8 mm 밑판, 밑판 두께5 mm, 수직판 두께6 mm, 밑판 위40 mm, 아래 핀8 mm. 원본 좌표 z[-8,45] mm. 원본 시각 메시 + 분리 상자 충돌 모델(빈 T 공간을 채우는 단일 convex hull 금지).
- 기본 공작물 `t_plate_pac`, 중심(x,y)=(0.27,0) m, 기존 PAC 타공판 위 z=14.3 mm. 앞쪽 필릿 80.6 mm(양끝5 mm 제외), 접합부 높이19.3 mm. 실물 핀 체결 위치와 TCP/카메라 외부 보정은 현장 확인 필요.
- 부스: `config/booth.json`. **실측 전 가정값**: 가로(y)90×깊이(x)80×높이(z)70 cm, 앞면 개방. 실제 치수로 bounds_m(m 단위) 갱신 후 measured=true로 바꾸고 서버/Isaac 재시작 및 재검증한다. 벽·천장 포함 충돌 모델. 부스 실측 확인 전 실제 공간 적합성을 보장하지 않는다.
- PhysX: URDF articulation + 테이블/PAC/T판/부스의 정적 충돌 상자12개(천장 조명 패널 포함). 관측 동기화이므로 중력0, 물리 드라이브 추종; 실제 하중·서보 토크 재현 모델이 아니다. 물리 링크 pose와 관절값을 약10Hz 발행하며 웹에서 상태를 확인한다. 5초 갱신 중단 시 오프라인 처리한다.
- 경로 검증은 기존 MuJoCo 안전 게이트를 유지한다. 이번 형상·임시 배치의 앞쪽 필릿 계획은 통과(점수96.7, 충돌0건). 실행 하드웨어 허가나 실제 용접 품질 검증을 뜻하지 않는다.

```bash
# 별도 터미널 두 개
bash scripts/run_server.sh
bash scripts/run_isaacsim.sh
# 짧은 검증
bash scripts/run_isaacsim.sh --seconds 30
```

실물 텔레옵은 이번 환경 작업에서 종료 상태다. 다시 켤 때는 두 팔 자세/주변 공간을 확인한 뒤 별도 터미널에서 `bash scripts/run_teleop.sh`를 실행하면 관측값이 Isaac으로 전달된다. 웹 ‘실물 연결’로 시리얼 포트를 중복 소유하지 않는다. 실물 보정 파일과 EEPROM은 이번 환경 작업에서 변경하지 않았다.

## E91 추가 — 천장 조명과 실물 카메라 2개

`config/booth.json`의 lights에 천장 중앙 확산 패널1개를 임시로 정의했다(30×20cm, z=68.5cm, 4500K, USD intensity1000). 실제 위치/개수/밝기는 미측정이다. MuJoCo 광원·패널 충돌체, Isaac USD RectLight·패널 충돌체, 웹 3D 조명을 각각 반영했다. **현재 RTX 카메라 렌더러가 실행되지 않으므로 Isaac 렌더 영상의 노출/그림자/검출 성능은 검증하지 못했다.** 웹 3D의 조명 표현을 Isaac 합성 카메라 검증으로 해석하지 않는다.

`/isaac` 오른쪽에 **실물 USB 원본** 상단/손목 영상을 붙였다. 매 프레임마다 포트를 다시 열지 않고 한 캡처를 공유한다. 640×480, MJPEG 요청, 목표10fps. by-id 고정 장치, 재연결 재시도, 2초간 새 프레임이 없으면 영상 대신 연결 끊김 표시. 영상 밝기·선명도·프레임 속도·보정파일 유무를 표시한다. 노트북 내장 카메라나 시뮬 프레임으로 대체하지 않는다.

- 상단: `usb-Generic_USB_Camera_YHTek-video-index0`
- 손목: `usb-Generic_USB_Camera_200901010001-video-index0`
- 역할/장치 설정: `config/camera_sources.json`; WELDBOT_CAMERA / WELDBOT_WRIST_CAMERA가 있으면 우선한다.
- API: `/api/cameras/live/status`, `/api/cameras/live/top.jpg`, `/api/cameras/live/wrist.jpg`.

현재 카메라 기반 동작 **미완료**: 실제 상단 외부보정·손목 내부/손-눈 보정 파일 없음. 실사 스캔은503으로 거부하며 가상 영상으로 대체하지 않는다. 명시적 MuJoCo 카메라 스캔 시험도 검은 T형 판의 내부 직선을 찾지 못해 검출0이었다. CAD 계획 통과와 영상 인식 통과를 구별한다. 기존 CV(색 분할·Hough)와 VLM 결합 구조는 학습된 제어정책이 아니다. 이번 추가에서 학습 정책이나 VLM 서버를 새로 설치/훈련하지 않았다.

사용자의 카메라 기반 요구를 반영해 T형 판의 auto/vision 계획은 검출이 없으면409, 실물 카메라가 아닌 계획의 real 실행은403으로 차단한다. CAD 좌표로 대신 진행하지 않는다. 명시적인 source=cad는 환경/도달성 시뮬 시험용으로만 허용한다. T형 판 검출을 기존 fillet 공작물로 바꾸는 트윈 재구성도 막아 부스/지그가 사라지지 않게 했다.

후속 실물 준비: 부스/조명 실측 → 실제 T판 배치와 두 카메라 초점/시야 확인 → 상단 내부/외부·손목 내부/손-눈 보정 → 검은 T판 영상 인식 개선/학습 정책 연결 → 영상으로 판을 옮겼을 때 목표가 따라 변하는 검증. 현재 화면의 두 영상 수신 성공이 이 단계들의 완료를 뜻하지 않는다.

## E89 어깨만 5°로 저속 재시험 — 2026-11-01

사용자가 단계적 재시험에 동의해 아래 조건으로 실행했다. E88의 전체관절10°/20°·s 제안은 적용하지 않았다.

```bash
.venv/bin/python scripts/teleop_bridge.py --fps 30 --max-step 2 --ramp-s 3 \
  --run-step 2 --joint-step shoulder_lift=5 --speed-deg-s 10 \
  --gripper-percent-s 40 --record outputs/teleop_e89_20261101.jsonl
```

처음3초는 기존2°, 이후 shoulder_lift만5°이며 나머지 관절의 상대목표 한도는 그대로다(그리퍼는2%). 팔 명령 속도 상한10°/s, 그리퍼40%/s. 보정파일·EEPROM은 바꾸지 않는다. 같은 관절을 중복 지정하거나 존재하지 않는 이름·NaN·음수 한도를 쓰면 모터 연결 전에 거부한다. USB복구시 시작한도로 돌아가고 같은 관절별 한도를 다시 적용한다.

설정·기록·약30Hz 실행은 확인했으며 실제 상향 추종 개선 여부는 사용자가 천천히 리더를 들어보는 재시험 후 판정한다. 웹■정지로 종료할 수 있다. 관련 시작/속도/관절한도·Mock·뷰 검사21passed.

사용자 재시험 피드백: **“이전보다 잘 올라옴”**. 이 조건을 재현하는 실행 명령은 `bash scripts/run_teleop.sh`이다(기존 텔레옵을 종료한 뒤 실행). 시작3초2°→어깨5°,다른관절기존2,명령10°/s와관절기록을유지한다. 전체가동범위·모든관절의추종까지검증됐다는뜻은아니다. 보정파일은변경하지않았다.

후속E90: IMG_1933.jpeg촬영시각의로그에서팔꿈치요청18.07°·실측94.73°·전송92.73°로,팔꿈치에남은2°한도에약15초정체한현상을확인했다. 웹정지후다음시험안은 `bash scripts/run_teleop.sh --joint-step elbow_flex=5`(어깨5°유지·팔꿈치5°·나머지2·명령10°/s)이며추가한도변경확인전실행하지않았다. 보정값변경없음.

이후 사용자 ‘네’ 동의로 E90 조건을 실행했다. 관절 기록을 유지하며 실제 팔꿈치 개선 여부는 재시험 피드백을 기다린다. 이전 E89 실행 스크립트 기본값은 그대로이며 E90은 위의 elbow_flex 옵션을 추가해 실행한다.

최종 E90 피드백: 사용자 **“잘 됨!!”** 확인. `bash scripts/run_teleop.sh`의 기본값을 어깨·팔꿈치5°/명령10°·s로 맞췄다. 이제 elbow_flex 옵션을 추가로 중복 지정하지 않는다. 나머지관절상대한도2·시작3초2·관절기록·웹정지를유지한다. 기존실행중세션은재시작하지않았다. 이는사용자수동재시험의동작확인이며전체가동범위정밀도측정은아니다.

## E87 당시 검증 상태 (이력; 최신 상태는 위 E91 참고)

- Isaac Sim **5.1.0.0 설치 완료**, Python 3.11.18 별도 환경. 양쪽 venv의 pip check 통과. Isaac의 packaging==23.0과 충돌한 환경 생성 기본 wheel은 호환되는 0.45.1로 맞췄다.
- **RTX 실행 미완료**: 드라이버595.99.02·RTX5070 Laptop에서 SimulationApp 초기화 중 librtx.scenedb.plugin.so의 carbOnPluginStartup에서 native crash. 로봇 URDF를 불러오기 전 실패했다. 공식 이슈677의 Blackwell/R595 오류 서명과 일치하나, 이 PC에서 드라이버 교체 대조는 하지 않았다. [공식 이슈](https://github.com/isaac-sim/IsaacSim/issues/677), [NVIDIA의 검증 드라이버 안내](https://forums.developer.nvidia.com/t/isaac-sim-error-on-rtx-5060-gb-laptop-gpu/371956).
- 드라이버 변경·재부팅은 실행하지 않았다. `/isaac` 웹 경로는 준비했지만 **실제 Isaac 영상과 PhysX 동기화는 아직 실행 검증 전**이다. 아래 구성·실행 절차를 구동 성공 결과로 읽지 않는다.
- 리더·팔로워 각7개 모터 응답·기존 보정과 EEPROM 일치 확인. 저장 보정을 LeRobot 캐시에 복원했고 새 가동범위·URDF 영점을 측정한 것은 아니다.
- 실제 텔레옵은 29.9~30.0Hz. 사용자가 ‘위로 올리면 팔로워가 끝까지 못 올라옴’을 보고해 웹 정지로 종료했다. 어깨 들기 관절에 2° 상대 이동 제한이 계속 적용된 로그가 있어 과도한 제한과 하중·보정 영향을 구분해야 한다. 원인 확정 전 제한·보정을 변경하지 않았다. 사용자 요청으로 같은 설정의 영상 촬영용 세션을 다시 시작했다.
- 새 웹·텔레옵 시작/정지 검사와 기존 Mock 하드웨어 검사 **12 passed**. Isaac 구동 성공·실물 완전 추종 성공과는 구별한다.

## 구성

### 영상 분석 후 준비한 재시험 (E88, 실물 적용 전)

사용자 IMG_1932.mov(92.4초)의 약45~65초에서 리더를 들어도 팔로워가 충분히 올라오지 않는다. 같은 실행 로그에 shoulder_lift가10초당약300회 상대목표 제한에 걸린 기록이 있다. LeRobot의 max_relative_target=2는 속도 제한이 아니라 **현재 실측 위치 대비 목표 오차를2°로 제한**한다. 부하가 걸린 관절이 중력에 버티는 데 더 큰 목표 오차가 필요하면 상승하지 못할 수 있다. 이것이 유력 원인이지만 영상과 기존 클램프 횟수만으로 보정·하중 원인을 확정하지 않는다.

촬영 때 제가 run-step2를 계속 유지한 설정도 원인 후보다. 새 가동범위 측정이나 보정파일 변경으로 해결하려 하지 않고, 속도와 목표 오차 한도를 구별하는 대조 시험을 준비했다.

```bash
# 사용자 확인 후 실행할 재시험 명령(아직 실물 적용하지 않음)
.venv/bin/python scripts/teleop_bridge.py --fps 30 --max-step 2 --ramp-s 3 \
  --run-step 10 --speed-deg-s 20 --gripper-percent-s 40 \
  --record outputs/teleop_e88.jsonl
```

- 시작3초는 기존상대오차2°, 이후10°. 추가로 팔 목표 변화는20°/s, 그리퍼40%/s로 제한한다. 실제 서보의 이동 속도를 보증하는 값은 아니다.
- 실제 전송된(clamp후)목표를 다음 속도 제한의 기준으로 삼아, 제한중 보이지 않는 목표가 누적되지 않도록 했다. 긴통신지연도2제어주기 이상의 큰 목표변화로 이어지지 않게 한다.
- 요청·속도제한후·실제전송목표·실측관절값을기록해, 명령이잘리는지와보낸목표를못따르는지를구별한다. NaN/Inf명령거부,USB복구후기준자세재설정,웹정지·roll경계가드를유지한다.
- 이 대조시험은 상대목표오차 한도를늘리므로 사용자 확인을받은뒤 수행한다. 정지중인팔을자동재시작하지않는다.
- 새속도제한·기존시작/정지·Mock/뷰검사16passed. 실물성공여부는재시험후기록한다.

```
리더암 ── teleop_bridge.py ──▶ 실물 팔로워
                                  │ 관절 관측(ZMQ :5557)
                                  ▼
                     WeldBot 서버 :8765
                        │ /api/status
                        ▼
            Isaac Sim 5.1 (별도 Python 3.11)
              URDF 관절 + PhysX + RTX 카메라
                        │ JPEG·상태
                        ▼
                http://localhost:8765/isaac
```

Isaac 프로세스는 관측값을 받아 PhysX 관절 목표로 적용하고 렌더 영상을 웹으로 제공한다. 시리얼 포트를 열거나 실물 명령을 보내지 않는다. 실물 팔로워 관측이 없으면 웹 트윈의 자세를 따른다. 기존 계획·용접 실행의 MuJoCo 시뮬 검증 게이트를 Isaac 관측 화면으로 대신하지 않는다. 전체 계획기·안전 검증 엔진의 Isaac 이식은 이 관절 동기화와 별도 작업이다.

## 설치

- 프로젝트 `.venv`: Python 3.12, 기존 WeldBot·LeRobot·SO-102·ZMQ.
- `.venv-isaacsim`: Python 3.11, Isaac Sim 5.1.0 전체 번들·확장 캐시. 두 환경의 numpy·torch 고정값이 달라 분리한다.
- Isaac 환경은 `.gitignore`로 제외한다. USD·변환 URDF·영상은 `outputs/isaacsim/`에 생성한다.

```bash
# 이 PC의 기존 miniforge 사용
~/miniforge3/bin/conda create -y -p "$PWD/.venv-isaacsim" python=3.11 pip
.venv-isaacsim/bin/python -m pip install --upgrade pip
.venv-isaacsim/bin/python -m pip install -r requirements-isaacsim.txt --extra-index-url https://pypi.nvidia.com
.venv/bin/python -m pip install -c requirements.txt -r requirements-teleop.txt
```

SO-102 플러그인의 키보드 도구 의존성 evdev를 빌드할 때 Python.h가 필요할 수 있다. 이 PC에서는 이미 설치된 conda Python 3.12 개발 헤더를 CFLAGS로 지정해 해결했으며 고정 패키지 버전은 바꾸지 않았다. 일반 Ubuntu 환경은 python3.12-dev 개발 헤더를 설치하면 된다.

Isaac 실행에는 NVIDIA Omniverse EULA 동의가 필요하다. 실행 스크립트는 OMNI_KIT_ACCEPT_EULA=YES를 설정한다. 설치·실행 요청에 따라 공식 패키지를 사용한다.

공식 5.1 안내: [Python 3.11 설치](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html), [요구 사양](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html). RTX 5070 Laptop 8GB는 해당 버전의 VRAM 최소 권장 16GB보다 작다. 로컬 경량 장면의 실제 구동 결과와 대규모 학습·다중 카메라 실행 가능성을 구별한다.

## 실행

```bash
# 터미널 1: 별도 WELDBOT_TELEOP_ZMQ 값을 지정하지 않으면 :5557 사용
bash scripts/run_server.sh

# 터미널 2: 먼저 관절 관측만 확인(토크·목표 변경 없음)
.venv/bin/python scripts/teleop_bridge.py --read-only

# 터미널 3: Isaac Sim 5.1 PhysX → 웹 3D (기본, RTX 렌더러 미사용)
bash scripts/run_isaacsim.sh
# 제한된 시간 검증: bash scripts/run_isaacsim.sh --seconds 30
# RTX/데스크톱 창(현재 드라이버에서는 초기화 실패): --rtx / --gui
```

웹 제어 화면: http://localhost:8765/ . Isaac 화면: http://localhost:8765/isaac . 상태: `/api/isaac/status` . 프레임: `/api/isaac/frame.jpg` . 프로세스가 5초 이상 응답하지 않으면 상태를 오프라인으로 표시하고 오래된 프레임 요청은 503으로 거부한다.

실물 텔레옵을 시작할 때는 읽기 전용 프로세스를 Ctrl+C로 끝내 포트를 반환하고, 두 팔을 유사한 자세로 맞추고 팔로워 동작 공간을 비운 뒤 실행한다:

```bash
.venv/bin/python scripts/teleop_bridge.py --fps 30 --max-step 2 --run-step 2
```

기본 serial_ports.json의 USB 일련번호로 리더·팔로워를 찾는다. 웹 서버의 ‘실물 연결’과 텔레옵은 같은 시리얼 포트를 동시에 소유할 수 없다. 텔레옵 중에는 서버를 실물 연결하지 않고 ZMQ 관측만 받게 한다.

시작 시 양쪽 보정을 검증한 뒤 팔로워 현재 위치를 Goal_Position에 써서 오래된 목표에 의한 토크 ON 이동을 방지한다. `--run-step 2`는 이번 준비에서 사용하는 보수적인 설정이다. wrist_roll의 ±180° 경계 되감김 가드는 유지한다.

정지: 텔레옵 터미널에서 Ctrl+C 또는 웹 `■ 정지`. 웹 정지는 `outputs/teleop.stop` 신호를 전달하며, 브리지는 다음 제어 루프에서 이를 확인해 현재 자세 유지 목표를 쓰고 종료한다. 기본 종료는 팔로워 토크를 유지한다. `--release-on-exit`는 토크를 끄므로 팔을 지지하지 않은 상태에서 사용하지 않는다.

## 보정

이번 연결에서 모터 7개씩의 EEPROM Homing_Offset·Min/Max Position을 읽어 `so102_calibration.zip`의 리더·팔로워 보정과 비교했다. 모두 일치해 저장된 보정을 LeRobot 캐시에 복원했다. EEPROM·`config/arm_calibration.json`을 다시 쓰거나 관절 영점 확인 플래그를 임의로 바꾸지 않는다.

이는 기존 보정의 일치 확인·복원이며 새 가동범위 측정이나 새 URDF 영점 측정이 아니다. 실제 팔과 트윈의 방향·자세가 다르면 동작을 중지하고 해당 관절을 확인한다. 새 가동범위 보정은 사람이 중간 자세·전체 가동범위를 직접 제시해야 하며, 이후 URDF 영점 확인을 다시 해야 한다. 카메라 내·외부 보정은 팔 보정과 별도이며 보드·마커가 있는 실제 영상이 필요하다.

USB 접근 권한 오류가 나면(재연결 시 ACL이 사라질 수 있음):

```bash
sudo setfacl -m u:$USER:rw /dev/ttyACM0 /dev/ttyACM1
```

현재 USB 일련번호 매핑: 리더 5AB0158890 → ttyACM0, 팔로워 5AE6053717 → ttyACM1. 포트 번호는 재연결 시 바뀔 수 있어 실제 실행은 일련번호로 식별한다.

텔레옵은 준비·보정·데이터 수집용이다. 대회 시연은 자율 모드로 운용한다.

## E92 카메라 버퍼·웹·모델 입력 지연 점검

E91의 약10fps는 앱이 읽는 빈도였다. E92에서 V4L2 설정 응답과 프레임 번호를 확인하니 손목 카메라는10fps 요청에도30fps를 출력했다. 초당10회만 read하고 쉬는 코드를 제거했다. Linux64 V4L2 MMAP으로 드라이버 시퀀스·monotonic timestamp를 읽고, 준비된 버퍼를 비운 뒤 최신 프레임만 앱의 단일 슬롯에 덮어쓴다. 드라이버 버퍼2개와 앱 슬롯1개는 별개이며 대기열을 없앴다고 센서 내부 지연까지0이라고 주장하지 않는다. [Linux 버퍼 시각 문서](https://docs.kernel.org/userspace-api/media/v4l/buffer.html).

웹과 모델은 직렬로 이어지지 않고 같은 최신 슬롯을 독립적으로 읽는다. FPS가 같을 필요는 없고, 느린 소비자는 중간 프레임을 건너뛰어야 한다. JPEG 응답에 프레임ID·streamID·driver sequence·프레임 나이를 넣었다. 웹은 카메라당 요청1개만 진행하고 디코드/rAF 그리기 시각을 기록한다. 표시 나이 상한이500ms를 넘는 프레임은 폐기하고, 이미 표시한 영상도 만료 시 숨긴다. 이 수치는 드라이버 timestamp부터 브라우저 그리기 요청까지의 보수적 상한이며 실제 모니터 발광까지의 glass-to-glass 측정이 아니다.

손목 USB 실측(E92, 상단 YHTek 장치가 사라진 상태):
- 연속 캡처 약30.00fps; 드라이버는 monotonic/start-of-exposure 플래그를 제공했다. 서버 도착 시 약28~32ms.
- 입력 어댑터를2Hz로12초 호출:24샘플, 프레임ID가매회15씩증가. 나이39.17~50.63ms(중앙40.23ms), 과거 프레임 FIFO를 소비하지 않음.
- 브라우저 그리기 약3.93fps; 그리기 시점 나이 상한84.44~335.57ms. 850ms 응답지연 주입 시 지연 프레임2개 폐기·이전 영상 숨김·회복 확인.
- `experiments/E92_camera_latency.json`, `E92_browser_latency.json`, `E92_camera_timing.png`; 지연·출처·카메라 보정 관련 검사13passed(0.32s).

향후 모델은 `weldbot.live_cameras.model_input(roles, after=...)`에서 직접 RGB를 받아야 한다. 기본200ms 나이 제한·80ms 두 카메라 촬영 시간차 제한·동일 프레임 중복 거부를 적용한다. 입력의 `assert_fresh()`를 추론 후 출력 채택 전에 다시 호출하면 추론 중 만료를 거부한다. 기존 상단/손목 snapshot 경로도 공유 캡처를 사용해 포트를 다시 열지 않는다. 제한값은 현재 설정값이며 작업에 적합한 제어 예산으로 검증된 수치가 아니다.

**실제 학습 모델/정책은 아직 연결되지 않았다.** E92의2Hz는 느린 소비자 시험이지 실제 모델의 처리속도 측정이 아니다. 두 카메라·실제 추론 부하·전처리·모터 출력까지 포함한 지연/지터는 상단 재연결과 모델 연결 후 재측정해야 한다. 물리 LED/타이머를 이용한 센서~화면 검증도 별도다. E92는 실물 팔을 움직이지 않았다.

## E93 Flask 웹 서버 (같은 네트워크 접속)

Flask+Flask-Sock를 Gunicorn(1 worker,16 threads,debug off)으로 `0.0.0.0:5000`에 실행했다. 현재 PC 주소 기준 **http://10.30.4.154:5000/isaac**. 제어 화면은 같은 주소의 `/`. 이 주소는 같은 네트워크용이며 인터넷 공개 도메인/라우터 포트포워딩을 만든 것은 아니다. Wi-Fi의 단말 격리/방화벽에 따라 다른 단말의 접속은 별도 확인이 필요하다. IP는 DHCP 변경 시 다시 확인한다.

기존 FastAPI 로봇 백엔드(:8765)와 Isaac 프로세스를 유지하고 Flask가 HTTP·SSE·웹소켓을 전달한다. Flask worker는 로봇/시뮬 모듈을 import하지 않아 모터 소유자나 Core를 중복 생성하지 않는다. JPEG의 프레임 ID/타임스탬프/Cache-Control을 보존하고 별도 영상 큐를 추가하지 않는다.

```bash
.venv/bin/python -m pip install -r requirements-flask.txt
# 터미널 1: 기존 백엔드(이미 켜져 있으면 중복 실행하지 않음)
bash scripts/run_server.sh
# 터미널 2: Flask 웹 서버
bash scripts/run_flask.sh
# 터미널 3: Isaac(이미 켜져 있으면 중복 실행하지 않음)
bash scripts/run_isaacsim.sh
```

설정: `FLASK_HOST`(기본0.0.0.0), `FLASK_PORT`(5000), `WELDBOT_BACKEND_URL`(http://127.0.0.1:8765). `/flask-health`에서 framework=Flask, backend_reachable, isaac_running 확인. 프록시 HTTP/헤더/POST/오류/SSE 검사4passed. 실제 LAN IP HTTP200·웹소켓 q7개 수신·손목 JPEG200과 프레임age헤더 보존 확인. 상단 카메라는 E92와 같이 장치 미연결503을 그대로 전달한다.

## E95 ACT/SmolVLA 준비 4단계 진행 상태

사용자가 ①카메라 안정화 ②장착/초점/해상도 고정 ③영상/실측관절/명령 시간정렬 ④텔레옵 수집→학습→모의용접평가 순서를 지정했다. 카메라 보정판은 RGB+관절 기반 ACT/SmolVLA 시작의 필수조건으로 두지 않는다.

1. **완료(현재 배선의60초검사)**: 두 카메라 약30fps·프레임나이 최대 상단70.41ms/손목66.76ms·끊김/오류/캡처재시작0. `experiments/E95_stage1_camera_stability.json`. 검사범위 내 통과이며 장시간/추론부하까지 보장하지 않는다. 현재상단도USB2허브경로7-1.1(480M)에서수신.
2. **진행 중**: 장치by-id·640×480 MJPEG·실제30fps·수집/실행전처리계획320×240·기준영상/hash를 `config/imitation_setup.json`에 기록. 소프트웨어 autofocus/절대focus 제어는 상단EIO·손목EINVAL로지원안됨(`E95_camera_controls.json`). 현재손목작업면영상흐림을사용자에게알리고실제작업거리에서초점/브래킷고정확인요청. physical_mount_and_focus_confirmed=false를임의로true로바꾸지않음.
3. **도구 준비, 실측 대기**: teleop_bridge trace_schema2. 리더읽기·팔로워명령전실측읽기·실제명령전송·명령후실측읽기의monotonic_ns 구간을분리. action은리더원목표가아닌안전clamp후실제sent값을기준. 읽기전용에서도timestamp방송/기록·지정시간종료가능. `scripts/check_observation_sync.py`는카메라/관절80ms·이미지200ms예산및명령인과순서를검사하고serial측정구간반폭을불확실성으로보고. 하드웨어동시트리거인증아님. USB재연결후ttyACM0/1접근권한없음, sudo-n은암호필요로실패→사용자에게기존setfacl명령다시실행요청. 포트쓰기·토크설정·실물동작은수행하지않음.
4. **미착수**: 실제시연아직없음. ACT baseline우선준비; 로컬ACT import/CUDA/lerobot-train --help확인. `scripts/train_act_local.sh`는새데이터셋경로를명시해야하고기존출력삭제없이새출력만허용(기존Thor도커학습스크립트를이PC에그대로실행하지않음). 데이터0개상태에서학습/모의평가성공이라고하지않음. 카메라설정/시간정렬확인후사람이리더로모의용접시연을제공해야함.

시간정렬/텔레옵시작/카메라지연 관련23passed. 실제동작주기와명령타이밍은접근권한/물리준비후추가측정한다. 기존모터보정/EEPROM/상대목표한도/10deg/s명령한도는바꾸지않았다.

## E96 재개 — 웹 확인·실제 시연 저장·LeRobot 변환 준비

`http://10.30.4.154:5000/setup`에 2단계 확인 화면 추가. 실제 작업 거리에서 두 카메라의 장착 고정/초점을 사람이 확인한 경우에만 두 체크박스와 저장 버튼을 사용한다. 현재 프로필 확인값은 false이며 임의 변경하지 않았다. 실제카메라수신/해상도/장치/촬영타임스탬프/주기를검사하고기준JPEG/hash와카메라설정hash를저장한다. 설정파일변경시수집은재확인을요구한다. 이페이지에서모터/관리자명령은실행하지않는다.

추가한 저장 경로:
- `/api/cameras/observation/sample`: 같은 latest-frame 객체의 JPEG+프레임ID+driver monotonic timestamp를 묶어 전달. 서로 다른 요청에서 영상과 metadata가 바뀌는 문제 방지. 현재2카메라20샘플 packet검사통과(시간차최대20.379ms,나이최대67.54ms). 이는관절동기/모터명령측정을뜻하지않음.
- `scripts/record_teleop_episode.py`: 별도텔레옵의ZMQ trace만받는수집기. 모터포트를열거나명령하지않음. 카메라물리확인프로필이없으면시작거부. read_only/초기ramp/누락·미래·stale/시각차위반은시연으로저장하지않음. 명령전실측state와안전clamp후실제sent action을2영상과같이보존. 기본raw출력datasets/teleop_raw/episode_*.
- `scripts/review_teleop_episode.py EP --success|--failure --note '확인내용'`: 실제사람의성공검토를기록. 자동성공판정없음,초기training_approved=false.
- `scripts/export_teleop_lerobot.py --raw datasets/teleop_raw --output datasets/새경로 --repo weldbot/새이름`: 최소5개의동일카메라프로필·성공검토된실제시연만선택. episode단위train/validation분리(프레임누출방지),20Hz causal resample과offset보고·80ms이상gap거부,320×240 RGB top/wrist·native deg6+gripper% state/action7개. 기존출력덮어쓰기/삭제없음.
- `scripts/train_act_local.sh`: DATASET_ROOT와DATASET_REPO를명시해학습. 실제수집된데이터없이는실행하지않음. 기존Thor sim데이터/모델을새시연성공으로대체하지않음.

검증: 관련33passed(E96_collection_tests.log),웹/setup 콘솔오류없음(E96_training_setup.png). 임시소프트웨어fixture5에피소드로실제LeRobot변환을시험해train4/80frames·validation1/20frames생성확인후임시데이터자동삭제(E96_export_fixture.log). **이는실물시연수집/ACT학습/모의용접성공이아니다.**

재개시현황:1단계유지(두카메라30fps),2단계사람의초점·장착확인대기,3단계ttyACM0/1 root:dialout 0660이고현재사용자접근불가로실측대기,4단계실제시연·학습·평가미시작. 사용자에게/setup 확인과기존setfacl명령을안내. 백엔드/Flask만기능반영재시작(실물exec없음확인후),Isaac유지. 보정/EEPROM/서보한도변경없음.

## E97 새 용접 대상 — 윗면·왼쪽 면을 제거한 3면 코너

사용자 IMAGE.jpg의 빨간 표시를 기준으로 바닥·뒷면·오른쪽 면만 남긴 새 형상을 생성했다. 사진을 스캔한 복원본이 아니라 요청한3면을새로모델링한것이며, 사용자지시에따라기존TalkFile_t_plate_black.stl의치수를기준으로했다.

- STL(프로젝트): `assets/workpieces/corner_3face_xyz.stl`
- 사용자 복사본: `/home/hsgawbi/Downloads/corner_3face_xyz.stl` (SHA256 동일)
- 다운로드: http://10.30.4.154:5000/api/workpieces/corner3.stl
- 크기(mm): 가로90.6(Y)×깊이74.8(X)×높이45(Z),바닥5·벽6. 기존STL의아래8mm위치고정핀은새형상에넣지않았다.
- 원점: 바닥외측최소(0,0,0). X=깊이·Y=가로·Z=높이,앞/왼쪽/위개방. 두수직벽과바닥이공유하는3개내부이음선을X/Y/Z로정의(끝단각5mm여유). 길이X58.8/Y74.6/Z30mm.
- `scripts/build_corner3_stl.py`로재생성/치수조절. 기본치수는기존판과유사하며생성된JSON치수로시뮬충돌상자도만든다. STL은mm기준binary,48삼각형·단일연결watertight solid·체적72140.4mm³. CSG격자경계로내부중복면없이생성,열린공간을단일convexhull로채우지않고3상자충돌모델사용.
- 기본공작물 `corner3_pac`, PAC 위중심(0.27,0) m. 기존포토부스/조명·카메라유지. E97 당시 XYZ 가이드를 표시했으나 사용자 요청으로 E99에서 선과 알파벳을 제거했다. 내부 seam 좌표는 유지한다. 실물팔명령없음.

사용자추가요청으로은색금속재질반영. mesh payload PBR satin_steel: metallic1.0/roughness0.4,금속기본색RGB(.48,.51,.56). 웹Three.js환경반사와금속재질,IsaacUSD UsdPreviewSurface/MaterialBinding·평면faceVarying normals를함께적용했다. **STL은형상파일이므로재질은Isaac USD장면에별도로저장한다.** 현재웹은기존PhysX→Three.js관측방식이며RTX카메라렌더러정상화로주장하지않는다.

실제Isaac 프로세스 상태workpiece_name=corner3_pac/workpiece_meshes=[corner_3face_xyz]·running=true,생성USD `outputs/isaacsim/weldbot_scene.usda`에3축BasisCurves·metallic1/roughness.4바인딩존재확인. 형상/기존T판/뷰/카메라출처관련12passed. 웹pageerror0. `experiments/E97_corner3_tests.log`, `E97_isaac_scene_status.json`, `E97_corner3_preview.png`, `E97_isaac_corner3_metal.png`.

이번요청은형상생성/장면교체/재질반영이다. 세방향용접의실제도달성·카메라인식·학습성공까지검증한것은아니다. ACT시연수집 task문구와준비프로필대상을새3면으로맞췄지만실제수집/학습은이전단계물리확인·USB접근권한대기상태다.

## E102 복귀 후 실물 수집 → ACT / SmolVLA 학습 → 추론

실물 데이터 수집·학습은 Isaac RTX와 별개로 실행한다. Isaac 합성 데이터 수집은 여전히 RTX 초기화 문제로 대기다. 580 패키지는 내려받았지만 관리자 암호가 필요해 실제 드라이버는 595.99.02 상태다. 아래 작업은 이 PC의 `/home/hsgawbi/irc2026` 터미널에서 실행한다.

### 1. 사람이 확인할 준비

- `/setup` (http://10.30.4.154:5000/setup)에서 두 카메라 장착과 실제 작업 거리의 초점을 직접 확인한 후 저장한다. 손목 카메라 초점은 아직 사람의 확인이 필요하다. 확인 상태를 에이전트가 대신 승인하지 않았다.
- 리더/팔로워 포트 권한을 복구한다. USB 재연결이나 재부팅 후 다시 필요할 수 있다.

```bash
sudo setfacl -m u:$USER:rw /dev/ttyACM0 /dev/ttyACM1
.venv/bin/python scripts/collect_real_session.py --check
```

`--check`는 읽기 전용이다. 카메라 프로필·최신 영상·관절 보드 접근 권한·백엔드 실물 연결·텔레옵 포트 점유를 확인한다. 장치 식별은 USB 일련번호 기반이며 고정 ACM 번호를 추측해서 팔을 열지 않는다. **실물 판은 사용자가 선택해야 하며 시뮬 장면에서 추측하지 않는다.** 두 팔 자세를 맞추고 주변을 비운 뒤 수집을 시작한다.

### 2. 시연 수집

첫 smoke test는 한 용접선 구간을 일정한 방향으로 따라가는 모의 용접 시연부터 시작한다. 실물 판이 T형이면 아래 `--workpiece`를 `t_plate_pac`로 바꾼다. 실제 작업이 다른 경우 지시문도 실제 시연에 맞춘다. 같은 작업 지시를 수집과 추론에 사용한다.

```bash
.venv/bin/python scripts/collect_real_session.py --start --operator-ready --workpiece corner3_pac --episodes 5 --seconds 30 --task "Trace one fillet seam with a mock welding torch."
```

이 명령은 사람이 준비했음을 확인한 뒤 기존 제한(30Hz, 관절 목표 속도10°/s, 기본 상대2°/어깨·팔꿈치5°, 시작램프3초)을 유지한 텔레옵을 실행한다. 먼저10초 동안 영상·실측 관절·명령 시간 정렬을 감사하고, 실패하면 수집하지 않는다. 각 시연 전에 Enter로 준비를 확인하며 Ctrl+C로 세션 종료 시 마지막 자세를 유지한다. 서보 보정/EEPROM은 변경하지 않는다. 웹 ■ 정지 요청도 기존 bridge에서 처리한다.

기록은 `datasets/teleop_raw/episode_*`에 실제 JPEG 두 장, 명령 전 실측값과 실제 제한 적용 후 전송값을 저장한다. 시작램프·시각 불일치·읽기 전용 점검은 시연으로 저장하지 않는다. 실물 작업 중 카메라 위치나 초점을 바꾸면 `/setup`에서 다시 확인하고 별도 데이터 묶음으로 구분한다.

### 3. 시연 검토와 학습 데이터 변환

아래 `EPISODE_PATH`는 실제 수집된 에피소드 경로로 바꾼다. `inspect_teleop_episode.py`의 HTML은 원본 JPEG를 샘플링한 접촉 시트이며 전체 동작 비디오나 자동 성공 판정이 아니다. 실제 시연 전체와 안전·완료 여부를 확인한 사람이 성공/실패를 표시한다.

```bash
.venv/bin/python scripts/inspect_teleop_episode.py EPISODE_PATH --output outputs/episode_review.html
.venv/bin/python scripts/review_teleop_episode.py EPISODE_PATH --success --note "용접선 구간 추종과 완료 자세를 직접 확인"
```

실패 시 `--success` 대신 `--failure`를 사용한다. 검토되지 않은 시연과 실패 시연은 학습에 넣지 않는다. 성공 검토된5개 이상을 모은 뒤 다음 명령으로 같은 데이터 형식을 두 모델에 사용한다. 5개는 파이프라인 smoke test의 최소치이며 성능 확보용 데이터 수량이 아니다.

```bash
.venv/bin/python scripts/export_teleop_lerobot.py --raw datasets/teleop_raw --output datasets/real_smoke --repo local/weldbot_real_smoke
```

에피소드 단위로 train/validation을 분리하고 20Hz로 causal resample한다. 관절 순서와 단위는 SO-102 native 6개 deg + gripper percent, 상태/명령 각각7개, RGB top/wrist는320×240이다. 관측 주기 누락·80ms 초과 gap은 거부한다. 기존 출력 경로는 덮어쓰지 않는다.

### 4. ACT 또는 SmolVLA 학습

선택한 명령 **하나씩** 실행한다. 첫 짧은 학습은 실행 경로 확인용이며 실제 작업 성능은 별도로 평가한다. `--dry-run`을 붙이면 데이터 규격과 명령만 확인한다. 업로드는 기본 비활성화다.

```bash
.venv/bin/python scripts/train_policy_local.py --policy act --dataset-root datasets/real_smoke/train --repo local/weldbot_real_smoke_train --output outputs/act_real_smoke --steps 2000
```

```bash
.venv/bin/python scripts/train_policy_local.py --policy smolvla --dataset-root datasets/real_smoke/train --repo local/weldbot_real_smoke_train --output outputs/smolvla_real_smoke --steps 2000 --batch 1
```

SmolVLA 기본 가중치와 VLM processor/tokenizer를 로컬 캐시에 준비했다. `outputs/pretrained/smolvla_so102`는 원래 가중치를 수정하지 않고 **카메라2개·상태/명령7개**로 설정만 맞춘 베이스다. 원본의 다른 로봇 정규화 통계는 제거했으며 학습 시 우리 train split의 통계를 사용한다. `weldbot_base_provenance.json`에 원본 revision/hash를 기록했다. 베이스 자체는 이 작업을 배운 모델이 아니다. 다른 PC에서 재현할 때는 `requirements-learning.txt`를 설치하고 `scripts/prepare_smolvla_local.py`를 한 번 실행한다.

### 5. 저장 모델 추론 확인

학습하지 않은 validation split으로 ACT 추론을 검사한다. SmolVLA를 학습했다면 checkpoint와 output 경로를 해당 모델로 바꾼다.

```bash
.venv/bin/python scripts/predict_policy.py --checkpoint outputs/act_real_smoke/checkpoints/last/pretrained_model --dataset-root datasets/real_smoke/validation --repo local/weldbot_real_smoke_validation --output outputs/act_validation_predictions.json --frames 100
```

결과에는7개 예측 목표값, 실제 시연 명령값, 관절별 MAE와 추론 시간이 기록된다. 관절 deg와 그리퍼% 오차는 따로 보고하며 이것을 실제 작업 성공률로 간주하지 않는다.

다음은 실물 최신 영상과 실측 관절값을 사용하는 **관측 전용 추론**이다. 텔레옵과 중복해서 포트를 열지 않도록 텔레옵 종료 후 터미널1에서 읽기 전용 방송을 시작한다.

```bash
.venv/bin/python scripts/teleop_bridge.py --read-only --fps 30
```

터미널2:

```bash
.venv/bin/python scripts/policy_shadow.py --checkpoint outputs/act_real_smoke/checkpoints/last/pretrained_model --task "Trace one fillet seam with a mock welding torch." --output outputs/act_live_shadow.jsonl --seconds 30
```

이 과정은 모터에 명령을 보내지 않는다. 같은 호스트의 monotonic 시각으로 JPEG/관절 정렬을 확인하고 추론 종료 시 입력/관절이200ms를 넘으면 예측을 폐기한다. 느린 예측을 큐에 쌓지 않는다. 실제 팔 자동 구동은 이 관측 검사와 작업별 안전·추종 검증 후 별도로 연결해야 한다.

### E102 확인한 범위

실물 시연0개/학습0회 상태를 유지했다. `build/E102_fixture_dataset`의 소프트웨어 테스트 전용120프레임으로 ACT와 SmolVLA를 각각 GPU에서2업데이트 학습·저장·재로딩·5개 입력 추론했다. 두 모델 모두7개 유한값 출력. 이 fixture와 checkpoint는 실물 작업에 사용하지 않는다. ACT 추론 중앙값 약8ms, SmolVLA 약123ms(각5입력, 첫 실행 포함 최대204/410ms)로 측정됐으며 웹/USB/모터를 포함한 지연 검증은 아니다. SmolVLA가20Hz로 동작한다고 보장하지 않는다. 관련37tests 통과, 패키지 pip check/compile/diff 검사 통과. 실제 카메라 장착·초점 확인과 USB 포트 권한은 사용자 복귀 후 필요하다.


## 50회 수집 → ACT 학습·추론 자동 실행

사용자가 50회 수집 뒤 ACT smoke test와 Downloads 모델 저장을 요청했다. `scripts/run_sim_act_smoke.py`는 전체 경로 수집·자동 품질 검사·에피소드별 80/20 분리·ACT 200업데이트·체크포인트 재로딩·미학습 에피소드 전체 추론·모델 폴더/ZIP 저장을 차례로 실행한다. 한 단계라도 실패하면 다음 단계로 넘어가지 않고 `--run/status.json`에 실패 단계와 오류를 남긴다. 모델은 추론까지 성공한 후에만 최종 Downloads 경로로 복사한다.

```bash
.venv/bin/python scripts/run_sim_act_smoke.py \
  --run outputs/act_sim_xyz_smoke_20261101 \
  --raw datasets/sim_laser_xyz_50_20261101_gawbi \
  --plans build/E117_act_smoke_plans \
  --dataset datasets/sim_laser_xyz_50_lerobot_20261101 \
  --model-output /home/hsgawbi/Downloads/ACT_sim_xyz_smoke_model_20261101 \
  --episodes 50 --steps 200 --batch 2
```

새 Isaac 장면은 모델 JSON 안에 로봇 베이스 world 위치도 저장하므로, 장면 내보내기 후에는 웹 서버를 종료한 상태에서도 이 작업을 실행할 수 있다. ACT에는 상단·손목 두 카메라를 사용한다. 짧은 학습·재로딩·오프라인 추론의 smoke test이며, 폐루프 용접 성공률이나 실물 성공률을 의미하지 않는다.


### E117 완료 결과 (2026-11-02)

50회 모두 자동 검사 통과, 충돌0, 추종 최대0.13444°. 학습40회45,200프레임 / 검증10회11,300프레임(에피소드 중복0). ACT200업데이트(batch2), loss95.364→5.104. 저장 체크포인트를 다시 불러 검증 한 회의1,130프레임 전체에서7개 유한 목표값을 출력했다. Downloads에 복사한 모델도5프레임 재로딩/동일 예측 확인했다.

추론 중앙값7.07ms/P99 8.26ms. 첫 콜드스타트205.81ms, 첫10프레임 이후 최대9.20ms로, 카메라·통신·모터까지 포함한 실시간 지연 검증은 아니다. 관절 MAE는 약2.00/3.43/2.19/5.39/2.24/0.0003deg, 그리퍼5.29%p. 이 결과를 폐루프 용접 성공으로 간주하지 않는다. 모델 ZIP에는 가중치·설정·전후처리 통계·수집 설정 참고본·검증/추론 보고서를 포함했다. 원본·변환 데이터 및 모델 가중치는 Git에서 제외한다. 웹 서버5000/8765는 종료 상태를 유지했다.
