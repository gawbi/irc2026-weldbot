# archive — 지금 안 쓰는 코드·자료 (2026-11-13 정리)

실물 LeRobot 파이프라인(카메라·손 감시·YOLO·녹화·실행·학습·웹)이 **실제로 불러오는 파일**만 저장소 위에 남기고,
나머지를 원래 경로 그대로 여기로 옮겼다. 지운 것은 없다.

- 예: `scripts/teleop_bridge.py` → `archive/scripts/teleop_bridge.py`, `experiments/E75…` → `archive/experiments/E75…`
- 되살리기: `git mv archive/<경로> <경로>` (import 하는 다른 파일도 같이 되살려야 할 수 있다)

| 폴더 | 무엇 |
|---|---|
| `scripts/` (151) | 옛 WeldBot 서버·LLM·OpenClaw·Isaac·시뮬 ACT·텔레옵 브리지·일회성 실험 스크립트 |
| `weldbot/` (38) | 옛 서버(`server.py`, `agent.py`, `cli.py`)·시뮬 학습·Isaac·비전 정책 등, 남은 코드가 import 하지 않는 모듈 |
| `tests/` (34) | 위 모듈의 테스트 |
| `web/` (16) | 옛 수집·Isaac·카메라 화면, 관제 v2 로컬판(`monitor_v2_local.html`) |
| `docs/` (27) | 옛 설계·온보딩·Isaac 문서, 발표·보고서·데모 영상 |
| `experiments/` (530), `ros2_ws/`, `openclaw/`, `ppt/` | 실험 기록, ROS2 패키지, LLM 게이트웨이 설정, 발표 그림 |
| 최상위 파일 | `p.html`, `명령어음.md`, `SYMLINKS_from_thor.txt`, URDF·보정 zip, Isaac·Flask requirements |

남길 것은 진입점(실행 중인 서비스, `scripts/` 의 실행·녹화·학습 스크립트, 웹 화면)에서 import·경로 참조를 따라가 정했다.
`hardware/`·`assets/`·`soarm101_7dof_description/`·`seamdet/`·`config/` 는 남은 코드(`weldbot/scene.py`, YOLO 보기)가 읽어서 그대로 두었다.

## 2026-12-01 추가로 옮긴 것 (1단계 Thor·MuJoCo 스택)

11-13 정리 때는 실물 경로의 `weldbot/hardware.py` 가 `scene.py`(→ `import mujoco`)를 import 해서 시뮬 스택 전체가 위에 남아 있었다.
`hardware.py` 에 관절 이름·ROOT 를 직접 두고, MuJoCo 를 쓰던 `MockBus`·`RealArm` 을 떼어 낸 뒤 나머지를 옮겼다
(떼기 전 원본 = `archive/weldbot/hardware.py`).

| 위치 | 옮긴 것 |
|---|---|
| `weldbot/` (18) | scene, kinematics, sim, weld_planner, render, layout, camcal, kincal, tools, wristcam, laser_tool, block_free, booth_cloth, booth_lighting, sim_surfaces, pac_board, t_plate, corner3 |
| `scripts/` | kincal_real.py, sysid_servo.py |
| `seamdet/` | 시뮬 합성 YOLO(gen_dataset, scene_gen, train, infer, report, labelme2yolo, overnight.sh), 합성 ㄱ자(corner3_data, train_corner3), export_wrist_rig |
| `tests/` | 위 모듈 테스트 5개 |
| `hardware/` | pin_jigs·t_plate 생성 스크립트(시뮬 씬 클래스를 씀, STL 은 원래 자리에 남김) |
| `config/` | 남은 코드가 읽지 않는 설정 25개(isaac*, sim_*, booth, demo, layout, wps, tools 등) |
| 그 외 | `soarm101_7dof_description/`(URDF), `docs/HARDWARE_BRINGUP.md`(1단계 실기 투입 가이드) |

## 옮겨 둔 1단계 README (2026-12-01)

저장소 README 의 1단계(Thor·LLM·MuJoCo) 부분을 그대로 옮겼다. 경로는 이제 대부분 `archive/` 아래에 있다.

### WeldBot — 시뮬레이션이 먼저 용접해 보는 7축 자율 용접 로봇 (IRC 2026)

자연어로 용접을 지시하면 온디바이스 LLM 에이전트(OpenClaw + Qwen3.6-35B-A3B, Jetson AGX Thor)가
카메라로 찾은 용접선에 맞춰 용접 조건을 정하고, MuJoCo 디지털 트윈이 물리적으로 검증한 계획만
7축 SO-ARM101(STS3215 × 7) 실물로 보낸다.

| 문서 | 내용 |
|---|---|
| `docs/report/index.html` | 보고서/홈페이지 (실험 수치 자동 집계, `python scripts/build_report.py`) |
| `docs/WORKLOG.md` | 모든 작업·실험의 시간순 기록 |
| `docs/HARDWARE_BRINGUP.md` | 실물 팔 투입 절차(서보 ID, 영점, 강성 식별, 카메라, 안전) |
| `docs/AGENT.md` | LLM 에이전트·OpenClaw·웹 UI 구성과 실험(E13~E19, E40~E43) |
| `docs/DEMO.md` | 대회 당일 시연 대본·체크리스트·비상 대응 |
| `docs/ARCHITECTURE.md` | 소프트웨어 구조(객체지향 계층·ROS 2 연동) 점검과 개선 순서 |
| `docs/presentation/WeldBot_IRC2026.pptx` | 발표 자료(`python scripts/make_deck.py` 로 재생성) |

### 구성

```
weldbot/            핵심 파이썬 패키지
  scene.py          URDF → MuJoCo 씬(180×75 cm 테이블, 공작물 4종, 모의 토치, 카메라)
  kinematics.py     5D IK (L-BFGS-B 경계 최적화, 롤 여유자유도)
  weld_planner.py   용접 경로(작업각/진행각/위빙/스티치/크레이터) + 검증 리포트
  sim.py            물리 시뮬 실행(양자화·지연·중력 보상·외부 루프·비드 평가)
  vision.py         용접선 인식(Lab 분할 + 내부 직선/원 + 평면 역투영)
  render.py         Thor 헤드리스 EGL 렌더
  hardware.py       STS3215 드라이버(Feetech SDK / LeRobot / Mock) + RealArm(안전·처짐 보상)
  server.py         FastAPI 디지털 트윈 서버(시뮬 우선 게이트, 시뮬 미리보기→실물 강제, SSE 진행 스트림)
  agent.py          LLM 에이전트(툴 8종, 내장 툴콜 루프 / OpenClaw 게이트웨이 백엔드)
  inspect.py        용접 후 검사(피복·계획 외 끊김·계획 대비 편차 + VLM 참고)
  autonomy.py       완전 자율 모드(시작 신호 1회 → 새 공작물 감지 → 인식·계획·검증·실행·검사·보고, ■ 연동)
  camcal.py / imgq.py   스캔별 ArUco 재보정·마커 가림, 영상 품질 진단·잡음 제거
  kincal.py         기구학 캘리브레이션(토치 ArUco → 관절 영점 + 토치 장착 추정)
  backlash.py       기어 유격 측정(삼각파 이력 − 트윈 기준)·검증 시뮬 반영
  tools.py          용접봉/토치 프로파일(config/tools.json) — 모델·IK·검증이 공구 치수를 자동으로 따름
  wristcam.py / handeye.py / wrist_locate.py   실물 손목 카메라 장착·손-눈 보정·모델 기반 공작물 정합
  cli.py            `weldbot` CLI — OpenClaw exec 허용목록의 유일한 명령
web/                3D 디지털 트윈 웹 UI (three.js 로컬 벤더링, 고스트 미리보기·비드·대회 모드)
ros2_ws/            ROS 2 Jazzy: soarm101_7dof_description, weldbot_ros(브리지·런치·RViz)
openclaw/           OpenClaw 설정 템플릿·weldbot 스킬(SKILL.md)·CLI 래퍼 (설치: scripts/setup_openclaw.sh)
scripts/            실험·학습·셋업 스크립트 (eval_*, gen_demos, to_lerobot, train_act, sysid_servo, ...)
experiments/        실험 원본 결과(E*)
```

### 빠른 시작 (Jetson AGX Thor)

```bash
scripts/start_all.sh            # LLM(:8080) → 서버(:8765) → OpenClaw 게이트웨이(:18789), 헬스체크 포함
                                # 웹 UI: http://<thor>:8765  (대회 모드 체크 → 자연어 지시만 노출)
scripts/start_all.sh stop       # 모두 종료
# 개별 실행: scripts/run_llm.sh / scripts/run_server.sh / scripts/run_openclaw_gateway.sh
# ROS 2 (선택)
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ros2 launch weldbot_ros weldbot.launch.py
```

### 주요 결과 (자세한 내용은 보고서)

- 이음 4종 × 위빙 3종 계획 12/12 검증 통과, 위치오차 ≤ 0.02 mm
- 중력 보상 + 엔코더 외부 루프 + 강성 식별: 서보 강성 ±25% 불일치에서도 비드 편차 ≈ 0.3 mm (가상 서보)
- 카메라 용접선 인식 횡오차 0.4–1.4 mm, 보정(모서리 16점) 위치 1.0 mm·회전 0.15°, 스캔마다 ArUco 재보정으로 카메라가 1 cm·2.5° 밀려도 횡오차 ~1 mm (합성 검증, E49b/E51)
- Thor LLM: Qwen3.6-35B-A3B 디코드 42 tok/s, 한국어 툴콜 8/8
- LeRobot ACT 모방학습: 진행 시계 + CV 용접선 끝점 관측으로 피복률 21% → 60%, 시연 2.5배는 효과 없음 → **DAgger 2회로 79%·성공 8/10**(대조 실험 63%, 다른 배치 세트에서도 48% → 68% 재현)
- 조준점 보정: 토치 각도가 손목 한계로 타협될 때 비드 이탈 맞대기 5.3 → 0.17 mm, 원형 3.4 → 0.20 mm
- 명령 선행 120 ms: 위빙(지그재그 3 mm) 증착 오차 1.96 → 0.80 mm
- OpenClaw(로컬 Qwen3.6) → 스킬 → 서버: '시뮬 미리보기 → 실물' 자동 진행, 계획 지시 6/6·평균 24 s
- **완전 자율 모드**(E55): 웹 UI `▶ 자율 모드` 한 번 → 새 공작물을 스스로 감지해 인식→계획→시뮬 검증→시뮬 미리보기→실물→검사→보고. 필릿 임무 92 s 후 겹치기 공작물로 바꾸자 6 s 만에 감지해 두 번째 임무(둘 다 pass, 편차 0.31/0.21 mm, MockBus 실기 + OpenClaw). ■ 는 자율 모드까지 해제하고 진행 중 임무의 계획·실행을 서버가 거부. 신뢰성(E59): OpenClaw + 실기 Mock 로 4종 번갈아 8회 8/8 pass
- 기구학 캘리브레이션(E54): 토치 위 ArUco 를 상단 카메라로 30자세 측정 → 관절 영점·토치 장착 추정, 토치 끝 오차 7~27 → 0.6~1.1 mm(5 시드)
- 기어 유격(E56): 유격 1° 까지 외부 적분 루프로 증착 오차 평균 ≤ 0.6 mm(엔코더가 못 보면 7.5 mm), 가스 프리플로우 0.4 s 로 아크 시작 오차 2.55 → 0.51 mm. 실측 스크립트 → 검증 시뮬 자동 반영
- 인식 → 트윈 동기화(E55c): 카메라로 본 공작물(종류·위치·각도)로 트윈을 다시 세움, 카메라 경로 자율 임무 3/3(내장·OpenClaw 모두)
- 회전 포지셔너 시제품(E58, 시뮬): 원형 보스 원주 피복 53% → 100%, 유격 1° 에서 p95 2.5 → 0.7 mm — 턴테이블 제작 시 적용
- **용접봉 프로파일**(E60~E61): 봉 6종(모의·MIG·피복봉 Ø2.6/3.2/4.0·TIG) — 계획기는 재학습 없이 치수만 바꾸면 되고(통과 건 오차 0.22~0.24 mm), 학습 정책(ACT)은 봉 길이가 15 mm 만 바뀌어도 피복 99% → 1% 로 무너짐(재학습 필요, 자동화 스크립트). 권장 봉 길이 ≤ 170 mm(그리퍼 원점 기준). 판 위치·회전·봉 860 조건 실행 허가 통과 563 → **714**(충돌 회피 이동·접근/후퇴 방향 선택·방향 반전 폴백, E60d)
- **손목 카메라**(E62~E67, 손목 카메라만으로 자율 감시·임무 가능): 그리퍼 모터 아래 구멍 2개 + 공식 SO-101 Hex-Nut 카메라 마운트(`hardware/wrist_cam_mount/`, 작업 영역 충돌 0) → 손-눈 보정(조립 오차 2.7 mm·1.6° → 0.86 mm·0.06°) → 손목 스캔: 이음 종류 16/16(VLM + 판 이음 3종 모델 정합 판별), 위치 평균 0.62 mm(모델 기반 렌더-비교) → 트윈 동기화 → 실제 용접선 대비 피복 100%·횡편차 0.1~0.3 mm. 영상 교란(잡음·밝기·흐림·JPEG)에서도 종류 8/8·위치 평균 ≤ 0.53 mm(E70)
- 실물 연결 시 가상 카메라 인식은 실기 계획에 쓰지 않음(지그 좌표로 대체, 위반 시 403), 공작물이 바뀐 뒤의 옛 계획 실행 거부(409)
- 안전: 독립 코드 리뷰 결함 17건 수정, 실물 첫 투입 저속 모드(25/50/100%)·자동 사전 점검(`scripts/preflight.py`)
- 검증(10/15 01:17): 인수 시험 16/16, pytest 54건, 시연 리허설 5/5, 백업 영상 `docs/media/demo_autonomy.mp4`(자율 모드) · `demo_ui_openclaw.mp4`(자연어 지시)
- **실물 팔·카메라는 아직 미연결 — 실기 경로는 가상 서보(MockBus)로만 검증**


### 산업 레퍼런스 적용 (자세한 출처: `docs/ROADMAP.md`)
- **WPS(용접 절차서)**: `config/wps.json` — 이음·공정별 작업각·진행각·토치 거리·속도 범위, 값마다 출처(Miller·Lincoln·Hobart·교재). 계획이 범위를 벗어나면 표시하고, LLM 이 WPS 번호를 인용해 설명.
- **작업 흐름 UI**: 적재 → 스캔 → 스캔 확인 → 경로 검토(시뮬) → 승인 → 용접 → 검사(Abagy·Kranendonk·Yaskawa 방식), 용접선 신호등·진행률(Fronius WeldCube), 실시간 추종 오차 그래프·경보(FANUC·Lincoln), 비드 히트맵, 한 번에 보고서(`/api/report/<id>.html`).
- **반복 학습 제어(ILC, E73)**: 같은 경로를 반복하며 백래시 오차 학습 — 원형 평균 0.51 → 0.14 mm, 최대 3.32 → 0.70 mm(시뮬, 백래시 1°).
- **여러 판 배치·용접 순서(E74)**: `config/layout.json` 4판(겹치기·맞대기·필릿·원형)을 한 계획으로, 가까운 순서(공중 이동 −48%), TWI 변형 제어 후진법·건너뛰기 분할.
