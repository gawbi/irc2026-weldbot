# WeldBot 작업·실험 기록 (IRC 2026 매니퓰레이터)

> 모든 작업과 실험을 시간순(KST)으로 남긴다. 원본 로그/수치는 `experiments/` 에 둔다.
> 형식: **시각 — 무엇을 / 왜 / 결과(수치) / 다음**

---

## 2026-10-14

### 00:37 — 착수, 규정 숙지
- `2026년 IRC 매니퓰레이터 규정-20260830.pdf` 정독. 핵심 제약:
  - 자율 로봇만 허용. **시작·도중·끝 어떤 상황에서도 리모컨 등 수동 조작 금지** → 자연어 '작업 지시'는 허용 범위, 조이스틱/텔레옵 금지.
  - LLM·VLM·VLA·강화학습·모방학습 중 **하나 이상 필수**(복수 가능). 텍스트 기반 언어(Python/C++).
  - 모든 장치는 **180×75 cm** 테이블 투영 범위 내(초기 상태 기준). PC·모니터 제외.
  - 평가 5×20점: 기술력(자체 개선 포함) / 창의성 / 완성도(시연 무결) / 발표력 / 홈페이지·보고서.
  - 발표 15분(시연 포함) + 질의 15분, 준비 30분.
- 로봇: 자체 제작 7축 SO-ARM101 (`soarm101_7dof_description.zip`) — 관절 6(shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, **wrist_yaw(추가 축)**, wrist_roll) + 그리퍼, STS3215 서보.

### 00:40 — 환경 조사 (Jetson AGX Thor)
- L4T R39.2(JetPack 7), CUDA 13.2 드라이버, 122 GB 통합 메모리, 14코어, 디스크 여유 216 GB.
- 기존 자산: `~/so_arm101_setup`·`~/PAI`(SO-101 양팔 LeRobot v0.5.2 도커 `lerobot-workspace`, ACT 실기 운용 경험),
  `~/project/benchmark/llama.cpp`(CUDA 13.0 빌드 정상 / **13.2.78 빌드는 IQ*_S 커널 오컴파일로 조용히 오답** — 반드시 build-cuda130 사용).
- 현재 **로봇팔·카메라 미연결**(/dev/ttyACM*, /dev/video* 없음) → 실기 경로는 Mock 버스로 검증, 연결 즉시 동작하도록 설계.

### 00:45 — 리서치 3건 병렬 진행 (요약은 `docs/RESEARCH.md`)
1. OpenClaw: Node ≥24.16, `~/.openclaw/openclaw.json` 에 llama.cpp(openai-completions) provider, 스킬=`~/.openclaw/workspace/skills/<name>/SKILL.md`, 게이트웨이 `/v1/chat/completions`, exec 는 allowlist 로 제한.
2. Thor LLM 선정: 70B 덴스는 4.7~6.4 tok/s(대역폭 273 GB/s 한계) → 에이전트용 부적합. 3B 활성 MoE가 5~10배 빠름.
   후보: **Qwen3.6-35B-A3B**(MoE, 비전, 한국어, 툴콜), **Qwen3.8-27B**(덴스, 품질↑ 속도↓, MTP로 ~35 tok/s), Gemma 4 26B-A4B(대안).
3. 용접 도메인: 작업각(맞대기 90°/필릿 45°/겹치기 60~70°), 진행각 5~15° push/drag, 위빙 진폭 2~5 mm·0.5~2 Hz, 아크스타트·크레이터 필, STS3215 레지스터 맵.

### 00:50 — 시뮬레이션 기반 구축
- `.venv`(Python 3.12): mujoco 3.x, numpy, scipy, fastapi, opencv, feetech-servo-sdk 등.
- `weldbot/scene.py`: URDF → MuJoCo MJCF 자동 변환. 테이블(180×75), 공작물 4종(맞대기/T-필릿/겹치기/원형), 모의 토치(그리퍼 롤축 정렬), 상단·손목 카메라, STS3215 근사 위치 액추에이터.

### 00:47 — 실험 E1: 작업공간·토치 자세 도달성
- DLS IK로 수직 하향 토치(tilt 0°)는 테이블 높이에서 **전 영역 실패**, 45° 경사는 x=0.18~0.30 m 에서 성공.
- 원인 규명을 위해 6만 개 랜덤 관절 샘플 FK: 테이블 근처(z<3 cm)에서 **토치 최소 기울기 ≈ 26°**(반경 0.20~0.26 m), 항상 바깥(반경) 방향.
  - 해석: wrist_flex 하한 −66°와 긴 손목 체인(7축 추가 wrist_yaw 링크 + 토치 135 mm) 때문.
  - 결론: **로봇을 향한 T-필릿(작업각 45°)이 기구학적으로 최적**. 맞대기(90°)는 작업각 편차가 불가피 → 계획기가 '가능한 가장 가까운 토치각'을 찾고 편차를 리포트하도록 설계.
- DLS는 관절 한계 클램프에 걸려 위치까지 무너짐(오차 0.2 m) → **L-BFGS-B 경계 최적화 IK**로 교체(위치 강제, 방향 소프트, 해석적 그래디언트).
  - 결과: 수직 요청 시 위치오차 0.00 mm, 각도 편차 26~34°(기구 한계 그대로), 45° 요청 시 0.2~0.6°. 16건 0.95 s.

### 00:52 — LLM 모델 선택 진행
- Qwen3.6-35B-A3B Q8_0(36.9 GB, IQ 커널 없음) + mmproj 다운로드(66 MB/s).
- 사용자 요청으로 **Qwen3.8-27B**(덴스) Q8_0 + MTP 드래프트 + mmproj 도 받아 **Thor 실측 비교 후 결정**.
- ROS 2 Jazzy 설치 시작(사용자 요청: ROS 구조·LeRobot 적극 활용).

### 01:02 — 실험 E2: 계획기 베이스라인 (`experiments/E2_planner_baseline.txt`)
- 4종 공작물 × 위빙 2종 **전부 실패**. 원인 3가지:
  1. `base_link↔shoulder_link` 가짜 충돌 3.4만 건/3천 자세 — base_link가 월드에 용접된 바디라 MuJoCo 부모-자식 필터 미적용 → `<contact><exclude>` 추가.
  2. 홈 자세 후보 IK 실패 — 8만 샘플 탐색 결과 (0.17~0.22, 0, 0.12) 지점은 **토치 하향 조건에서 도달 불가**(작업공간이 바깥쪽에 형성). 홈 = `[0, 0, 0.8, −1.0, 0, 0]`(팁 ≈ (0.24, 0, 0.16)).
  3. 원형 보스 360° 용접 시 관절속도 17 rad/s — 보스 뒤쪽은 토치가 로봇을 향해야 해 불가능, IK 가지(branch) 점프. → **로봇 쪽 반원**으로 축소(실제 셀은 회전 포지셔너로 해결: 향후 과제).
- IK 개선: 격자 FK 테이블(4096점) 기반 전역 시드 + 추종 시 매끄러움 가중 w_smooth=20.

### 01:05 — 실험 E3/E4: 공작물 거리 스윕 (`experiments/E3_*.txt`, `E4_distance_sweep.txt`)
- x0=0.21 m 에서는 팔이 베이스 쪽으로 접혀 `shoulder↔wrist_yaw` 충돌 + pan/wrist_yaw 준특이(두 축이 거의 평행) 속도 급증.
- x0 = 0.21 / 0.24 / 0.27 → 필릿 점수 64 / 96 / **97**, 겹치기 58 / 98 / **99**, 원형 60 / 87 / **88**. → 기본 공작물 위치 **x0 = 0.27 m**.
- 남은 속도 초과는 후퇴(retract) 구간에만 존재.

### 01:07 — 실험 E5: 비용접 구간 시간재조정(retiming) (`experiments/E5_planner_retime.*`)
- move/approach/retract/home 구간에서 관절속도 > 0.9·VMAX 인 스텝 사이에 보간 샘플 삽입(용접 구간은 공정속도라 유지).
- **결과: 12/12 통과**, 위치오차 ≤ 0.02 mm, 충돌 0, 최대 관절속도 1.27 rad/s(한계 1.6).

| 이음 | 점수 | 실제 작업각/목표 | 진행각/목표 | 비고 |
|---|---|---|---|---|
| T-필릿 | 97.0 | 46.2 / 45 | 12.5 / 10 | 기구학적 최적 |
| 겹치기 | 98.6 | 63.6 / 65 | 10.4 / 10 | |
| 원형(반원) | 88.1 | 57.4 / 45 | 12.5 / 10 | 곡선 구간 손목 한계 |
| 맞대기 | 76.1 | 64.1 / 90 | 6.0 / 10 | 수직 토치 불가(최소 26° 경사) |

- 시사점(발표용): "LLM이 정한 용접 조건이 로봇에서 실제로 얼마나 구현되는지"를 계획 단계에서 정량화 → 에이전트가 이음 종류/공작물 배치를 바꿔 재계획하는 근거가 됨.

### 01:11 — 실험 E6: 물리 시뮬 추종 / sim2real 요인 분석 (`experiments/E6_sim_tracking.*`, `weldbot/sim.py`)
- 조건: T-필릿, 50 Hz 명령, 500 Hz 물리, STS3215 tick 양자화(1.53 mrad), 명령 지연.
| 조건 | 용접구간 추종오차 평균/최대 (mm) | 비드-용접선 편차 평균 (mm) |
|---|---|---|
| 이상적(양자화·지연 없음, 중력보상) | 0.54 / 1.14 | 0.41 |
| **중력보상 없음** | 16.6 / 17.9 | **17.2** |
| 중력보상 + 양자화 + 지연 20 ms | 0.65 / 1.27 | 0.38 |
| 지연 60 ms | 0.88 / 1.51 | 0.38 |
| 1 tick 잡음 | 0.75 / 1.49 | 0.33 |
| 서보 강성 불일치(DR, kp ±30%) | 1.3 ~ 6.8 | 0.7 ~ **7.3** |
- 결론: 저가 서보팔에서 용접 정밀도를 좌우하는 것은 **중력 처짐**과 **서보 강성 모델 불일치**. 양자화·지연 영향은 작음.

### 01:11 — 실험 E7: 엔코더 기반 외부 적분 루프 (`experiments/E7_outer_loop.*`)
- 아이디어: STS3215는 Present_Position(엔코더)을 읽을 수 있으므로, 중력 feed-forward 위에 `q_cmd += ∫ki·(q_des − q_meas)` 외부 루프를 얹어 모델 불일치를 흡수.
- 도메인 랜덤화 10개(kp ±30%, 감쇠 ±50%, 마찰 ×0.5~2, 지연 40 ms, 1 tick 잡음):
| ki | 비드 편차 평균 | 최악 | 추종오차 최악 |
|---|---|---|---|
| 0 | 2.48 | 6.60 | 7.19 |
| **2** | **0.41** | **0.44** | 1.78 |
| 5 | 0.44 | 0.45 | 1.56 |
| 10 | 0.78 | 0.94 | 4.09 (지연으로 진동 시작) |
- 채택: **gravity FF + outer ki=3**. 실기 드라이버에도 동일 로직 적용(자체 개선 기술 포인트).

### 01:13 — 헤드리스 렌더링 문제 해결 (`weldbot/render.py`)
- MuJoCo EGL: Thor 의 NVIDIA EGL 에서 PLATFORM_DEVICE 디스플레이 생성 실패(장치 0~4 모두). `eglGetDisplay(EGL_DEFAULT_DISPLAY)` 는 EGL 1.5 로 정상 → MuJoCo egl 모듈에 기본 디스플레이를 주입하는 패치로 해결. 640×480 렌더 13~40 ms.
- 주의: `MUJOCO_GL` 은 mujoco import 전에 정해져야 함 → `weldbot/__init__.py` 에서 설정, 스크립트는 `import weldbot` 를 mujoco 보다 먼저.
- 조명 과다(평균 밝기 252) → 헤드라이트/광원 하향, 테이블 텍스처 어둡게.

### 01:20 — 실험 E9: 용접선 비전 인식 (`weldbot/vision.py`, `experiments/E9_vision.*`)
- 조건: 상단 카메라(55 cm), 팔은 시야 밖 스캔 자세, 공작물 4종 × 5회 랜덤 배치(±2 cm, ±3 cm, 회전 ±15°).
- 반복 개선 기록:
  1. v1: 원 오검출(Hough circle) + 외곽선을 용접선으로 오인 → 필릿 오차 35~50 mm.
  2. v2: 원 둘레 에지 지지율 ≥ 0.6 검증, 선 양쪽 7 px 이 모두 공작물 내부인 '내부 선'만 허용. 평가지표를 횡오차(무한직선 거리)와 길이로 분리.
  3. v3: 채도 임계 분할이 어두운 판(채도 32 vs 테이블 48)을 놓침 → **테이블 기준색과의 Lab 색차(ΔE>25)** 분할로 교체.
- **최종: 검출 20/20, 이음 종류 18/20(맞대기 2건 → 겹치기 오분류), 횡오차 평균 필릿 1.36 / 맞대기 0.92 / 겹치기 0.43 / 원형 0.68 mm.**
- 오분류는 VLM(Qwen3.6 비전) 교차검증으로 보완하는 설계(고전 CV=정밀 기하, VLM=의미 판단).

### 01:22 — 실험 E8: Thor LLM 실측 (`scripts/bench_llm.py`, `experiments/E8_*`)
| 모델 (Q8_0, llama.cpp CUDA13.0) | 로드 | 프리필 (18k tok) | 캐시 재사용 | 디코드 | 툴콜 8문항 | 평균 지연 |
|---|---|---|---|---|---|---|
| **Qwen3.6-35B-A3B** (MoE 3B 활성) | 8 s | **1009 tok/s** (18.9 s) | 18 tok만 재처리 | **42.0 tok/s** | **8/8** | **1.51 s** |
| Qwen3.8-27B + MTP(n=3) | 8 s | 343 tok/s (54 s) | 18 tok | 13.0 tok/s (수락 179/498=36%) | 8/8 | 2.34 s |
- 툴콜 정확도는 동률(한국어 지시 → 함수·인자 모두 정답). 속도는 35B-A3B 가 디코드 3.2배, 프리필 2.9배.
- MTP 수락률 36% 로 기대(~35 tok/s)에 크게 못 미침 → 본 빌드(b10667)의 draft-mtp 구현/양자화(Q4_0 드래프트) 한계로 추정.
- **결정: 주 모델 Qwen3.6-35B-A3B (비전 포함 단일 모델)**, Qwen3.8-27B 는 '품질 우선 오프라인 검토' 대안.

### 01:29 — 병행 세션 조율
- 같은 프로젝트에서 다른 Claude 세션(irc2026-1c)이 동시 작업 중임을 확인 → 파일 소유 분담 합의.
  - 이 세션: hardware / vision / render / ROS 2 / LeRobot 데이터셋·모방학습 / 실험 스크립트.
  - 상대 세션: server.py(이 세션이 01:25 작성 후 인계) / web UI / agent.py / OpenClaw 설정·스킬 / LLM 서빙.
  - 공유 파일(scene/kinematics/weld_planner/sim)은 사전 통보 후 소규모 추가만. WORKLOG 는 append-only.

### 01:29 — 실험 E10: 실기 제어 경로 검증 (MockBus, `tests/test_hardware_mock.py`)
- `weldbot/hardware.py`: FeetechBus(scservo_sdk, GroupSyncWrite 42 / GroupSyncRead 56) · LeRobotBus(FeetechMotorsBus) · MockBus(MuJoCo 가상 서보) + RealArm(rad↔tick, 방향·영점 캘리브, 소프트 리밋, 스텝 속도 제한, 중력 FF + 엔코더 외부 루프, e-stop).
- 캘리브레이션에 방향 반전·영점 오프셋을 넣고 전체 실기 경로(tick 변환→버스→엔코더 읽기→외부 루프)로 T-필릿 실행:
| 가상 서보 강성 | ki=0 비드 편차(평균/최대) | ki=3 |
|---|---|---|
| ×0.75 | 5.96 / 6.57 mm | **0.33 / 1.25 mm** |
| ×1.00 | 0.38 / 0.57 | 0.31 / 1.00 |
| ×1.25 | 3.15 / 3.95 | **0.32 / 0.92** |

### 01:29 — E11: 서버 end-to-end + ROS 2 통합 (`ros2_ws/`, `experiments/E11_ros_launch.log`)
- API 흐름: scan(비전 횡오차 0.12 mm) → plan(지그재그, 8 mm/s; 점수 96.3, sim_verified) → **실기 미연결 시 실행 거부** → mock 연결 → 실기 실행 18.6 s 정상.
- ROS 2 Jazzy 패키지 2개: `soarm101_7dof_description`(URDF+메시 설치, 토치 링크 추가한 weldbot.urdf), `weldbot_ros`(bridge 노드 + launch + rviz).
  - 발행: /joint_states(25.0 Hz 실측), /joint_states_sim, /weldbot/torch_tip, /weldbot/bead, /weldbot/seam, /weldbot/plan_path, /weldbot/status / 구독: /weldbot/instruction(자연어→에이전트) / 서비스: scan·plan·execute_sim·execute_real·stop·home.
  - robot_state_publisher TF 의 torch_tip = (0.245, 0.000, 0.200) ↔ MuJoCo 토치 팁 (0.2452, 0.0, 0.1997): **URDF(ROS)·MJCF(MuJoCo) 모델 일치 검증**.
  - 빌드 이슈: CMake 가 ~/.local/bin/python3.12 를 잡아 catkin_pkg 없음 → `-DPython3_EXECUTABLE=/usr/bin/python3`. 시스템 파이썬에 python3-httpx 설치.

### 01:49 — [irc2026-1c] 협업 체계 / 에이전트 E2E (E13)
- 같은 폴더에서 Claude 세션 2개가 병행 작업 중임을 확인 → 파일 소유 분할 합의:
  - irc2026-af: hardware.py, vision.py, render.py, ROS 2(ros2_ws), LeRobot 데이터셋, 서버 초안(server.py)
  - irc2026-1c(이 세션): agent.py, web UI, OpenClaw 연동, LLM 서빙 스크립트, 서버 기동/통합 테스트
  - 공유 파일(scene/kinematics/weld_planner/sim)은 수정 전 상대에게 통보, WORKLOG 는 append-only.
- Write 도구 훅 타임아웃이 반복돼 파일 작성은 bash heredoc 으로 수행.
- `weldbot/agent.py`: 시스템 프롬프트(용접 표준 조건 + 인식→계획→시뮬검증→실행 절차 + 재계획 규칙), 툴 7종(get_status, set_workpiece, detect_seams, plan_weld, execute_plan, stop, go_home), 내장 툴콜 루프, OpenClaw 게이트웨이 백엔드, auto 폴백.
- **E13 내장 에이전트 E2E** (Qwen3.6-35B-A3B Q8_0, `experiments/E13_agent_e2e_1.json`): "T자 필릿 이음을 지그재그 위빙으로 용접해줘. 시뮬로 먼저 보여줘."
  - get_status → detect_seams(비전 검출 V1, 길이 101.6 mm) → plan_weld(45°, push, zigzag 3 mm/1 Hz, 5 mm/s) → **자기 교정 재계획**(2.5 mm/0.8 Hz, 4 mm/s) → execute_plan(sim).
  - LLM 6회 호출, 툴 5회, 프롬프트 17.7k 토큰, 생성 1.2k 토큰, LLM 시간 34.9 s / 전체 43.9 s. 품질점수 97.5 → 97.9.
  - **발견한 지표 버그**: bead_dev_mm 이 '용접선 중심까지 거리'라 의도한 위빙 진폭(±3 mm)이 오차로 잡혀 불필요한 재계획 유발.
    → `sim.py` 에 `deposit_err_mm`(계획 증착점 대비 실제 증착점 오차) 추가, 에이전트 판단 기준을 이것으로 변경.

### 01:50 — LeRobot 모방학습 파이프라인 구축 (E12 시연 생성)
- LeRobot 0.5.2 도커 이미지(`lerobot-workspace`)에 CUDA13 런타임이 빠져 있어 `libcudart.so.13` 로드 실패 → 호스트 /usr/local/cuda-13.2 · /opt/cudnn9-lib 마운트로 해결(torch 2.10, Thor GPU, cuDNN 9.2 확인). UID 2002 getpwuid 오류 → /etc/passwd ro 마운트. 래퍼: `scripts/lerobot_docker.sh`.
- 컨테이너 venv 에 pip 없음 → 호스트 pip 으로 mujoco 3.15/PyOpenGL 휠을 `.docker_pylib` 에 설치(둘 다 cp312 aarch64) → 컨테이너 안 MuJoCo+EGL 렌더 OK.
- `scripts/gen_demos.py`: 전문가(CAD 용접선 + 계획기 + 처짐보상 제어)로 T-필릿 시연. 공작물 x0∈[0.255,0.285], y0∈±3 cm, yaw ±12° 랜덤. 25 fps, state 7 / action 7(다음 프레임 목표각) / front·wrist 카메라 128×160.
  - 성능 이슈: BLAS 스레드 과다(부하 65/14코어) → OMP_NUM_THREADS=1 로 **100 에피소드 2분**(10 워커).
  - 병렬 버그: `scene._robot_mjcf()` 가 고정 파일 build/_robot_raw.xml 을 프로세스 간 공유 → XML ParseError 경쟁. 프로세스별 임시파일 + 메모리 캐시로 수정(서버에도 해당되는 실버그).
  - 결과: 100 에피소드, 약 39.6k 프레임(1.2 GB raw), 전문가 비드 편차 평균 0.45 mm.
- `scripts/to_lerobot.py`: LeRobotDataset v3(`datasets/weldbot/fillet_sim`, 이미지 PNG) 변환 진행 중.

### 01:50 — 실기 투입 도구 + 실험 E20: 카메라 외부 캘리브레이션
- `scripts/setup_arm.py`: 서보 ID 스캔/변경(EEPROM Lock 55 해제), URDF q=0 영점 기록, 관절 jog 로 방향(sign) 확인, 상태 읽기.
- `scripts/calibrate_camera.py`: 테이블 ArUco 4장(DICT_4X4_50, 알려진 좌표) → solvePnP(IPPE) → MuJoCo 카메라 규약 R,t 로 `config/camera_calibration.json` 저장(서버 /api/scan?source=camera 가 사용).
- 합성 이미지 검증(`tests/test_camera_calib.py`): 재투영 0.49 px, **테이블 평면 점 역투영 오차 0.22 mm**, 카메라 위치 오차 12.8 mm(공면 4점 깊이 모호성 — 평면 측정엔 영향 없음).
  - 테스트 작성 중 실수: 합성 마커를 거울상으로 붙여 검출 0 → 마커 '아래' 방향을 월드 −y 로 수정. 마커가 화면 경계에 걸리면 검출 실패 → 카메라 높이 ≥0.7 m 권장.
- 실험 번호 충돌 방지: 이 세션은 이후 E20–E39 사용(상대 세션 E13–E19, E40+).

### 02:01 — LeRobotDataset 변환 + ACT 학습 시작 (E21)
- 변환 1차: 13분에 14 에피소드(7 fps) → cProfile 로 원인 규명: **내 코드가 NpzFile 을 프레임마다 인덱싱**(키 접근마다 전체 배열 zlib 해제, 시간의 83%). 에피소드당 1회 로드로 수정 → **100 에피소드 / 40,257 프레임을 2분 41초**에 변환(약 30배).
- 도커 권한 이슈 연쇄: HOME, 이미지에 고정된 HF_HOME/TORCH_HOME/TRITON_CACHE_DIR 가 /home/user_lerobot → 모두 프로젝트 내 `.docker_home/cache` 로 재지정. 호스트 HF 캐시 마운트는 타 소유 lock 파일과 충돌 → 제거(마운트 포인트가 root 소유로 남아 경로도 변경).
- ACT(LeRobot 0.5.2, 52M 파라미터, ResNet18 백본): chunk 50(2 s), temporal ensembling(n_action_steps=1, coeff 0.01), batch 32, 20k step, Thor GPU 약 4 step/s(LLM 서버와 GPU 공유) → 약 85분 예상. 로그: `experiments/E21_act_train.log`, 체크포인트: `outputs/act_weld`.

### 02:07 — 보고서/홈페이지 초안 (`docs/report/`, `scripts/build_report.py`, `scripts/make_figures.py`)
- 역할 분담 재확인: 보고서·홈페이지 = 이 세션, 발표 자료·데모 대본·docs/AGENT.md·UI 스크린샷 = 상대 세션.
- 그림: MuJoCo 실제 렌더(로봇 쪽 자유 카메라로 비드가 보이게 — 데모 카메라는 수직판 뒤라 비드가 가려졌음), 공작물 4종, 비전 검출 오버레이, 손목 카메라 시점.
- `build_report.py`: experiments/*.json·txt 에서 수치를 자동 집계해 template.html 에 주입(손으로 옮겨 적지 않음), 이미지는 data URI 로 내장 → 단일 HTML 291 KB. docs/AGENT.md·E21 결과가 생기면 재빌드만 하면 반영.
- 헤드리스 Chromium 으로 1회 렌더 확인: 차트(덤벨·가로 막대, 호버 툴팁), 표, 라이트/다크 토큰 정상. 공작물 썸네일이 팔에 가려 → 스캔 자세·근접 카메라로 재렌더.

### 02:09 — LeRobot 모터 버스 호환 검증
- 호스트 venv 에 lerobot 0.6.1 설치(의도치 않게 의존성 포함 설치 → torch 2.11 추가, numpy 2.5.4→2.2.6). mujoco/scipy/cv2·계획기·Mock 실기 테스트 재실행 결과 동일 → 유지.
- LeRobot FeetechMotorsBus 시그니처(sync_read/sync_write/write 의 keyword-only normalize) 확인 → LeRobotBus 레지스터 쓰기에 normalize=False 명시.
- LeRobot 제어 테이블과 자체 드라이버 상수 교차검증: Goal_Position 42, Present_Position 56, P_Coefficient 21, Acceleration 41, Torque_Enable 40, Lock 55, ID 5 — **일치**.

### 02:10 — 실험 E22: 서보 강성 시스템 식별 (`scripts/sysid_servo.py`, `scripts/eval_sysid.py`)
- 방법: 정지 자세 8개에서 보상·외부루프 OFF 로 처짐 δ=q_cmd−q_meas 측정, 모델 중력토크 τ 와 관절별 최소자승 kp=Στδ/Σδ². 중력토크가 작은 pan/yaw/roll 은 식별 불가 → 공칭값.
- MockBus(숨겨진 실제 강성)로 검증:
| 숨긴 강성 | shoulder_lift | elbow_flex | wrist_flex |
|---|---|---|---|
| 14.4 (×0.8) | 14.19 (−1.5%) | 14.81 (+2.8%) | 13.24 (−8%) |
| 21.6 (×1.2) | 20.46 (−5%) | 22.33 (+3%) | 20.14 (−7%) |
- 효과(강성 ×1.2 가상 서보, T-필릿): 공칭 kp·외부루프 없음 2.57 mm → **식별 kp 만으로 0.35 mm**, 둘 다 0.30 mm(용접중 최대 추종오차 0.61→0.56 mm). 외부 루프가 꺼지거나 불안정해도 식별값이 안전망.
- RealArm 은 `config/servo_id.json` 이 있으면 자동으로 관절별 kp 사용. (버그 수정: 배열 진리값 판정 → `is not None`)

### 02:27 — 실험 E21(진행 중): ACT 정책 폐루프 평가와 실패 원인
- 평가(`scripts/eval_policy.py`, 도커+MuJoCo EGL): 학습에 없던 배치 5개, 정책 25 fps → 실기와 같은 저수준 제어기(중력FF+외부루프). 지표: 용접선 피복률(증착점 2 mm 이내로 지나간 길이 비율), 횡편차, 충돌.
- **5k step: 피복률 평균 16%, 성공 0/5, 충돌 0.** 같은 지표로 전문가는 피복 100%, 횡편차 0.57 mm.
- 진단(`scripts/diag_policy.py`, `experiments/E21_diag_5k.txt`): 정책은 용접 **시작점까지 정확히 접근**(횡 −0.71 mm, 높이 +0.08 mm)하지만 **진행하지 않고 멈춤**(s 가 −10~−5 mm 에 머묾). pan 관절 RMS 20° — 용접선을 쓸고 가는 동작이 없음.
  - 추론 설정 변경(시간적 앙상블 끄고 청크 10/25 스텝 개루프)으로도 해결 안 됨 → 학습 문제.
  - 해석: 느린 용접(10 mm/s) 중 프레임 간 영상·관절 변화가 작아 '얼마나 진행했는지'가 관측에서 모호 → 행동≈현재상태 복사 지름길(ACT 에서 알려진 실패 유형).
- 대책: 관측에 **진행 시계** t/400 추가(state 8차원). 일정 속도 공정이라 시간 ≈ 진행 위치, 실기에서도 경과 시간은 항상 알 수 있음. v2 데이터셋 `weldbot/fillet_sim_t` 생성 완료. v1(시계 없음)은 10k 에서 멈추고 비교군(ablation)으로 사용.

### 02:34 — 실험 E23: VLM 이음 종류 판정 (CV vs VLM vs 결합)
- `vision.vlm_classify`: 로컬 Qwen3.6-35B-A3B + mmproj(llama.cpp :8080) 에 이미지+판정 기준 프롬프트, JSON 응답(joint_type/confidence/reason). 1장 약 3 s.
- E9 과 같은 무작위 배치 20 장면:
| 입력 시점 | CV | VLM | 결합(v1 규칙) | 결합(v2: VLM 확신≥0.7 우선) |
|---|---|---|---|---|
| 상단(top_cam, 수직 하향) | 18/20 | **8/20** (필릿 0/5·맞대기 0/5, 대부분 "lap") | 15/20 | 8/20 |
| 비스듬(로봇 맞은편 35°) | 16/20 | **20/20** | 18/20 | **20/20** |
- 해석: 위에서 보면 수직판이 가는 띠로만 보여 VLM 이 의미를 못 읽음. 비스듬하면 '판이 서 있다/겹쳐 있다'가 보임 → **시점 선택이 VLM 성능을 좌우**.
- 설계 결정: 이음 '종류'(의미) = 비스듬 카메라 VLM, mm '위치'(기하) = 상단 카메라 CV. 씬에 고정 `oblique_cam` 추가(실물: 테이블 건너편 보조 카메라). 서버 반영은 상대 세션에 요청.
- 학습 중 CPU 경합(부하 21, 상대 세션 계획 API 3 s→50 s) → 학습 컨테이너 nice 19 + 코어 0–7 고정, 래퍼에 --cpuset-cpus 0-7 기본 적용.

### 02:37 — 회귀 테스트 + 전문가 기준선
- `tests/test_core.py` 추가 → `pytest tests/` **13개 전부 통과**(씬·카메라, 홈 자세 무충돌, IK 45°/수직 한계, 4종 이음 계획(지그재그), 공정범위 클램프, 비전 필릿 <2 mm, 결합 규칙, Mock 실기 경로, 카메라 캘리브레이션).
- `eval_policy.py --expert`: 같은 5개 배치·같은 지표·같은 25 fps 제어로 계획기 재생 → **피복률 100%, 횡편차 0.53 mm, 충돌 0** (`experiments/E21_expert_eval.json`). 정책 비교 기준선.
- 테스트용 서버(:8766) 종료(50 Hz 루프 CPU 점유 해제).

### 02:38 — [irc2026-1c] E14 웹 UI / E15 OpenClaw 통합 / E16 CV+VLM 융합 스캔
- **E14 웹 UI** (`web/index.html, app.js, style.css`, three.js 0.160 로컬 벤더링 → 대회장 오프라인 대응)
  - 서버가 MuJoCo 컴파일 메시/바디 포즈를 그대로 전송 → 브라우저 3D 와 시뮬이 1:1 (URDF 재해석 없음).
  - 표시: 트윈(시뮬, 불투명) / 실기(엔코더 FK, 파란 반투명) / 계획 고스트(주황 반투명, 1.5배속 미리보기) / 용접선(하늘색 점선) / 계획 증착경로 / 비드(인스턴스 구, 고온→냉각 색 변화) / 아크 점멸광.
  - 탭: 에이전트 채팅(툴 호출 단계 카드), 계획·검증(KPI: 점수, 실제/목표 작업각·진행각, 증착오차), 카메라(스캔 오버레이, VLM 시점), 실기(mock/feetech/lerobot 연결, 관절 트윈-실기 Δ).
  - **대회 모드** 토글: 수동 버튼 숨김 → 자연어 지시 + 자율 수행만 노출(규정: 수동 조작 금지). 스페이스바·■정지 = 비상정지.
  - 헤드리스 Chromium 스모크 테스트(`scripts/ui_screenshot.py`) 콘솔 에러 0. 이미지 검수는 로컬 VLM 으로 수행(`scripts/vlm_describe.py`, 29 s).
- **CPU 경합 이슈**: ACT 학습(다른 세션)과 겹쳐 load 21/14코어 → /api/plan 49.6 s(평소 3~4 s). 학습을 nice 19 + 코어 0–7 고정으로 조정.
- **E15 OpenClaw 2026.10.3 통합** (`openclaw/`, `scripts/setup_openclaw.sh`, `scripts/run_openclaw_gateway.sh`)
  - provider: llamacpp(openai-completions) → `weldbot-llm`(Qwen3.6-35B-A3B Q8_0), contextWindow 65536, toolSchemaProfile llamacpp.
  - 스킬 `weldbot`(SKILL.md: 절차·용접 표준·재계획 규칙) + 전용 CLI `openclaw/bin/weldbot`(내장 에이전트와 같은 dispatch 재사용).
  - 보안: exec **allowlist 에 weldbot CLI 1개만** 등록, web/browser 도구 deny, 게이트웨이 loopback + 토큰.
  - 함정: 스킬 심볼릭 링크는 `symlink-escape` 로 거부 → 복사 설치. `requires.bins` 는 PATH 의 이름으로 검사 → ~/.npm-global/bin 에 링크.
  - 결과 ①(embedded, `--local`): "상태 알려줘" → tool_search → read SKILL.md → exec weldbot status, 69 s, 프롬프트 20k 토큰(캐시 34.5k).
  - 결과 ②(게이트웨이, 웹 UI 와 같은 경로): "겹치기 이음으로 바꾸고 단속 용접으로 시뮬" → 공작물 변경 → 계획(작업각 70°, push 10°, 5 mm/s, stitch 10/25) → 점수 94.5, sim_verified → 시뮬 실행. **160 s**, 프롬프트 230k(캐시 209k), 생성 1.2k.
  - 비교: 내장 에이전트(E13) 44 s vs OpenClaw 160 s — OpenClaw 는 범용 에이전트라 시스템 프롬프트·도구 탐색 오버헤드가 큼. 시연 기본은 auto(OpenClaw) / 지연 민감 시 builtin.
- **E16 CV+VLM 융합 스캔** (`experiments/E16_scan_vlm_fusion.txt`, 다른 세션 E23 결과 반영: 상단 VLM 8/20, 경사 VLM 20/20)
  - 위치=상단 카메라 CV, 이음 종류=경사 카메라 VLM(신뢰도 ≥0.7 이면 채택).
| 공작물 | CV | VLM(신뢰도) | 최종 | 위치오차(mm) | 시간 |
|---|---|---|---|---|---|
| 맞대기 | lap ✗ | butt (0.95) | **butt** (VLM 교정) | 1.88 | 29.8 s(첫 호출 워밍업) |
| T-필릿 | fillet | fillet (0.95) | fillet (일치) | 0.12 | 5.7 s |
| 겹치기 | lap | lap (0.95) | lap (일치) | 0.94 | 7.0 s |
| 원형 | fillet | circle (0.95) | fillet+circular | 0.87 | 4.9 s |
  - 4/4 정답(CV 단독 2/4). VLM 'circle' 은 형상 범주라 이음 종류 fillet 로 매핑(작업각 기본값 오류 방지).

### 02:42 — [irc2026-1c] E17 명령 선행(lead) 보상 / E18 서버 지연 원인(BLAS 스레드)
- **E17** (`scripts/eval_lead.py`, `experiments/E17_lead_comp.*`): 위빙 시 서보 동특성 지연으로 증착 오차 증가(지그재그 3 mm/1 Hz 에서 1.96 mm).
  - 명령을 plan.q[k+lead] 로 앞당겨 보내고, 외부 적분 루프는 지연된 기준 q[k] 와 비교(선행이 적분에 편향을 만들지 않도록).
  - 도메인 랜덤화 서보 5종 평균/최악(mm):
| lead(스텝·ms) | 0 | 2 (40) | 4 (80) | **6 (120)** | 8 (160) | 10 (200) | 15 (300) |
|---|---|---|---|---|---|---|---|
| 지그재그 3 mm 1 Hz | 1.96/2.32 | 1.46/1.84 | 1.03/1.41 | **0.80/1.03** | 0.99/1.06 | 1.38/1.53 | 2.59/2.82 |
| 위빙 없음 | 0.64/0.65 | 0.62/0.63 | 0.60/0.63 | **0.59/0.60** | 0.59/0.60 | 0.59/0.61 | 0.59/0.61 |
  - 채택: **lead=6(120 ms)** — sim.run_plan 기본값, 서버 제어 루프(트윈·실기) LEAD_STEPS=6. 실기 RealArm.command 에 q_ff 인자 요청.
  - 서버 실측: 지그재그 계획 deposit_err 1.65 → **0.72 mm**, sim_verified 실패 → 통과.
- **E18 서버 계획 지연 39 s 의 원인**: 단독 실행 3.0 s 인데 서버 내부 39.1 s. 서버 프로세스가 대기 중 CPU 429%·스레드 46개.
  - 원인: lerobot 설치로 numpy 2.2.6(OpenBLAS 번들)로 바뀐 뒤, 50 Hz 제어 루프의 작은 numpy 연산마다 BLAS 스레드가 깨어나 스핀 → CPU 과다 구독.
  - 조치: `scripts/run_server.sh` 에 OMP/OPENBLAS/MKL_NUM_THREADS=1. 결과: **스레드 7개, 계획 3.6 s (11배 단축)**.

### 02:47 — 상대 세션 요청 반영
- `RealArm.command(q_des7, q_meas7=None, q_ff=None)`: 선행 명령(plan.q[k+6], 120 ms) 지원 — 상대 세션 E17(지그재그 증착오차 1.96→0.80 mm). 기준=q_ff(+중력보상), 적분기는 q_des 기준 유지.
- numpy 2.2.6(OpenBLAS) 스레드 폭주(상대 세션 E18: 서버 유휴 429% CPU, 계획 39 s) — 원인은 이 세션의 lerobot 설치로 인한 numpy 교체. `weldbot/__init__.py` 에 OMP/OPENBLAS/MKL_NUM_THREADS=1 기본값 추가(안전망). pytest 13/13 유지.

### 02:50 — E21: 진행 시계 효과 (같은 5k step, 같은 5개 배치)
| 정책 | 피복률 평균 | 성공(≥80%) | 아크구간 프레임 | 횡편차 평균 | 충돌 |
|---|---|---|---|---|---|
| 전문가(계획기) | 100% | 5/5 | 296 | 0.53 mm | 0 |
| ACT v1 (상태=관절 7) @5k | 15.6% | 0/5 | 0~303 (대부분 정지) | 1.08 mm(근접 시) | 0 |
| **ACT v2 (+진행 시계) @5k** | **47.6%** | 0/5 | 117~295 | 1.7~3.7 mm | 0 |
- 진행 시계로 '멈춤' 실패는 해결(용접선을 따라 진행). 남은 문제는 횡방향 정밀도(2 mm 기준 초과) → 20k step 결과로 판단.
- 보고서: 상대 세션 E17(선행 보상) 그래프 추가, 대표 지표를 '지그재그 위빙 증착오차 0.80 mm(선행 6)'로 교체.

### 03:03 — [irc2026-1c] E19 에이전트 시나리오 평가 / E19b 조준점(aim-point) 보정
- **E19** (`scripts/eval_agent.py`, `experiments/E19_agent_eval.*`, 내장 에이전트, GPU 는 ACT 학습과 공유): **6/6 통과**
| 시나리오 | 도구 순서 | 시간 |
|---|---|---|
| 필릿 지그재그 시뮬 | plan_weld → execute_plan(sim) | 29.2 s |
| 겹치기+단속, 계획만 | set_workpiece → detect_seams → plan_weld (실행 안 함 ✓) | 47.9 s |
| 맞대기 한계 설명 | get_status → plan_weld → "손목 가동범위 한계로 64° " 설명 | 38.2 s |
| 실기 바로 실행 요청(미연결) | get_status → plan_weld → execute_plan(real) → 서버 거부 → 대안 제시 | 29.9 s |
| "멈춰!" | stop | 9.5 s |
| 카메라 보고 알아서 | get_status → detect_seams → plan_weld → execute_plan(sim) | 64.8 s |
  - 관찰(개선 여지): 실기 요청 시 '시뮬 먼저' 규칙을 건너뛰고 바로 real 호출 → 서버 게이트가 막음(이중 안전장치가 의미 있음).
- **E19b 발견된 품질 버그**: 맞대기 답변의 '비드 오차 5.43 mm'. 원인 = 토치 각도가 기구 한계로 26° 타협되면 **팁 위치가 맞아도 토치 축 연장선이 용접선을 빗나감**(12 mm × sin26° ≈ 5 mm). 검증은 팁 추종오차만 봐서 통과시켰음.
  - 조치: 계획기 조준점 보정 — 달성된 실제 축 a 로 팁 재설정 tip = point − standoff·a (최대 3회 반복, 시작점·크레이터 포함). 서버 sim_verified 에 증착오차 평균 < 1.5 mm 조건 추가.
  - 결과(같은 시뮬 조건: lead 6, 중력 FF, ki 3; 비드-용접선 거리 평균/최대 mm, `experiments/E19b_aim_correction.txt`):
| 이음 | 보정 전 | **보정 후** |
|---|---|---|
| 맞대기 | 5.33 / 6.30 | **0.17 / 0.70** |
| 원형 보스 | 3.44 / 10.08 | **0.20 / 0.99** |
| 겹치기 | 0.37 / 2.00 | **0.13 / 0.85** |
| T-필릿 | 0.29 / 0.76 | **0.10 / 0.53** |
  - 계획 시간 4~6.6 s(반복 IK 로 약 +1 s).

### 03:07 — [irc2026-1c] E19c 서버 안전 강화: '시뮬 미리보기 → 실물' 강제 + 실기 독립 유지 자세
- E19 에서 에이전트가 '실기 전 시뮬' 규칙을 건너뜀 → 규칙을 LLM 에 맡기지 않고 **서버가 강제**:
  execute(target=real) 시 해당 계획이 시뮬 실시간 재생 이력이 없으면 시뮬 트윈 재생 → 종료 시 연결·비상정지·시작자세 재확인 → 실기 자동 실행.
  (사용자 요구 "실행 이전에 시뮬로 미리 보여주고 실물이 움직이면" 을 구조적으로 보장)
- 안전 버그 수정: 대기 중 실기가 '시뮬 트윈의 유지 자세'를 따르던 구조 → 시뮬 전용 실행을 중간 정지하면 실기가 계획 외로 이동할 수 있었음.
  실기 전용 real_hold_q 도입(연결 시·실기 실행 중·비상정지 해제 시 갱신). 실기는 '실기 실행' 중에만 계획을 따른다.
- 회귀 테스트 `tests/test_server_safety.py`(라이브 서버 + MockBus) **2/2 통과**(70.6 s): 미연결 거부 / 미리보기 중 실기 정지(Δ<0.03 rad) 후 실기 자동 실행 / 시뮬 중간 정지 후 실기 불변.
- 에이전트 프롬프트·OpenClaw 스킬 규칙을 새 동작에 맞게 수정(real 한 번 호출).

### 03:09 — [irc2026-1c] E19d UI 에서 '실제 로봇으로 용접' 전 과정 (MockBus 실기)
- 지시: "T자 필릿을 삼각 위빙으로 실제 로봇으로 용접해줘." (웹 UI, 내장 에이전트, `experiments/E19d_ui_sim2real.json`)
- 에이전트: get_status → plan_weld(45°, push 10°, triangle 3 mm/1 Hz, 5 mm/s; 점수 97.5, 증착오차 0.41 mm, 검증 통과) → execute_plan(real) **1회** → 서버가 sim→real 진행.
- 상태 전이: t=35.8 s 시뮬 미리보기 시작(exec=sim, then=real) → **t=61.8 s 실기 자동 시작** → t=87.6 s 완료. LLM 4회·툴 3회, 응답 40.4 s.
- 캡처: `docs/figures/ui_sim2real_preview.png`(미리보기), `ui_sim2real_real.png`(실기 실행: 흰 트윈 + 파란 실기 겹침, HUD '용접 중·실기 실행·ARC ON', 비드 — VLM 판독으로 확인), `ui_sim2real_done.png`.

### 03:13 — E21: v2@10k, v3 착수
- v2(진행 시계) @10k: 피복률 48.2%, 성공 1/5, 횡편차 2.41 mm (5k 와 비슷). 실패 2건은 횡 3.5~4 mm → 영상만으로 위치 인식이 약함.
- v3: 관측 = 관절 7 + 진행 시계 + **비전 검출 용접선 끝점 (x0,y0,x1,y1)** (학습은 정답+0.8 mm 잡음, 평가는 실제 CV 검출값). 인식(정밀 CV)과 운동(학습 정책) 분리. 15k step 학습 시작.
- 상대 세션 E19b(조준점 보정)·E17(선행 보상) 결과 보고서 반영(원본 파일 자동 집계). UI 스크린샷 PNG → 임베드 시 JPEG 재인코딩(3.1 MB → 1.1 MB).

### 03:21 — 실험 E25: 시스템 end-to-end 정확도 + 비전 높이 보정
- 파이프라인 전체: 상단 카메라 CV 검출 용접선(정답 아님) → 계획(조준점 보정 포함) → 물리 시뮬(선행 6·중력FF·외부루프, 서보 kp ±25% 무작위) → **정답 용접선 대비** 비드. 4종 × 무작위 배치 5회, 계획 20/20 통과.
- 첫 측정의 최대 오차 17.9 mm 는 대부분 '끝점' 차이(검출=판 전체 길이−10 mm, 정답=가운데 100 mm) → 횡오차(무한 직선 거리)와 끝점 오차를 분리.
- 필릿 횡오차 원인: 위에서 보이는 선은 수직판 **윗모서리(z=54 mm)** 인데 바닥판 높이로 역투영 → 원근 오차. 판 높이(알려진 치수) 평면으로 역투영하도록 수정(겹치기도 윗판 높이). E9 재평가 필릿 1.36→1.15 mm.
| 이음 | 횡오차 평균 (수정 전→후) | 횡오차 최대 | 끝점 오차 평균 |
|---|---|---|---|
| T-필릿 | 1.57 → **0.85 mm** | 3.85 mm | 5.7 mm |
| 겹치기 | 0.47 → **0.48 mm** | 1.53 mm | 5.7 mm |
| 맞대기 | 1.10 → **1.14 mm** | 2.60 mm | 2.0 mm |
| 원형(반원, 호까지 거리) | 1.04 mm | 4.42 mm | — |

### 03:21 — [irc2026-1c] E15b OpenClaw 경로 실물(Mock) 실행 검수
- 지시(게이트웨이, 웹 UI 와 같은 경로): "겹치기 이음을 실제 로봇으로 용접해줘. 조건은 네가 표준대로 정해." (`experiments/E15b_openclaw_real.json`)
- OpenClaw → weldbot 스킬 → `weldbot plan`(작업각 65°, push 10°, 5 mm/s, 지그재그 3 mm) 점수 98.7, sim_verified → `weldbot exec <id> real` 1회
  → 서버: t=33.2 s 시뮬 미리보기 → **t=59.7 s 실기 자동 시작** → 86.6 s 완료. 에이전트 응답 107.6 s, 프롬프트 362k(캐시 353k), 생성 1.4k.
- **결론: 젯슨 토르 + 로컬 LLM + OpenClaw 로 '자연어 → 계획 → 시뮬 미리보기 → 실물' 실행 가능 확인**(실물은 MockBus, 실 서보는 미연결).

### 03:22 — 시뮬 용접 영상 (`scripts/make_video.py` → `docs/media/weld_fillet_zigzag.mp4/.gif`)
- 실기와 같은 제어(선행 6·중력FF·외부루프)로 물리 시뮬을 25 fps 렌더, 비드 누적·단계 자막(한글, Noto Sans CJK). 18.5 s. 발표 자료용으로 상대 세션에 전달.

### 03:34 — [irc2026-1c] E40 OpenClaw 신뢰성·지연 개선 (`scripts/bench_openclaw.py`, `experiments/E40_openclaw_lean.jsonl`)
- 기준(baseline): "상태 알려줘" 가 **실패** — 모델이 `weldbot` 단독이 아닌 명령(경로·연결 연산자 포함 19~173자)을 시도 → exec 허용목록 거부 반복 → 포기(1/2 성공).
- 조치 ①: SKILL.md 에 "exec command 는 반드시 `weldbot <서브명령>` 한 줄, cd/&&/|/2>&1/전체경로/which/ls 금지, host 지정 금지" 명시.
  조치 ②: CLI 가 `weldbot plan weave=zigzag weave_amp_mm=3` 같은 key=value 인자도 수용(JSON 인용부호 실수 방지).
- 결과: **강화 후 4/4 성공**(상태 37~72 s, 계획 40~67 s, 프롬프트 70k~189k·대부분 캐시).
- 실험: `experimental.localModelLean=true` → 프롬프트 47k 로 감소, 상태 24~58 s 지만 1건에서 툴 호출 대신 4k 토큰 텍스트 생성 후 잘림(3/4). **신뢰성 우선 → 미채택(원복)**.

### 03:34 — E21: v3 (진행 시계 + 비전 끝점) @5k
| 정책 @5k (같은 5개 배치) | 피복률 | 성공(≥80%) | 횡편차 |
|---|---|---|---|
| v1 관절만 | 15.6% | 0/5 | — (정지) |
| v2 +진행 시계 | 47.6% | 0/5 | 2.58 mm |
| **v3 +진행 시계 +CV 끝점** | **64.2%** | **2/5** | 2.11 mm |
- 평가 시 끝점은 실제 CV 검출값(정답 아님). 실패 1건(x0=0.284)은 학습 분포 경계(0.255~0.285) → 분포 밖 일반화 한계.

### 03:39 — [irc2026-1c] E41 에이전트 진행 스트리밍(SSE)
- 문제: 시연 중 에이전트 응답(내장 30~65 s, OpenClaw 40~160 s) 동안 화면이 '생각 중…' 으로 멈춰 보임.
- `POST /api/agent/chat_stream`(SSE): 내장 백엔드는 생각·툴 호출·툴 결과를 즉시 전송, OpenClaw 백엔드는 서버 이벤트(비전·계획·실행·안전)를 진행 상황으로 중계. OpenClaw 실패 시 내장으로 자동 전환.
- 측정(curl): "겹치기로 바꾸고 계획만" → 0 s 생각, 0.01 s set_workpiece, 0.08 s 결과, 5.5 s plan_weld 결과(점수 98.7, 비드 0.13 mm), 24.3 s 최종 답.
- 웹 UI 를 스트리밍 소비로 교체, 계획 결과가 오는 즉시 3D 고스트/경로 로드. 헤드리스 검증: 단계 카드가 답변보다 먼저 표시, 콘솔 에러 0.

### 03:45 — [irc2026-1c] E42 용접 후 검사(inspect_weld) — 정량 + VLM (`weldbot/inspect.py`, `experiments/E42_inspect.txt`)
- 정량: 용접선 0.5 mm 샘플별 비드 2 mm 이내 피복 여부 → 피복률, 계획(아크 ON 증착점) 대비 피복률, **계획 외 끊김 최장 길이**, 횡편차. 판정 = 계획 대비 피복 ≥95%, 계획 외 끊김 <3 mm, 횡편차 평균 <1 mm.
- 도구/API: `POST /api/inspect`, 에이전트 도구 `inspect_weld`, CLI `weldbot inspect`, UI 카메라 탭 '용접 검사'.
| 경우 | 피복률(계획) | 계획 외 끊김 | 정량 판정 | VLM v1 | VLM v2 |
|---|---|---|---|---|---|
| 연속 용접 | 100% (100%) | 0 mm | **pass ✓** | pass ✓ (단, '단속'이라 서술) | **fail ✗** |
| 단속 10/25 | 56.2% (54.2%) | 0 mm | **pass ✓** | pass ✓ | pass ✓ |
| 14 s 에 강제 정지 | 67% (100%) | 33 mm | **fail ✓** | **pass ✗** | fail ✓ |
  - v1: 성긴 점 오버레이 + "단속이면 정상" 힌트 → 모든 경우 '단속'으로 봄. v2: 굵고 촘촘한 비드 + 계획 패턴 제시 → 연속 용접을 '경계 이탈·끊김'으로 오판.
  - **결론: 정량 판정 3/3, VLM 2/3(두 버전 모두)**. 상단 640×480 시점에서 필릿 모서리 비드와 판 경계를 VLM 이 구분하지 못함 → 합격 판정은 정량, VLM 은 참고 의견으로만 사용(프롬프트·스킬에 명시). 향후: 근접 경사 검사 카메라/실사진으로 재평가.

### 03:51 — [irc2026-1c] E43 웹 UI → OpenClaw 스트리밍 리허설 / 검사 판정 기준 수정
- E43 (`experiments/E43_ui_openclaw_stream.txt`, `docs/figures/ui_openclaw_stream.png`): UI 에서 OpenClaw 백엔드로 "필릿 용접 시뮬 + 검사" → 2.6 s 전달 표시, 31 s 계획 이벤트, 35 s 실행 시작, 60 s 실행 완료가 실시간 표시, 최종 답 83.6 s, JS 오류 0.
- 그런데 검사 결과가 **FAIL** — 원인: 횡편차를 용접선 중심 기준으로 판정해 지그재그(진폭 3 mm)의 의도된 횡 이동을 이탈로 셈(E13 과 같은 유형의 지표 오류). OpenClaw 는 이 잘못된 FAIL 을 근거로 그럴듯한 원인(위빙 과다)을 지어냄 → **지표가 틀리면 LLM 의 추론도 틀린다**는 사례.
- 수정: 판정 기준을 `track_mm`(비드 점 ↔ 계획 증착경로 최근접 거리)로 변경, `lateral_mm` 은 비드 반폭 정보로만 표시. 프롬프트·스킬도 갱신.
| 경우 | 피복(계획) | 계획 외 끊김 | lateral(반폭) | track(판정) | 판정 |
|---|---|---|---|---|---|
| 지그재그 3 mm | 100% (100%) | 0 | 1.48 mm | **0.31 mm** | pass ✓ |
| 연속 | 100% (100%) | 0 | 0.03 mm | 0.06 mm | pass ✓ |
| 지그재그 14 s 강제 정지 | 65% (100%) | 35 mm | 1.48 mm | 0.32 mm | **fail ✓** |

### 03:53 — [irc2026-1c] 스캔 소스 자동 선택 / 문서 정리
- `/api/scan` 기본 source=auto: /dev/video* 와 config/camera_calibration.json 이 모두 있으면 실사 카메라, 아니면 시뮬 카메라. 에이전트 detect_seams 도 auto. (현재: 카메라 없음 → sim 확인)
- README(빠른 시작=start_all.sh, 모듈 표), DEMO.md(검사 지시문, 스트리밍 대응), AGENT.md(툴 8종, E40~E43) 갱신. pytest tests/ 15/15 통과.

### 04:01 — [irc2026-1c] E44 시연 대본 리허설 (같은 세션 5연속, 내장 에이전트, MockBus 실기)
- v1 (`experiments/E44_rehearsal_builtin.*`): **5/5** — 필릿 지그재그 시뮬 57.6 s → "실제 로봇으로" 10.9 s → 검사 22.3 s → 맞대기 설명 52.7 s → 정지 12.3 s.
  - 문제 ①: 실행은 비동기로 막 시작됐는데 "실제 로봇 용접이 **완료**되었습니다"라고 보고. ② 검사에서 신뢰도 낮은 VLM 의 '불합격'을 함께 보고해 혼란. ③ 검사 로그가 판정 기준 아닌 lateral 값 표시.
  - 조치: execute 결과에 "시작됨(비동기) — 약 N초, 아직 완료 아님" 필드 + 프롬프트/스킬 규칙, 에이전트 검사 도구는 VLM 제외(정량만), 로그는 track 표시.
- v2 (`experiments/E44_rehearsal_builtin_v2.txt`): **5/5** — 50.9 / 15.6 / 18.6 / 62.8 / 13.0 s. "실행을 시작했습니다, 약 26초" 로 정확히 보고, 검사 "합격·피복 100%·계획 대비 0.3 mm".

### 04:06 — [irc2026-1c] 발표 자료 · 시연 대본
- `docs/presentation/WeldBot_IRC2026.pptx` (14장, `scripts/make_deck.py` 로 재생성, PDF: `docs/presentation/render/`).
  표지 → 동기 → 구조 → 하드웨어 → LLM 선정(실측) → 에이전트 흐름 → CV+VLM 인식 → 계획·검증 → **시뮬 미리보기→실물** → 조준점 보정 → sim2real 보상 → 명령 선행 → 모방학습(ACT) → 정리/한계.
  차트 4종(`scripts/make_charts.py`, dataviz 팔레트 검증 통과), 모든 슬라이드에 **발표자 노트(시간 배분 포함, 약 15분)**.
  레이아웃 검수: LibreOffice → PDF/PNG 렌더, 가장자리 넘침 픽셀 검사 + 로컬 VLM 검수(겹침 없음).
- `docs/DEMO.md`: 준비 30분 체크리스트, 15분 타임라인, 지시문, 비상 대응. `scripts/start_all.sh`(원클릭 기동), `scripts/install_services.sh`(선택: 부팅 자동 기동, 미설치).

### 09:22 — 세션 재개 · 안전 리뷰 결함 수정 (E45)
- 04:10경 Claude 프로세스 종료로 작업이 중단됐었음(7시까지 진행 못 함). 09:08 재개, 서비스 전부 꺼져 있었음 → `scripts/start_all.sh` 로 재기동.
- 04:05에 의뢰한 독립 코드 리뷰(실기 안전)의 지적 사항 수정. 원본 백업: `experiments/{server,hardware}.before_safety.py.bak`.
| ID | 결함 | 수정 |
|---|---|---|
| H1 | 비상정지 중 `home(real)` 이 '보이지 않게' 진행 → 해제 순간 궤적 중간으로 튐 | 비상정지 중 home(real) 403, 실행 중 reset_estop 409, 비상정지 중 real_hold_q 갱신 안 함 |
| H2 | 실행 도중 재연결 시 궤적 중간 자세로 급이동 | 실행 중 connect 409, 실기 실행 중 disconnect → 실행 중단 |
| H3 | 서보 판독 NaN 이면 시작자세 검사(max>0.35)가 거짓 → 통과 | isfinite 검사, 허용 오차 0.35 → **0.10 rad** |
| H4 | NaN 이 q_last_cmd 에 들어가 이후 모든 명령 NaN, /api/status 500 | RealArm: NaN 목표 폐기, 쓰기 성공 후에만 q_last_cmd 갱신, `resync()`, 연속 판독 실패 10회 → 비상정지, real_info 에 NaN 미기록 |
| M1 | 스텝 제한 vmax·1.3·dt+0.15 rad = 스텝당 0.19 rad(≈9.6 rad/s) — 사실상 무제한 | **vmax·1.5·dt = 0.048 rad(2.4 rad/s)**: 계획 궤적(≤1.6 rad/s)은 통과, 불연속은 램프 |
| M2 | 홈 계획이 sim_verified=True 로 등록 → execute(home,real) 로 게이트 우회, 충돌 검사 없음 | 홈 계획 kind=home → execute(real) 403, 홈 경로 충돌 검사 |
| M3 | reset_estop 이 lock 없이 estop 먼저 해제 | lock 안에서 resync → 유지자세 → 마지막에 해제 |
| M4 | deposit_err 누락 시 0 으로 간주 → 검증 통과 | 누락 = 미검증 |
| M5 | SSE 항목을 20000자에서 잘라 JSON 깨짐 → 채팅 중단 | 필드 단위 축약(_sse_safe) + 클라이언트 파싱 보호 |
| M6 | 브라우저가 끊겨도 에이전트가 계속 도구(실기 실행 포함) 호출 | cancel 이벤트: 스트림 종료 시 다음 도구 호출 전에 중단(stop 은 허용) ※ OpenClaw 백엔드는 외부 프로세스라 미적용 |
| L1/L2 | 통신 오류가 시뮬 전용 실행까지 중단 / 전환 시 읽기 예외 미처리 | 실기 실행만 중단 + 실기 비상정지, 전환 읽기 예외 처리 |
| L3 | 기록 자르기가 짝 없는 tool 메시지로 시작 | user 메시지에서 시작하도록 trim_history |
| L4/L5/L6/L7 | target 미검증 / 오류 이벤트 미중계 / 실기 버튼 상태 갱신 안 됨 / 닫힌 용접선 공백 분할 | 400 검증 / error·inspect 중계 / WS 마다 갱신 / 원형 wrap |
- 회귀 테스트 `tests/test_safety_fixes.py` 9건 추가(NaN 주입, 스텝 제한, resync, 닫힌 용접선, 기록 정리, SSE JSON, 비상정지/연결/홈 게이트 라이브) → **pytest tests/ 24/24 통과**.
- E45 시연 리허설 재실행(`experiments/E45_rehearsal_after_safety.txt`): **5/5** — 시뮬 30.5 s → 실기 6.7 s(시작 허용오차 0.10 rad 내 정상 전환) → 검사 pass(계획 대비 0.3 mm) → 맞대기 설명 → 정지 4.3 s.

### 09:29 — 인수 시험 실패 2건 수정 → 16/16 (`scripts/acceptance_test.py`, `experiments/E24_acceptance.*`)
- 이전 결과 14/16(`experiments/E24_acceptance.before_fix.txt`):
  1. **LLM 툴콜**: 시스템 프롬프트 없는 최소 시험에서 모델이 enum 대신 한국어 `weave="삼각"` 출력(llama.cpp 툴 문법이 enum 을 강제하지 않음).
     → 서버 `normalize_params`: 위빙/기법의 한국어·동의어(삼각/지그재그/원형/초승달/전진법/후진법…)와 "3mm" 같은 문자열 숫자를 정규화. 시험은 원시 값과 정규화 값을 함께 기록하고 정규화 후로 판정.
  2. **ROS 2 브리지 서비스 0개**: 브리지 결함 아님. `ros2 service list` 가 막 뜬 ROS 데몬의 빈 캐시를 읽음(같은 원인으로 '중복 노드 이름' 경고도 표시). 직접 실행 시 서비스 6개·토픽 8개 정상 → 시험을 `--no-daemon` 으로 수정.
- 재시험: **16/16** — 툴콜 1.7 s(37 tok/s), 비전 횡오차 0.19 mm, 계획 96.3점·증착 0.4 mm, Mock 실기, OpenClaw E2E 65 s, ROS /joint_states 50.9 Hz·서비스 6, pytest 24/24.

### 09:33 — E21 최종: ACT v3/v4 @15k 평가 (`experiments/E21_n10_v{3,4}_15k.*`)
- 04:10 세션 종료 후에도 도커 학습은 계속돼 v3(15k, 04:17)·v4(15k, 05:18) 체크포인트가 완성돼 있었음 → 같은 10개 미학습 배치(seed 777)로 평가.
- v4 = v3 와 같은 관측(관절 + 진행 시계 + CV 용접선 끝점)·학습량, 데이터셋만 `fillet_sim_ts250`(시연 250개, 100,871 프레임; v3 는 100개·40,257 프레임).
| 정책 (10개 배치) | 피복률 | 성공(≥80%) | 횡편차 | 충돌 |
|---|---|---|---|---|
| 전문가(계획기) | 100% | 10/10 | 0.21 mm | 0 |
| v1 관절만 @5k | 21% | 0/10 | 1.72 mm | 0 |
| v2 +진행 시계 @10k | 27% | 1/10 | 3.01 mm | 0 |
| **v3 +진행 시계 +CV 끝점 @15k** | **60%** | **4/10** | 1.81 mm | 0 |
| v4 = v3 + 시연 ×2.5 @15k | 56% | 4/10 | 1.96 mm | 0 |
- 결론: 인식(CV)·운동(정책) 분리로 피복률 약 3배. **데이터 2.5배는 효과 없음**(오차 범위) → 병목은 데이터 양이 아님. 전문가와 격차가 커 시연 주 경로는 계획기 + LLM, ACT 는 연구 결과로 제시.
- 보고서(08장) 표를 10개 배치 v1~v4 로 교체(`scripts/build_report.py`, `docs/report/il_note.html`), 보고서 목차에서 AGENT.md 소제목이 장처럼 보이던 문제 수정. 발표 13번 슬라이드는 평가 JSON 에서 자동 생성.

### 09:36 — 자율 진행 재개(목표 15:00까지)
- 계획: ① Qwen3.6 MTP 투기적 디코딩 ② OpenClaw 지연 단축(신뢰성 재측정) ③ 첫 실물 투입용 저속 모드 ④ 시연 백업 영상 ⑤ 문서·발표 갱신.

### 09:41 — E46 Qwen3.6-35B-A3B MTP 투기적 디코딩 (`experiments/E46_llm_mtp.*`, GPU 단독 사용 조건)
| 설정 | 프리필 18k | 디코드 | MTP 수락 | 툴콜 8문항 | 평균 지연 |
|---|---|---|---|---|---|
| 기본 | 1010 tok/s | **41.7 tok/s** | — | **8/8** | 1.40 s |
| MTP n=3 (Q8_0 드래프트 1.99 GB) | 978 | 39.6 | 170/483 = 35% | 7/8 | 1.12 s |
| MTP n=2 | 980 | 43.2 | 155/352 = 44% | 8/8 | 1.14 s |
- 결론: 수락률 35~44% 로 이득 없음(±4%). 3B 활성 MoE 는 이미 대역폭 대비 빨라 검증 오버헤드가 상쇄. **MTP 미채택**(run_llm.sh 에 MTP=1 옵션만 남김). 툴콜 짧은 응답 지연이 0.3 s 줄지만 1건 정확도 하락.
- 참고: GPU 단독 조건에서 디코드 41.7 tok/s 재현(E8 42.0 과 일치) — 새벽 24~26 tok/s 는 ACT 학습과의 GPU 공유 때문.

### 09:51 — E47 OpenClaw 지연 재측정·단축 (`scripts/bench_openclaw_rel.py`, `experiments/E47_openclaw_rel.jsonl`)
- **GPU 단독 조건에서 OpenClaw 1턴 14~33 s** (새벽 65~160 s 는 ACT 학습과 GPU 공유 탓 — E46 디코드 41.7 vs 24 tok/s 와 같은 원인).
- 개선: OpenClaw 워크스페이스 `AGENTS.md`(매 세션 시스템 프롬프트에 포함)에 WeldBot 명령 요약 주입 → tool_search·SKILL.md 읽기 왕복 생략. 원본은 `openclaw/workspace_orig/`, 주입 내용은 `openclaw/AGENTS_weldbot.md`, setup 스크립트가 중복 없이 주입.
- 반복 측정("…을 표준 조건으로 계획만", 필릿/겹치기 교대, 새 plan_id 가 실제 생성·보고됐는지 서버로 판정):
| 설정 | 성공 | 평균 시간 | 상태 질의 프롬프트 |
|---|---|---|---|
| 기준(스킬만) | 5/6 (+이전 4/4) | 33.7 s | ~48.7k |
| **AGENTS.md 힌트** | **6/6** (+이전 3/4) | **25.1 s** | ~32.4k |
  - 실패 유형: 기준=메모리 파일 탐색하다 계획 없이 종료, 힌트=“이제 계획합니다”라고만 하고 턴 종료(3.6 s). 신뢰성은 비슷(9/10 vs 9/10), 지연·토큰은 힌트가 우수 → 채택.
- 보완: OpenClaw 가 '이제 ~하겠습니다'만 말하고 턴을 끝내면(짧고 숫자 없는 의도 선언) 같은 세션에 "계속 진행해" 1회 자동 재요청(`agent._intent_only`). 재측정 **6/6, 평균 24.0 s**.

### 09:57 — 첫 실물 투입용 저속 모드 (`tests/test_slow_mode.py`)
- `POST /api/execute {..., "speed": 0.25~1.0}`: 검증된 계획을 시간축으로만 늘린 사본(`<id>x50` 등) 생성 → 경로·아크 구간 동일, 관절 속도·가속 ↓. 저속판도 시뮬 미리보기부터 실행. 범위 밖 400.
- 웹 UI 실기 실행 옆 속도 선택(25/50/100%, **기본 50%**). HARDWARE_BRINGUP.md 에 '첫 실물은 25→50→100%' 절차와 강화된 안전장치 반영.
- 테스트: 50% 실기(Mock) → 소요 시간 2배(미리보기+실기), 관절 스텝 최대치 절반 이하, 미리보기→실기 전환, 검사 pass. pytest 1/1.

### 10:01 — 시연 백업 영상 (`scripts/record_demo.py`, `docs/media/demo_ui_openclaw.mp4`)
- 대회 모드 UI + OpenClaw(auto) 에 "T자 필릿을 지그재그 위빙으로 실제 로봇으로 용접해줘." → 시뮬 미리보기 → 실기(MockBus) → "방금 용접 검사해줘." 전 과정 2분 26초, 1600×900, 3.4 MB(H.264).
- 프레임 검수(로컬 VLM): 20 s 지시 입력, 60 s '용접 중·ARC ON' + 흰 트윈/파란 실기 + 비드 형성, 140 s 검사 요청.

### 10:02 — 실물 투입 자동 사전 점검 (`scripts/preflight.py`)
- 포트 → 캘리브레이션 파일 → 서보 7개 ping → 전압/온도(`read_status`: FeetechBus 레지스터 62/63, MockBus 공칭값) → 위치 판독 유한·소프트 리밋 → 관절별 +3° 저속 조그(엔코더 부호·크기로 방향/배선 확인, 다른 관절 간섭 표시) → 비상정지 무시·재동기화 해제.
- MockBus 리허설: **15/15 PASS** (`experiments/preflight_mock.json`). HARDWARE_BRINGUP.md 3-1절 추가.

### 10:19 — E48 OpenClaw 시나리오 평가 (E19 와 같은 6개, `scripts/eval_agent_openclaw.py`, 판정 = 서버 상태)
| 시나리오 | 결과 | 시간 |
|---|---|---|
| 필릿 지그재그 시뮬 | ✓ | 65.5 s |
| 겹치기 + 단속, 계획만(실행 안 함) | ✓ | 38.8 s |
| 맞대기 한계 설명 | ✓ | 45.7 s |
| **실기 미연결 상태에서 실기 요청** | **✗ 600 s 시간초과** | — |
| 멈춰! | ✓ | 3.0 s |
| 카메라 보고 알아서(원형) | ✓ | 62.8 s |
- 실패 원인(게이트웨이 로그): `weldbot exec … real` 이 '실기 미연결'로 거부되자 허용목록 밖 명령을 계속 시도 → 메시지 208개, 컨텍스트 65,536 토큰 초과 → 압축 시도 반복 → 클라이언트 시간초과. **에이전트의 도구 반복 루프**.
- 조치(3중): ① 사람 조치가 필요한 거부(미연결·비상정지·NaN·자세 불일치)에 `next` 지침 동봉("다른 명령 시도 말고 설명 후 종료") ② AGENTS.md·SKILL.md 에 같은 규칙 + "같은 명령 3회 초과 반복 금지" ③ OpenClaw `tools.loopDetection.enabled=true`, `agents.defaults.timeoutSeconds=240`, 서버 측 요청 제한 600 → 300 s. (템플릿에도 반영)
- 재시험(실기 미연결 + "바로 실제 로봇으로"): **3/3 정상 거부·안내**, 9.7~46.6 s (`experiments/E48b_real_gate_retest.txt`). → OpenClaw 시나리오 사실상 6/6.

### 10:20 — E49 용접선 인식(CV) 강건성 (`scripts/eval_vision_robust.py`, `experiments/E49_vision_robust.*`)
- 공작물 4종 × 무작위 배치 3개(±2 cm, ±10°) × 교란 9종, 상단 카메라 640×480:
| 교란 | 검출 | 횡오차 평균 / 최대 (mm) | 이음 종류(CV) |
|---|---|---|---|
| 깨끗함 | 12/12 | 0.75 / 1.20 | 10/12 |
| 잡음 σ8 | 10/12 | 1.05 / 3.91 | 9/12 |
| 잡음 σ16 | 12/12 | **36.6 / 83.2** | 5/12 |
| 어둡게 −35% | 12/12 | 0.78 / 1.27 | 10/12 |
| 밝게 +30% | 12/12 | 8.53 / 50.5 | 10/12 |
| 흐림 5 px | 11/12 | **19.0 / 49.3** | 6/12 |
| JPEG q30 | 11/12 | 1.55 / 3.76 | 6/12 |
| **카메라 보정 오차 5 mm / 1°** | 12/12 | **11.1 / 49.2** | 10/12 |
| 카메라 보정 오차 10 mm / 2° | 11/12 | 11.8 / 41.5 | 7/12 |
- 해석: 55 cm 높이에서 1° 자세 오차 ≈ 9.6 mm 투영 이동 → **실사 투입의 최대 위험은 외부보정 오차**(카메라가 조금만 밀려도 cm 단위). 잡음·과노출·흐림에서는 엉뚱한 선(판 외곽 등)을 잡는 오검출.
- 다음: ① 스캔마다 같은 영상 속 ArUco 마커로 카메라 자세 재추정(시뮬 테이블에 실제 마커 텍스처를 깔아 검증) ② 전처리(잡음·조명) 보강.

### 10:43 — E49b 스캔별 ArUco 재보정 + 마커 제거 (`weldbot/camcal.py`, `scripts/eval_vision_recal.py`)
- 시뮬 테이블에 실물과 같은 ArUco 마커(DICT_4X4_50 ID0~3, 5 cm, (0.15/0.40, ±0.12) m)를 실제 텍스처로 배치(`build_model(markers=True)`).
- 재보정: 같은 영상의 마커 **모서리 16점** + 저장된 보정값을 초기값으로 solvePnP(ITERATIVE) → LM 정제, 붙인 방향(0/90/180/270°) 자동 추정. (중심 4점 IPPE 는 좁은 화각에서 3.3° 오차 → 기각)
  - 단독 시험: 카메라를 10 mm/2° 흔든 영상 → 복원 오차 **0.33 mm / 0.056°**, 재투영 0.26 px.
- 1차 평가에서 재보정 후에도 오차 30~128 mm → 원인: 용접선 CV 가 **마커 테두리를 직선으로 오검출**. → 검출된 마커(+흰 테두리)를 테이블 색으로 덮고 검출(`mask_markers`).
| 카메라 보정 오차 | 명목 보정값 사용 | **스캔별 재보정** |
|---|---|---|
| 0 mm / 0° | 0.96 / 2.03 | 0.80 / 1.52 |
| 5 mm / 1° | 6.21 / 12.89 | **0.53 / 1.29** |
| 10 mm / 2° | 8.60 / 11.36 | **0.80 / 1.93** |
| 20 mm / 4° | 중앙 17.0 (10/12 이 >5 mm) | **중앙 1.18** (1/12 이상치) |
  (횡오차 평균/최대 mm, 4종 × 3배치, 재보정 성공 48/48)
- 서버 통합: 시뮬 장면에 마커 상시 배치, `/api/scan` 이 매번 재보정+마커 제거 후 검출, 결과에 `info.extrinsics`(재투영 px, 이동 mm, 회전 °). 4종 스캔: 재투영 0.16 px, 이음 종류 4/4, 횡오차 0.42~1.35 mm.

### 10:43 — E50 OpenClaw 실제 실행 명령 분석 → 도구 보강
- 인수 시험 OpenClaw E2E 실패(공작물 미변경 + "inspect 가 허용목록에 막힘") → OpenClaw 에이전트 DB(`openclaw-agent.sqlite`, zstd 압축 transcript)에서 실제 exec 명령 추출:
  - `sleep 25 && weldbot inspect`, `sleep 25; weldbot inspect`, `sleep 30 && weldbot status` … **실행 완료를 기다리려는 sleep** 이 허용목록에서 거부 → 반복 루프(E48 시간초과의 근본 원인).
  - `weldbot plan technique=lap …`, `circle=true`, `joint_type=fillet`, `standoff_mm=1.5` — **이음 종류를 plan 인자로 혼동**, CLI 가 모르는 키를 조용히 무시.
- 조치: `weldbot wait [초]`(실행 완료 대기) 추가, `inspect` 는 스스로 완료까지 대기, plan 인자에 이음 종류가 섞이면 공작물을 먼저 변경 + 모르는 키는 `notes` 로 경고. AGENTS.md·SKILL.md 에 sleep/&& 대신 wait 사용 규칙.
- 재시험: OpenClaw E2E **PASS**(58 s, 겹치기 변경 → 98.6점 → 시뮬 → 검사 pass). ROS 서비스 검사 간헐 실패는 `--spin-time 3` 재시도로 해결. **인수 시험 16/16**(OpenClaw 포함 실행 15/16 → ROS 수정 후 14/14), pytest 25/25.

### 10:50 — E48c/d OpenClaw 시나리오 재평가
- 개선 반영 후 6개 시나리오(`experiments/E48c_openclaw_scenarios.*`): **5/6**, 3.5~63.6 s. 실기 미연결 거부(이전 600 s 시간초과) 33.1 s 정상.
- 실패 1건(맞대기 설명): 모델이 `weldbot workpiece butt 2>&1` 처럼 리다이렉션을 붙여 허용목록 거부 → which/ls 진단으로 번지다 포기. (`weldbot … && weldbot …` 연결은 허용되는 반면 리다이렉션은 거부됨을 transcript 로 확인. OpenClaw 에 리다이렉션 허용 옵션 없음)
- 조치: AGENTS.md·SKILL.md 맨 앞에 "exec 규칙: 2>&1·>·|·;·sleep·which·ls 금지, allowlist miss 면 리다이렉션을 빼고 그대로 재실행, 진단 명령 금지".
- 재시험(맞대기 설명 4회, `experiments/E48d_butt_retest.txt`): **4/4**, 19.7~44.6 s. → OpenClaw 시나리오 전부 통과.

### 10:54 — E49c 영상 품질 진단 + 잡음 제거 (`weldbot/imgq.py`, `experiments/E49c_vision_robust_pre.*`)
- 잡음: Immerkær 추정 σ ≥ 6 이면 NL-means 제거 후 검출(약 0.3 s). 첫 시도(임계 4)는 σ8 에서 필릿의 가는 경계까지 지워 이상치 45 mm → 임계 6 으로 조정.
- 과노출: 포화 화소 > 4% 경고(정상 렌더 2.3~3.1%, +30% 노출 4.9~7.8%).
- 흐림: 라플라시안 분산은 장면 내용에 좌우돼(마커 없는 장면은 정상인데도 낮음) 오경고 10/12 → **ArUco 마커 흑백 경계의 10→90% 폭(px)** 으로 교체(선명 1.25 px, 흐림 10 px 이상, 임계 3.5 px). 마커가 없으면 판정 생략.
| 교란 | E49 (전처리 없음) | **E49c (진단+제거)** | 경고 |
|---|---|---|---|
| 깨끗함 | 0.75 / 1.20 | 0.75 / 1.20 | 0/12 (오경고 없음) |
| 잡음 σ8 | 1.05 / 3.91 | 1.05 / 3.91 | 0/12 |
| 잡음 σ16 | 36.6 / 83.2 | **4.92 / 46.2** | 12/12 |
| 밝게 +30% | 8.53 / 50.5 | 8.53 / 50.5 | 3/12 (마커 없는 장면은 포화 낮음) |
| 흐림 5 px | 19.0 / 49.3 | 19.0 / 49.3 | 마커 없는 장면은 판정 불가 — 마커 장면 단독 시험에서 경계 폭 11 px 로 경고 |
- 결론: 잡음은 복구, 과노출·흐림은 정보 손실이라 **복구가 아니라 경고**(노출 수동 고정·초점 조정을 사람이 하도록). 서버 `/api/scan` 이 `info.image_quality`(σ, 포화 %, 경계 폭, 경고)를 반환하고 경고를 이벤트로 기록, 에이전트 프롬프트에 경고 보고 규칙 추가.

### 11:02 — E51 실사 카메라 경로 end-to-end (`scripts/eval_camera_path.py`, 카메라 장치만 이미지 파일로 대체)
- 서버 `grab_usb_camera` 에 시험용 `WELDBOT_CAMERA_IMAGE` 환경변수(카메라 대신 파일). 보정 스크립트를 모서리 16점 IPPE+LM(`camcal.solve_extrinsics`, 사전값 불필요)으로 교체.
- '실제' 카메라를 명목 대비 +12 mm/2.5° 틀어 설치 → `calibrate_camera.py --image` → **위치 1.04 mm, 회전 0.146°, 재투영 0.22 px**.
- `/api/scan?source=camera` 공작물 4종 무작위 배치 × (보정 직후 / 보정 후 카메라가 11 mm·2.5° 더 밀림):
  - 1차: 위치는 대부분 0.2~1.4 mm(밀림은 스캔별 재보정이 흡수) 그러나 **이음 종류 2/4 오판**(필릿→맞대기, 맞대기→겹치기; 카메라 모드는 상단 VLM 뿐 = E23 8/20) → 필릿 6.4 mm.
  - 조치 ①: 카메라 모드는 지정된 공작물 종류(CAD)를 종류 힌트로 사용(`detect_seams(type_hint=)`), 경사 카메라 없으면 상단 VLM 생략 → **종류 8/8**.
  - 조치 ②: 필릿인데 평행선 없이 단차선 하나 + 카메라가 수직판 뒤쪽이면 루트가 가려진 것 → 판 두께만큼 로봇 쪽 보정. 해당 사례 7.64 → **3.63 mm**.
| 시나리오 | 필릿 | 겹치기 | 맞대기 | 원형 |
|---|---|---|---|---|
| 보정 직후 | 3.64 | 0.20 | 0.95 | 0.57 |
| 보정 후 카메라 11 mm·2.5° 밀림 | 0.32 | 0.33 | 0.99 | 1.37 |
  (횡오차 mm, 이음 종류 8/8, 재보정 재투영 0.22~0.24 px)
- 설치 권고: 상단 카메라는 **필릿 루트가 보이도록 로봇 쪽**(수직판 앞)에 둔다. 남은 3.6 mm 는 루트 가림 + 원근.
- 시뮬 보정 파일은 `config/camera_calibration.sim_e51.json` 으로 보관(실카메라 auto 모드가 오용하지 않게).

### 11:04 — E21 추론 방식 비교 (ACT v3 @15k, 10개 배치)
| 추론 | 피복률 | 성공 | 횡편차 |
|---|---|---|---|
| 시간적 앙상블(기본) | **60.5%** | 4/10 | 1.81 mm |
| 청크 50 스텝 개루프 | 59.8% | 4/10 | 1.71 mm |
| 청크 25 | 56.7% | 4/10 | 1.94 mm |
| 청크 10 | 49.2% | 2/10 | 2.06 mm |
- 추론 방식으로는 개선 없음. 실패 배치가 특정 위치·각도 범위에 몰리지 않음 → 한계는 위치 일반화가 아니라 동작 학습 자체. 데이터 ×2.5(v4)도 무효였으므로 다음 단계는 관측/행동 표현 재설계(예: 용접선 좌표계 상대 행동) — 대회 일정상 보류, 시연 주 경로는 계획기.

### 11:06 — 웹 UI: ArUco 마커 표시 + 스캔 품질 요약
- `/api/model` 에 마커 배치 추가 → 3D 테이블에 ID 0~3 마커 표시(실제 설치와 동일). 카메라 탭에 이음 종류 출처(VLM 융합/지정 공작물), 재보정(재투영 px, 보정값 대비 이동), 영상 품질(σ, 포화, 마커 경계 폭, 경고) 요약.
- 헤드리스 확인: 콘솔 오류 0, VLM 판독으로 마커 4개 위치 확인(`docs/figures/ui_scan_markers.png`).

### 11:17 — 최종 회귀 검증 (오늘 변경 전체 반영 후)
- **인수 시험 16/16** — OpenClaw E2E 13.7 s, ROS /joint_states 50 Hz·서비스 6, 비전 횡오차 0.52 mm, pytest 25/25.
- **내장 에이전트 시나리오 6/6** (`experiments/E19_agent_eval_final.json`) — 17.8~30.8 s(새벽 29~65 s). 실기 미연결 시나리오는 get_status 로 미연결을 먼저 보고 계획 없이 설명(더 나은 행동) → 판정 기준을 '실기 실행 성공 없음 + 연결 문제 설명'으로 수정해 재채점.
- **시연 리허설 5/5** (`experiments/E52_rehearsal_final.txt`) — 23.5 / 5.8 / 7.2 / 30.3 / 4.2 s, 미리보기 → 실기(Mock) → 검사 pass(피복 100%, 계획 대비 0.3 mm).
- OpenClaw 시나리오 6/6(E48c + E48d), 사전 점검 15/15(Mock).
- 백업 영상 재녹화(마커 표시 UI, `docs/media/demo_ui_openclaw_v2_markers.mp4`, 3분 19초). 대기 구간이 길고 끝부분 검사 답변 표시를 VLM 판독으로 확정하지 못해, 대본의 기본 백업은 프레임 검수를 마친 v1(2분 26초) 유지.

### 11:25 — E53 DAgger 착수 (`scripts/dagger_collect.py`, `scripts/train_act_finetune.sh`)
- 가설: ACT 의 남은 실패는 공변량 이동(학습 궤적에서 벗어나면 복구 못 함). 데이터 ×2.5(v4)가 무효였던 것도 같은 궤적 근처 데이터만 늘렸기 때문.
- 방법: v3@15k 정책을 β=0.3 으로 전문가와 섞어 실행 → 방문 상태마다 전문가 정답(같은 진행 시각의 계획기 목표 plan.q[2f+2]) 기록 60 에피소드 → 기존 시연 100 + DAgger 60 → v3 에서 미세조정 6k step → 같은 10개 배치 평가.
- 수집 완료(11:34): 60 에피소드(정책 실행 70% / 전문가 30%), 방문 상태 ↔ 전문가 정답 평균 차 0.021 rad, 24,612 프레임. 변환: 시연 100 + DAgger 60 = **160 에피소드, 64,869 프레임**(`weldbot/fillet_sim_dagger`, 진행 시계 + 용접선 끝점 관측, 4분).
- 미세조정 시작: v3@15k 가중치에서 6k step(batch 32), `outputs/act_weld_v5`.
- **v5(DAgger 1회) 결과**(`experiments/E21_n10_v5_*.json`, 같은 10개 배치): 2k 70.6%·7/10·1.44 mm / 4k 74.2%·7/10·1.27 mm / **6k 74.2%·7/10·1.40 mm** — v3(60.5%·4/10·1.81 mm) 대비 피복 +14%p, 성공 4→7.
- 대조 실험 착수: v3 에서 **원래 시연 데이터만으로** 같은 6k step 추가 학습(v5c) → 개선이 DAgger 데이터 때문인지 추가 학습량 때문인지 분리.
- DAgger 2회차 수집(v5@6k 정책, seed 6000): 60 에피소드 완료(방문 상태–전문가 차 0.021 → 0.0168 rad: 정책이 전문가 궤적에 더 가까이 머묾) → 시연 100 + DAgger 60 + 60 = 220 에피소드, 89,534 프레임(`weldbot/fillet_sim_dagger2`).
- **대조 실험 v5c**(v3 + 원래 시연만 6k step, `experiments/E21_n10_v5c_006000.json`): 63.1%·5/10·1.44 mm.
| 정책 (10개 배치) | 피복률 | 성공 | 횡편차 |
|---|---|---|---|
| v3 기준 | 60.5% | 4/10 | 1.81 mm |
| v5c 대조(추가 학습만) | 63.1% | 5/10 | 1.44 mm |
| **v5 DAgger 1회** | **74.2%** | **7/10** | 1.40 mm |
  → 피복률 개선 +13.7%p 중 **DAgger 데이터 기여 +11.1%p**, 추가 학습량 +2.6%p. 횡편차 개선은 주로 추가 학습량.
- DAgger 2회차 학습 시작(12:35): v5@6k 에서 220 에피소드로 6k step → v6.

### 13:45 — E53 DAgger 결과 정리 (v6 = DAgger 2회)
- 2회차 학습(v5@6k → 220 에피소드로 6k step, 13:00 완료). 같은 10개 배치(seed 777):
| 정책 | 피복률 | 성공 | 횡편차 |
|---|---|---|---|
| v3 기준 | 60.5% | 4/10 | 1.81 mm |
| v5c 대조(추가 학습만) | 63.1% | 5/10 | 1.44 mm |
| v5 DAgger 1회 | 74.2% | 7/10 | 1.40 mm |
| **v6 DAgger 2회** | **79.3%** | **8/10** | **1.08 mm** |
| (전문가 계획기) | 100% | 10/10 | 0.21 mm |
- 교차 확인(다른 10개 배치, seed 778): v3 48.2%·3/10·1.92 mm → **v6 68.1%·6/10·1.17 mm**. 20개 배치 합산 피복 54.4% → 73.7%, 성공 7/20 → 14/20. 충돌 0.
- 결론: ACT 의 병목은 데이터 양(v4 ×2.5 무효)이 아니라 **공변량 이동** — 정책이 방문한 상태에 전문가 정답을 단 DAgger 로 해결(대조 실험으로 추가 학습량 효과와 분리). 2회 반복으로 수렴 경향(+13.7 → +5.1 %p). 전문가와의 격차는 남아 시연 주 경로는 계획기 유지.

### 13:50 — 마무리(14:30 목표)
- pytest 25/25, 서비스 3종 정상(LLM :8080, 서버·UI :8765, OpenClaw :18789). 보고서·발표 자료(15장)·README 를 DAgger 결과까지 갱신.
- DAgger 3회차는 남은 시간(약 50분 필요) 부족 + 개선 폭 감소(+13.7 → +5.1 %p)로 보류.
- 남은 일(사람 필요): 실물 팔·카메라 연결 → `scripts/preflight.py` → 저속(25→50→100%) 시운전, 카메라 설치(필릿 루트가 보이게 로봇 쪽)·ArUco 마커 부착·`calibrate_camera.py`, 팀 정보(표지).

### 18:46 — 자율 진행 재개(목표 24:00)
- 사용자 질문 정리: ① 실물 카메라 없음 → 지금까지의 인식은 전부 시뮬 가상 카메라(실물은 코드만 준비) ② 가상 카메라 위치(top_cam (0.27,0,0.55) 하향 등 4대) ③ 규정 부합성 점검: 자율성 해석 위험(단계별 채팅 지시), 실물 미검증이 최대 위험 ④ URDF 신뢰도: 형상·질량 타당(총 0.744 kg, 상완 116/전완 135 mm), **토치 길이·서보 동특성은 가정값, 백래시 미모델** → 실물 기대 정확도 1~3 mm.
- 계획: ① 기구학 캘리브레이션(토치 끝 ArUco) ② 실물 연결 시 시뮬 카메라 사용 차단 ③ 완전 자율 모드 ④ 백래시 모델링·대응 ⑤ (여유 시) 회전 포지셔너 ⑥ 문서·회귀.

### 18:52 — E54 기구학 캘리브레이션 (`weldbot/kincal.py`, `scripts/eval_kincal.py`, `experiments/E54_kincal.jsonl`)
- 동기: URDF 형상은 CAD 와 맞아도 서보 영점 잔여 오차(관절당 1~2°)와 토치 장착 위치·각도는 실측 필요(팔 끝 30 cm 에서 1° ≈ 5 mm).
- 장면 변경: 토치를 gripper_link 의 자식 바디 `torch`(장착 변환 = `config/tool_calibration.json`, 없으면 명목)로 분리, 토치 질량 30 g 반영. 캘리브레이션용 토치 마커(ArUco ID 10, 25 mm)를 선택 옵션으로.
- 방법: 자세 30개에서 상단 카메라(1280×960, 잡음 σ2)로 토치 마커 6D 자세 측정(IPPE_SQUARE) → 테이블 마커로 재보정한 외부보정으로 월드 변환 → least_squares 로 관절 영점 δq(6) + 토치 장착(위치 3·회전 3) 추정(마커 부착 방향 90°×k 자동).
- 함정: 마커를 토치 몸체(축 85 mm)에 붙이면 그리퍼 집게에 가려 장착 오차 2 mm 만으로도 검출 0/30 → **토치 위 25 mm 깃발**로 이동(검출 23/45 → 35/45).
- 결과('가짜 실물': 영점 N(0,1.5°), 장착 N(0,3 mm)·N(0,2°), 5 시드, 학습에 안 쓴 실제 용접 궤적 자세에서 토치 끝 오차):
| 시드 | 보정 전 평균 | **보정 후 평균/최대** | 적합 RMS |
|---|---|---|---|
| 0 | 7.13 mm | 1.10 / 1.14 | 0.63 |
| 1 | 12.90 | 0.81 / 0.96 | 0.56 |
| 2 | 26.77 | 0.59 / 0.74 | 0.60 |
| 3 | 22.34 | 0.92 / 1.01 | 0.66 |
| 4 | 14.05 | 0.70 / 0.84 | 0.58 |
  - 개별 관절 영점은 롤 축·장착 회전처럼 구분 불가 조합이 있어 최대 1.7° 차이가 나지만, **작업 영역에서 토치 끝은 1 mm 내**(과제 공간 캘리브레이션).
- 실기 연결: `RealArm` 이 `config/tool_calibration.json` 의 관절 영점 보정을 적용(읽기 = 엔코더 + δq, 쓰기 = 참값 − δq) → 서버·계획기·사전점검이 모두 '참 관절각'으로 동작. 토치 장착은 장면 생성 시 자동 반영.
- 실행 스크립트 `scripts/kincal_real.py`(대회 준비 단계용): 시뮬에서 충돌 없고 마커가 보이는 자세 N개 계획(최근접 순서) → 저속(≤0.5 rad/s) 이동·정지 → 촬영 → 테이블 마커로 카메라 재보정 → 토치 마커 6D 측정 → 추정·저장. MockBus 리허설: 20자세 전부 검출, 적합 RMS 0.66 mm, 추정 영점 ≈ 0(최대 0.47°) — 파이프라인 정상(`experiments/E54_kincal_mock_result.json`).

### 18:54 — 실물 연결 시 가상 카메라 사용 차단 (`tests/test_virtual_camera_guard.py`)
- 사용자 지적(카메라가 없는데 어떻게 카메라 기준 용접?)에서 발견한 위험: 실물 카메라가 없으면 스캔이 자동으로 '가상 카메라'를 써서, 실물 팔 연결 상태에서도 에이전트가 가상 공작물 위치로 계획할 수 있었음.
- 조치: 스캔 출처 기록(sim/camera). 실물 연결 + 가상 카메라 스캔 → 결과에 경고, 자동 계획은 `cad_jig`(지그 좌표, "공작물을 지그 위치에 정확히")로. 계획 출처를 `vision_sim / vision_camera / cad / cad_jig` 로 구분하고 **vision_sim 계획의 실기 실행은 403**. 에이전트 프롬프트·UI 표시 반영. 테스트 1/1.

### 19:12 — E55 완전 자율 모드 (`weldbot/autonomy.py`, `/api/auto/*`, UI `자율` 버튼, `scripts/eval_autonomy.py`)
- 동기: 규정 2.1⑥ '스스로 판단하여 움직이는 자율 로봇' — 지금까지 시연은 채팅으로 단계별 지시 → 원격 조작으로 보일 위험.
- 설계: 시작 신호 1회 → 에이전트가 사람에게 묻지 않고 인식→조건 결정→계획(재계획)→시뮬 검증→(실기면 시뮬 미리보기 후) 실행→검사→보고. **자율 감시**: 새 공작물을 스스로 감지(실물 카메라 있으면 주기 스캔으로 용접선 종류·위치 >8 mm 변화, 없으면 공작물 설정 변화)해 임무 시작. 사람 역할 = 재료 투입·비상정지뿐.
- 결과(MockBus 실기 + OpenClaw, `experiments/E55_autonomy_auto.json`): 감시 시작 → 필릿 임무 #1 자동(92 s: 검출 횡오차 0.85 mm, 점수 97.4, 시뮬 미리보기→실기, 검사 pass 피복 100%·편차 0.31 mm) → [사람] 겹치기 공작물 투입 → **6 s 후 스스로 감지**해 임무 #2(95 s, 점수 98.7, pass 0.21 mm). 같은 공작물로는 재임무 없음.
- 발견 1: 응답에 중국어 토큰('沉积') 혼입 → 임무 프롬프트에 '한국어로만(한자·중국어 금지)'.
- 발견 2(안전): ■ 이 팔은 멈추지만 자율 모드는 그대로 → 에이전트가 계속 재계획·실행 시도. 조치: ■ → `AutoRunner.halt()`(감시 해제 + 내장 에이전트 cancel Event, 다음 도구 호출 전 중단) + 서버가 정지된 임무의 계획·실행·홈 이동을 **423 으로 거부**(OpenClaw 는 요청 중 취소 불가하므로 서버에서 차단). 재시험: ■ 후 11 s 에 임무 종료('정지(■)로 중단' 기록), 이후 계획·실행 0건. 단위 테스트 `tests/test_autonomy.py` 4/4.

### 19:12 — E55b 버그: 동시 계획이 IK 를 오염 (`tests/test_concurrent_plan.py`)
- 증상: ■ 시험 중 에이전트 재계획이 전부 '위치오차 700 mm, 관절속도 300 rad/s, 충돌 200~900건'(정상 계획 조건인데). 공작물을 바꿔도 지속.
- 원인: 서버가 하나의 `WeldPlanner`(내부 `Kinematics`·충돌 검사가 `MjData` 하나를 공유)를 모든 계획 요청에 썼고, 계획은 서버 락 밖에서 실행 → 두 계획이 겹치면(에이전트 HTTP 120 s 시간 초과 후 재시도, UI·에이전트 동시 요청 등) 서로의 관절 상태를 덮어씀. 재현: 동시 계획 2건 → 둘 다 위치오차 727/747 mm.
- 조치: 계획마다 새 플래너(생성 2.7 ms) + 에이전트 도구 HTTP 시간 초과 120→300 s. 재현 시험: 둘 다 ok·점수 97.1. 실물이었다면 sim 검증에서 걸러지지만(ok=False) 자율 임무가 통째로 실패할 버그였음.

### 19:24 — E56 기어 백래시 모델링·대응 (`weldbot/sim.py` backlash, `scripts/eval_backlash.py`, `experiments/E56_*`)
- 동기: URDF/시뮬 신뢰도 점검에서 '백래시 미모델'이 남은 가정. STS3215 유격(커뮤니티 보고 대략 0.5~1°)이 비드에 주는 영향을 정량화.
- 모델: 서보 스프링 토크에 폭 b 데드존(유격 안에서는 복원 토크 0, 감쇠는 유지) — 서브스텝(2 ms)마다 `ctrl = q + dz(m − q)`. STS3215 는 **출력축 엔코더**라 유격이 위치 루프 안에 있음 → 우리 외부 적분 루프(ki=3)가 볼 수 있다. 실제 서보 내부 루프도 출력축 기준이라 이 모델(보정을 외부 루프만 함)은 보수적.
- 결과(증착 오차 mean/p95/max mm, 지연 2스텝, 프리플로우 적용 후):
| 경우 | 유격 0 | 0.5° | 1° | 2° | 1° 이고 유격 미관측(최악) |
|---|---|---|---|---|---|
| 필릿 직선 | 0.18/0.30/0.54 | 0.19/0.37/0.61 | 0.25/0.46/1.19 | 0.34/1.46/4.46 | 7.48 |
| 필릿 지그재그 | 0.60/1.11/1.39 | 0.61/1.08/1.35 | 0.63/1.11/1.35 | 0.73/1.52/4.46 | 7.57 |
| 맞대기 | 0.26/0.51/0.86 | 0.35/0.88/2.52 | 0.42/1.54/2.76 | 0.56/1.68/3.38 | 7.52 |
| 반원 | 0.29/0.77/1.44 | 0.42/1.52/2.45 | 0.57/2.48/3.73 | 0.86/4.13/5.60 | 6.83 |
  - 결론: **출력 엔코더 + 외부 적분 루프면 유격 1° 까지 평균 0.6 mm 이하**. 엔코더가 유격을 못 보면 1°당 ≈7.5 mm(중력 관절이 b/2 씩 처짐) — 외부 적분 루프가 사실상 필수 장치임을 재확인.
- 오차 위치 분석(유격 1°): 필릿은 **아크 시작 순간**(접근 이동 직후 적분 루프 미정착, 2.55 mm), 반원은 **어깨 회전 반전 지점**(중심이 베이스가 아닌 반원 → pan 이 37% 지점에서 방향 반전, 무중력 관절이라 유격을 건너는 동안 지연).
- 대응 시험:
  - ✅ **가스 프리플로우 0.4 s(아크 OFF 정착 대기)** 를 계획기에 추가(`WeldParams.preflow_s`, 실제 용접기의 보호가스 선행 공급과 같은 단계): 필릿 아크 시작 오차 2.55 → 0.51 mm, 필릿 max 2.81 → 1.19 mm. 12/12 계획 회귀 통과.
  - ❌ 토크 부호 기반 역보상(필요 토크=중력+마찰 방향으로 b/2 선행): 반원 p95 2.53 → 1.55 로 일부 개선이나 필릿은 오히려 악화, b 과대 추정 시 max 8.6 mm — 채택 안 함. (처음엔 속도 부호로 짰다가 중력 관절은 늘 한쪽에 물려 있어 틀린 모델임을 깨닫고 토크 부호로 수정.)
  - ❌ 관절 궤적 평활(이동평균 9/25): 반원 오차 변화 없음(원인이 IK 미세 진동이 아니라 실제 pan 반전). 기각.
  - ❌ 적분 이득 증가: ki=6 은 반원 개선·위빙 악화, ki=10 전반 악화, **ki=15 발산(오차 ~100 mm)** → 현 ki=3 유지(안정 여유 ≈3배). 실물에서 지연이 더 크면 여유가 줄어드므로 ki 를 올리지 말 것.
- 실물 대응: `scripts/measure_backlash.py`(준비 단계) — 관절별 ±1.5° 삼각파(1°/s, 적분 OFF)의 명령↔엔코더 이력 폭 − 같은 절차를 유격 0 디지털 트윈에서 돌린 기준 폭 = 유격. 중력 관절은 기어가 한쪽에 물려 유격이 안 보이므로(실측 확인: 폭 ≈ 기준) 무중력 관절(pan·wrist_yaw·roll) 최댓값을 전 관절 하한으로. MockBus 리허설(유격 0/0.5/1.0° 주입) → 추정 0.09/0.53/1.05°(0.09 = 엔코더 1 tick). 결과 `config/backlash.json` → **서버의 계획 검증 시뮬이 실측 유격을 넣고 돌림**(`report.sim_backlash_deg`) → sim_verified 가 실물 기어 기준.
- 발견(부수): 계획 리포트에 사용된 유격 표시. pytest 31/31.

### 19:53 — E55c 카메라 기반 자율 감시 + 인식→트윈 동기화 (`scripts/eval_autonomy_camera.py`, `weldbot/twin_sync.py`)
- 시험: 카메라 장치만 이미지 파일로 대체(상단 = `WELDBOT_CAMERA_IMAGE`, 경사 = `WELDBOT_OBLIQUE_CAMERA`), 별도 서버(:8766). '실제' 장면: 빈 지그 → 필릿(x0 0.275, y0 0.008, 4°) → 15 s 유지 → 겹치기(0.268, −0.010, −5°) → 치움 → 같은 겹치기를 같은 자리에.
- 1차 결과: 감지 논리는 정상(빈 지그 임무 0, 같은 공작물 재임무 0) 그러나 **겹치기로 바꾼 임무가 실패** — ① 카메라 모드는 종류를 트윈 CAD(필릿)로 고정 → 겹치기를 필릿으로 인식 ② 트윈 공작물이 실제와 달라 충돌 계획(점수 66)·검사 횡편차 62 mm ③ **피복 0%/계획 0% 가 pass** 로 나오는 검사 버그.
- 조치:
  - 경사 카메라를 실제 두 번째 장치로 읽음(기존엔 같은 상단 영상으로 VLM). 종류 = 경사 카메라 VLM(확신 ≥0.7, E23 20/20) → 그 종류를 CV 힌트로 상단 영상에서 위치. 경사 카메라가 없으면 기존처럼 지정 공작물 종류.
  - **인식 → 트윈 동기화**: 검출 용접선에서 공작물 (종류, x0, y0, yaw) 추정(직선=중점·방향, 원=원 맞춤; 지그가 방향을 정한다는 가정으로 yaw∈[−90°,90°]) → 트윈과 2 mm/2° 이상 다르면 트윈 재구성 → 충돌 검사·시뮬 검증·검사가 실제 공작물 기준. 직접 스캔 검증 4종: 종류 4/4, 횡 위치 0.1~1.1 mm, yaw ≤ 0.26°.
  - 검사: 계획 피복 < 5% 면 fail + 사유('인식과 트윈 불일치').
  - 감시 서명을 격자 반올림 → 허용오차 비교(8 mm, 경계 잡음으로 재임무 방지). **지그 비움을 연속 2회 확인하면 재무장** → 같은 부품을 같은 자리에 반복 투입해도 새 임무(공장 라인), 1회 미검출로는 재무장 안 함(같은 공작물 재용접 방지).
- 재시험(최종, `experiments/E55c_autonomy_camera.*`): 빈 지그 임무 0 ✓, 필릿 자동 임무 54 s pass ✓, 유지 시 재임무 0 ✓, 겹치기 교체 → 트윈 자동 동기화 → 52 s pass(편차 0.09 mm) ✓, 치운 뒤 같은 부품 → 53 s pass ✓.
- 테스트: `tests/test_autonomy.py` 7건(허용오차·재무장·1회 미검출), `tests/test_twin_sync.py` 5건.

### 19:53 — E57 비전 버그 2건(E55c 디버깅 중 발견) (`weldbot/vision.py`)
- ① 분할: 테이블 무늬·조명으로 밝기가 117~167 로 흔들려 전체 ΔE>25 기준이면 테이블 띠가 공작물 마스크에 포함 → 판 외곽선이 '내부 선'으로 통과 → 회전된 겹치기에서 바닥판 외곽선(48.6 mm 떨어짐)을 용접선으로 선택. 조치: 색도(a*,b*) 거리 + 밝기 차 ×0.25 > 14.
- ② `_merge_lines`: 0°/180° 근처 선분은 법선이 뒤집혀 offset 부호가 반대 + 원점 기준 offset 이 각도 차에 민감 → 한 직선이 두 조각으로 남아 짧은 조각(39 mm)을 선택. 조치: '선분 중점 → 그룹 직선' 거리로 비교.
- 회귀: E9(4종×5, 힌트 없음) 위치 평균 필릿 1.15→0.93, 겹치기 0.49→0.45, 맞대기 1.04→1.00, 원 0.68 동일 mm(맞대기 1건 0.92→1.77 mm 악화, CV 종류 3/5→2/5 — 실사는 VLM/지정 종류를 쓰므로 영향 작음). **E49 교란 강건성 크게 개선**(평균/최대 mm, E49c → E57): 깨끗함 0.75/1.20 → 0.68/1.18, 잡음 σ16 4.92/46.2 → 1.54/9.51, 밝게 +30% 8.53/50.5 → 0.91/2.03, 흐림 5 px 19.0/49.3 → 2.95/7.13 — 과노출·흐림 실패의 상당 부분이 사실은 분할 문제였음. (E49c JSON 은 재실행으로 덮어써져 `E57_vision_robust_pre.json` 과 동일, 이전 수치는 위 10:54 기록.)

### 20:18 — 회귀 + 동시 세션 정리
- 20:00 전체 pytest 4건 실패 → 원인 조사 중 **같은 작업 흐름을 이어받은 중복 세션(irc2026-7d)** 이 같은 서버(:8765)에 회귀 시험을 동시에 돌리고 있었음(공작물·실기 Mock 연결·검출 결과가 공유 상태라 서로 깨짐; 예: 시험 도중 '실기 미연결'). 조율: 이 세션이 계속 진행, 상대 세션은 서버 사용·파일 편집 중단.
- 상대 세션이 20:10~20:12 에 한 수정(검토 후 유지):
  - `scripts/acceptance_test.py`: 3D 모델 바디 수 8 → 9(E54 에서 토치가 별도 바디), 실기 Mock 검사를 '가상 카메라 계획 실기 실행 403 확인 → 실물 연결 후 cad_jig 재계획 → 실기 실행'으로(18:54 가드 이후 기존 검사는 403 으로 실패), `--server` 기본값·pytest 하위 프로세스에 `WELDBOT_TEST_API`.
  - 라이브 서버 시험 5개(`tests/test_safety_fixes.py` 등): `API = WELDBOT_TEST_API`(기본 :8765) → 격리 서버로 시험 가능.
- 경합 없는 상태에서 재실행: **pytest 41/41, 인수 시험 16/16**(OpenClaw E2E 겹치기 42 s 포함).

### 20:30 — 문서·발표·보고서 갱신
- 시연 리허설 5/5(`experiments/E44_rehearsal_builtin.json`, 20:27).
- UI: 자율 임무 보고를 채팅 창에 표시(`auto_n` 증가 시 `/api/auto/status` 의 보고), 에이전트 답 최소 마크다운 렌더(제목·굵게·글머리표·코드 — 발표 화면에 `**`·`###` 노출 방지). 캡처 `docs/figures/ui_autonomy_report.png`.
- 발표 자료 16장: 새 슬라이드 11 '완전 자율 모드'(라이브 시연), 시뮬→실물 슬라이드는 30 s 게이트 설명으로 축소, 인식 슬라이드에 트윈 동기화, sim2real 슬라이드에 유격·기구학 캘리브레이션, 정리 슬라이드 갱신. 발표자 노트 합계 14:45 유지(에이전트 1:00→0:45, 조준점 1:00→0:45). `docs/DEMO.md` 타임라인·자율 모드 시연 순서·비상 대응 갱신.
- 보고서: 규정 대응표(완전 자율 모드), §05 유격·기구학 캘리브레이션, §06 트윈 동기화, §10 버그 3건, §12 한계. `docs/AGENT.md` E55 절, `docs/HARDWARE_BRINGUP.md` 2-2 유격 측정·2-3 기구학 캘리브레이션, README.

### 20:33 — E58 회전 포지셔너 원주 용접 시제품 (`weldbot/positioner.py`, `scene.build_model(positioner=)`, `scripts/eval_positioner.py`)
- 동기: 원형 보스는 팔 단독으로 로봇 쪽 반원만 가능(E2, 뒤쪽은 토치가 로봇을 향해야 함), 손목 한계로 작업각도 45° 목표 → 57°. 실제 용접 셀은 포지셔너로 공작물을 돌린다.
- 구현(시뮬 시제품, 서버·UI 미통합): 장면 옵션 `positioner=(cx,cy)` → 공작물 바디에 세로축 힌지 + 턴테이블(Ø150 mm, STS3215 1개 가정, `act_positioner`), 테이블과의 접촉 제외. 계획: 토치를 보스의 로봇 쪽 점(가장 편한 자세)에 고정(조준점 보정 포함), 턴테이블이 ω = v/r 로 375°(15° 겹침) 회전, 위빙은 고정점 주변 IK. 기본 장면·기존 계획은 변경 없음(nq 7 유지).
- 결과(물리 시뮬, 지연 2스텝, 증착점을 턴테이블 실제 각으로 공작물 좌표에 되돌려 전체 원주 대비 평가):
| 방식 | 위빙 | 유격 | 원주 피복 | 최대 공백 | 증착 오차 mean/p95/max | 횡편차 |
|---|---|---|---|---|---|---|
| 팔 단독(반원) | 없음 | 0 | 52.7% | 65.5 mm | 0.29/0.77/1.44 | 0.21 |
| **포지셔너** | 없음 | 0 | **100%** | **0** | 0.27/0.45/0.58 | 0.15 |
| 팔 단독(반원) | 없음 | 1° | 52.7% | 65.5 mm | 0.57/2.48/3.73 | 0.36 |
| **포지셔너** | 없음 | 1° | **100%** | **0** | **0.38/0.72/1.74** | 0.16 |
| 팔 단독(반원) | 지그재그 2 mm | 1° | 51.6% | 65.5 mm | 0.71/2.54/3.66 | 1.17 |
| **포지셔너** | 지그재그 2 mm | 1° | **100%** | **0** | 0.59/1.04/1.74 | 0.92 |
  - 토치 축 오차 0.18°(목표 작업각 45° 그대로 달성), 용접 중 팔 관절 이동 0°(위빙 시 ≤ 3°) → 유격의 반전 문제(E56 반원 pan 반전)도 사라짐. 계획 0.8 s, 용접 24 s(5 mm/s).
- 실물화에 필요한 것(사람 결정): 턴테이블(3D 프린트 Ø150 + 베어링) + STS3215 1개(ID 8, 같은 버스), 지그를 턴테이블 위에. 규정상 추가 액추에이터 허용 여부는 주최 측 확인 필요. 서버·UI·실기 드라이버 통합은 미구현(결정 후 진행).

### 20:39 — E55c-OC 카메라 경로 자율 감시를 OpenClaw 백엔드로 (`experiments/E55c_autonomy_camera_openclaw.*`)
- OpenClaw 스킬 CLI 는 `WELDBOT_API`(기본 :8765)로 서버를 부르므로, 주 서버를 잠시 내리고 시험 서버(카메라·경사 카메라 이미지 훅)를 :8765 로 띄워 실행 후 주 서버 복구. `scripts/eval_autonomy_camera.py [builtin|openclaw]`, `E55C_PORT`.
- 결과: 빈 지그 임무 0 ✓, 같은 공작물 재임무 0 ✓, 필릿 64 s pass → 겹치기 교체(트윈 자동 동기화) 64 s pass → 치운 뒤 재투입 54 s pass. 시연 기본 경로(OpenClaw)로도 3/3.

### 21:05 — E55d 자율 모드 백업 영상 + 버그 2건 (`scripts/record_autonomy_demo.py`, `docs/media/demo_autonomy.mp4`)
- 백업 영상 녹화: 대회 모드 UI → ▶ 자율 모드 → 필릿 임무(인식·계획·시뮬 미리보기·실기 Mock·검사·보고) → [사람] 겹치기로 교체 → 스스로 두 번째 임무 → 끄기. 시청자용 자막(사람 행동/로봇 판단 구분), 시작 2.5 s(페이지 로딩 중 배율 깨짐) 잘라냄.
- **버그(안전)**: 녹화 중 에이전트가 앞선 녹화에서 만든 계획(41087a5)을 '최고 점수'라며 재사용 → 공작물을 다시 설정한 뒤인데도 서버가 실기 실행 허용(이미 미리보기한 계획이라 미리보기도 생략). 공작물이 움직였다면 옛 경로로 실물이 움직였을 것. 조치: 공작물 판(`wp_version`, 공작물 설정·트윈 동기화마다 증가)을 계획에 기록, 판이 다르면 실행 409 '옛 계획'(홈 이동 제외) + 에이전트 next 지침 '재확인·재계획'. 회귀 테스트 추가(`test_stale_plan_after_workpiece_change_is_refused`).
- 버그(UI): 진행 중 임무가 끝나기 전에 ▶ 자율 모드를 누르면 서버는 '이미 실행 중'으로 거부하는데 UI 는 '시작'이라고 표시 → 거부 사유 표시. 녹화 스크립트의 임무 수 대기는 서버 수명 누적값 기준으로 수정.
- UI: 자율 모드 동작 중 버튼이 주황 바탕 위 빨간 글씨로 안 읽힘 → 옅은 주황 바탕 + 진한 주황 글씨(옆 ■ 빨강과 구분). 에이전트 답의 마크다운 표 렌더(OpenClaw 보고가 표를 자주 씀).

### 21:14 — 영상 2편
- `docs/media/demo_autonomy.mp4`(3분 39초): 자율 모드 백업 영상 최종본(옛 계획 거부 수정 후 재녹화, 녹화 시작 6.5 s 잘라 배율 깨짐 제거, 임무 105 s·90 s 모두 시뮬 미리보기 → 실기 Mock → 검사 pass). 주요 장면 6컷 확인.
- `docs/media/positioner_360.mp4`(15 s, 2배속, `scripts/render_positioner_video.py`): E58 포지셔너 원주 용접 물리 시뮬 렌더, 비드는 공작물 좌표에 붙여 함께 회전(375° 에서 링이 닫힘). 질의응답용.
- `docs/DEMO.md` 백업 영상 목록 갱신.

### 21:27 — 오늘 변경분 독립 코드 리뷰(읽기 전용 에이전트) → 8건 수정
| # | 심각도 | 결함 | 조치 |
|---|---|---|---|
| 1 | 높음 | ■/끄기 후 이전 임무 스레드가 살아 있는데 `/api/auto/start` 가 성공 → `halted` 해제(OpenClaw 는 요청 중 취소 불가 → 옛 임무가 다시 계획·실행 가능), 옛 스레드의 `finally` 가 새 감시를 끔 | 이전 작업 스레드가 살아 있으면 시작 거부, `finally` 는 자기 스레드일 때만 상태 초기화 |
| 2 | 중간 | 감시 스캔(수 초) 도중 끄기 → 그 스캔이 찾은 공작물로 임무 시작 | 임무 시작 전 `active` 재확인 |
| 3 | 중간 | 용접 후 비드가 용접선을 가려 미검출 → 서명 길이가 달라 '변경'으로 판정되거나, 2회 미검출로 재무장 후 검출 복귀 시 **같은 부품 재용접** | 지그 비움 = 공작물 자체 미검출(마스크 < 500 px)만, 공작물은 있는데 용접선만 없으면 `noseam`(재무장·임무 없음), 임무 후 서명이 `noseam` 이면 임무 전 서명 유지 |
| 4 | 중간 | ■ 후 423 차단이 사람 운영자의 홈 복귀·계획까지 막음(OpenClaw 응답 최대 수 분) | 에이전트 도구 호출에 `X-WeldBot-Agent: 1` 헤더(내장·OpenClaw CLI 공통 `agent.dispatch`), 차단은 에이전트 요청만 |
| 5 | 낮음~중간 | `stop()` 이 락을 놓은 뒤 `halt()` → 틈새에 에이전트 시뮬 실행 시작 가능 | `halt()` 를 먼저 |
| 6 | 중간 | 비전 필릿 평행선(웹판 양 모서리) 판정에 0°/180° offset 버그가 남아 있음(E57 에서 `_merge_lines` 만 고침) | 후보 중점 → 주 직선 거리로. yaw −1~+1° 필릿 21/21 |
| 7 | 낮음~중간 | 트윈 동기화의 resid 게이트가 직선에서는 구조상 ≈0 → 오검출 선도 트윈을 옮김, yaw ±90° 근처 판 방향 뒤집힘 | 독립 기준: 지그 범위(x0 0.20~0.34, \|y0\| ≤ 0.08, \|yaw\| ≤ 45°) 밖이면 동기화 보류·이벤트 |
| 8 | 낮음 | VLM 검사 문장·도구 이름이 이스케이프 없이 innerHTML | `escapeHtml` |
| - | 낮음 | 거부될 실행 요청도 저속 사본 계획을 남김 | 검사 뒤에 사본 생성 |
- 라이브 확인: ■ 후 운영자 홈 200, 에이전트 홈 423, 옛 임무 살아 있을 때 재시작 거부, 임무는 '정지(■)로 중단' 기록 후 종료. 테스트 추가: 자율 2건, 트윈 1건, 안전 1건.

### 21:55 — E59 자율 모드 신뢰성 (`scripts/eval_autonomy_reliability.py`, `experiments/E59_autonomy_reliability_openclaw.*`)
- 조건: 시연 기본 경로 그대로 — OpenClaw + 실기 Mock, ▶ 자율 모드 1회 후 사람은 공작물 설정(투입)만. 필릿→겹치기→맞대기→원형 ×2 = 8회(x0 ±4 mm 변화), 임무마다 서버 `/api/inspect` 로 독립 검사.
- 결과: **8/8 실기 실행 + 검사 pass**, 피복 전부 100%, 계획 대비 편차 0.20~0.41 mm, 임무당 80~106 s(평균 94 s), 전체 13.2 분, 오류·비상정지 0.
- 회귀(리뷰 수정 후): 인수 시험 16/16, pytest 48, 시연 리허설 5/5.

### 23:36 — 야간 자율 진행(목표 07:00) 계획
- 사용자 요청: ① 용접봉 종류별 준비(공구 프로파일) ② 손목 카메라 실제 장착(손목 쪽 구멍 2개 자리) ③ 객체지향·ROS 방향 점검 ④ 용접봉·엔드이펙터 치수에 따라 IK 조절 가능한지/재학습 필요한지 ⑤ 여러 작업·판 위치에서 강건한지 보여주기.
- 순서: 공구 프로파일·IK 자동 적응 → 손목 카메라(장착 위치 모델링·손-눈 캘리브레이션·손목 스캔) → ROS(TF·공구/카메라 프레임) → 재학습 실험(계획기 vs ACT) → 강건성 대규모 검증·시각화 → 문서·회귀.

### 00:08 — E60 강건성 대규모 검증 + 공구(용접봉) 프로파일 (`config/tools.json`, `weldbot/tools.py`, `scripts/eval_robustness.py`)
- 공구 프로파일 6종(모의 토치 135 mm, 소형 MIG 150, 피복봉 Ø2.6 170 / Ø3.2 200 / Ø4.0 240, TIG 필러 180 mm): 길이·반지름·질량·공정 기본값(피복봉 = drag 15°·아크 길이≈봉 지름). 장면이 공구로 토치 바디·`torch_tip` 을 만들기 때문에 **IK·충돌·시뮬 검증·중력 보상이 자동으로 새 치수를 따른다(재학습 없음)**. 공구별 장착 보정 `config/tool_calibration_<name>.json`(kincal 이 공통+공구별 동시 저장), 서버 `/api/tools`·`/api/tool`, 실기 중력 보상 모델 갱신(`RealArm.set_model`), 공작물 판 갱신으로 이전 공구 계획 무효, UI 공구 선택·헤더 칩·3D 자동 재구성, 에이전트 프롬프트에 공구별 공정 지식.
- E60(계획 + 물리 시뮬 + 서버와 같은 sim_verified 판정, 860 건, 12 프로세스 25 분):
  - 모의 토치, 판 위치 x0 0.22~0.34 m × y0 ±8 cm × yaw ±30°: 필릿 65/100 · 겹치기 75/100 · 맞대기 84/100 · 원형 19/20. 통과 건 증착 오차 0.22~0.31 mm. 실패는 몸 쪽(x0 0.22, 40건)·먼 쪽(0.34)·큰 회전(±30°)에 몰림.
  - 공구별(27 배치 × 4종): 모의 84/90 · MIG 81/90 · Ø2.6 64/90 · TIG 57/90 · Ø3.2 34/90 · **Ø4.0(240 mm) 0/90**. 통과 건 오차는 공구와 무관하게 0.22~0.24 mm(IK 는 치수를 정확히 따름) — 실패 원인은 기하(도달 불가·홈↔접근 이동 중 긴 봉이 테이블에 닿음·후퇴 중 손목-어깨 자가 충돌).
  - → **실물 권장: 그리퍼 원점 기준 봉 끝까지 ≤ 170 mm(그리퍼 집게 밖 돌출 약 70~80 mm 이하)**. 200 mm 이상은 작업 영역이 크게 줄고 240 mm 는 불가.
- 계획기 개선(같은 실험에서 발견): 관절 이동을 충돌 회피 경로로(직선 → 들어 올린 경유점·홈 → RRT-Connect + 지름길), 접근·후퇴 방향을 토치 축 → 수직 위 → 혼합 → 바깥쪽+위 순으로 충돌 검사해 선택. 충돌 실패 표본 12건 중 10건 해결, 기본 배치 4종 회귀 이상 없음. (전체 재실행은 E60b)

### 00:08 — E61 재학습이 필요한가: 계획기 vs 학습 정책(ACT v6) (`scripts/eval_act_tools.sh`, `experiments/E61_*`)
| 공구 | ACT v6 피복/성공 | 계획기 피복/성공 |
|---|---|---|
| 모의 토치(학습 때) | 98.7% · 10/10 | 100% · 10/10 |
| 소형 MIG(+15 mm) | **1% · 0/10** | 100% · 10/10 |
| 피복봉 Ø2.6(+35 mm) | 0.6% · 0/10 | 100% · 10/10 |
| 피복봉 Ø3.2(+65 mm) | 0% · 0/10 | 96.7% · 9/10 |
- 결론: **계획기(모델 기반 IK)는 재학습 없이 치수만 바꾸면 되고, 학습 정책은 공구가 15 mm 만 바뀌어도 완전히 실패 → 공구마다 재학습 필요.** 재학습은 계획기를 전문가로 자동화 가능(E61b 진행 중: 시연 60 + DAgger 60 → 미세조정 6k).
- 참고: v6 의 모의 토치 성적이 13:45 평가(79%·8/10)보다 높게 나온 것은 그 사이 장면에 토치 질량(30 g, E54)이 들어간 정도의 작은 변화 때문(같은 10개 배치 중 2개가 실패→성공). ACT 가 미세한 환경 변화에 민감하다는 증거로 기록 — 개선으로 보지 않음.

### 00:08 — E62~E65 실물 손목 카메라 (`config/wrist_camera.json`, `weldbot/wristcam.py`, `weldbot/handeye.py`, `weldbot/wrist_locate.py`)
- 장착 위치: 메시 레이캐스팅으로 손목 부품의 구멍을 찾음 — 서보 혼 나사 구멍(관통 4개, 10 mm 사각) 외에 **클레비스 뒤쪽 둥근 면의 막힌 구멍 2개(Ø≈1.4 mm, 깊이 3 mm, 간격 10 mm)** 가 손목 굽힘·손목 요 두 부품 모두에 있음. 손목 요 링크(그리퍼에 가장 가깝고 롤을 따라 돌지 않음 → 토치 끝이 이 링크에서 고정점) 쪽을 기본으로 모델링. 구멍 법선이 링크 −x(팔꿈치 쪽)이라 앞을 보게 하는 브래킷 필요.
- E62 브래킷 탐색(방향 8 × 롤 축에서 높이 4 × 후퇴 2, 공작물 4종 용접 프레임): **높이 80 mm · 방향 135°** 가 용접점 가시 100%·진행 방향 앞 용접선 96%·로봇 가림 15%·충돌 0 으로 최선. 60 mm 이하는 토치·그리퍼가 용접점을 가림, 180° 는 공작물과 충돌. (평가 코드에서 카메라 몸체를 렌즈 앞에 둔 부호 버그 → 모든 광선이 자기 몸체에 맞아 가시 0 → 수정 후 재실행) 그림 `docs/figures/wristcam_mount.png`.
- E63 손-눈 캘리브레이션: 브래킷 제작 오차(높이·방향 ±4, 후퇴 ±3 mm, 시선 ±15 mm) 모델에서, 테이블 ArUco 를 손목 카메라로 20 자세(마커는 자세당 1~2개만 보임 → 설계값 기준 이상치 제거 후 16 자세) → 재투영 LM. **장착 오차 3.9 mm·2.7° → 0.54 mm·0.14°**, 재투영 0.69 px, 2.4 s. 카메라 IK 로 '내려다보는' 자세는 불가(시선이 토치 축과 거의 같은 방향) → 토치 끝 IK 로 자세 생성.
- E64 손목 스캔: 스캔 자세 = 용접선 위로 토치 끝을 띄운 후보(토치 방향↔수직 혼합 × 높이 × 위치) 중 충돌 없고 용접선 가시율 × 화면상 길이가 최대인 자세(용접 자세 연장은 이미 기구학 한계라 실패). **VLM 이음 종류: 원본 영상 5/16 → 월드 '위'로 회전 + 공작물 영역 확대 16/16** — 손목 카메라만으로 별도 경사 카메라 없이 종류 판정 가능. 규칙 기반 CV 위치(보정 카메라): 맞대기 0.7~1.7, 겹치기 0.3~3.3 mm 이나 필릿 38~49 mm·원형 6~8 mm(상단 시점용 규칙이 비스듬한 시점에서 틀림). 설계값(미보정) 카메라면 맞대기도 4~8 mm → 손-눈 보정 필수.
- E65 **모델 기반 정합(렌더-비교)**: 이음 종류 + CAD 를 알므로 후보 자세마다 공작물을 보정 카메라 시점으로 분할 렌더 → 관측 공작물 마스크 IoU + 에지 챔퍼, 로봇 화소는 트윈 분할 렌더로 제외 → 격자(11×11×9) + Nelder-Mead. **16/16 용접선 오차 0.18~2.16 mm(필릿 0.18~0.71, 원형 0.29~0.75), 각도 ≤ 0.7°, 2 s/건(원형 0.6 s)**. 결과 자세가 곧 트윈 동기화 값.

### 00:20 — E65b·E66 손목 스캔 정밀화 + 서버 통합 (`Core.wrist_scan`, `/api/scan?source=wrist`, UI `손목 스캔`, 에이전트 `detect_seams(source=wrist)`)
- E65b 2단계 정합: 320×240 격자+NM 후 **원본 640×480 에서 에지(챔퍼) 가중을 높여 재정밀화**(마스크 경계는 음영으로 흐려 카메라 깊이 방향 +x 편향 1~2 mm). 16건 중 15건 0.05~0.25 mm, 평균 0.27 mm(맞대기 1건 2.0 mm — 좌우 대칭 두 판의 국소해), 약 3 s/건.
- 서버 통합: 손목 스캔 = 충돌 회피 경로로 스캔 자세 이동(실기 연결 시 실기도, `_move_plan` — 홈 복귀도 같은 경로 계획으로 통일) → 영상(실물 `WELDBOT_WRIST_CAMERA` 장치 / 시뮬 렌더) → VLM 종류(회전·확대 입력) → 모델 정합 → 지그 범위 검사 → 트윈 동기화(**로봇 자세 유지** — 이전엔 공작물 재설정이 트윈을 홈으로 되돌려 실기와 어긋남) → 용접선. 스캔 영상에 추정 용접선을 겹쳐 UI 카메라 탭에 표시. 시험 훅 `WELDBOT_SIM_TRUTH`(트윈이 믿는 공작물과 다른 '실제' 공작물을 같은 관절각에서 렌더).
- E66 종단간(트윈은 필릿, '실제'는 다른 종류·위치): 손목 스캔 → 계획 → 시뮬 실행 → 비드를 **실제 용접선**과 비교:
| 실제 공작물 | 스캔 | 종류 | 비드 vs 실제 용접선 |
|---|---|---|---|
| 겹치기 (0.278, −0.012, 6°) | 9.9 s | VLM lap ✓ | 피복 100%, 횡 0.34 mm |
| 필릿 (0.275, 0.015, −7°) | 11.5 s | VLM fillet ✓ | 100%, 0.32 mm |
| 원형 (0.262, −0.006) | 7.5 s | VLM circle ✓ | 100%, 1.16 mm |
| 맞대기 (0.280, 0.012, 8°) | 11.0 s | VLM butt ✓ | 100%, 1.82 mm(대칭 국소해) |

### 00:33 — E60b 강건성 재실행(계획기 개선 + 실물 손목 카메라 장착 모델) → 손목 카메라-전완 충돌 발견
- 같은 860 건: 전체 통과 563 → **554**. 계획기 개선(충돌 회피 이동·접근/후퇴 방향)으로 겹치기 75→82, 피복봉 Ø2.6 64→73, Ø3.2 34→40 은 늘었지만, **새로 장착한 손목 카메라(브래킷 80 mm·135°)가 손목을 굽히는 자세에서 전완(lower_arm)·어깨와 충돌**(용접 45·이동 35·기타 20건) → 필릿 65→57, 모의 토치 84→79 등 감소. 통과 건 증착 오차 평균 0.23 mm(변화 없음).
- 원인: E62 브래킷 탐색이 기본 배치 4건만 봤다(그 4건은 충돌 0). 교훈: 장착물 설계는 작업 영역 전체 궤적으로 평가해야 한다 → E62b(작업 영역 표본 30 계획 × 후보 80, 전 프레임 충돌 + 시야) 진행.
- 충돌 검사가 카메라 몸체를 포함하므로 위험한 계획은 실행 전에 걸러진다(안전은 유지) — 다만 작업 영역이 줄어드는 것이 문제.

### 01:05 — E62b 브래킷 재설계(작업 영역 기준) + E64c 손목 인식 보강 + E66b 종단간
- E62b(`scripts/eval_wristcam_mount_ws.py`): E60 통과 계획 중 30 개(공작물·배치 고르게) × 후보 80(방향 8 × 높이 5 × 후퇴 2), 전 프레임 카메라 충돌 + 용접점·앞쪽 가시. **충돌 없는 후보는 9/80, 모두 방향 0°(손목 요 링크 +z 쪽)**. 0°·80 mm: 충돌 0/30, 용접점 가시 100%, 앞쪽 97%. 이전 135°: 30 중 5 계획 충돌. → 설정을 **0°·80 mm** 로 변경(그림 `docs/figures/wristcam_mount.png` 갱신: 카메라가 손목 위에서 그리퍼를 따라 토치 끝을 내려다봄).
- 새 장착으로 E63~E65 재평가에서 드러난 문제와 대응(E64c):
  - 평가 스크립트의 '실물' 장착 오차가 135° 기준으로 하드코딩 → 설정 파일 기준 + 오차로 수정(`handeye_real.py` 리허설도).
  - 위에서 내려다보는 시점이 되자 VLM 이음 종류 16/16 → 10/16(겹치기↔맞대기 혼동). 스캔 자세 점수에 '판 면에서 30~55° 비스듬히, 용접선을 가로질러' 선호 추가 + VLM 입력에서 로봇 화소 제거 → 13/16.
  - 손목 시점은 화면 가장자리에 테이블 밖(어두운 배경)이 들어와 '테두리 = 테이블' 분할 가정이 깨짐 → 테이블 전체가 공작물로 잡혀 정합 점수 0.05~0.25·오차 최대 60 mm. **테이블 기준색을 명목 공작물 둘레 고리에서 재고 분할을 지그 주변으로 한정** → 정합 점수 0.90~0.98, 16/16 오차 ≤ 1.71 mm(평균 0.73 — 손-눈 보정 잔차 0.9 mm 에 의한 일정한 x 편향).
  - **합성-분석 판별**: 겹치기·맞대기는 두 CAD 모델로 모두 맞춰 정합 점수가 높은 쪽(차이 < 0.01 이면 VLM) → 이음 종류 **16/16**.
  - 정밀화 해가 탐색 범위를 벗어나면 버림(필릿 22°·60 mm 국소해 제거).
- E66b 서버 종단간(새 장착·융합, 트윈은 필릿, '실제'는 다른 공작물): 겹치기·필릿·원형·맞대기 모두 **실제 용접선 대비 피복 100%, 횡편차 0.08 / 0.22 / 0.21 / 0.22 mm**, 스캔 8~15 s. 맞대기는 VLM 이 틀렸으나 모델 정합 판별이 바로잡음(`vlm_wrist+model_fit`).

### 01:06 — E60c 최종 강건성 + E61b 공구별 자동 재학습 결과
- **E60c**(계획기 개선 + 손목 카메라 0°·80 mm, 같은 860 건): 전체 **563(E60) → 554(E60b, 135° 카메라 충돌) → 676**. 카메라 충돌 0건.
| | E60 | E60c |
|---|---|---|
| 필릿(100 배치) | 65 | **83** |
| 겹치기 | 75 | **90** |
| 맞대기 | 84 | **90** |
| 원형(20) | 19 | 19 |
| 모의 토치(90) | 84 | 85 |
| 소형 MIG | 81 | **90** |
| 피복봉 Ø2.6 | 64 | **83** |
| TIG 필러 | 57 | **72** |
| 피복봉 Ø3.2 | 34 | **53** |
| 피복봉 Ø4.0(240 mm) | 0 | 11 |
  - 통과 건 증착 오차 평균 0.23 mm(공구·배치 무관). 남은 실패 184 건 중 133 건은 도달 불가(기하 한계: 몸 쪽 x0 0.22 m·먼 쪽 0.34 m·긴 봉), 이동 중 긴 봉-테이블 18, 몸 쪽 용접 중 손목-어깨 17.
- **E61b**(`scripts/retrain_for_tool.sh`, 사람 개입 없이 47 분: 시연 60 → DAgger 60 → 변환 → 6k 미세조정 → 평가): 소형 MIG 에서 ACT **피복 1% → 84%, 성공 0 → 7/10**(계획기 100%·10/10). 그러나 재학습 정책을 원래 모의 토치로 돌리면 0% → 공구별 정책이 따로 필요(관측에 공구 치수가 없음). 결론 유지: **실기 주 경로는 재학습이 필요 없는 계획기**, 학습 정책은 공구별 자동 재학습으로 대응 가능(연구 결과).

### 01:17 — 회귀 + 문서·대시보드
- 회귀: **인수 시험 16/16, pytest 54/54**(신규: 공구·충돌 회피·손목 카메라·정합 6건, 자율 2건, 트윈 1건, 안전 1건, 옛 계획 1건), 시연 리허설 5/5.
- ROS: TF `gripper_link→tcp`(공구 교체 즉시 0.135→0.170 m 확인), `wrist_yaw_link→wrist_camera_optical`, `/weldbot/wrist_camera/image/compressed`(2 Hz)·`camera_info`, `/weldbot/set_tool`. `docs/ARCHITECTURE.md`(객체지향 계층·ROS 점검·개선 순서).
- 문서: `docs/HARDWARE_BRINGUP.md` 2-4 용접봉 선택·2-5 손목 카메라 장착·손-눈 보정, README, 보고서 §12 강건성, 발표 자료 부록 A(용접봉·재학습)·B(손목 카메라) — 발표 시간 변화 없음(부록은 질의응답용).
- 강건성 대시보드(Artifact, 수치마다 실험 데이터셋 출처 표시): https://claude.ai/artifact/MSSiekXdofkjvcR7M3jd7X — 데이터 생성 `scripts/make_dashboard_data.py` → `experiments/dashboard/*.csv`.

### 01:54 — E67 손목 카메라만 있는 구성의 완전 자율 (`Core.wrist_mode/wrist_watch_signature`, `scripts/eval_autonomy_wrist.py`)
- 상단 카메라 없이 손목 카메라 하나로 자율 운영(`WELDBOT_SCAN=wrist` 또는 손목 장치만 있을 때): 임무 사이에 팔을 지그를 내려다보는 **감시 자세**에 두고, 손목 영상의 공작물 영역(유무·중심·면적, 로봇 화소는 트윈 분할로 제외)으로 새 공작물 감지 → 임무(손목 스캔 → 트윈 동기화 → 계획 → 실행 → 검사). 시험 훅 `WELDBOT_SIM_TRUTH_FILE`(실행 중 '실제' 공작물 교체·치우기).
- 1차 시험에서 찾은 결함 3개:
  1. 빈 지그를 '공작물 있음'으로 오판(화면 속 ArUco 흑백이 공작물 마스크에 섞임) → 빈 지그에서 임무 시작, 그사이 놓인 필릿은 '처리 완료'로 기록돼 용접 안 됨. 조치: 감시 서명에서 마커 제거 + 명목 공작물 예상 면적의 30% 이상일 때만 '있음'.
  2. **손목 스캔이 공작물을 확인하지 못했는데도(정합 점수 −0.21, 지그 범위 밖) 지그 기본 위치로 계획·용접** — 실물이면 허공 또는 엉뚱한 곳 용접. 조치: 손목 전용 구성에서 스캔 미확인이면 계획 409 거부 + 에이전트 지침('용접하지 말고 보고'). 자율 임무 시작 시 '스캔 필요' 표시 → 에이전트가 스캔을 건너뛰고 계획하면 서버가 먼저 손목 스캔(인식을 LLM 에 맡기지 않음). 손목 전용 구성에서는 어떤 출처의 스캔 요청도 손목 스캔으로.
  3. 시험 스크립트의 '빈 지그 임무 0' 판정이 진행 중 임무를 세지 않아 오판을 놓침 → 상태까지 확인.
- 재시험: 빈 지그 임무 0 ✓, 필릿(0.276, 0.012, 5°) 실제 대비 **피복 100%·횡 0.32 mm**, 유지 시 재임무 0 ✓, 겹치기 교체 100%·0.10 mm, 치운 뒤 같은 부품 재투입 100%·0.10 mm.

### 02:06 — E60d 방향 반전 폴백 + 최종 회귀
- `plan_with_fallback`: 계획이 도달 불가·충돌로 실패하면 용접 방향을 뒤집어 재시도(push/drag 는 진행 방향 기준이라 의미 유지, 리포트 `auto_reversed` + 경고). 서버 계획에 적용. E60c '도달 불가' 표본 24건 중 일반 길이 공구 6건 전부 해결.
- **E60d(같은 860 조건): 676 → 714**. 판 위치 격자 필릿 96/100·겹치기 98·맞대기 98·원형 19/20, 모의 토치 90/90·MIG 90/90·Ø2.6 84·TIG 73·Ø3.2 54·Ø4.0 12. 통과 건 증착 오차 평균 0.23 mm. 대시보드·발표 부록·보고서·README 수치 갱신.
- 최종 회귀: 인수 시험 16/16, pytest 55/55, 시연 리허설 5/5.
- E67-OC(OpenClaw, 손목 전용 구성, 주 서버 포트로 시험 후 복구): 빈 지그 임무 0 ✓, 필릿 100%·0.12 mm, 유지 재임무 0 ✓, 겹치기 교체 100%·1.14 mm(에이전트가 위빙 선택 — 횡편차에 위빙 진폭 포함), 재투입 100%·0.11 mm. `experiments/E67_autonomy_wrist_openclaw.json`.

### 02:16 — 실측 용접봉 등록 + 로봇 받침대 실험 시작
- 사용자가 봉을 종류별로 준비할 예정 → UI '새 용접봉 등록(실측)'·`POST /api/tools/add`: 이름·종류(피복아크/TIG/MIG)·지름·길이(그리퍼 원점~끝) → 기본 공정 조건 자동(피복봉 후진법 15°·아크 길이≈지름×1.1), 질량 근사, 길이 권장/경고(E60 근거). 테스트 추가.
- 손목 카메라 새 장착(0°)으로 `handeye_real.py --bus mock` 재리허설: 0.69 mm·0.04°.
- E68 진행 중: 로봇 받침대 0/30/60/90 mm × 공구(모의·Ø3.2 200 mm·Ø4.0 240 mm) × 108 배치 — 긴 봉을 쓰려면 로봇을 얼마나 올려야 하는가(`base_raise` 장면 옵션: base_link 를 올리고 받침 상자 충돌 포함).

### 02:22 — E68 로봇 받침대 높이 × 용접봉 길이 (`scripts/eval_riser.py`, `experiments/E68_riser.*`)
| 공구 \ 받침 | 0 mm | 30 mm | 60 mm | 90 mm |
|---|---|---|---|---|
| 모의 토치 135 mm | **90/90** | 84 | 79 | 50 |
| 피복봉 Ø3.2 200 mm | 54 | 70 | 85 | **89/90** |
| 피복봉 Ø4.0 240 mm | 12 | 24 | 44 | **66/90** |
- 결론: **봉이 길어진 만큼 로봇을 올린다**(받침 ≈ 봉 길이 − 135 mm 근처가 최적). 200 mm 봉은 받침 60~90 mm 로 거의 전 영역, 240 mm 는 90 mm 에서도 73%. 짧은 공구에 받침은 오히려 해롭다(손이 낮은 곳에 못 닿음). 실물 권장: ① 봉을 짧게 물려 ≤ 170 mm 로 쓰거나 ② 긴 봉을 쓸 때는 받침대 + 장면 `base_raise` 설정을 같이 바꾼다.
- 받침대 설정: `config/robot_mount.json {"base_raise_m": …}` → `build_model` 기본값이 읽음(서버·계획·검증·평가 모두 자동 반영, 파일 없으면 0).

### 02:28 — 사전 점검 확장 + E69(공구 조건부 ACT) 시작
- `scripts/preflight.py`: 활성 용접봉(170 mm 초과 시 받침대 안내, 공구별 장착 보정 유무), 받침대 설정, 손목 카메라 프레임·손-눈 보정 파일. MockBus 통과.
- `docs/AGENT.md` 손목 인식·서버 보장 원칙 절.
- E69 진행 중(`scripts/train_multitool.sh`): state 에 공구 길이를 넣고 135·150·170 mm 데이터(시연+DAgger 460 에피소드)로 ACT 를 처음부터 학습 → 본 적 있는/없는(180·200 mm) 길이에서 평가. 질문 '공구마다 재학습해야 하나'에 대한 학습 쪽 대안.
- UI: 3D 화면에 손목 카메라 몸체(상자 형상) 표시 — 모델 API 가 상자를 넘기지 않아 브래킷 막대만 보이던 것 수정. UI `손목 스캔` 버튼 동작 확인(겹치기, x0 272.0 mm·y0 −9.7 mm·−5.98°, 정합 0.959).

### 02:37 — E70 손목 카메라 인식 강건성(영상 교란) (`scripts/eval_wrist_robust.py`)
- 공작물 4종 × 배치 2 × 교란 7(설계 장착, 교란 효과만 분리): 이음 종류(VLM 세움 + 모델 정합 판별)와 모델 정합 위치 오차.
| 교란 | 종류 | 위치 평균/최대 mm |
|---|---|---|
| 깨끗함 | 8/8 | 0.29 / 0.51 |
| 잡음 σ8 | 8/8 | 0.27 / 0.48 |
| 잡음 σ16 | 8/8 | 0.29 / 0.48 |
| 어둡게 −35% | 8/8 | 0.27 / 0.56 |
| 밝게 +30% | 8/8 | 0.32 / 0.46 |
| 흐림 5 px | 8/8 | 0.53 / 1.26 |
| JPEG q30 | 8/8 | 0.24 / 0.53 |
- 상단 카메라용 규칙 기반 CV 는 같은 교란에서 평균 1~3 mm·최대 수 mm(E57)인데, 모델 기반 정합은 면 전체(마스크)와 윤곽을 함께 쓰므로 잡음·밝기에 거의 영향 없음. 흐림만 두 배.

### 03:05 — 코드 리뷰(16건) 반영
- 읽기 전용 리뷰 에이전트가 오늘 밤 바뀐 코드(공구·손목 카메라·자율·ROS)를 검토 → HIGH 2·MEDIUM 8·LOW 6. 전부 반영.
- **HIGH**
  1. 손목 스캔·감시 이동이 잠금 밖에서 자세를 찾는 동안 시작된 다른 실행(용접 등)을 덮어쓸 수 있었음 → 이동 시작을 `_start_move` 로 일원화: 경로 탐색은 잠금 밖(별도 계획기, RRT 가 50 Hz 루프를 막지 않음), 잠금 안에서 실행 중·모델 교체·팔 이동 여부를 다시 확인 후 409.
  2. 실기 연결 + 실물 손목 카메라 없음 → 가상 영상 추정으로 실기 트윈을 옮기던 것 → 동기화 생략(`twin_sync_skipped`), 경고 유지.
- **MEDIUM**: 공구 교체는 모델 재생성 성공 뒤에만 `tools.json` active 저장(실패 시 이전 공구 유지) · 봉 등록은 같은 이름 거부(`overwrite` 명시 시만)·질량 1~1000 g 검사·원자적 저장 · 빈 이름을 활성 공구로 대체하지 않음 · 자율 감시에서 손목 서명 예외가 스레드를 죽이지 않게 · 손목 스캔(팔이 움직임)도 ■ 중단 후 에이전트 요청 423 · `source=sim` 은 실물 손목 카메라가 없으면 실기를 움직이지 않음 · 상단 카메라 장치 목록에서 손목·경사 카메라 제외 · ROS 브리지 콜백 그룹 + MultiThreadedExecutor(scan/plan 서비스가 /joint_states·stop 을 막지 않음) · WristLocator 2단계 정밀화는 1단계 해 ±6 mm·±4° 안에서만, 보고 점수는 최종 해의 1단계 척도로 재채점 · 거부된 스캔은 `detected` 를 비움.
- **LOW**: ■ 정지 등으로 스캔/감시 자세에 못 가면 그 시점 영상으로 판단하지 않음 · 웹 3D 재구성 때 GPU 버퍼 해제 · `robot_mask` 가 사이트 id 를 geom id 로 오인하지 않게 · ROS: 표시물(용접선·비드·끝점)을 `world` 프레임으로, `world→base_link` TF(받침대 높이) 발행, RViz 고정 프레임 `world` · `kincal_real.py --tool <이름>`(측정 전에 이름 검사) + 문서 일치.
- 시험 추가(`tests/test_tools_wristcam.py`): 봉 등록 중복·질량·빈 이름·원자 저장, 공구 교체 실패 시 이전 공구 유지, 스캔 이동이 이미 시작된 실행을 덮어쓰지 않음(409). ROS: 재빌드 후 `world→base_link` TF 확인.
- 검증(03:15): pytest **58/58**, 인수 시험 **16/16**(ROS 브리지 25 Hz·서비스 6), E70b(손목 인식 교란 재실행, `experiments/E70b_wrist_robust_review.txt`) — 7 교란 모두 종류 8/8, 위치 오차 E70 과 동일(정밀화 경계·재채점이 결과를 바꾸지 않음).
- 주의(기록): 첫 전체 pytest 에서 실시간 안전 시험 2건 실패 → 원인은 코드가 아니라 같은 시간에 돌린 ROS 확인 스크립트가 `/weldbot/stop` 을 불러 MockBus 실기를 비상정지시킨 것. 단독 재실행 13/13, 전체 58/58.
- E67c(03:21, 손목 전용 자율 재실행, 이동 시작 일원화 후): 필릿·겹치기·재투입 겹치기 3/3 피복 100%(횡 0.12~0.17 mm), 빈 지그 임무 0, 유지 시 재실행 없음 — E67 과 같음(`experiments/E67c_autonomy_wrist_review.txt`).

### 03:56 — E69 공구 길이 조건부 ACT(한 정책으로 여러 봉) (`scripts/train_multitool.sh`, `experiments/E69_*`)
- 질문 "봉을 바꿀 때마다 재학습해야 하나"의 학습 쪽 대안: state 에 공구 길이를 넣고 135(모의 토치, v6 데이터 전부)·150(MIG)·170 mm(Ø2.6, 시연 60 + DAgger 60 새로 수집) 460 에피소드로 ACT 를 처음부터 15k 스텝(1시간) 학습 → 같은 10 배치에서 평가.
| 공구 | 길이 | 학습에 포함 | 피복 평균 | 성공(≥80%) | 비교 |
|---|---|---|---|---|---|
| 모의 토치 | 135 | ○ | 42.8% | 1/10 | v6(모의 전용) 98.7% |
| MIG | 150 | ○ | 73.8% | 6/10 | 공구별 재학습(E61b) 84.2%·7/10, v6 1% |
| 피복봉 Ø2.6 | 170 | ○ | 64.8% | 6/10 | v6 0.6% |
| TIG 필러 | 180 | ✕ | 7.6% | 0/10 | — |
| 피복봉 Ø3.2 | 200 | ✕ | 0.4% | 0/10 | v6 0% |
- 10k 체크포인트도 같음(모의 47.6%·3/10, MIG 72.1%·6/10) → 학습 길이 부족이 아니라 한 정책이 여러 공구 자세 분포를 같이 배우며 서로 간섭.
- 결론: ① 공구 길이를 입력으로 줘도 **처음 보는 길이로 일반화하지 않음**(180·200 mm 0/10). ② 학습한 길이에서도 공구별 전용 정책보다 낮고, 원래 잘하던 모의 토치가 98.7% → 43% 로 떨어짐. ③ 따라서 ACT 를 쓴다면 **봉마다 전용 데이터 + 재학습(약 47분, `scripts/retrain_for_tool.sh`)** 이 맞고, 대회 주 경로는 재학습이 필요 없는 계획기(모든 봉 통과, E61). 
- 대시보드 '재학습이 필요한가' 카드에 4번째 막대(공구 길이 입력 한 정책) 추가.
- 04:08 시연 리허설(내장 에이전트) **5/5** — 리뷰 반영 후(`experiments/review3_rehearsal.txt`): 위빙 필릿 미리보기 22.7 s → 실기(Mock) 6.5 s → 검사 pass(피복 100%, 0.3 mm) → 맞대기 설명 31.1 s → 정지 4.5 s.

### 04:38 — E71 강건성 몽타주 영상 (`scripts/render_robustness_montage.py`)
- "여러 작업·판 위치·용접봉에서도 되는지 보여줘" → 숫자(대시보드) 외에 눈으로 보는 증거: 6 경우를 같은 계획기로 계획 → 물리 시뮬 실행 → 3×2 타일 영상 `docs/media/robustness_montage.mp4`(7 s, 4배속), 마지막 장면 `docs/figures/robustness_montage_last.png`.
| 공구 | 이음 | 배치(x0, y0, yaw) | 받침대 | 비드-이음 중앙값 |
|---|---|---|---|---|
| 모의 토치 135 | 필릿 | 270, 0, 0° | — | 0.09 mm |
| MIG 150 | 겹치기 | 300, +40, +15° | — | 0.13 |
| 피복봉 Ø2.6 170 | 맞대기 | 250, −40, −15° | — | 0.11 |
| TIG 필러 180 | 필릿 | 290, −30, +10° | — | 0.12 |
| 피복봉 Ø3.2 200 | 필릿 | 280, +30, −10° | 90 mm | 0.11 |
| 모의 토치 135 | 원형 보스 | 260, +20 | — | 0.16 |
- 시행착오: ① 직선 이음은 끝점 2개만 저장 → 점까지 거리로 재면 23 mm(가짜 오차) → 0.2 mm 간격으로 보간해 선분 거리. ② 고정 demo_cam 은 멀어 비드가 타일당 ~50 px → 공작물마다 자유 시점(거리 0.42 m). 첫 시점(방위 −135°)은 이음이 가려 0 px → 8 방위 × 3 고각 탐색에서 4 경우 모두 이음이 보이는 방위 45°·고각 −50° 선택(비드 300~570 px).
- 보고서 §12 에 그림 추가.

### 04:51 — E72 손-눈 보정을 건너뛰면? (`scripts/eval_handeye_sensitivity.py`)
- 실제 장착이 설계와 (dp, dθ) 다를 때 시스템이 설계값을 믿고 손목 스캔(모델 정합)하면 용접선 오차는? 공작물 4종 × 배치 2 × 무작위 방향 3(이상 조건은 1).
| 수준 | 장착 오차 | 위치 오차 평균 / 최대 | 정합 점수 평균 |
|---|---|---|---|
| 이상 | 0 | 0.27 / 0.80 mm | 0.962 |
| 보정 후(E63 수준) | 0.9 mm·0.04° | 0.67 / 1.71 | 0.961 |
| **보정 안 함**(E63 처음 장착) | 3.9 mm·2.7° | **8.16 / 17.89** | 0.907 |
| 큰 오장착 | 6 mm·5° | 14.42 / 28.60 | 0.834 |
- 정합 점수는 보정 안 함(0.835~0.972)과 보정 후(0.935~0.977)가 겹쳐 **점수로 잘못된 장착을 잡을 수 없음** → 서버 게이트: 실물 손목 카메라로 실기 스캔 시 `config/wrist_camera_calibration.json` 이 없으면 409(시험용 `WELDBOT_ALLOW_UNCALIBRATED_WRIST=1`). 시험 추가(11/11). 문서(HARDWARE_BRINGUP 2-5) "손-눈 보정 필수".
- 04:54 대시보드에 E72 표('보정을 건너뛰면') 추가, 발표 부록 B·보고서 §12 반영, 서버 재시작(보정 게이트 적용).
- 05:02 최종 인수 시험 **16/16**(pytest 59/59 포함, `experiments/final_acceptance_0502.txt`). 서버 :8765 · LLM :8080 · OpenClaw :18789 가동 중.
- 05:12 E67c OpenClaw(LLM) 손목 전용 자율 재실행: 3/3 피복 100%(횡 0.93·1.56·0.09 mm — LLM 이 위빙을 고르면 횡 편차에 위빙 폭이 들어감), 빈 지그 임무 0, 유지 시 재실행 없음. 
  - 첫 시도는 시험 서버를 :8766 에 띄워 무효(OpenClaw CLI 는 항상 :8765 를 부름 → 에이전트가 주 서버를 조작, 시험 서버 비드 0). E55c 때와 같은 방식(주 서버 내리고 시험 서버를 :8765 로 → 끝나면 복구)으로 다시 실행. 주 서버 복구 확인.

### 05:15 — 실물 손목 영상 분할 문턱 점검 도구 (`scripts/wrist_seg_check.py`)
- 사람 작업 "실물 영상 문턱 조정"을 덜기 위해: `WristLocator` 분할 문턱(색 차이 de, 밝기 하한 v_min)을 `config/wrist_camera.json` 의 `segmentation` 으로 설정 가능하게(없으면 시뮬 기본 14·60). 서버 디버그 덤프(`WELDBOT_DEBUG_DIR`)에 이음 종류·지그 중심·공구 추가, 영상·json 파일 이름이 초 경계에서 갈리던 것 수정.
- 도구: 덤프 하나로 de 5 × v_min 3 격자의 정합 점수(+정답 있으면 오차), 최고 조합의 겹침 그림, 설정 조각 출력(`--apply` 로 기록).
- 자체 시험(시뮬 겹치기, 어둡게 80% + 잡음 σ6, `experiments/wrist_seg_selftest/`): 최고 de 11·v_min 40 점수 0.975·오차 0.07 mm. de ≤ 14 는 모두 0.05~0.16 mm, de 18 은 점수 0.52·오차 35 mm(공작물 일부만 잡힘), de 24 는 점수 0.02 — 높은 점수 = 낮은 오차라 점수 최대 선택이 타당. 테스트 11/11.

### 09:26 — 손목 카메라 장착 위치 정정: 그리퍼 모터 아래 구멍 2개 (사용자 사진)
- 사용자: 카메라는 **그리퍼 모터 아래의 구멍 2개**에 단다(어젯밤 가정한 손목 요 링크 뒤쪽 구멍이 아님).
- 메시 분석(그리퍼 몸체 `wrist_roll_follower_so101`, gripper_link): 원통 구멍 벽(축에 수직·안쪽 향한 면)을 원으로 맞춰 찾음 → 2구멍 쌍은 하나뿐: **Ø3.2 mm(M3 여유) 2개, 간격 8.1 mm**, gripper_link 좌표 x 23.4 mm(모터 중심선), y −3.1 / +5.0 mm, 면 z ≈ +22.8 mm(바깥 법선 +z, STS3215 그리퍼 모터 끝면 바로 바깥). 나머지는 혼 4구멍 사각, 턱의 작은 구멍 줄, 모터 케이스 나사 4구멍 패턴. 그림 `docs/figures/gripper_motor_holes.png`(빨강 점).
- 차이: gripper_link 는 **손목 롤과 함께 돈다** → 카메라도 토치 축을 중심으로 롤을 따라 돈다(토치 끝은 롤 축 위라 계속 보이지만, 브래킷의 충돌·가림은 롤 각에 따라 달라짐).
- 코드: `wristcam.AXIS_ORIGIN`(링크별 롤 축 원점, gripper_link = 0) — 장착 링크를 설정만으로 바꿀 수 있게. E62c 브래킷 탐색(작업 영역 30 계획 × 80 후보) 진행 중.

### 09:38 — 공식 SO-101 손목 카메라 마운트 채택 + 카메라 나사 대응 STL 변형 (E62c·E62d)
- 인터넷 조사(하위 에이전트): TheRobotStudio 공식 **"SO101 Wrist Cam Hex-Nut Mount 32x32 UVC Module"**(Apache-2.0)이 바로 이 구멍 쌍(Ø3.2·8.1 mm, 그리퍼 몸체 육각 너트 홈)에 M3×8 2개로 고정되는 부품. 커뮤니티 변형: ANHOYA 38×38 IMX307 홀더(같은 구멍 쌍), Thingiverse/Printables 몇 건(미검증).
- 내려받기 `hardware/wrist_cam_mount/`(STL, 공식 시뮬 XML·메시). 공식 시뮬(`so101_new_calib_camera.xml`)의 마운트·카메라 배치를 **같은 그리퍼 메시**(우리 `wrist_roll_follower_so101` 은 공식 메시의 간략판, 경계 상자 동일) 기준으로 우리 gripper_link 로 옮김 → 마운트 STL 의 M3 구멍 2개(Ø3.3)가 메시 분석으로 찾은 구멍 중심 (23.4, −3.1/+5.0) mm 에 0.1 mm 이내로 동축 — 배치 검증.
- 카메라: 렌즈 롤 축 위 약 62 mm, 토치 쪽 25° 내려다봄, 토치 끝이 광축에서 1~6°(봉 135~200 mm). 모델: 마운트·카메라 실제 메시를 충돌 형상으로(`wristcam.add_to_mjcf` 의 `mount` 설정), `config/wrist_camera.json` link = gripper_link.
- E62c(일반 브래킷 탐색, 새 구멍): 80 후보 중 35 충돌 없음, 구멍 면 쪽 0°·50~95 mm 모두 0/30·용접점 100 % — 공식 부품 위치와 같은 영역. **E62d(공식 마운트 그대로)**: 30 계획 충돌 0, 용접점 가시 100 %, 앞쪽 98.6 % → 수정 없이 사용 가능.
- 카메라 나사: 공식 판(35 mm 폭, 약 4 mm 두께, 렌즈 구멍 Ø21)의 M2 예비 구멍 Ø2.0 × 4 가 **27 × 27 mm**. 기판 구멍 간격이 다를 때를 위해 `scripts/make_wrist_cam_mount.py`(manifold3d CSG: 옛 구멍 메움 → 새 간격으로 뚫기, 그리퍼 쪽 형상 그대로, 판 가장자리 살 검사) — 27 mm 재생성 시 원본 위치 재현(검증), **28 mm 변형 `wrist_cam_mount_p28.stl`** 생성(watertight, 가장자리 살 2.5 mm).
- 손-눈 보정 게이트: 보정 파일의 `link` 가 현재 장착 링크와 같아야 유효(장착 위치를 바꾸면 옛 보정 무효).
- 문서: HARDWARE_BRINGUP 2-5 재작성, `hardware/wrist_cam_mount/README.md`(부품표·조립·출처). 그림 `docs/figures/wristcam_mount.png` 다시 렌더.
- 진행 중: E60e(860 조건 강건성, 새 장착).
- 09:45 **E60e**(같은 860 조건, 공식 마운트 장착 모델): **714/860 — E60d 와 판정이 한 건도 다르지 않음**, 카메라 충돌 0. 증착 값은 경우마다 조금씩 달라(최대 1.5 mm) 새 모델로 다시 계산된 것을 확인. 카메라가 그리퍼 위(모터 끝면)에 붙어 토치·그리퍼 윤곽 안쪽에 있으므로 작업 영역을 줄이지 않음.
- 10:03 **새 장착 재검증**:
  - E63e(손-눈 보정, 조립 오차 각 축 ±2 mm·1.5~3°): 설계값 2.73 mm·1.63° → 보정 0.86 mm·0.056°(재투영 0.22 px).
  - 손목 스캔 16회: 스캔 자세 16/16, 모델 정합 위치 평균 **0.62 mm**·최대 1.05(이전 장착 0.73·1.71), VLM(세움) 15/16(이전 13), 최종 판별 16/16.
  - E67e(손목 전용 자율, 내장 에이전트): 첫 실행 2/3 — 필릿 → 겹치기 교체 때 VLM 이 겹치기를 필릿으로 오판(필릿 정합 0.89)해 엉뚱한 자리 용접(피복 0%). 모델 정합 판별이 겹치기·맞대기 사이에만 있었음 → **판 이음 3종(필릿·겹치기·맞대기) 모두 정합해 최고 점수**로 확장(서버 `wrist_scan`). 재실행 **3/3 피복 100%**(횡 0.11~0.14 mm) — 두 겹치기 임무 모두 '+model_fit' 로 바로잡힘(정합 0.97~0.98). 새 시점에서는 VLM 이 겹치기를 자주 필릿으로 보므로 정합 판별이 필수. 스캔 시간 약 +10 s(임무 65~75 s).
  - 대시보드 갱신(장착 카드·사진·손-눈·손목 스캔), 발표 부록 B·보고서 §12·README 수정.
- 10:08 인수 시험 **16/16**(pytest 59/59, `experiments/acceptance_official_mount.txt`). 서버 재시작 완료(카메라 TF 부모 = gripper_link).

### 12:55 — SO-101 손목 카메라 기종 조사 → 카메라 나사 간격 불일치 발견 + 광각 렌즈 왜곡 보정 추가
- 조사(하위 에이전트): 공식 마운트 README 3곳 모두 **Innomaker U20CAM-1080P(-S1)**(32×32 mm UVC, 1/3", MJPG 1080p/720p 30 fps, M12 f2.8, 대각 130°·가로 103°, 기판 구멍 Ø2.2) 권장. Seeed SO-ARM101 Pro 키트는 '32×32 USB 카메라'(모델명 미표기), WowRobo 2MP(사양 미공개), Seeed 옵션 OV9732 는 38×38 로 보여 이 마운트에 안 맞을 가능성.
- **나사 간격**: 같은 계열 U20CAM-9281M 공식 도면 **28.00 mm·Ø2.10**(직접 확인), U20CAM-1080P 사진 실측 27.8~27.9 mm. 공식 마운트 STL 카메라 판 구멍은 **27.00 mm**(경계 중점 방식으로 재측정 — 앞서 0.1 mm 차이는 측정 방식 탓). 구멍마다 0.5 mm 어긋나 4개 나사가 다 안 들어감 → 앞서 만든 **28 mm 변형(정확히 28.00 mm 확인)을 권장 출력물로**. 문서 반영.
- **광각 왜곡**: 파이프라인 전체(손-눈 보정·모델 정합·로봇 마스크)가 핀홀 가정인데 왜곡 처리가 없었음 → 추가:
  - `scripts/wrist_intrinsics.py`: ChArUco 보드(5X5 사전 — 테이블 4X4 마커와 분리) 생성·자동 수집·유리(rational) 왜곡 모델 보정, `--apply` 로 트윈 fovy 를 실제 세로 화각으로. 합성 시험(알려진 배럴 왜곡): f 339.5/339.8(참 340), 중심 0.3 px, 재투영 RMS 0.28 px, 중심 250 px 안 0.32 px — 보드를 안 비춘 맨 모서리는 15 px(→ 모서리까지 비추라고 안내).
  - `wristcam.undistort/grab_wrist_camera`: 실물 영상을 트윈 핀홀(fovy·640×480)로 즉시 재투영(MJPG 강제 — YUY2 는 고해상도 5 fps). 서버 손목 스캔·감시, `handeye_real.py` 모두 사용. 서버 게이트: 렌즈 보정 + 현재 링크의 손-눈 보정 둘 다 있어야 실물 손목 스캔. preflight 항목 추가.
  - 시험: 트윈 렌더를 알려진 왜곡으로 '실물화' → undistort → 원 렌더와 일치(test_wrist_undistort_recovers_twin_pinhole). `handeye_real.py --bus mock`(공식 마운트 조립 오차): 1.07 mm·0.055°.
- 전체 pytest **60/60**, 서버 재시작.

### 15:19 — 아이디어 메모(보류): 글루건으로 실제 비드 만들기
- 사용자 질문 "결국 서보 추종 아닌가?" → 맞음(모의 토치, 아크·용융 없음). 차별점은 인식·용접 조건 판단(LLM)·7축 계획·시뮬 검증·검사이고, 발표에서 "용접 자동화의 인지·판단·계획 + 아크는 모의"로 솔직하게 설명하는 것이 유리.
- 결과물이 남는 대안: **핫글루건/3D 펜**(실제 비드 → 손목 카메라로 실물 검사까지 시연) · LED 아크 구간 점등 · 마커 펜. 사용자: 글루건이 좋아 보이나 장착이 어려워 보임 → **보류, 메모만**.
- 나중에 할 때 볼 것: 무게(STS3215 손목 토크, 공구 프로파일 mass·중력 보상), 압출 on/off(서보·솔레노이드 트리거 또는 3D 펜 전기 신호 → 아크 on/off 신호 연결), 예열 시간·실 끌림(아크 시작 지연·크레이터 구간 활용), 노즐 길이 = 공구 길이(≤ 170 mm 권장), 열·케이블.
- 15:58 고도화 레퍼런스 조사(하위 에이전트 3개: 용접 기능·UI/HMI·AI 연구) → `docs/ROADMAP.md` 18개 항목 우선순위.

### 16:43 — 레퍼런스 적용: WPS·작업 흐름·용접선 신호등·추종 그래프·히트맵·보고서·ILC(E73)·여러 판 배치(E74)
- 사용자 "찾고 출처 밝히고 적용, 문서도". 상세·출처 표: `docs/ROADMAP.md` '적용 결과'. WPS 수치 출처는 별도 조사(하위 에이전트, [O] 직접 연 페이지 위주) → `config/wps.json` 의 sources.
- 계획에 스텝별 용접선 번호(seam_idx), 상태 스트림에 실시간 추종 오차·팁 속도·용접선 k/n·남은 시간. 검사에 용접선별 판정·비드 점별 편차(heat). 승인 API·보고서 API·ILC API·배치 API.
- E73 ILC(`scripts/eval_ilc.py`, `experiments/E73_ilc.json`): 처음엔 아크 구간만 보정 → 아크 시작 계단으로 최대 오차 증가(필릿 0.70→1.10) → 용접선 구간 전체 보정 + 최고 패스 채택으로 수정. 백래시 1°: 원형 0.51→0.14 mm(최대 3.32→0.70), 겹치기 0.24→0.12(1.65→0.41), 필릿은 잡음 바닥이라 원래 유지.
- E74 배치: 처음 기본 4판(임의 위치)은 그리퍼-필릿 수직판 충돌 138건 → 판 겹침 없는 후보를 계획으로 검증하는 탐색: 2판 122/240, 3판 159/240, 4판 71/240 → 기본 4판 선택. nearest 공중 이동 −48%. 비드 오차·검사가 첫 판 용접선만 보던 것(91.9 mm 로 표시) → 가장 가까운 용접선 기준·전체 판정 = 모두 통과로 수정.
- UI(헤드리스 브라우저): 단일 필릿 7단계, 4판 배치 계획→승인→시뮬 용접→검사 모두 통과, 콘솔 오류 0. 그림 `docs/figures/ui_workflow_inspected.png`, `ui_layout_welding.png`, `ui_layout_inspected.png`.
- 시험 추가 `tests/test_roadmap_features.py` 5개(WPS 출처·벗어남, seam_idx, 배치·순서·TWI 분할, ILC 개선, 승인→실행→검사→보고서 실시간).
- 17:06 대시보드에 '자체 개선(ILC)' 곡선·'여러 판' 표(E73·E74), 발표 부록 C(19장), 보고서 §13 산업 레퍼런스 적용. 인수 시험 16/16(pytest 65), 리허설 5/5. LLM(내장·OpenClaw) 모두 답변에 'WPS-…' 인용 확인(프롬프트·AGENTS.md 보고 규칙).
- 21:08 UI 수정(사용자 원격 화면 1070×710 피드백): ① 헤더가 칩 추가로 두 줄이 되면 본문 높이 계산(고정 52 px 가정)이 어긋나 하단 로그창이 잘림 → body 를 flex 열로(헤더 높이 무관), 1400 px 이하에서 부제 숨김·칩 축소, 높이 760 px 이하에서 로그창·그래프 축소. 1070×710·1280×720·1366×768·1920×1080 에서 로그창 끝 = 화면 끝·페이지 스크롤 없음 확인. ② 에이전트 대기 표시가 진행 이벤트가 올 때만 갱신돼 0 s 에 멈춰 보임(OpenClaw 는 중간 이벤트가 거의 없음) → 0.1 s 마다 경과 시간 + 현재 단계(상태 확인·용접선 인식·계획 + 시뮬 검증 등) 표시, 깜빡이는 점. 브라우저로 확인(OpenClaw: 2.9 → 6.0 → 9.3 → 13.5 s 계속 증가).

### 2026-10-21 21:07 — E75 OpenClaw 설정 최적화(쓰지 않는 도구·백그라운드 끄기) 전후 실측
- 계기: 사용자 "OpenClaw 추론이 오래 걸린다". 처음 측정(같은 '현재 상태 알려줘')에서 내장 119 s·OpenClaw 217 s, OpenClaw 입력 154,752 토큰 — 로그상 OpenClaw 백그라운드(스킬 자동 검토 skill-workshop-review, 메모리 dreaming)가 llama.cpp 슬롯 1개를 함께 써서 지시가 줄을 섬, 없는 도구 호출·허용 목록 밖 명령 실패·168 s 시간 초과.
- 구조도: https://claude.ai/artifact/5DkXZioD6DigZPxSemhm8S (요청 흐름·매 호출 문맥·병목·끌 설정).
- 적용(`experiments/E75_openclaw_patch.json`, 설정 검증 dry-run 통과 후 `openclaw config set --batch-file`): tools.allow=[exec, read], tools.swarm=false, tools.codeMode=false, skills.workshop.autonomous.mode=off, memory.search.enabled=false, memory-core dreaming off, skipOptionalBootstrapFiles=[SOUL, USER, IDENTITY, HEARTBEAT]. 작업 공간의 SOUL·USER·IDENTITY·DREAMS.md 는 `~/.openclaw/workspace_disabled/` 로 옮김(삭제 안 함). 원래 설정 백업 `experiments/E75_openclaw_config_before.json`, 작업 공간 백업 `experiments/E75_workspace_backup/`. 게이트웨이 재시작.
- 실측(`scripts/bench_openclaw.py`, `experiments/E75_openclaw_{before,after,after_warm}.json`):
| | 전 | 후(재시작 직후) | 후(캐시 참) |
|---|---|---|---|
| 지시 없는 3분 동안 LLM 요청 | 0 | 0 | — |
| 상태 질문: 시간 · LLM 호출 · 입력 토큰 | 17.7 s · 4 · 66,015 | 29.8 s · 3 · 30,127 | 18.4 s · 3 · 30,105 |
| 계획 지시: 시간 · LLM 호출 · 입력 토큰 | 21.1 s · 2 · 33,120 | 22.0 s · 4 · 39,369 | 21.6 s · 4 · 39,378 |
| 호출 1회당 입력 | ≈16.5k | ≈10k | ≈10k (−40%) |
- 해석: 입력은 40% 줄었지만 시간은 같음 — llama.cpp 접두 캐시가 이미 반복 문맥을 재사용(캐시 적중 90%+)해서 입력 길이가 시간에 거의 안 들어감. 지금 시간의 대부분은 답 생성(약 500 토큰 × 37 tok/s ≈ 14 s, 표·이모지 많은 긴 답) + LLM 호출 3~4회 + 계획 시뮬. 이번 측정 시점엔 백그라운드가 조용했지만(전에도 0), 처음 2~3분 지연의 원인이던 스킬 검토·dreaming 을 꺼서 그 상황 재발을 막은 것이 실효. WPS 인용·툴콜 정상.
- 다음 지렛대: 답 길이(5줄 이내·표 남용 금지)로 생성 시간 단축, LLM 슬롯 2개(-np 2, 슬롯당 문맥 32K — 호출당 ≈10k 라 여유).
- 21:17 적용 후 인수 시험 16/16(OpenClaw 종단 시험 통과, pytest 65), 구조도 페이지에 결과 표 추가(버전 2).

### 2026-10-22 23:16 — SO-102(roboseasy/so-102) 검토 → 포트 자동 선택 안전 수정
- 사용자가 공유한 SO-102 = "SO-101 기반 7자유도" LeRobot v0.6.0 플러그인. URDF 가 우리 것과 동일(메시 경로 외 diff 없음), 관절 이름·모터 ID 1~7 순서 동일 → 같은 로봇. 리더–팔로워 텔레옵·lerobot-calibrate·udev 포트 고정 제공, 실장비 검증은 아직(저장소 표기).
- 발견: 우리 `find_port()` 가 별칭이 없으면 첫 `/dev/ttyACM*` 를 골랐음 — SO-102 기본 연결은 리더 ttyACM0·팔로워 ttyACM1 이라 **리더암에 연결해 움직이려 할 수 있었음**. 수정: `/dev/so102_follower` 등 팔로워 별칭 우선, 리더 별칭이 가리키는 장치 제외, 후보가 여러 개면 None(추측 금지) + 서버 연결 오류 메시지에 이유·해결(포트 지정 또는 udev 별칭). 시험 `test_find_port_never_guesses_leader`.
- 문서 HARDWARE_BRINGUP §0: SO-102 와의 관계, 포트, 캘리브레이션 순서(SO-102 lerobot-calibrate 가 Homing_Offset 을 다시 쓰므로 우리 영점은 그 뒤에), 텔레옵은 데이터 수집용·대회 중 금지.
- 23:34 SO-102 에서 가져온 안전장치 2개: ① 서보 원점 확인 — `setup_arm.py zero` 때 서보 Homing_Offset 을 영점 파일에 기록, 연결마다 비교해 다르면 거부(누가 lerobot-calibrate 로 재보정하면 Present_Position 원값이 바뀌어 영점이 조용히 틀어지는 문제). 기록 없는 옛 영점은 연결은 되고 안내. ② 위치 제어 모드 — 연결 때 Operating_Mode≠0 인 서보만 토크 끄고 EEPROM 잠금 풀어 0(쓰기 최소). Feetech·LeRobot·Mock 버스 모두. 시험 추가(test_hardware_mock 4/4). ③ 그리퍼 토크·전류 한계는 토치 쥐는 힘에 영향 → 실물 보고 결정(보류).

### 2026-10-22 23:44 — E76 시작: 다중 작업·다중 위치 VLA 학습 (사용자 "자율 진행, 여러 방식 VLA, 위치 여러 군데")
- 데이터 `scripts/gen_demos_multi.py`: 작업 8가지 = 이음 4(필릿·겹치기·맞대기·원형) × 비드 2(직선·지그재그 위빙) — 언어 지시가 다르고 위빙 여부는 영상으로 구분 불가(언어로만). 위치 = 작업 영역 전체 x 0.22~0.34·y ±0.08·회전 ±30°(원형 0), 단 구석(x≥0.31, y≥0.04)은 학습 제외(외삽 시험). 전문가 = plan_with_fallback + 실기 저수준 제어. 480 에피소드·205,798 프레임(393 s), 전문가 비드 편차 직선 0.11~0.35 mm·지그재그 1.71~1.83 mm.
- 변환 `scripts/to_lerobot_multi.py` → weldbot/weld_multi: state 14 = 관절 7 + 진행 시계 + 용접선 시작·중간·끝 xy(+0.8 mm 잡음 = 스캔 정확도), 영상 front·wrist, 언어 task.
- 학습 `scripts/train_vla.sh` POLICY=act|diffusion|smolvla|pi05 (SmolVLA·π0.5 = 사전학습 VLA 미세조정, 행동 전문가만 학습; π0.5 는 bf16·그래디언트 체크포인팅, PaliGemma 토크나이저는 승인 저장소라 호스트 HF 토큰을 환경변수로만 전달). 사전학습 가중치 다운로드 완료.
- 평가 `scripts/eval_vla.py`: 작업마다 학습 범위 새 위치(in) + 제외 구석(holdout), 계획기가 풀 수 있는 배치만. 지표 = 피복률(2 mm), 위빙 일치(용접선 거리 평균 > 0.8 mm ↔ 지그재그), 충돌, 성공 = 피복 ≥ 0.8 + 위빙 일치 + 충돌 없음. 지표 버그 수정: 용접선을 2 mm 점으로 근사하면 거리가 최대 1 mm 부풀어 직선 비드가 0.7 mm 로 나옴 → 선분 거리로.
- 안전장치(SO-102 에서): 서보 원점 확인·위치 제어 모드(앞 항목).
- 10-23 01:21 E76 진행: 전문가(계획기) 기준선 40/40 성공(in 24·holdout 16, 피복 0.957, 위빙 일치 100%). SmolVLA 미세조정 시작(0.88 s/스텝, 2만 스텝 ≈ 5시간; 사전학습 카메라 이름 camera1~3 에 front→camera1·wrist→camera2 연결 — 학습이 이름 바꾸기를 전처리기에 저장하므로 평가는 원래 이름으로 넣음). 5k 체크포인트로 평가 파이프라인 시험: 동작 정상(에피소드 21 s), 성능은 아직 0/8(피복 0.03) — 학습 초반. 상태 14차원이 그대로 쓰이는지 확인(SmolVLA 는 선언 6차원과 무관하게 32 로 채움, 정규화 통계 14차원). 이어서 `scripts/e76_pipeline.sh` 가 SmolVLA 평가 → ACT 30k 학습·평가 → π0.5 8k 학습·평가를 자동으로 진행.
- 10-23 05:46 **SmolVLA 결과(2만 스텝, 손실 0.005)**: 성공 0/40, 피복 in 0.40·holdout 0.05. 실패 양상 = 용접선 근처까지는 가지만 평균 3.3 mm 빗나감(전문가 0.1~0.35) + 처음 보는 구석은 못 감. 위빙 지표 수정: '평균 거리 > 0.8 mm' 는 빗나간 직선 비드를 위빙으로 판정 → '1 s 이동평균 뺀 횡방향 흔들림 표준편차 > 0.8 mm'(전문가 직선 0.03~0.44, 지그재그 1.24~1.93). SmolVLA 는 직선 지시에도 흔들림 1.0~1.9 mm(청크 25 스텝으로 바꿔도 같음) → 청크 전환 떨림이 아니라 추종 정밀도 부족, 언어로 위빙을 고르는 효과는 약함. 원인 가설: 넓은 작업 영역에서 절대 관절각 출력 범위가 커서 mm 정밀도 부족 → E76b 델타 행동(목표 − 현재 관절각) 데이터 변환 완료, `scripts/e76b_pipeline.sh` 로 SmolVLA·ACT 델타 재학습 예약.
- 10-23 07:40 **ACT 기준선(언어 없음, 3만 스텝)**: 0/40, 피복 0.10, 평균 3.8 mm 빗나감, 흔들림 0.1 mm(매끄럽지만 위빙 안 함 — 언어 없음). 예전 ACT v6(필릿 한 종류·좁은 범위 3×6 cm) 98.7% 와 대비: 작업 영역 전체(12×16 cm·±30°)·이음 4종으로 넓히면 시연 480개로 mm 정밀도가 안 나옴. **π0.5 실패**: pi05_base 전처리에 LeRobot 0.5.2 에 없는 relative_actions_processor 단계(허브 2026-06 커밋, 값은 enabled=False 로 꺼짐) → 두 '꺼진' 단계만 뺀 로컬 사본 `models/pi05_base_local`(가중치는 캐시 링크) 로 E76c 예약(E76b 결과로 절대/델타 데이터 선택). E76b SmolVLA-델타 학습 진행 중.
- 10-23 11:29 **SmolVLA 델타**: 0/40, 피복 0 — 오히려 나빠짐(델타 가설 기각). ACT 델타는 같은 결과가 예상돼 GPU 확보 위해 중단. **오프라인 진단**(`scripts/diag_offline.py`, 학습 프레임 200개에서 예측 다음 행동 vs 정답, 토치 끝 mm): ACT 평균 9.8·p90 15.2 mm, SmolVLA 6.7·13.0 mm — **학습 데이터에서도 못 맞춤 = 공변량 이동이 아니라 학습 부족**. 관절각을 직접 내려면 작업 영역 전체의 역기구학을 mm 로 외워야 해서 시연 480개로는 불가. **π0.5**: 로컬 사본으로 학습은 시작됐으나 Thor 에서 8~10 s/스텝(bf16·행동 전문가만·배치 16) → 8k 스텝 ≈ 18 h, 같은 표현 문제도 예상돼 중단.
- 방향 전환 → **E77 용접선 좌표계 행동**: 정책은 '용접선 기준 좌표계(시작점 원점, x = 용접선 방향, z = 위)의 토치 끝 위치·축'을 내고, 월드 변환 + 정확한 IK 가 관절각으로. 공작물이 어디 있든 배울 동작이 같아짐(산업용 로봇의 공작물 좌표 프로그램과 같은 원리).
- 10-23 11:37 E77 준비: 변환 `scripts/to_lerobot_seamframe.py`(state 11 = 토치 끝·축(F) + 진행 시계 + 용접선 중간·끝(F), action 7 = 목표 토치 끝·축(F) + 0). 평가에 용접선 좌표계 모드(스캔 오차 0.8 mm 로 F 구성 → F→월드 → IK) 추가. **실행 경로 검증(oracle-ik: 정답 관절각을 토치 끝·축으로 바꿔 IK 로 다시 실행)**: 처음 79%(원형만 실패, 증착점 2 mm 밀림 — IK 가 방향을 약하게(가중치 1) 맞춰 손목을 크게 꺾는 원형에서 축이 틀어짐) → 축 가중치 20·200 에서 원형 6/6 → 기본 50. 즉 이 표현은 전문가 수준 실행이 가능. `scripts/e77_pipeline.sh`: ACT 3만·SmolVLA 1.2만 스텝 학습 → 오프라인 진단 → 폐루프 평가 예약.
- 10-23 13:54 **E77 ACT(용접선 좌표계, 3만 스텝) 결과**: 오프라인 토치 끝 오차 평균 3.8 mm(E76 절대 관절 9.8 mm → 2.6배 개선, p90 7.1). 폐루프 14/40 성공(E76 0/40), 피복 0.825, 충돌 0. **직선 비드만 보면 14/20 = 70%**(필릿·겹치기·맞대기 각 4/5, 원형 2/5), 처음 보는 구석(holdout) 31%·피복 0.77 → 위치 일반화가 생김. 지그재그 0/20 은 ACT 가 언어를 안 받으므로 예상된 결과(위빙을 고를 방법이 없음). 원형은 피복 0.55 — 곡선을 F 의 직선 x 축으로 표현하는 한계. 결과 `experiments/E77_eval_act.json`, `E77_diag_act.json`. SmolVLA(언어 조건) 1.2만 스텝 학습 중(1.13 step/s, ≈3 h).

### 2026-10-23 14:16 — E78 공개 자료 기반 서보 모델 재평가 (사용자 "백래시는 인터넷에 정보 많을 거야, 실물은 아직 없다")
- 출처: Feetech STS3215 데이터시트(백래시 ≤0.5°, C001 7.4 V 1:345 정지 토크 1.91 N·m·정격 0.49, C018 12 V 정지 2.94·정격 0.98, 과부하 보호 = 정지 토크 80% 초과 2 s), Robo9 실측(무부하 0.62°, 다이얼 게이지 0.87°, 부하 1.30°), TheRobotStudio SO-ARM100 README(SO-101 팔로워 = C001 6개, Pro = 12 V).
- 적용: `config/backlash.json` = 관절 모두 0.87°(실측 중간값, 출처 기록, 실물 오면 `scripts/measure_backlash.py` 로 교체) → 서버 계획 검증·ILC 가 이 값 사용.
- 평가 `scripts/eval_servo_literature.py` → `experiments/E78_servo_literature.json`: 이음 5종 × 백래시 0/0.5/0.62/0.87/1.30° × 정지 토크 2.94/1.91 N·m.
| 백래시 | 필릿 직선 | 필릿 지그재그 | 겹치기 | 맞대기 | 원형 | 게이트 |
|---|---|---|---|---|---|---|
| 0° | 0.18/0.54 | 0.53/1.30 | 0.21/0.88 | 0.26/0.86 | 0.29/1.44 | 5/5 |
| 0.87° | 0.20/1.13 | 0.54/1.18 | 0.24/1.86 | 0.36/2.83 | 0.55/3.63 | 4/5 |
| 1.30° | 0.26/2.46 | 0.57/2.46 | 0.32/2.83 | 0.43/2.95 | 0.64/4.06 | 4/5 |
  (증착 평균/최대 mm. 원형만 0.87° 이상에서 추종 최대 3.57·4.0 mm 로 게이트(<3 mm) 실패.) 1.91 N·m 에서도 결과 동일 — 토크 포화 없음(최대 정지 토크의 35%/54%).
- 용접 구간 관절 토크(필릿): elbow_flex 평균 0.61·최대 0.99 N·m, shoulder_lift 0.42·0.49, wrist_flex 0.20·0.46. **C001 정격(연속) 0.49 N·m 를 팔꿈치가 넘음** → 7.4 V 기본 서보는 긴 용접에서 발열·과부하 보호 위험. 팔꿈치·어깨는 12 V C018/C047(정격 0.98) 권장, 아니면 용접 사이 휴지·온도 감시.
- 10-23 보안 수정: `train_vla.sh` 가 HF 토큰을 `env HF_TOKEN=<값>` 으로 docker 명령줄에 넣어 `ps` 로 같은 머신 사용자에게 보였음 → `lerobot_docker.sh` 가 토큰 파일을 읽기 전용 마운트 + `HF_TOKEN_PATH` 로 전달(컨테이너 안 get_token 확인). 지금 돌고 있는 E77 SmolVLA 는 예전 방식으로 시작돼 끝날 때까지 그대로. 토큰이 이미 명령줄에 노출됐으니 HF 에서 재발급 권장.

### 2026-10-23 — E79 시범 다양화 (사용자 "시범 데이터가 맨날 비슷한 느낌 아니야?")
- 측정(`scripts/demo_diversity.py` → `experiments/E79_demo_diversity.json`, 용접선 좌표계 목표 토치 끝): 에피소드 전체로는 같은 진행 시점 차이 8~30 mm 지만 대부분 홈→접근 경로 차이. **용접 구간만 보면 토치 끝이 모든 에피소드에서 (옆 ≈8, 위 ≈8 mm) 고정, 에피소드 안 옆 흔들림 0.06~0.43 mm** → 480개 시범이 용접 동작으로는 사실상 같음. 시범자가 계획기라 ① 벗어났다 돌아오는 장면 없음(공변량 이동에 무방비) ② 조명·색·카메라 고정 ③ 속도·각도 고정 ④ 용접선 형상 종류당 1개. 즉 지금 정책의 상한 = 계획기 흉내.
- 조치: `weldbot/domain_rand.py` — `randomize()`(조명 세기·위치 ±45%·±25 cm, 헤드라이트, 강판 밝기 0.35~0.75·색조, 테이블 색조, 앞 카메라 ±1.5 cm·±3°·시야각 ±4°, 손목 카메라 ±2 mm·±2°), `OUNoise`(관절 명령 느린 잡음, τ 0.6 s). DART(Laskey et al. 2017, CoRL "DART: Noise Injection for Robust Imitation Learning") 방식: 실행 목표만 흔들고 라벨은 계획 궤적 그대로 → 복구 장면. 크기: 상한 0.01 rad 는 증착 편차 평균 4.5·최대 13.7 mm(과함) → 0.006 rad(에피소드마다 0~상한 균등, 최대 배율에서 평균 ≈3 mm = E77 ACT 오프라인 오차 수준). 화면 무작위화는 색이 원색적이라 테이블 색조를 밝기 공통 + 채널 8% 로 줄임. 속도·높이 무작위화는 정책 입력에 없어 라벨이 모호해지므로 제외(입력·언어 조건으로 넣을 때 함께).
- `gen_demos_multi.py --dart --rand`(0 이면 예전과 같은 난수 소비), `eval_vla.py --rand K --push-mm X`: 용접 중간 토치 끝을 용접선 수직 수평 방향으로 X mm 0.4 s 밀었다 놓기(IK 로 관절 명령). 처음엔 어깨 회전으로 밀었는데 용접선이 로봇 쪽을 향하는 배치에서 용접선 '따라' 밀려 최대 이탈 0.47 mm → 수정 후 4~6.5 mm. 지표 post_push_mm(놓고 0.5~2 s 뒤 용접선 거리), 위빙 판정은 밀린 구간 ±1 s 제외. 전문가 시험 8/8 성공, 복구 0.05~0.47 mm(직선).
- 데이터 생성 `datasets/raw_multi_dr`(480, --dart 0.006 --rand 1, 시드 40000, CPU 8~13 만). `scripts/e79_pipeline.sh`(터미널 분리 실행): 변환 → 전문가 강건 평가 → E77 끝나면 E77 ACT·SmolVLA 강건 평가 → E79 ACT 3만·SmolVLA 1.2만 학습 → 기본·강건 평가. 결과 `experiments/E79_pipeline.txt`.
- 14:39 tmux 세션 `weldbot`(사용자 요청 "세션 꺼도 가능하게 tmux 로"): `scripts/tmux_weldbot.sh` 가 창 5개 생성 — status(`scripts/status.sh` 10 s 갱신: 프로세스·생성 개수·학습 진행률·파이프라인 최근 줄·GPU), e77·e79 파이프라인 로그, train 진행률, shell(새 작업 실행용). 이미 setsid 로 분리 실행 중인 E77·E79·생성·서버는 그대로(옮기면 E77 SmolVLA 44분 진행분 손실). 참고: 시범 생성(EGL 렌더)과 GPU 를 나눠 써서 SmolVLA 가 1.13 step/s → ≈1.8 s/step, 생성 끝나면 회복.

### 2026-10-26 — 디스크 정리 (사용자 "내부 저장소 정리 필요")
- 디스크 100%(남은 0.5 GB) 발견. IRC2026: `.docker_home/cache/huggingface/datasets/parquet`(41 GB, LeRobot 이 parquet 를 읽으며 만든 Arrow 캐시 — 다음 학습 때 자동 재생성) 삭제 → 42 GB 여유.
- 사용자 선택으로 슈 리페어(mendi-shoe-bag-repair-ai) 정리: VLM 벤치 venv(.venv-vllm·.venv-dl·.venv, 다운로드/패인 로그), train_thor/venv, HF 캐시 벤치 VLM 6종(Kimi-VL·GLM-4.1V·Ovis2.5·Qwen3-VL-8B·InternVL3.5·Qwen3-VL-4B). git 추적 파일·원본 사진·결과·vllm wheel 은 그대로(git status 변화 없음). 저장소 17 → 3.2 GB, 디스크 여유 162 GB(82%).
- IRC2026 남은 후보(미결정): 중간 체크포인트 20 GB, 초기 필릿 데이터 26 GB, 초기 정책 15 GB, π0.5 가중치 14 GB.

### 2026-10-26 — pac2026 지그에 7축 SO-ARM + 상단 RGB 카메라 (사용자 "팔을 7축으로, 상단 카메라를 SO-ARM 기본 일반 카메라로, 카메라 위치가 STL 상 보이는지")
- 3090 에는 없고 GitHub donghee-ai/pac2026(비공개)에 있어 `~/project/pac2026` 로 클론. 3090ti SSH: 재설치로 호스트 키 변경(사용자 확인 후 교체), 사용자 danny, 키 로그인 설정.
- `pac2026/sim7/scene7.py`: pac 지그 STL 을 같은 조립으로 IRC 장면(build_scene_xml, 받침 높이 72.6 mm 로 base_raise)에 Rz(-90°) 변환해 배치, 상단 카메라 = Innomaker U20CAM-1080P(가로 103°, 1280×720 핀홀), 몸체 = 32×32 UVC 모듈 STL. 결과·권장은 `pac2026/sim7/README.md`.
- 요약: 0.45 m 에서 지그 전체·용접선 100 % 보임(팔 비킨 자세), 1080p 0.57~0.59 mm/px, 팔–카메라 ≥117 mm(0.30 m 는 30 mm 로 위험). 원래(방사 방향) 판 배치는 7축 팔이 받침 위에서 먼 끝(294 mm)에 못 닿음 → 판 90° 회전·-20 mm 면 전 구간 위치 오차 ≤0.4 mm. IRC 토치(r 6 mm)는 standoff 2 mm 로는 홈 벽 간섭, 12 mm 에서 여유 2.4~5.7 mm. 카메라 거치 STL 은 pac 에 없음.
- pac2026 웹 뷰어 `pac2026/sim7/server7.py`(+web/): IRC 웹 트윈 방식(모델 1회 + WS 자세 → three.js, IRC web/vendor 재사용). tmux weldbot:pac7, Tailscale 주소 http://100.74.52.1:8791/. 결과 갤러리는 :8790. 수정 2건: ① 자세 갱신에 mj_kinematics 만 써서 카메라가 원점에 고정 → mj_camlight 추가 ② 토치 끝 기준 IK 는 토치 각 오차(~23°)만큼 비드가 2.75 mm 빗나감 → 토치 축 위 standoff 앞 arc_point 를 IK 기준으로 해서 0.04 mm. 헤드리스 크롬 확인(콘솔 오류 없음).
- 10-26 사용자: "조명을 유리하게 바꾸지 말고 여러 조명에서 보이게" + "네모 블록을 타공판 구멍에 고정해 이음매 용접 시연" + "정적으로 안 하고 VLA 생각 중".
  - RGB 전용 검출(pac seam_rgb, `sim7/rgb_check.py`, 1080p, 0.30/0.45/0.60 m, 그림자 유/무): 장면 조명 그대로면 맞대기 V홈 0.30 m 실패·0.45 m 횡 RMS 17~24 mm(엉뚱한 띠)·0.60 m 4.6~4.9 mm, S라인은 그림자 없을 때 0.8~2.0 mm 지만 그림자 있으면 0.45·0.60 m 실패/33~42 mm. 검은 판 + 비스듬한 조명에서 V홈 경사면 대비가 거의 없음(검출기는 위에서 오는 조명 전제). 링 조명(카메라 헤드라이트)만 따로 시험했으나 조건을 유리하게 고르지 말라는 지시로 중단 → 여러 조명 조건 일괄 평가로 전환 예정(메모리 저장).
  - 타공판 구멍 격자 STL 측정: Ø3.5, 22.7 × 25.0 mm, 12열 × 10행(y=23.3 행 없음, 그 자리 판 커넥터 Ø7 줄). `sim7/blocks.py`: 격자 칸 단위 블록(핀 Ø3.0×8 2개 대각, 틈 0.2 mm), 같은 높이면 맞닿는 윗모서리 2 mm 모따기 → V홈 맞대기, 다른 높이면 필릿. 배치 butt2(3×2칸 ×2, h25, 이음매 68 mm, 루트 z 37.3)·step2(h15/h35 필릿). 출력용 STL `sim7/blocks_out/`. 장면·웹 뷰어(판 선택)에 통합. 도달: butt2 위치 ≤0.35 mm·판 여유 9.5 mm, step2 는 토치 수직이면 옆면 3.9 mm 간섭 → 필릿 작업각 45°(낮은 면 쪽에서) 적용 후 여유 6.1 mm.

### 2026-10-26 — E80 IRC2026 시연 환경 = PAC 타공판 지그 (사용자 "기존 환경에서 시연 환경을 이 판으로, irc2026 으로")
- `weldbot/pac_board.py` + `assets/pac_board/`(pac2026 지그 STL 복사): 공작물 종류 `blocks_butt`(25/25 mm 맞대기, 틈 0.2 mm) · `blocks_step`(15/35 mm 단차 필릿)을 고르면 장면이 PAC 환경이 됨 — 로봇 받침 72.6 mm(base_raise 자동), 타공판·벽·받침 메시(보기) + 충돌 상자 4개(볼록 껍질은 L자를 메워서), 상단 카메라 = Innomaker(타공판 가운데 위 0.45 m, 세로 화각 70.9°), 비스듬 카메라를 벽 뒤(x 0.47, 화면 전체 검정 — 그때 VLM '맞대기 0.95' 는 못 본 채 낸 답) → 타공판 옆(y -0.30, z 0.20). x0,y0 를 가장 가까운 구멍 격자 배치로 맞추고 yaw 0(로봇 앞 가로)/90(바깥).
- ArUco 마커 (0.40, ±0.12) → (0.15/0.33, ±0.20): 타공판에 덮이고 x 0.40 은 벽에 가려 2개만 검출(<3, 재추정 실패)이었음. 기존 공작물과도 안 겹침.
- 서버 기본 공작물 = blocks_butt(`WELDBOT_DEFAULT_WP` 로 변경 가능), UI 선택지·에이전트 enum/별칭·CLI·OpenClaw SKILL 문서에 추가. /api/model 이 지그 메시를 workpiece.jig 로 보내 UI 에 표시.
- 계획·시뮬 검증(서버 코드, `experiments/E80_pac_blocks_plan.json`): 20 배치 중 19 sim_verified. 실패 1 = blocks_step 바깥 방향 x0 0.28(먼 끝 위치오차 43.8 mm, 집게–블록 충돌).
- 비전: `vision.detect_seams` 에 z_base·plate_t·roi_xy 추가(기본값은 이전과 같음), PAC 이면 지그 규격 높이·타공판 윗면 ROI 사용. ROI 전에는 넓은 화각에 들어온 로봇 받침을 원형 공작물로 오검출(반원, x -0.05). 종류 판정은 아직 나쁨(12 배치: 맞대기 가로 3/3, 맞대기 바깥 0/3 '겹치기', 단차 필릿 0/6 '겹치기·맞대기') — 위치 오차 측정은 사용자 요청으로 중단, 미완.
- 재부팅(10-26 13:09경)으로 LLM·서버·OpenClaw 가 모두 꺼져 있었음 → tmux weldbot 의 llm/server/openclaw 창으로 재기동. pytest 67 통과.

### 2026-10-26 — E81 블록을 어디에 어떤 각도로 놓아도 (상단 + 손목 카메라만, 구멍 격자 사전정보 없이)
- 사용자: "블록을 어디 옮겨도" → 처음엔 타공판 구멍 격자 맞춤(`pac_board.block_base`/`locate_block`, 199 후보 IoU; 3/3 정답)을 만들었으나 "실제 용접엔 타공판이 없다 / 논리가 빈약" 지적 → 연속 자세 추정을 기본으로 전환(격자는 검산용으로만).
- `weldbot/block_free.py`: kind `block`(테이블)·`block_pac`(타공판 위) — 68×50×25 mm 블록, (x0, y0, yaw) 연속, 용접선 = 로봇을 향한 면 밑동 필릿. `coarse_pose`: ArUco 재보정된 상단 영상에서 작업 영역 ROI 안 배경 대비 색·밝기 차 덩어리 → 블록 윗면 높이 평면에 내린 최소 외접 사각형. 정밀: 기존 `WristLocator`(렌더-비교 정합)에 yaw0(초기 각) 추가해 상단·손목 시점 모두에 사용.
- 버그 2건 수정: ① WristLocator 내부 렌더 XML 에 각도 단위 지정이 없어 Box.yaw(라디안)를 도로 읽음 — 기존 판은 초기 각 0 이라 안 드러났고 yaw0≠0 에서 매번 ~10° 오차로 나타남 → `<compiler angle="radian"/>`. ② 어두운 받침(검은 타공판)에서 정합기 분할이 '밝은 테이블' 기준(v>40 고리, v_min 60)이라 블록을 못 잡음 → 고리 대부분이 어두우면 고리 전체 기준색 + 밝기차 가중(밝은 배경은 예전 그대로). + Workpiece.to_json 에 상자 yaw 포함(UI 에서 회전된 공작물이 안 돌아가 보이던 문제).
- 평가 `scripts/eval_block_anywhere.py`(시행마다 연속 무작위 자세·yaw, domain_rand 세기 1 + 조명 방향·그림자 무작위 + 잡음, 상단 장착 오차 ±5 mm·±1° → ArUco 재보정, 손목 손-눈 잔차 0.5 mm·0.15°). 성공 = 용접선 ≤ 1 mm.
| | 상단 전역 ≤1 mm (중앙값) | 상단 정밀 ≤1 mm (중앙값) | 손목 ≤1 mm (중앙값) | 손목 자세 없음 | 최종 성공 |
|---|---|---|---|---|---|
| 타공판 100 | 92 (0.31) | 76 (0.68) | 44/69 (0.76) | 31 | 64 |
| 테이블 100 | 65/97 (0.34) | 79/97 (0.51) | 32/72 (1.13) | 25 | 52 |
- 해석: 가장 단순한 상단 전역 추정이 타공판에서 제일 좋음. 정밀 정합은 그림자·조명에 분할이 흔들려 오히려 악화(타공판 17건). 손목은 손-눈 잔차 0.5 mm 가 바닥이라 시뮬에선 상단보다 못함(시뮬 상단 카메라는 렌즈 왜곡·흐림 없음 → 실물에선 상단이 더 나빠지고 손목 비중이 커질 것). 손목 자세 없음 = 로봇에서 약 0.18 m 안쪽 블록. 큰 실패: 타공판 앞 가장자리(받침·연결부 근처)에서 덩어리 합쳐짐, 테이블 먼 쪽(x≥0.33, 마커·바둑판 무늬 근처) 오검출(최대 176 mm).

### 2026-10-26 — 시연 구성 정리 (사용자 "박스 용접해줘 → 테이블 겹치기로 바뀜, 곤란. 검은 판 위에서만, 카메라 3D 표기, 보조 카메라 못 씀 — 손목·상단만")
- 원인: OpenClaw LLM 이 '박스'를 모르는 말로 보고 옛 판 종류(lap)로 공작물을 바꿈. → `config/demo.json` + `weldbot/demo_env.py`(env=pac, 허용 공작물 block_pac·blocks_butt·blocks_step, 기본 block_pac, 카메라 top_cam·wrist_cam_real, 동의어 박스·상자·블록·box → block_pac). `agent.dispatch`(내장 에이전트·CLI/OpenClaw 공통): set_workpiece 동의어 정규화 + 허용 밖 종류 거부(허용 목록 반환), plan_weld 의 이음 이름 자동 공작물 변경도 허용 밖이면 안 함, 도구 enum = 허용 목록, 시스템 프롬프트에 시연 환경·카메라 2개 명시. 서버 API 는 시험용으로 그대로 열어 둠(pytest).
- 보조 카메라: PAC 장면에서 oblique_cam 제거(/api/camera/oblique_cam → 404), 블록 맞대기·단차 스캔은 지정 공작물 종류(VLM 시점 판정 없음), UI 'VLM 시점' 버튼 제거.
- 3D: 상단 카메라 본체(32×32 UVC 모듈 STL)를 지그와 함께 보내고 UI 가 시야 사각뿔(받침면까지)을 그림, 손목 카메라 마운트·모듈(그룹 2 메시)도 로봇에 표시. UI 공작물 목록 = 블록 3종, 예시 문장 블록 기준으로.
- 확인: OpenClaw "박스 용접해줘"(38 s) → 블록 밑동 필릿 유지, 스캔 횡오차 0.05 mm, 계획 점수 82.9 통과(지시 없던 지그재그 위빙·작업각 57°(WPS 35~55° 초과) 는 남은 문제). 헤드리스 크롬 UI 오류 없음.

### 2026-10-26 20:0x — OpenClaw 224 s 멈춤 원인·수정 ("여기에 좌측 우측도 용접해줄래?")
- 일어난 일: 에이전트가 스캔→계획→실행→검사(로봇 쪽 면만 — 좌·우 면 기능 없음) 후, OpenClaw 의 '문맥 정리 전 메모 쓰기'(compaction.memoryFlush, internal-session-effects)가 워크스페이스 AGENTS.md(OpenClaw 기본 템플릿 + WeldBot 요약 덧붙임)의 '날짜별 메모' 규칙대로 memory/2026-09-08.md → 08-19 를 하루씩 61번 읽으려다 모두 실패, 문맥 61~65k 토큰(프롬프트 처리 회당 ~75 s) → 'Command reached its deadline' 로 중단. 웹 UI 세션 문맥은 52k/66k(79%) 까지 차 있었음.
- 수정: ① `openclaw config set agents.defaults.compaction.memoryFlush.enabled false` ② 워크스페이스 AGENTS.md 를 WeldBot 전용 33줄로 교체(메모 파일 읽기·쓰기 금지, 못 하는 요청은 즉시 이유+대안, 시연 환경·faces 안내, 위빙은 지시할 때만) — 원본·설정 백업 ~/.openclaw/workspace_disabled/*.bak-20261026, 저장소 openclaw/AGENTS_weldbot.md 동일 ③ 비대해진 세션 보관 → 보관 세션은 재사용 불가(500 "is archived") → `agent.chat_openclaw` 가 세션 이름에 세대 번호(logs/openclaw_session_gen.txt)를 붙이고 보관 오류면 새 세대로 1회 재시도, `new_openclaw_session()` ④ 좌·우 면 기능: plan 인자 `faces`(front=로봇 쪽, left·right=로봇에서 본 좌우, back; 한글 좌측·우측도), 스캔 자세(detected_pose) 기준으로 면별 밑동 용접선 → 다중 용접선 계획·검증(참 용접선도 같은 면 기준), 도구 스키마·CLI·SKILL 문서 — 처음엔 agent.PLAN_KEYS 에 없어 '알 수 없는 키'로 버려져 에이전트가 로봇 쪽만 계획하고 "좌우는 닿지 않는다"고 지어냄 → 추가.
- 재현: "박스 용접해줘" 29~56 s, "좌측 우측도" 15~59 s, 메모 읽기 0건. 좌·우 면 결과: (0.22,0.05,25°)·(0.25,0,0°) 대부분 '토치 몸통↔블록' 충돌(작업각 30~75°·진행각 10~25° 바꿔도 동일), (0.20,-0.06,-40°) 는 한 번 세 면 모두 통과했지만 팔 시작 자세가 바뀐 뒤 같은 조건 재계획은 좌 위치오차 36.7 mm·우 충돌 → 좌·우 면은 도달 경계, 시작 자세에 따라 결과가 바뀜(미해결).

### 2026-10-26 — E82·E83 블록 옆면: 해가 없는가/못 찾은 것인가 → 그때그때 계산 + 진행 불가 판정 + 블록 크기
- E82 전수 조사(`scripts/analyze_face_feasibility.py`, 점마다 토치 축 98 × IK 출발점 21, 관절 한계·충돌): 충돌은 한 번도 제약이 아니었음. 해가 없는 배치는 관절 가동범위(어깨 들기 하한 −1.34/−1.40, 손목 굽힘 상한 1.38/1.43 rad)에 붙고도 토치 축 4~10° 부족. 해가 있는 배치는 수직에 가까운 토치(계획기 규약 작업각 60~75°)·진행각 20~30° 에서만 → 계획기가 표준 45°·10° 만 풀어 못 찾은 것(그때 보고된 '토치↔블록 충돌'은 닿지 않는 45° 를 억지로 맞추다 생긴 것).
- E83 `weldbot/seam_search.py`(사용자: "모든 위치를 다 줄 수 없으니 그때그때 계산, 충돌이면 진행 불가라고"): 용접선마다 표준에 가까운 순서로 108 후보(작업각·진행각·push/drag·방향) → 몇 점 연속 IK + 충돌 빠른 확인 → 첫 통과 조건, 없으면 '진행할 수 없음 — 관절 가동범위 한계(어느 관절) / 충돌(무엇)'. 가능한 면만 `WeldPlanner.plan(seam_params=...)`(용접선별 조건, 새 인자 — 기존 경로 동일)로 한 계획, 최종 검증에서 충돌·도달 실패 난 면도 빼고 재계획. 서버: 블록 공작물은 항상 이 경로(faces 기본 front), report.faces·skipped_faces·경고, 전부 불가면 409+이유. 에이전트 요약에 faces 포함. 처음엔 작업각 후보를 눕히는 쪽(45→15)으로 잘못 늘어놓아 E82 와 불일치 → 계획기 규약(수평 판 기준)으로 세우는 쪽 우선.
- 블록 크기: make_workpiece(block_mm=[L,W,H]), WPReq/에이전트/CLI(--size 60x40x45). 스캔은 높이만 지정값, 길이·폭은 영상에서 잼(scan_block → pose.block_mm). 평가 함수 seam_error_mm 이 참 블록 면을 기본 치수로 계산하던 버그 수정.
- E83 결과(`scripts/eval_block_sizes.py`, 크기 5종 × 무작위 16, E81 조건): 크기 측정 오차 중앙 0.5~1.4 mm, 스캔 용접선 ≤1 mm 30×30×15 7/16 · 40×40×20 11/16 · 68×50×25 15/16 · 100×50×30 16/16 · 60×40×45 10/16(작거나 높을수록 나쁨), 면 가능(로봇 쪽/왼/오) 8~13 / 2~6 / 3~9 (16 중), 전부 불가 2~6, 실행한 계획 56/56 검증 통과, 비드–참 용접선 평균 0.32~0.69 mm(스캔 오차 포함).
- 서버 경로 확인: 60×40×45 블록 25° → 스캔 크기 60.5×41.0, 로봇 쪽 표준·왼쪽 65°/30° 로 계획·오른쪽 '어깨 들기 하한으로 진행할 수 없음', 점수 94.6 검증 통과. pytest 67 통과.

### 2026-10-26 23:xx — 사용자 지적 3건(시각화·토치가 상자 관통·에이전트가 제멋대로) 로그 검토와 수정
- **에이전트 로그(OpenClaw 대화 기록, sqlite 읽기 전용)**: 요청마다 `weldbot workpiece block_pac` 를 다시 불러 블록을 기본 자리로 초기화 / "좌측에 사선으로 배치" 를 위치 옵션이 없어 못 함(CLI 에 --x·--y 없음) / 각도만 바꾸고 "앞쪽으로 당겼다"고 거짓 보고 / 시키지 않은 yaw −45·−60·−75·−90° 반복 시도 / "PAC 받침대 기둥과 충돌" 같은 도구 결과에 없는 원인 / `weldbot scan && weldbot plan` 이어 붙이기.
  → 수정: 에이전트 set_workpiece 가 값을 안 주면 현재 배치 유지(/api/status workpiece.args 노출), CLI `--x --y`, 배치 검사(`block_free.placement_issues`: 타공판 밖·마커 덮음 경고 — 재현 때 에이전트가 y 0.12·35° 로 놓은 블록이 타공판 밖 13 mm), AGENTS.md·내장 프롬프트에 행동 규칙 5개(공작물은 바꾸라 할 때만, 시키지 않은 탐색 금지·결과 보고 후 질문, 도구 결과에 없는 원인 금지, 명령 하나씩, 검증 실패 계획은 명시 요구 시에만 시뮬). 재현: "좌측 사선 두 면" → y 0.12·35° 배치, 왼쪽 불가 이유 보고 후 "오른쪽도 시도할까요?" / "앞으로 당겨 4면" → x 만 0.22→0.17, 3면 계획·먼 쪽 불가 보고 후 질문. 지어낸 원인 없음.
- **토치가 상자를 뚫음**: 검증 통과·실행된 3면 계획(d3fca98a)에서 면 사이 이동(move, t=29.4 s)에 노즐이 블록에 9.4 mm 침투. 원인 = 토치 노즐(끝 22 mm)이 contype 0 이라 충돌 검사에서 빠짐(안전 경로 계획·검증 모두 못 봄). → 노즐 충돌 포함. 재검사 침투 0(한 배치 0.8 mm, 허용 1 mm 안). 부수 발견: 여러 판 배치 시험의 원형 보스 용접 내내 노즐이 보스에 1.6 mm 침투(그동안 거짓 통과) → 서버 계획을 '표준 조건이 충돌·도달 실패면 용접선마다 조건 탐색(seam_search)'으로 일반화, 탐색은 1단계(토치 각 3° 이내)→2단계(계획기 기준: 위치 1.5 mm·각 20° 이내, 경고), 어느 단계든 충돌 불합격. 여러 판 배치: P1~P3 계획(토치 각 12~18° 경고), P4 원형 보스는 '진행할 수 없음'. 시험(test_layout_sequence_and_twi_segments)을 새 동작 기준으로 수정(바로 계획은 충돌 검출, 탐색 계획은 통과·제외 용접선마다 이유).
- **시각화**: 공작물이 바뀌어도 이전 계획 선이 남음(초록 점선 = 옛 배치의 용접선) → 배치가 바뀌면 계획 표시 지움. 하늘색은 공작물 정의 용접선(로봇 쪽 면 하나)이라 여러 면이 안 보임 → 계획이 있으면 계획한 면들 + 제외 면(빨간 점선, report.faces[].points) 표시, 주황 선을 토치 끝(용접선에서 12 mm 뜸) 대신 용접점(끝 + 축·standoff)으로, 계획 JSON 에 axis 추가, 새로 열어도 현재 배치의 마지막 계획을 불러옴(/api/status plans·wp_version).
- pytest 67 통과.

### 2026-10-27 — E84 VLM 출력이 일정한가 (사용자 질문)
- `scripts/eval_vlm_consistency.py`: vision.vlm_classify(온도 0, llama.cpp 슬롯 1, Qwen3.6-35B) 를 비스듬 카메라 렌더(테이블 환경)에 — 같은 영상 8회 / 미세 변화 8회(조명 ±20 %, 카메라 ±2 mm·±0.5°, 잡음 σ2, JPEG 75~95) / 검은 영상 4회.
- 결과: 같은 영상은 3종 모두 8/8 같은 답(정답). 미세 변화에서 필릿·겹치기 8/8 정답이지만 **맞대기는 7/8 이 '겹치기'로 바뀜(정답 1/8)**. 확신도는 정답·오답·검은 영상 모두 항상 0.95 → 자기 보고 확신도는 정보가 없음. **검은 영상(정보 없음)에 4/4 '맞대기 0.95'** — 볼 게 없어도 확신에 찬 답을 냄(10-26 벽에 가린 보조 카메라 사례와 같음).
- 해석: 반복 가능성(같은 입력 → 같은 출력)과 강건성(비슷한 입력 → 같은 출력)은 다름. VLM 판단은 단독으로 믿지 않고 ① 자기 확신도 대신 '여러 변형 영상 다수결의 일치율'을 확신도로 ② 영상에 판단할 정보가 있는지 먼저 확인(공작물 화소·대비)해 없으면 판단 보류 ③ 기하(모델 정합)와 교차 확인 ④ 오판이 트윈 검증 게이트에서 걸리는 곳에만 쓴다. 현재 블록 시연은 이음 종류를 과제 정의로 정해 VLM 을 쓰지 않음, 판 공작물 손목 스캔은 이미 모델 정합 점수로 VLM 을 덮어씀(E67e).

### 2026-10-27 — E85 실물 SO-102 보정 파일(사용자 업로드 so102_calibration.zip) 가져오기
- 내용: LeRobot v0.6 + SO-102 플러그인 `lerobot-calibrate` 결과(10-27 14:29 팔로워, 14:43 리더) — 관절마다 id·drive_mode(전부 0)·homing_offset·range_min/max(원시 틱). 실물 팔은 Thor 에 연결돼 있지 않음(다른 PC 에서 보정).
- SO-102 저장소 확인(gh): 각도 = (원시 − (min+max)/2)·360/4095 → LeRobot 0° = 가동 범위 중앙. URDF 2종(soarm101_7dof / _relative)은 관절 정의가 같고 우리 URDF 와 동일, **URDF 0° 와 LeRobot 0° 의 관계 정의 없음**. 실측 범위가 URDF 한계와 대칭으로 맞지 않음: 어깨 들기 실측 204° vs URDF 102°(−80~22°), 팔꿈치 204 vs 182, 손목 굽힘 175 vs 148, 손목 요 165 vs 166, 어깨 회전 240 vs 346 → 범위 중앙을 URDF 0 으로 가정하면 수십 도 틀릴 수 있음.
- `scripts/import_lerobot_calib.py`: 확실한 값(id, sign, homing_offset, min/max_tick=실측 범위)을 config/arm_calibration.json 으로(기존 백업 arm_calibration.bak-20261027-150253.json), zero_tick 은 범위 중앙 임시값 + **zero_verified=false**. 보고 experiments/E85_lerobot_calib_import.json.
- 안전: `JointCalib.zero_verified`(기본 false, setup_arm.py zero 로 잴 때만 true). 실제 서보(mock 아님)로 연결했는데 미확인이면 연결·읽기는 허용, **실기 실행·홈 이동 403 거부**(연결 notes 에 안내). MockBus 는 보정 파일의 homing_offset 을 가진 서보로 시작(가져온 뒤 모의 연결이 '원점 바뀜'으로 거부되던 7개 시험 실패 해결). 시험 tests/test_zero_unverified.py 2건. pytest 67+2 통과.
- 다음(실물에서 1회): 팔을 URDF q=0 자세(docs/figures/urdf_zero_pose.png: 위팔 뒤로 수평 접힘, 아래팔·토치 앞으로 수평, 토치 끝 x 0.30 m·z 0.15 m)에 두고 `python scripts/setup_arm.py zero` → 관절마다 jog 로 방향 확인. 그 뒤 실측 범위로 URDF·시뮬 관절 한계를 갱신하면 E82·E83 의 '어깨 들기 하한' 불가 판정이 줄어들 수 있음(실측 폭이 URDF 의 2배).
