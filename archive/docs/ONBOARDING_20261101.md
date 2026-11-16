> wang 로컬 최신: 고정 대각 카메라 비활성화, 상단·손목 RTX 라이브 실행. 손목은 실물 마운트 기준 약62mm 높이로 복원해 집게 표시. 현재 STL 로더/다운로드 API는 hardware/corner3/corner3_xyz.stl(핀3mm)을 사용한다. 아래 E119 검토 당시의 기존 STL 사용·카메라 가시성 설명은 이후 수정된 기록이다. 커밋/푸시 없이 로컬 변경 유지.

## 후속 작업 기준: icr2026-wang / wang (2026-11-02)

앞으로 작업할 폴더는 `/home/hsgawbi/icr2026-wang`, 브랜치는 `wang`이다. `/home/hsgawbi/irc2026-donghee`의 `dev-zmq` 기준 커밋999dca1에서 별도 worktree를 만들었다. 후속 카메라·검출 학습 코드3커밋은 포함하고, 이번 인수인계 반영은 **미커밋 로컬 변경**으로 남겼다. 사용자 요청으로 방금 만든 ef5929f 커밋을 활성 브랜치에서 되돌렸고, 기존 로컬·원격 `gawbi`는 d7e9617, 기존 `dev-zmq`는999dca1로 복원했다. `wang`에는 새 커밋을 만들거나 원격 푸시하지 않았다.

`.venv`와 `.venv-isaacsim`은 원래 `/home/hsgawbi/irc2026` 환경을 공유한다. 대용량 데이터·모델·텔레옵 로그는 복사/이동/덮어쓰기하지 않았다. 기존 ACT50회와 Downloads 모델은 원래 경로에, 새 인식 데이터/모델/로그는 `/home/hsgawbi/irc2026-donghee/datasets` 및 `outputs`에 남아 있다. 아래 검토 수치와 학습 결과 경로도 해당 원본 폴더 기준이다. 새 작업에서 사용할 때는 그 절대 경로를 지정한다.

- **실물 카메라**: 일시적 V4L2 손상 프레임을 버리고 스트림은 유지하도록 수정. USB는 `scripts/camera_zmq.py pub` 한 프로세스만 열고, 모델/서버/웹이 ZMQ로 구독한다(5558). 별도 웹은 `camera_zmq.py web`(기본 localhost:8770). `run_server.sh`는 pub도 시작하며, 서버가 끝나도 pub은 남을 수 있다. 직접 USB를 여는 보정 도구 전에는 pub을 중지해야 한다.
- **검증 기록**: E118 로컬30초에서 상단24→29.7fps, 기존1.2초 공백 제거. 다중 소비자 모델입력280/280, 프레임나이 최대93.7ms, 두 영상 시간차 최대48.4ms. 장시간·추론부하·LAN 검증은 남아 있다. 이번 검토의 카메라 관련 테스트23개 통과.
- **부품**: 손목 p28 STL은 `hardware/wrist_cam_mount/wrist_cam_mount_p28(main).stl`로 이름만 변경. `hardware/corner3/corner3_xyz.stl`도 추가됐으나, 현재 시뮬 생성기는 여전히 `assets/workpieces/corner_3face_xyz.stl`을 읽는다. 새 STL은 바닥 아래3mm 형상이 추가돼 기존 것과 동일하지 않다.
- **새 데이터는 ACT 시연이 아닌 인식용 이미지**: `seamdet/corner3_data.py`가 MuJoCo로 생성. 상단/손목 각각 학습6000·검증600·테스트600장, 총14,400장. 바닥 X/Y 이음을 잇는 ㄱ자만 대상으로 하며 수직 Z 이음은 라벨링하지 않는다. 판 배치·팔 가림·광도·블러 등을 무작위화한다.
- **인식 모델**: 상단 `yolo11s-pose`는 꼭짓점3개, 손목 `yolo11s-seg`는 선1/선2 마스크. 상단은40에폭 기록, 손목은40에폭 설정이나9에폭까지만 기록됐으며 현재 실행 중인 학습은 없다. 가중치는 `outputs/seamdet/corner3_top/weights/best.pt`, `corner3_wrist/weights/best.pt`. 현재 프로젝트 `.venv`에는 ultralytics가 없어 이번 검토에서 모델 추론을 재실행하지 않았다. 설치 환경 확인 필요.
- **아직 연결되지 않은 부분**: 서버 `/api/seam/*`는 기존 `v12_s`를 기본 사용한다. 새 인식 모델을 실물 영상/제어/ACT에 연결한 변경은 없다. 합성 검증 점수를 실물 정확도로 보지 않는다. 별도 테스트셋 평가 결과도 확인되지 않았다.
- **실물 기록**: 텔레옵 원시 로그3개, 총70,500행(약39분). 영상쌍이 들어 있는 ACT 시연 에피소드로 전환된 데이터는 확인되지 않았다.

상세 근거: `experiments/E119_donghee_review.json`, 기존 실측 결과: `experiments/E118_camera_zmq.json`. 현재 반영은 `icr2026-wang`의 로컬 파일 기준이다. 새 커밋·푸시 없이 유지하며 서버·모터·학습을 시작하지 않았다.

---

> 2026-11-01 최신 실행 상태·녹화 파일·미완료 작업은 [ISAACSIM.md](ISAACSIM.md)의 맨 위를 먼저 확인하세요. 아래는 초기 온보딩 기록입니다.

# WeldBot 개발 환경 인수 결과 — 2026-11-01 (KST)

최신 추가(E91): Isaac Sim5.1 PhysX 실행 및 `/isaac` 웹 3D 연결 완료. 첨부 T판·임시 포토부스·천장 조명 반영, 오른쪽 실물 상단/손목 USB 영상 표시. 실제 카메라 보정·검은판 인식/학습 정책은 미완료이며 CAD 대체 자동 실행은 차단했다. 실행 방법·현재 한계는 [ISAACSIM.md](ISAACSIM.md) 참고. 아래 내용은 초기 E86 인수 시점 기록이다.

기준 커밋: `0129304`. 실물 팔·카메라 미연결. 아래 실측은 이번 PC에서 실행한 결과이며, Thor의 과거 실험 수치와 구별한다.

## 1. 환경과 실행 결과

| 항목 | 이번 확인 |
|---|---|
| OS / Python | Ubuntu 24.04.5 LTS, x86_64 / Python 3.12.3 |
| GPU | RTX 5070 Laptop, 8151 MiB, 드라이버 595.99.02 |
| 설치 | `.venv` 생성, requirements.txt 고정 버전 21개 전부 설치, 버전 변경 없음 |
| 의존성 | `pip check`: No broken requirements found |
| PyTorch | 2.11.0+cu130 / torchvision 0.26.0, `torch.cuda.is_available() == True` |
| 렌더링 | 기본 EGL로 MuJoCo 640×480 RGB 영상 생성 확인 |
| 서버 | `bash scripts/run_server.sh`, http://localhost:8765 |
| 브라우저 | Chromium, 3D 화면 확인, canvas 2개, `/ws` 연결, pageerror 0 |
| 전체 pytest | 76 passed, 2 warnings, 358.41 s. 단, 종료 정리에서 SIGSEGV(exit 139): 완전 통과 아님 |
| 인수 시험 | 10/13 통과. Thor 플랫폼·LLM 2개 환경 실패, pytest 비정상 종료 1개 실패. OpenClaw 2개·ROS 1개 생략 |

샌드박스 안에서는 DNS·GPU·로컬 네트워크 접근이 제한되어 설치·GPU 검사·서버 및 시험을 승인된 샌드박스 외부 실행으로 수행했다. 처음의 nvidia-smi 실패는 드라이버 결함이 아니었다. Chromium은 `/tmp/irc2026-browsers`에 설치했으므로 임시 폴더 정리 후 재설치가 필요하다.

### 종료 오류: 환경 실패와 구별한 코드 문제

- 첫 전체 실행: 76개 assertion 통과 후 Python 종료 과정에서 SIGSEGV(exit 139). FastAPI `on_event` deprecation warning 2개는 별개다.
- 재현 범위 축소: `tests/test_zero_unverified.py`만 실행해도 7개 통과 후 exit 139. 반면 단일 EGL 카메라 테스트는 1개 통과·exit 0.
- gdb: Python 주 스레드는 `Py_FinalizeEx`/GC에 있고, 종료 중인 다른 스레드의 스택에 MuJoCo `_functions...so`와 pthread unwind가 있었다. 직접 GPU 불능이나 특정 assertion 실패로 설명할 수 없다.
- 코드 근거: `server.py:1204`의 startup은 매 TestClient 시작마다 새 Core를 만들며, `server.py:105`의 daemon 제어 스레드를 종료·join하는 shutdown 처리가 없다. 루프는 각 인스턴스의 `running`이 true인 동안 계속 돈다(`server.py:172`).
- 대조 실험: 저장소 변경 없이 `/tmp` 진단 래퍼에서 동일한 7개 테스트를 실행한 후 남은 Core 루프 6개를 `running=False`로 종료·join했다. 결과 7 passed(6.14 s), 남은 Core 루프 0, exit 0. 서버 수명주기 정리 결함과 현재 MuJoCo/Python 종료 동작의 상호작용이 유력하다.
- 후속 수정 후보: 앱 startup/shutdown 또는 lifespan에서 Core·제어 스레드·렌더러·수신 스레드를 한 쌍으로 관리하고 TestClient 반복 시작/종료 후 스레드 잔존 및 subprocess exit 0를 검증한다. 이번에는 코드 수정 전에 보고하라는 요청에 따라 진단·기록만 수행했다. 이 진단 래퍼 결과를 원본 전체 pytest의 정상 종료 결과로 대신 계산하지 않는다.

### 재현 명령

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip check

# 터미널 1: 선택적 텔레옵 방송 수신을 분리한 서버
WELDBOT_TELEOP_ZMQ=tcp://127.0.0.1:59999 bash scripts/run_server.sh

# 터미널 2: live API를 쓰는 테스트가 있어 서버를 먼저 실행한다
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  .venv/bin/python -m pytest tests/ -q --tb=short
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  .venv/bin/python scripts/acceptance_test.py --skip-openclaw --skip-ros
```

마지막 명령은 서버 상태를 바꾸며 기존 `experiments/E24_acceptance.json`을 덮어쓴다. 이번에는 저장 경로만 바꾸는 `/tmp` 래퍼로 원본 스크립트를 실행해 Thor 기록을 보존하고 `experiments/E86_acceptance_x86_64.json`에 기록했다. 판정 로직은 변경하지 않았다.

### 사용할 수 있는 범위와 보류 항목

- 가능: 장면 생성, IK, 조건·경로 계획, 물리 시뮬 검증, CV 가상 영상 인식, 비드 정량 검사, 웹 트윈, MockBus 실행·안전 검사.
- LLM :8080 없음: 자연어 툴콜, 내장 LLM 에이전트, VLM 이음 분류·참고 검사, 실제 LLM을 쓰는 자율 임무 E2E는 검증하지 못했다. AutoRunner의 가짜 에이전트 단위 시험 통과는 LLM E2E 성공과 다르다.
- OpenClaw :18789·CLI 없음: 게이트웨이 자연어 E2E 및 CLI 설치 검사를 생략했다.
- ROS 2 Jazzy 없음: ROS 토픽·서비스·TF 브리지 검사를 생략했다.
- `outputs/`, `datasets/` 없음: 학습 정책·YOLO 가중치가 있다고 가정하지 않는다. YOLO 오버레이는 가중치가 없어 503을 반환하는 경로이며, `ultralytics`도 requirements.txt에 없다(`weldbot/server.py:1374`).
- 재생성 경로: `scripts/gen_demos_multi.py` → `scripts/to_lerobot_multi.py` → `scripts/train_act.sh` 또는 `scripts/train_vla.sh`. 실제 옵션·Docker·모델 다운로드 조건은 해당 스크립트를 먼저 확인한다. 이번에는 학습·가중치 다운로드를 수행하지 않았다.
- 백업 영상 `docs/media/demo_autonomy.mp4`와 발표 PPTX `docs/presentation/WeldBot_IRC2026.pptx`는 이번 체크아웃에 존재함을 확인했다. 영상·발표 내용의 최신성은 재검증하지 않았다.

## 2. 한 장 구조도

```mermaid
flowchart TD
    U[사용자 자연어 / 자율 모드 시작] --> UI[웹 UI · three.js]
    UI --> A[agent.py · 내장 LLM / OpenClaw]
    O[OpenClaw 스킬] --> CLI[weldbot CLI]
    A --> O
    A --> S[server.py · Core / FastAPI]
    CLI --> S
    AUTO[autonomy.py · 감시 / 임무] --> A
    S --> V[vision / wrist_locate · 카메라 인식]
    V --> T[twin_sync · 공작물 트윈 갱신]
    T --> P[WPS + WeldPlanner + Kinematics]
    P --> SIM[SimRobot · MuJoCo 물리 검증]
    SIM --> G[서버 안전 게이트]
    G --> PRE[실시간 시뮬 미리보기]
    PRE --> R[RealArm · ServoBus]
    R --> M[MockBus / Feetech / LeRobot]
    M --> I[inspect · 정량 결과 / 보고]
    S --> WS[WebSocket / SSE · UI 피드백]
    ROS[ROS 2 HTTP 브리지] <--> S
```

기반은 객체지향 Python 라이브러리이며 ROS는 HTTP 연동 계층이다. 핵심 모델은 `Workpiece/Seam`, `WeldParams/Plan`, `Kinematics`, `WeldPlanner`, `SimRobot`, `ServoBus/RealArm`, `AutoRunner`이다. 7개 모터 중 팔 관절은 6개, 나머지는 그리퍼다. 토치 위치 3 + 축 방향 2의 5D 과제를 풀며 축 둘레 롤 여유를 사용한다(`weldbot/scene.py:26`, `weldbot/kinematics.py:30`).

## 3. 자연어 → 실물 데이터 흐름

1. `/api/agent/chat` 또는 SSE 채팅으로 지시를 받는다. 내장 루프는 8개 도구를 호출하고, OpenClaw는 스킬·허용된 CLI로 같은 REST API를 쓴다(`weldbot/agent.py:177`, `weldbot/agent.py:287`, `weldbot/agent.py:380`).
2. 상태·공구·공작물을 확인하고 스캔한다. 상단 CV·마커 재보정 또는 손목 카메라 모델 정합으로 `Seam` 좌표를 만든다. VLM은 구성에 따라 보조 역할이며 현재 블록 경로는 이음 종류를 과제 정의로 정한다(`weldbot/server.py:376`).
3. 카메라 인식 자세로 트윈을 동기화해 이후 충돌·도달 검사가 같은 공작물을 보게 한다. 손목 전용 모드는 새 임무마다 스캔을 강제한다(`weldbot/server.py:576`).
4. 조건은 WPS 기본값 → 공구 기본값 → 사용자 지시 순이다. 블록 면별 조건 탐색은 가능한 면과 제외 이유를 나누며 모든 면이 불가하면 409를 반환한다(`weldbot/server.py:614`).
5. `WeldPlanner`가 접근·용접·후퇴 궤적을 만들고 IK, 위치오차·속도·충돌을 검사한다. `Kinematics.solve`는 경계 L-BFGS-B 최적화다(`weldbot/kinematics.py:111`, `weldbot/weld_planner.py:542`).
6. `SimRobot`이 양자화·지연·중력·백래시·보상 제어를 넣어 실행한다. `report.ok`이며 용접 중 최대 팁 추종오차 <3 mm, 평균 증착오차 <1.5 mm여야 `sim_verified=true`다(`weldbot/server.py:674`, `weldbot/server.py:695`).
7. 실행 요청 시 서버가 연결·영점·인식 출처·정지·계획 버전·시작 자세를 확인한다. 실기 요청은 같은 계획의 실시간 시뮬 미리보기가 없으면 먼저 재생하고 실기 조건을 다시 확인한다(`weldbot/server.py:730`, `weldbot/server.py:202`).
8. RealArm이 50 Hz로 서보에 보상 명령을 전송한다. 엔코더 기반 FK·비드·진행 상태를 웹에 보내고, 종료 후 검사·보고한다(`weldbot/hardware.py:346`, `weldbot/server.py:186`, `weldbot/server.py:507`).

발표용 설명: “언어 모델은 용접 조건과 절차를 결정하고, 기구학·물리 모델이 실행 가능성을 검증합니다. 실물 실행 허가는 서버가 판단합니다.” 현재 비드는 모의 증착 또는 엔코더 FK 기반 평가이며 실제 용융 금속 품질 검사로 표현하지 않는다.

## 4. 안전 게이트

| 조건 | 동작 / 근거 |
|---|---|
| 실제 서보 연결 + 영점 미확인 | 실기 실행·홈 403, 대기 중 보상 명령도 전송하지 않음. `server.py:751`, `server.py:798`, `server.py:242` |
| 시뮬 미검증 | 실기 실행 403. `server.py:757` |
| 가상 카메라 인식 계획 | 실기 실행 403, 실물 카메라 또는 CAD 지그 좌표 요구. `server.py:754` |
| 공작물/공구 변경 뒤 옛 계획 | 버전 불일치 409. `server.py:743` |
| 미연결 / 비상정지 | 실기 실행 거부. `server.py:748`, `server.py:759` |
| NaN 판독 / 시작 자세 오차 >0.10 rad | 실행 409. `server.py:762` |
| 실기 첫 실행 | 실시간 시뮬 미리보기 → 연결·정지·시작 자세 재확인. `server.py:202`, `server.py:768` |
| 손목 보정 누락 / 스캔 실패 | 손목 스캔 또는 후속 계획 409. `server.py:970`, `server.py:583` |
| 자율 임무 정지 이후 도구 요청 | 계획·실행·이동 423 차단. `server.py:1096` |
| 실행 중 재연결·정지 해제·공작물 변경 | 409 거부. `server.py:1630`, `server.py:1750`, `server.py:118` |
| 드라이버 | soft limit, 스텝 이동량 제한, NaN·통신 이상 처리, homing offset 변경 검출. `hardware.py:393`, `hardware.py:420`, `hardware.py:460` |

주의: UI 승인 기록은 서버의 물리 안전 게이트와 구별한다. `Core.execute`는 UI의 사람 승인 여부를 필수 조건으로 검사하지 않는다(`server.py:730`). WPS 범위 이탈도 경고 성격이므로 “표준 절차 완전 준수 자동 보증”으로 설명하면 안 된다.

## 5. 규정 PDF 대조

근거는 루트 `2026년 IRC 매니퓰레이터 규정-20260830.pdf` 원문 3~5쪽이다. 로컬 PDF를 pdftotext로 읽었다. 이번 검토는 해당 버전과의 비교이며 이후 공지 변경은 확인하지 않았다.

| 규정 | 확인 / 남은 점 |
|---|---|
| 로봇팔 팀당 1대, 자체 제작 자유도 제한 없음 | 6관절+그리퍼 구성은 제한과 충돌하지 않음. 대회 중 리더암을 추가 시연 장치로 운용하지 않도록 확인 |
| 초기 투영 범위 180×75 cm | 장면 상수는 x 폭 75 cm·y 폭 180 cm(`scene.py:31`). 실제 카메라 거치대·지그·전원 장치까지 포함한 초기 투영 실측은 미확인. 컴퓨터·모니터와 케이블 예외, 시연 중 일시 이탈 허용 |
| 시작·도중·끝 수동 조작 금지 | 자율 모드가 적합한 시연 경로. 대회 모드는 CSS로 버튼을 숨길 뿐(`web/style.css:90`, `web/app.js:459`), 키보드 조그 리스너에는 대회 모드 검사가 없음(`web/app.js:445`). 서버는 실물 연결 중 조그를 거부하지만 트윈은 수동 조작 가능(`server.py:1706`). 텔레옵·수동 동작을 끄는 운영 확인과 대회 모드 보강 필요 |
| 텍스트 기반 고급 언어 | Python 핵심·JavaScript UI로 충족하는 구조 |
| LLM/VLM/VLA/RL/모방학습 중 하나 이상 | 에이전트·모방학습 코드와 기존 실험은 존재. 이번 PC에서는 모델 미구동이므로 AI를 쓴 실제 시연 성공은 미확인. 계획기·시뮬만으로는 이 항목의 시연 근거가 부족 |
| 홈페이지/보고서, 발표 PPT | 보고서 생성 스크립트·PPTX 존재. README/DEMO의 판재 시연 설명은 현재 PAC 블록 기본값과 맞춰 갱신 필요 |
| 기술·창의·완성·발표·보고서 각20점 | 기술: 검증 게이트·보상·인식, 창의: 언어 지시+트윈, 완성: 실제 장치 자율 시연, 발표: 선택 근거/한계, 보고서: 실측/시뮬 분리 중심으로 준비 |
| 발표15분·질의15분·준비30분, 보고서 본선 이틀 전 | DEMO 대본은 시간 구성을 따름. 정확한 제출 마감은 추후 공식 공지 확인 대상 |

수동 UI가 코드에 존재한다는 사실만으로 참가 제외를 단정하지 않는다. 실제 시연에서 수동 운용하지 않는지와 모든 장치의 초기 설치 범위가 핵심 미검증 항목이다.

## 6. 알려진 한계와 다음 작업 후보

- README·ARCHITECTURE·DEMO의 테스트 수와 기본 공작물 설명이 최신 코드와 다르다. 현재 기본은 `block_pac`, UI·에이전트 허용 종류는 `config/demo.json`의 세 블록 종류다(`server.py:101`).
- 실물 제어·실물 카메라·실제 용접 품질은 이번에 검증하지 않았다. MockBus 통과를 실기 성능으로 보고하면 안 된다.
- 현재 보정 파일은 7개 관절 모두 `zero_verified=true`다. 첨부된 과거의 false 상태와 다르며 이번에는 파일을 수정하지 않았다. 새 PC·새 장치에 맞는지는 물리 검증 전 확정할 수 없다.
- 블록 측면·뒤쪽 도달성은 배치·시작 자세·관절 한계에 의존한다. 가능한 면만 용접하며 제외 이유를 명확히 보여야 한다(`seam_search.py`, WORKLOG E82/E83).
- 충돌 검사는 연속 충돌 보증이 아니다. validate는 5샘플마다 검사하고 1 mm 이상 침투를 검출 대상으로 삼는다(`weld_planner.py:525`, `weld_planner.py:549`).
- WPS 이탈은 경고이며, 실제 토치 자세가 기구 한계 때문에 목표와 다를 수 있다. 학습 정책은 공구 치수 변경에 재학습이 필요할 수 있다(기존 E60/E61 기록).
- VLM이 검은 영상에도 높은 확신도를 내던 문제가 과거 E84에 기록되어 있다. 확신도를 단독 안전 근거로 쓰지 않는다(`docs/WORKLOG.md:1088`).
- server.Core의 상태·인식·실행 책임이 크고 ROS는 HTTP 폴링 브리지다. 향후 Perception/Executor/SceneState 분리와 ROS action·동적 URDF가 개선 후보(`docs/ARCHITECTURE.md:32`).
- Thor 심볼릭 링크는 `SYMLINKS_from_thor.txt`의 기록이다. 없는 대상이나 모델을 존재한다고 가정하지 않는다.

이번 범위에서 애플리케이션 코드·requirements·안전 게이트·보정 파일은 변경하지 않았고 커밋도 하지 않았다. CLAUDE.md는 승인 전까지 저장하지 않는다.

## 7. 이번 실험 증거

- [인수 시험 JSON](../experiments/E86_acceptance_x86_64.json) / [실행 로그](../experiments/E86_acceptance_x86_64.log)
- [전체 pytest 로그](../experiments/E86_pytest_x86_64.log)
- [7개 테스트 종료 오류 재현](../experiments/E86_lifecycle_focused.log) / [스레드 정리 대조](../experiments/E86_lifecycle_probe.log) / [gdb 스택](../experiments/E86_exit_gdb.log)
- [설치된 의존성 목록](../experiments/E86_requirements_installed.txt)
- [브라우저 시뮬 미리보기 캡처](../experiments/E86_ui_preview.png) — REAL mock은 가상 서보다.

인수 시험 내부 재실행도 `76 passed, 2 warnings in 356.07s` 출력 후 비정상 종료하여 회귀 항목 FAIL이었다. 13항목 중 사용 가능한 기능 검사 10개는 통과했지만, 원래 Thor의 16/16과 동등한 전체 통과로 해석하지 않는다. 종료 시 서버는 stop·MockBus disconnect 후 기본 block_pac로 복구했고, 실행 없음·실기 미연결·UI HTTP 200을 확인했다. 서버는 :8765에 남겨 두었다.
