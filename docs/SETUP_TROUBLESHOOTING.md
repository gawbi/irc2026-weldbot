# 환경 세팅 시행착오 정리

2026-10-27 ~ 11-05에 세 대의 PC에서 환경을 맞추며 겪은 문제와 해결 방법을 모았습니다. 같은 문제를 다시 진단하지 않기 위한 문서입니다.

| PC | 용도 | 환경 |
|---|---|---|
| Windows 노트북 | SO-102 실물 팔, 카메라, 웹 | Windows 11, conda `lerobot060` (Python 3.12, lerobot 0.6.0, torch CPU 빌드) |
| Ubuntu 노트북 (gawbi) | Isaac Sim, ACT 학습 | Ubuntu 24.04, RTX 5070 Laptop 8 GB, `.venv` + `.venv-isaacsim` |
| Thor | 초기 개발, 모델 학습, LLM | Jetson 계열 L4T, Docker |

상태 표시: **해결** = 고쳤고 확인함 / **우회** = 피해 가는 방법만 있음 / **미해결** = 아직 남아 있음

## 지금 남아 있는 문제

| 문제 | 영향 | 상태 |
|---|---|---|
| `dev-zmq`의 웹 서버가 Windows에서 시작되지 않음 ([1번](#1-dev-zmq-서버가-windows에서-안-뜸)) | Windows 노트북에서 웹 트윈과 `/cameras` 사용 불가 | **미해결** |
| 상단 카메라가 오류 프레임을 냄 ([5번](#5-상단-카메라-12초-끊김)) | 끊김은 없어졌지만 30초에 8개 정도 프레임을 버림 | **우회** |
| 전체 pytest가 통과 후 종료 단계에서 SIGSEGV ([Ubuntu 절](#ubuntu-노트북)) | 전체 테스트가 exit 139로 끝남 | **미해결** (수정 기록 없음) |
| 트윈과 실물 사이의 위치 오차 ([보정 절](#보정과-트윈)) | 방향은 맞지만 위치가 조금 어긋남 | **미해결** |

---

## ZMQ

ZMQ는 세 군데에서 쓰고, 포트와 메시지 형식이 서로 다릅니다.

| 포트 | 프로그램 | 내용 | 동작 환경 |
|---|---|---|---|
| 5557 | `scripts/teleop_bridge.py` | 팔로워 관절값 | Windows, Linux |
| 5555 | `scripts/cam_zmq_server.py` | 카메라 영상, lerobot `ZMQCamera` 형식 (JSON + base64 JPEG) | Windows에서 실측 |
| 5558 | `scripts/camera_zmq.py pub` | 카메라 영상, 자체 형식 (역할, 메타데이터, JPEG) | Linux만 |

5555와 5558은 형식이 달라서 서로 받을 수 없습니다. 5555는 모든 네트워크 인터페이스에 열려 있어 같은 네트워크의 다른 PC에서도 영상을 볼 수 있고, 5558은 기본이 localhost입니다.

### 1. `dev-zmq` 서버가 Windows에서 안 뜸

**미해결** (2026-11-05 `lerobot060`에서 직접 확인)

- **증상:** `import weldbot.server`가 `ModuleNotFoundError: No module named 'fcntl'`로 실패합니다. `scripts/camera_zmq.py`도 같은 오류로 실패합니다.
- **원인:** `weldbot/v4l2_capture.py`가 Linux 전용인 `fcntl`을 파일 맨 위에서 불러옵니다. `live_cameras.py`가 이를 불러오고 `server.py`가 다시 그것을 불러오기 때문에, 카메라를 쓰지 않아도 서버 전체가 시작되지 않습니다.
- **함께 알아 둘 점:**
  - `run_server_win.bat`은 `run_server.sh`와 달리 카메라 퍼블리셔를 띄우지 않습니다.
  - `web/index.html`이 `dev-zmq`에서 삭제되어, `main`에 있던 제어 화면(실물 연결 버튼 등)이 없습니다.
- **Windows에서 지금 되는 것:** `teleop_bridge.py`와 `cam_zmq_server.py`는 `--help`까지 정상입니다. 이 브랜치에서 실물을 연결해 돌려 보지는 않았습니다.
- **고치는 방향:** `fcntl` import를 Linux 경로 안으로 옮기고, Windows에서는 OpenCV 캡처를 쓰게 합니다. 제어 화면을 되살릴지도 함께 정해야 합니다.

### 2. 시리얼 포트는 한 프로그램만 열 수 있음

**해결** (10-27)

- **증상:** 웹 서버가 COM12를 열면 `lerobot-teleoperate`가 같은 포트를 열지 못합니다. 그 반대도 마찬가지입니다.
- **해결:** `teleop_bridge.py`가 두 팔의 포트를 모두 맡고, 팔로워 관절값을 :5557로 방송합니다(약 29.8 Hz). 웹 서버는 구독만 하고 실물에 명령을 보내지 않습니다. 읽기만 하려면 `--read-only`를 씁니다.
- **ZMQ로 해결되지 않는 것:** 영점 오류, 트윈과 실물의 차이, 안전 문제는 그대로입니다. 텔레옵 중에는 웹 서버가 실물을 연결하면 안 됩니다.

### 3. `No module named 'zmq'`

**해결** (10-30)

- **원인:** 새 PowerShell 창에서는 `lerobot060`이 PATH에 없어서 시스템 Python 3.12가 실행됩니다. 패키지가 빠진 것이 아닙니다.
- **해결:** [PowerShell 설정](#powershell에서-conda가-안-됨)의 PATH 명령을 먼저 실행합니다. 스크립트 경로가 상대 경로이므로 `cd C:\project\irc2026`도 필요합니다.

### 4. lerobot 기본 이미지 서버의 두 가지 문제

**해결** (10-30, `cam_zmq_server.py`)

lerobot 0.6의 `image_server`를 먼저 썼다가 아래 두 문제가 나왔습니다.

- **영상이 섞임:** `top`과 `wrist`가 똑같은 손목 영상으로 나왔습니다. 원본 서버는 새 프레임이 있는 카메라만 메시지에 넣고, 클라이언트는 자기 카메라가 빠진 메시지를 받으면 다른 카메라 영상을 돌려줍니다.
- **1.7 fps:** 기본 YUYV로 두 대를 동시에 열면 상단 카메라가 1.7 fps로 떨어졌습니다. USB 대역폭 부족으로 보입니다. MJPG로 열면 두 대 모두 약 30 fps입니다.

`cam_zmq_server.py`는 메시지 형식을 유지하면서 MJPG로 열고, 매 메시지에 모든 카메라의 최신 프레임을 넣습니다. 수정 후 클라이언트 2개를 동시에 붙였을 때 영상이 섞인 적은 없었습니다.

```powershell
python scripts/cam_zmq_server.py --top 0 --wrist 2
```

당시 10초마다 나와야 할 상태 로그가 찍히지 않았습니다. 영상 수신은 정상이었고 원인은 조사하지 않았습니다.

### 5. 상단 카메라 1.2초 끊김

**우회** (11-02, Ubuntu, E118)

- **증상:** 상단 카메라가 약 6초마다 1.22초씩 끊겼습니다. 30초에 5회, 24.0 fps였습니다.
- **원인:** 카메라가 V4L2 오류 프레임을 내면 캡처 코드가 스트림을 닫고 1초 뒤에 다시 열었습니다.
- **해결:** 오류 프레임만 버리고, 30프레임 연속으로 오류일 때만 다시 엽니다. 수정 후 29.7 fps, 끊김 0회입니다.
- **남은 것:** 오류 프레임 자체는 30초에 8개 정도 계속 나옵니다. 원인은 찾지 못했습니다(당시 배선: 상단 USB3 포트 4-2).

### 6. 카메라를 여러 프로그램이 함께 쓰는 구조

**해결** (11-02, Ubuntu, E118)

USB 카메라는 `camera_zmq.py pub` 하나만 열고, 서버와 웹과 모델 입력은 :5558을 구독합니다. 메인 서버와 웹 2개, 모델 입력을 동시에 30초 돌렸을 때 모델 입력 280/280, 프레임 나이 최대 93.7 ms, 두 카메라 시간차 최대 48.4 ms였습니다. 장시간 실행, 실제 추론 부하, LAN 접속은 측정하지 않았습니다.

사용할 때 주의할 점:

- `--device`로 카메라를 직접 여는 보정 스크립트(`calibrate_camera`, `wrist_intrinsics`, `kincal_real`, `handeye_real`, `preflight`)를 쓸 때는 pub을 먼저 꺼야 합니다.
- `run_server.sh`로 띄운 pub은 서버를 꺼도 계속 돌아갑니다.
- 프레임 나이가 같은 PC의 시계 기준이라, 구독자는 pub과 같은 PC에 있어야 합니다.
- 직접 여는 방식으로 돌아가려면 `WELDBOT_CAMERA_TRANSPORT=usb`를 설정합니다.

### 7. 서버를 시험할 때 텔레옵 방송 분리

서버의 텔레옵 구독 주소는 기본이 :5557입니다. 시험 중에 실제 방송을 받지 않도록 쓰지 않는 포트로 돌립니다(E86).

```bash
WELDBOT_TELEOP_ZMQ=tcp://127.0.0.1:59999 bash scripts/run_server.sh
```

---

## Windows 노트북

### PowerShell에서 conda가 안 됨

**우회**

- **증상:** `conda`를 찾지 못합니다. `conda-hook.ps1`을 직접 실행해도 실행 정책 때문에 막힙니다.
- **해결:** 활성화 없이 창마다 PATH를 추가합니다. 이 명령은 **새 창마다** 필요합니다.

```powershell
$e="$HOME\miniconda3\envs\lerobot060"; $env:Path="$e;$e\Scripts;$e\Library\bin;$env:Path"
```

Anaconda Prompt를 쓰면 이 과정 없이 `conda activate lerobot060`이 됩니다.

### 설치와 버전

| 문제 | 해결 |
|---|---|
| Anaconda 기본 채널 약관 동의 문제 | conda-forge 채널만 사용 |
| lerobot 0.6.1과 0.6.0이 섞임 | 0.6.0으로 통일. 0.6.1은 Thor에 의도치 않게 설치된 버전이고, SO-102 플러그인은 `==0.6.0`으로 고정됨. 0.6.1로 학습한 ACT 체크포인트도 0.6.0에서 열림 |
| SmolVLA 체크포인트가 안 열림 | `transformers`가 없어서임. `lerobot[smolvla]` 추가 설치 필요 |
| ultralytics를 설치하면 `opencv-python` 5.0이 기존 headless 4.13과 겹침 | OpenCV를 빼고 설치 |
| `lerobot-find-port`가 COM 포트를 모름 | `COM12`처럼 직접 입력. 서버는 USB 일련번호로 찾음 |
| `lerobot060`의 torch가 CPU 빌드 | 이 환경에서는 GPU 학습 불가. YOLO도 CPU로 돌아감(프레임당 약 100 ms) |

### 시뮬레이션 렌더링 (MuJoCo)

**해결** (10-27 ~ 10-28)

원인은 그래픽카드(3060)가 아니라 Windows의 OpenGL 동작이었습니다. 세 단계로 고쳤습니다.

1. **서버가 바로 죽음:** 렌더링 기본값이 Thor용 EGL이었습니다. OS에 따라 자동으로 고르게 했습니다(Windows는 `glfw`).
2. **카메라 화면이 비어 있음** (`WGL: Failed to make context current`): OpenGL 컨텍스트는 한 번에 한 스레드만 쓸 수 있는데, 웹 서버는 요청마다 스레드가 달랐습니다. 렌더링 후 컨텍스트를 놓아주게 했습니다.
3. **잠시 뒤 노이즈 화면:** 렌더링 창은 만든 스레드에 속해서, 웹 서버가 쉬는 스레드를 정리하면 창도 같이 사라졌습니다. 렌더링 전체를 전용 스레드 하나에서 돌리게 했습니다.

2번 수정 후의 동시 요청 시험은 스레드가 정리되기 전에 끝나서 3번 문제를 잡지 못했습니다. Windows 렌더링을 시험할 때는 요청 사이에 15초 이상 쉬어야 합니다.

### 기타

| 증상 | 원인과 해결 |
|---|---|
| JSON 읽기 실패 | 기본 인코딩이 cp949임. `encoding='utf-8'` 지정 |
| Bash에서 한글이 깨짐 | `PYTHONIOENCODING=utf-8` 설정 |
| 커밋 전에 파일 전체가 바뀐 것으로 나옴 | 줄바꿈이 CRLF로 바뀜. LF로 되돌린 뒤 커밋. `config/arm_calibration.json`은 원래 CRLF |
| Bash에서 서버 실행 실패 | 경로 이스케이프 문제. PowerShell에서 `cmd /c "scripts\run_server_win.bat"`로 실행 |
| 서버 재시작 | `Get-NetTCPConnection -LocalPort 8765`로 PID를 찾아 종료. 이때 나오는 exit 255 알림은 정상 |
| 서버를 고쳤는데 웹이 그대로임 | 브라우저에서 Ctrl+F5 |

### Thor에서 복사

- **용량:** 전체 100 GB가 넘고 대부분 datasets(54 G)와 outputs(32 G)입니다. 코드와 문서는 합쳐 100 MB 정도입니다. 최종 체크포인트와 코드만 받아 약 13 G로 줄였습니다.
- **받지 않은 것:** 언어 모델(17 G)과 Linux용 `.venv`(5.3 G)입니다. 심볼릭 링크 61개는 Windows에서 전체 복사로 바뀌므로 대상만 `SYMLINKS_from_thor.txt`에 적어 두었습니다.
- **중단한 복사가 계속 돎:** 백그라운드 `ssh | tar`를 멈춰도 양쪽 프로세스가 살아 있어서 복사 3개가 동시에 돌고 속도가 3분의 1로 떨어졌습니다. 멈춘 뒤에는 양쪽 프로세스가 꺼졌는지 확인하고 직접 종료합니다.

---

## 하드웨어 연결

### 리더 팔 `Input voltage error`

**해결** (10-27, 10-29에 재발)

- **증상:** `Input voltage error`, 또는 `Missing motor IDs 1,2,3,5,7 on COM13`이 나옵니다. 모터 고장처럼 보입니다.
- **원인:** 리더에 12 V 어댑터가 꽂혀 있었습니다.
- **해결:** 리더는 5 V, 팔로워는 12 V를 씁니다. 같은 실수가 다시 났으니 어댑터에 표시해 두는 것이 좋습니다.

| 팔 | Windows 포트 | USB 일련번호 | 전원 |
|---|---|---|---|
| 팔로워 | COM12 | 5AE6053717 | 12 V |
| 리더 | COM13 | 5AB0158890 | 5 V |

### 텔레옵 중 USB가 끊김

**우회** (10-27)

- **증상:** 팔로워, 다음에는 리더의 COM 포트가 잠깐 사라졌고 `ClearCommError ... 액세스가 거부되었습니다`로 프로그램이 멈췄습니다. 모터 14개는 모두 정상이었습니다.
- **추정 원인:** 두 보드가 같은 USB 허브(`1-1.2`, `1-1.3`)에 꽂혀 있어 허브나 그 경로를 의심했습니다. 확정하지는 못했습니다.
- **조치:** `teleop_bridge.py`가 끊김을 재시도하고, 계속되면 포트를 다시 엽니다. 10초 안에 돌아오지 않으면 멈추고 팔로워는 자세를 유지합니다. USB는 허브 없이 노트북에 직접 꽂거나 전원이 있는 허브를 쓰는 것을 권장합니다.

### 카메라

- **Windows 인덱스:** 0 = 상단, 1 = **노트북 내장 웹캠**, 2 = 손목(10-30 기준). USB를 다시 꽂으면 바뀔 수 있으니 스냅샷으로 확인합니다.
- **Linux 장치 이름:** `/dev/video*` 번호 대신 `/dev/v4l/by-id`를 씁니다.
  - 상단: `usb-Generic_USB_Camera_YHTek-video-index0`
  - 손목: `usb-Generic_USB_Camera_200901010001-video-index0`
- **노출 (Windows DSHOW):** `CAP_PROP_AUTO_EXPOSURE`는 0.25가 수동, 0.75가 자동입니다. 상단 카메라는 `CAP_PROP_EXPOSURE=-7`에서 포화 픽셀이 38%(자동)에서 0%로 줄었습니다.
- **상단 카메라 인식 실패 (Ubuntu, E94):** 커널 로그에 `Cannot enable. Maybe the USB cable is bad?`와 descriptor timeout이 남았고, 영상 코드보다 아래 단계의 문제였습니다. 케이블, 허브, 카메라 중 어느 쪽인지는 확정하지 못했습니다.

---

## 보정과 트윈

### `lerobot-calibrate`에서 Enter만 누르면 저장되지 않음

**해결** (10-27)

- **증상:** 보정값을 되돌린 직후에는 맞았는데, 전원을 다시 넣으니 틀어지고 텔레옵이 "보정이 서보 값과 다름"으로 멈췄습니다.
- **원인:** 첫 질문에서 Enter를 누르면 새 보정 없이 기존 파일을 모터에 다시 씁니다. 토크가 켜져 있으면 EEPROM이 잠겨 있어 **RAM에만 들어가고** 전원을 끄면 사라집니다.
- **규칙:**
  - 새로 보정할 때는 첫 질문에 `c`를 입력합니다.
  - 보정값을 복원할 때는 토크 한계를 천천히 낮춘 뒤 `bus.disable_torque()`로 잠금을 풀고 `bus.write_calibration()`을 호출합니다. 토크를 갑자기 풀면 팔이 떨어지니 받쳐 둡니다.

### URDF 영점 자세로 보정하면 안 됨

**해결** (10-27)

URDF 0 자세에서 보정하면 `shoulder_lift`와 `elbow_flex`의 범위가 틱 0/4095 경계를 넘어갑니다. 공식 절차대로 **가동 범위의 중앙**에서 보정하고, URDF 영점은 계산해서 `config/arm_calibration.json`에 따로 둡니다. URDF 0 자세는 팔을 뻗은 모습이 아니라 접힌 모습이고, 상완이 수평에서 약 14° 들려 있습니다.

### 보정 후 영점이 조용히 틀어짐

**해결**

`lerobot-calibrate`는 서보의 Homing_Offset을 다시 씁니다. 그래서 이전에 잡은 영점이 아무 경고 없이 틀어집니다. 이제 `setup_arm.py zero`가 오프셋을 기록하고 연결할 때마다 비교해서, 다르면 연결을 거부합니다. **`lerobot-calibrate`를 했으면 영점 작업도 다시 합니다.**

보정 파일을 불러오는 스크립트가 lift와 elbow의 부호를 +1로 되돌린 적도 있습니다. 지금은 부호와 비율을 유지합니다.

### 실물 연결 순간 팔이 움직임

**해결** (10-27)

영점이 확인되지 않은 상태에서도 자세 유지 명령이 초당 50번 나가고 있었습니다. 그리퍼 목표는 0으로 고정돼 있었고, 팔 관절은 틀린 영점으로 계산한 보상값을 받았습니다. 이제 영점 미확인 상태에서는 실물에 명령을 보내지 않고 트윈이 실물을 따라갑니다.

### 트윈과 실물의 방향이 다름

**방향은 해결, 위치 오차는 미해결** (10-30)

- 팔 관절 6개는 모두 부호가 −1입니다.
- 그리퍼는 부호 문제가 아니라 크기 문제였습니다. 서보 128°가 URDF 36°에 해당해서 부호 +1, 비율 0.2804로 맞췄습니다.
- 사용자 확인 결과 방향은 맞지만 위치 오차가 조금 남아 있습니다. 기구학 보정(`kincal_real.py`)으로 줄일 수 있는지는 아직 시험하지 않았습니다.

### 텔레옵 제한값

| 현상 | 원인 | 조치 |
|---|---|---|
| 손목을 돌리다 경계를 넘으면 반대로 한 바퀴 돎 | wrist_roll 값이 ±180°에서 뒤집힘 | `roll_seam_guard`가 경계에서 멈춰 기다림 |
| wrist_roll 제한 경고가 쏟아짐 | 스텝당 10° 제한보다 빠르게 돌림. 오류가 아니라 제한기 동작 | `teleop_bridge.py` 기본값을 시작 3초 2°, 이후 30°로 변경 |
| 리더를 들어도 팔로워 어깨와 팔꿈치가 안 올라옴 (Ubuntu, E88~E90) | 2° 제한은 속도 한도가 아니라 실측과 목표의 차이 한도라서, 하중을 받는 관절에 힘이 부족함 | `run_teleop.sh` 기본값을 어깨·팔꿈치 5°, 명령 속도 10°/s로 변경. 재시험에서 잘 동작 |

Windows의 `teleop_bridge.py` 직접 실행과 Ubuntu의 `run_teleop.sh`는 기본값이 다릅니다.

---

## Ubuntu 노트북

### Isaac Sim 5.1

**해결** (11-01)

- **증상:** 드라이버 595.99.02에서 `librtx.scenedb.plugin.so` 초기화 중 native crash가 났습니다. 로봇을 불러오기 전 단계입니다.
- **원인:** 공식 이슈 [#677](https://github.com/isaac-sim/IsaacSim/issues/677)의 Blackwell/R595 오류와 증상이 같습니다.
- **과정:** 처음에는 RTX 없이 PhysX만 돌려 웹 3D로 보여 주는 방식으로 우회했습니다. 이후 `nvidia-driver-580-open` 580.178.04로 바꾼 뒤 RTX 녹화까지 정상 동작했습니다.
- **참고:** RTX 5070 Laptop 8 GB는 Isaac 5.1의 VRAM 권장치 16 GB보다 작습니다. 현재 장면은 돌아가지만 큰 학습이나 다중 카메라를 보장하지는 않습니다.

| 설치 문제 | 해결 |
|---|---|
| Isaac은 Python 3.11 필요, 프로젝트는 3.12 | `.venv-isaacsim`을 따로 만듦 |
| `packaging==23.0`과 기본 `wheel` 0.48 충돌 | `wheel` 0.45.1로 맞춤 |
| `evdev` 빌드 시 `Python.h` 없음 | `python3.12-dev` 설치 또는 CFLAGS로 헤더 지정 |

### 시리얼 포트 권한

**우회**

USB를 다시 꽂거나 재부팅하면 `/dev/ttyACM*` 접근 권한이 사라집니다. 포트 번호도 바뀔 수 있으니 번호를 확인한 뒤 실행합니다.

```bash
sudo setfacl -m u:$USER:rw /dev/ttyACM0 /dev/ttyACM1
```

현재 사용자가 `dialout` 그룹에 없어서 생기는 문제입니다. `sudo usermod -aG dialout $USER` 후 다시 로그인하면 영구적으로 해결될 것으로 보이지만, 아직 해 보지는 않았습니다.

### 그 밖의 문제

- **전체 pytest SIGSEGV (미해결):** 76개 통과 후 종료 단계에서 exit 139가 납니다. 서버가 테스트마다 새 제어 스레드를 만들고 정리하지 않는 것이 유력한 원인입니다. 스레드를 직접 정리한 대조 실험은 exit 0이었습니다(E86). 서버의 startup/shutdown 정리가 후속 수정 후보입니다.
- **`nvidia-smi` 실패:** 드라이버 고장이 아니라 에이전트 샌드박스가 GPU, DNS, 로컬 포트 접근을 막아서 생긴 문제였습니다. 샌드박스 밖에서 실행하면 정상입니다.
- **Chromium:** `/tmp/irc2026-browsers`에 설치했기 때문에 임시 폴더가 정리되면 다시 설치해야 합니다.

---

## Thor

| 문제 | 해결 |
|---|---|
| llama.cpp를 CUDA 13.2.78로 빌드하면 IQ*_S 커널이 오컴파일되어 오류 없이 오답을 냄 | CUDA 13.0 빌드(`build-cuda130`)만 사용 |
| LeRobot 도커 이미지에서 `libcudart.so.13` 로드 실패 | 호스트의 `/usr/local/cuda-13.2`와 `/opt/cudnn9-lib`를 마운트 |
| 도커에서 UID 2002 `getpwuid` 오류 | `/etc/passwd`를 읽기 전용으로 마운트. 래퍼는 `scripts/lerobot_docker.sh` |
| OpenClaw가 스킬 심볼릭 링크를 `symlink-escape`로 거부 | 링크 대신 복사해서 설치 |

---

## 새 환경을 세팅할 때 순서

1. 어댑터 전압을 확인합니다. 리더 5 V, 팔로워 12 V입니다.
2. Windows라면 창마다 PATH를 추가하고, 프로젝트 폴더로 이동합니다.
3. 포트를 잡는 프로그램이 이미 떠 있는지 확인합니다. 시리얼 포트와 USB 카메라는 각각 프로그램 하나만 열 수 있습니다.
4. 카메라를 MJPG로 열고, 인덱스나 장치 이름이 맞는지 스냅샷으로 확인합니다.
5. `lerobot-calibrate`를 했다면 영점 작업도 다시 합니다.
6. 프로그램을 멈춘 뒤에는 프로세스가 실제로 꺼졌는지 확인합니다.

## 근거 자료

- [WORKLOG.md](WORKLOG.md): 실험 기록 (E86~E118)
- [ISAACSIM.md](../archive/docs/ISAACSIM.md), [ONBOARDING_20261101.md](../archive/docs/ONBOARDING_20261101.md), [HARDWARE_BRINGUP.md](../archive/docs/HARDWARE_BRINGUP.md)
- [experiments/E118_camera_zmq.json](../archive/experiments/E118_camera_zmq.json): ZMQ 카메라 측정값
- Windows 노트북의 내용은 10-27 ~ 11-05 작업 세션 기록에서 정리했습니다.
