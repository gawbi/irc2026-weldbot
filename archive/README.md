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
