# WeldBot 소프트웨어 구조 — 객체지향·ROS 점검 (2026-10-15)

> 질문: "객체지향·ROS 쪽으로 가고 있는 게 맞나?"
> 답: **핵심 로직(기구학·계획·시뮬·하드웨어·인식)은 객체지향 라이브러리로 잘 나뉘어 있고, ROS 2 는 그 위의 '연동 층'이다.**
> 대회 규정이 ROS 를 요구하지 않으므로 지금 구조(파이썬 코어 + FastAPI + ROS 2 브리지)는 맞는 방향이다.
> 다만 ① 서버의 `Core` 가 너무 많은 일을 하고(약 1,200줄) ② ROS 가 HTTP 를 거치는 브리지라서 ROS 표준(ros2_control·action·TF 트리)과는 거리가 있다. 아래 3단계로 정리하면 ROS 친화적으로 바뀐다.

## 1. 계층

```
[사용자/심사위원]  웹 UI(three.js)  ·  OpenClaw(LLM 에이전트)  ·  ROS 2 도구(RViz, rqt)
        │ HTTP/SSE/WebSocket          │ weldbot CLI(허용목록)        │ 토픽·서비스·TF
        ▼                              ▼                              ▼
[서버 층]  weldbot/server.py: Core(상태·안전 게이트·실행 루프 50 Hz) + FastAPI 엔드포인트
           weldbot/autonomy.py: AutoRunner(자율 감시·임무)   weldbot/agent.py: 내장 LLM 툴콜 루프
        │
[라이브러리 층 — 객체지향, 서버·ROS·스크립트·테스트가 공유]
  scene.py      Workpiece/Box/Cyl/Seam(데이터) · URDF→MJCF(공구 프로파일·손목 카메라·포지셔너 옵션)
  kinematics.py Kinematics(사이트 기준 5D IK — torch_tip 이든 wrist_cam_view 든 같은 클래스)
  weld_planner  WeldParams · Plan · WeldPlanner(용접 경로·검증·충돌 회피 이동)
  sim.py        SimRobot(서보·지연·양자화·유격 모델, 계획 실행·비드 평가)
  hardware.py   ServoBus(추상) ← FeetechBus · LeRobotBus · MockBus  /  RealArm(안전·보상 제어)
  vision.py / camcal.py / imgq.py   상단 카메라 CV·재보정·영상 품질
  wristcam.py / handeye.py / wrist_locate.py   손목 카메라 장착·손-눈 보정·모델 정합(WristLocator)
  tools.py · backlash.py · kincal.py · twin_sync.py · positioner.py · inspect.py
        │
[물리]  MuJoCo 디지털 트윈  ·  STS3215 × 7 (Feetech SDK / LeRobot)  ·  USB 카메라
```

## 2. 잘 된 점 (객체지향)
- **하드웨어 추상화**: `ServoBus` 인터페이스 하나로 실물(Feetech/LeRobot)과 가상 서보(MockBus)를 바꿔 끼운다 → 실물 없이 실기 경로 전체를 시험(인수 시험·자율 신뢰성 8/8).
- **모델 하나로 모든 계산**: 장면(MJCF)이 공구·카메라·공작물을 다 담고, `Kinematics`·`WeldPlanner`·`SimRobot`·`RealArm`(중력 보상)이 그 모델을 공유 → **용접봉을 바꾸면 모델만 다시 만들면 IK·충돌·검증·보상이 자동으로 따라간다**(E60, 재학습 없음).
- 같은 `Kinematics` 클래스가 사이트만 바꿔 토치 IK 와 카메라 시선 IK 를 모두 푼다.
- 데이터 클래스(`WeldParams`, `Plan`, `Seam`, `Workpiece`)가 JSON 으로 직렬화돼 서버·에이전트·ROS·UI 가 같은 구조를 쓴다.
- 테스트 48건(대부분 라이브러리 단위) + 인수 시험 16항목.

## 3. 아쉬운 점과 개선 순서
| # | 문제 | 개선 | 효과 |
|---|---|---|---|
| 1 | `Core` 가 상태·안전·실행 루프·인식(상단·손목)·트윈 동기화·공구 교체까지 담당(약 1,200줄) | `Perception`(scan·wrist_scan·twin sync), `Executor`(50 Hz 루프·실기 게이트), `SceneState`(공작물·공구·판 번호)로 분리, `Core` 는 조립만 | 시험·리뷰 쉬움, 동시성 결함(E55b 같은) 국소화 |
| 2 | ROS 브리지가 HTTP 폴링(25 Hz) | 브리지 노드가 라이브러리를 직접 쓰거나 서버와 공유 메모리; 서비스 → **action**(`/weldbot/weld`: 목표=공작물/조건, 피드백=진행·비드, 결과=검사) | ROS 표준 흐름, 지연·폴링 제거 |
| 3 | URDF 의 토치가 135 mm 고정(RViz 표시) — TF `tcp`·`wrist_camera_optical` 은 이번에 동적으로 발행 | xacro 로 공구 프로파일·손목 카메라를 URDF 에 생성, `robot_description` 갱신 | RViz·MoveIt 이 실제 공구 치수 사용 |
| 4 | 서보 제어가 ROS 밖(RealArm 50 Hz) | (선택) `ros2_control` 하드웨어 인터페이스로 STS3215 노출, 우리 보상 제어기는 컨트롤러 플러그인 | 다른 ROS 도구·드라이버와 호환 |
- MoveIt 은 필요 없다고 판단: 용접은 '용접선을 따라 토치 자세를 지키는' 특수 경로라 일반 모션 플래너보다 전용 계획기(작업각·진행각·위빙·조준점 보정)가 맞다. 충돌 회피 이동만 일반 문제인데 이번에 RRT-Connect 로 해결(E60).

## 4. 이번(야간)에 ROS 쪽에 더한 것
- TF: `gripper_link → tcp`(활성 용접봉 끝, 공구 교체·장착 보정 즉시 반영), `wrist_yaw_link → wrist_camera_optical`(손-눈 보정 반영). `/api/frames` 가 원천.
- `/weldbot/wrist_camera/image/compressed` + `camera_info`(2 Hz) — rqt_image_view 로 손목 시점 확인.
- `/weldbot/set_tool`(std_msgs/String) — ROS 에서 공구 교체. 확인: `smaw_26` 지정 → TF tcp 0.135 → 0.170 m.
- `world → base_link` TF(받침대 `base_raise` 높이 반영) — 용접선·비드·끝점 표시물은 MuJoCo world 좌표이므로 `world` 프레임으로 발행, RViz 고정 프레임도 `world`(리뷰 반영, 03:05).
- 브리지 노드 콜백 그룹 분리 + `MultiThreadedExecutor`: 수 초 걸리는 `scan`/`plan` 서비스가 `/joint_states`·TF 발행과 `stop` 서비스를 막지 않는다.
