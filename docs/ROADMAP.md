# 고도화 로드맵 — 산업·연구 레퍼런스 조사 + 적용 (2026-10-15)

하위 에이전트 3개가 조사: ① 산업·연구 용접 로봇 기능, ② 용접 로봇 UI/HMI, ③ AI·LLM 용접 연구·대회 아이디어.
[O] = 페이지 직접 열어 확인, [S] = 검색 결과만. 노력: S ≤ 며칠, M ≈ 1주, L = 2~3주.

## 우선순위(우리 하드웨어·대회 채점 기준)

| # | 항목 | 레퍼런스 | 노력 | 채점 | 실물 필요 |
|---|---|---|---|---|---|
| 1 | 여러 판 배치 + 용접 순서 최적화(가접 → 중앙에서 바깥, 스킵·후퇴 용접, 열 균형) | TWI 변형 제어 [O] twi-global.com/technical-knowledge/job-knowledge/distortion-control-prevention-by-fabrication-techniques-036 · Hirebotics Beacon Enhanced Stitch [O] · Abagy "111 welds in 9 min" [O] | S~M | 기술·창의·완성 | 아니오 |
| 2 | UI 작업 흐름 단계 표시(적재 → 스캔 → 스캔 확인 → 경로 검토(시뮬) → 승인 → 용접 → 검사) + 승인 게이트 | Abagy 6단계 [O] abagy.com/step-by-step-process · Kranendonk RinasWeld [O] · Yaskawa Weld Builder [O] | M | 완성·발표 | 아니오 |
| 3 | 용접선 목록 신호등(대기·진행·통과·실패) + 3D 색 연동 + 진행률(k/n, %, 남은 시간) + 상태 칩 | Fronius WeldCube Premium [O] fronius.com/.../weldcube-premium · Inrotech Crawler HMI [S] · Novarc 상태 표시 [O] | S | 완성·발표 | 아니오 |
| 4 | 실시간 그래프(추종 오차·속도·토치 거리) + 허용 띠·경보 | FANUC Arc Production Monitor [O] · Lincoln CheckPoint [O] | S~M | 완성 | 아니오 |
| 5 | 반복 학습 제어(ILC): 같은 경로를 돌수록 백래시·처짐 보정이 학습돼 오차 감소(1→5회 그래프) | arXiv 2411.07862 [S] · Novarc NovAI Autonomy [O] | S~M | 기술(자체 개선) | 시뮬 먼저(백래시 모델 있음), 실물에서 손목 카메라로 측정 |
| 6 | WPS(용접 절차) DB + LLM 이 쓴 행을 인용·규칙 검증 · good/better/best 추천 | Kranendonk RinasWeld [O] · Hirebotics Beacon AI Suggestions [O] · SWISS TrajectoryGPT/WeldGPT(RCIM 2026) [S] | S | 기술 | 아니오 |
| 7 | 경로 도달성·특이점·관절 한계 색칠(초록/빨강) | RoboDK 경로 검증 [O] · OCTOPUZ PathAnalyzer [S] | M | 기술·발표 | 아니오 |
| 8 | 토치 자세 최적화(롤 여유 자유도 + 작업각·진행각 허용 범위 표본 → 충돌·조작성·관절 여유) | doi.org/10.3390/robotics15090178 [S] | S~M | 기술 | 아니오 |
| 9 | 카메라 영상에 검출 용접선·계획 경로·토치 점 겹쳐 그리기 | Foxglove Image 패널 [O] · Novarc NovEye [O] | M | 완성·발표 | 아니오(실물이면 더 좋음) |
| 10 | 비드 품질 히트맵(용접선 따라 오차를 색으로) + 한 번에 용접 보고서(HTML/PDF, 이음별 사진·조건·판정) | WeldCube PDF 보고서 [O] · Novarc NovData [O] | M | 완성·보고서 | 아니오 |
| 11 | 레이저 라인(구조광) 용접선 스캔: 650 nm 라인 레이저를 손목 카메라와 30~45°로 고정 → 삼각측량으로 용접선 3D·틈 폭·시작/끝 | arXiv 2405.00685 [O] · Lorch SeamPilot [O] · Binzel 비교 [O] | M | 기술·창의 | 예(레이저 모듈 수천 원) |
| 12 | 틈 측정 → 적응 채움(위빙 폭·속도·패스 수) — 11 이후 | Inrotech WeldLogic [O] · Novarc NovEye [O] | S | 기술 | 11 필요 |
| 13 | 다층 용접(루트·필·캡) + 층마다 재스캔 | WeldLogic [O] · ABB MultiRePlay [S] | M | 기술 | 시뮬 가능 |
| 14 | '빛 그림' 비드: LED 토치 장노출 사진 → 실물 경로를 비드처럼 → VLM 판정 + 보고서 | VLM 용접 평가(Olkov 2025) [O] · "Do Multimodal LLMs Understand Welding?" arXiv 2503.16537 [O] | S~M | 완성·창의 | 예(카메라만) |
| 15 | 검사 결과로 용접 조건 베이지안 최적화 + LLM 이 다음 제안 설명 | IEEE 7294310 [S] · Path Robotics Obsidian [O] | M | 기술(자체 개선) | 시뮬 먼저 |
| 16 | 음성 '용접 반장'(Whisper → Qwen → 도구) | robot_MCP(SO-100/101) [O] github.com/IliaLarchenko/robot_MCP | S | 창의·발표 | 마이크 |
| 17 | 접촉 감지(2~4점 터치로 경로 보정) | FANUC ArcTool 탐색 패턴 [O] · Binzel [O] | S~M | 기술 | 예(도전 탐침 또는 서보 부하) |
| 18 | 실시간 선행 추적(용접 중 공작물을 밀어도 따라감) | SeamPilot [O] | M~L | 기술·완성 | 11 필요 |

## 조사에서 나온 관찰
- 산업 'AI 용접'의 공통 핵심 = **CAD·티칭 없이 스캔 → 경로**(Path, Augmentus, Inrotech) + 용접 중 추적·조건 적응 + 데이터로 재학습(Path·Novarc [O]). 우리는 '스캔 → 경로'는 이미 있음.
- 취미용 팔(SO-100/101, xArm, myCobot)로 모의 용접을 한 공개 사례를 찾지 못함 — 차별점.
- LLM 이 용접 프로그램을 생성하는 동료 심사 논문, 확산 정책 용접 논문은 찾지 못함 — 신규성 주장 여지.
- VLM 용접 판정은 도메인 근거 없이는 불안정(arXiv 2503.16537 [O]) → 예시 영상·규칙 검증과 함께 써야 함.
- 발표 구성 참고: Path Robotics 의 "See → Understand → Weld"(보기 → 이해 → 용접) 3단 구성.

## 적용 결과 (2026-10-15 오후)

| # | 적용한 것 | 구현 위치 | 결과·검증 | 근거(출처) |
|---|---|---|---|---|
| 6 | **WPS(용접 절차서) 표** — 8행(GMAW 필릿·겹치기·맞대기·원형, SMAW 필릿·겹치기·맞대기, GTAW), 값마다 출처. 계획 조건 = WPS 기본값 → 공구 기본값 → 지시. 최종 조건·**실제 달성 작업각**이 WPS 범위를 벗어나면 `report.wps.deviations`. 여러 이음이면 용접선마다 자기 WPS. LLM 은 WPS 번호를 인용하고 벗어남 이유를 설명(프롬프트·OpenClaw 스킬). UI 에 WPS·출처 링크 | `config/wps.json`, `weldbot/wps.py`, `server.plan`, `/api/wps`, `/api/status.wps`, `agent.py` | 예: 속도 12 mm/s → "travel_speed_mm_s=12 (WPS 5.5~8.5)", 겹치기 판 달성 작업각 49° → "WPS 55~75°" | Miller MIG 기초·FCAW 기초, Bernard/Tregaskiss, Lincoln GMAW C4.200·Stick C2.410, Goodheart-Willcox 교재, Miller TIG, Hobart 박판, Hirebotics(Miller Deltaweld 크레이터 0.5 s) — URL 은 `config/wps.json` |
| 2 | **작업 흐름 단계 + 승인 게이트**: 적재 → 스캔 → 스캔 확인 → 경로 검토(시뮬) → 승인 → 용접 → 검사, '다음 단계 ▶' 한 버튼. 승인 = 누가·언제 계획 기록에 남음, 승인 전 UI 실기 실행 불가 | `web/app.js`(flowStatus·btn-next), `/api/plan/{id}/approve` | 헤드리스 브라우저로 7단계 끝까지(콘솔 오류 0) | Abagy 6단계, Kranendonk RinasWeld, Yaskawa Weld Builder |
| 3 | **용접선 신호등 목록 + 3D 색 연동 + 진행률·남은 시간 + 상태 칩**(추종·승인) | `renderSeams`, 계획 `seam_idx`(스텝별 용접선 번호), 상태 스트림 `exec.seam/n_seams/remain_s` | 4판 배치에서 대기→용접 중(%)→통과 순서로 바뀜, 클릭하면 그 용접선으로 시점 이동 | Fronius WeldCube Premium, Inrotech Crawler HMI, Novarc |
| 4 | **실시간 추종 오차 그래프 + 허용 띠(1 mm) + 경보**(아크 중 1 mm 를 0.5 s 넘게 벗어나면 채팅 경보) | `drawTrk/onState`, 상태 스트림 `exec.track_mm/speed_mm_s` | 아크 중 최대 0.93 mm(4판) — 띠 안 | FANUC Arc Production Monitor, Lincoln CheckPoint |
| 10 | **비드 히트맵**(계획 대비 편차 초록→노랑→빨강) + **한 번에 용접 보고서**(HTML→PDF: 판정·WPS·조건·용접선별 결과·영상·보정 상태·승인·이벤트) | `/api/inspect` `seams`·`heat`, `weldbot/report.py`, `/api/report/{id}.html` | 검사: 용접선별 판정, 여러 용접선이면 전체 = 모두 통과 | Fronius WeldCube PDF, Novarc NovData, Hirebotics Beacon Pro, Path Robotics 열 색 |
| 5 | **반복 학습 제어(ILC)** — 같은 경로를 반복하며 백래시·처짐 계통 오차를 학습. 저역 필터 + 용접선 구간 전체 보정 + **가장 좋은 패스만 채택**(나빠지면 원래 계획) | `weldbot/ilc.py`, `/api/plan/{id}/learn`, UI '반복 학습', E73 | 백래시 1°: 원형 평균 0.51→0.14 mm·최대 3.32→0.70, 겹치기 0.24→0.12·1.65→0.41, 필릿(이미 0.17)은 개선 없음 → 원래 계획 유지. 실기는 측정(카메라)이 필요 | arXiv 2411.07862, Novarc NovAI Autonomy |
| 1 | **여러 판 배치 + 용접 순서 + TWI 분할**: 판·용접선 이름 접두(P{i}-), 순서 nearest(공중 이동 최소, 필요하면 방향 반전), 분할 backstep(조각마다 진행 반대)·skip(간격 둔 조각 먼저) | `weldbot/layout.py`, `config/layout.json`, `/api/layout`, WeldParams `sequence/segment_mode/segments`, UI 공작물 '여러 판 배치'·순서·분할 | E74 배치 탐색: 2판 240 중 122, 3판 240 중 159, **4판 240 중 71** 통과(판 겹침 없음·한 계획 충돌 0) → 기본 4판(겹치기·맞대기·필릿·원형). nearest: 공중 이동 637→334 mm, 시간 97.6→91.1 s. backstep/skip 3조각 모두 시뮬 검증 통과(시간 139~143 s) | TWI Job Knowledge 36, Abagy "111 welds" |

남은 항목(실물·추가 장비 필요): 레이저 라인 구조광 스캔(#11)·틈 적응(#12)·실시간 선행 추적(#18)·접촉 감지(#17)·빛 그림 비드(#14)·음성(#16)·다층(#13)·도달성 색칠(#7)·카메라 겹침(#9)·토치 자세 최적화(#8)·베이지안 조건 최적화(#15).
