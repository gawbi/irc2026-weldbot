---
name: weldbot-web-ui
description: WeldBot 웹 화면(8780 녹화·실행 콘솔, 8790 관제, 8792 YOLO 보기)을 꾸미거나 고칠 때 쓴다. 서버 API는 그대로 두고 화면만 바꾸는 규칙, 디자인 토큰, 카메라 프레임을 :8770 웹소켓에서 직접 받는 방식, 미리보기·스크린샷 확인 절차.
---

# WeldBot 웹 UI

로봇을 실제로 움직이는 조종판이다. 화면은 마음껏 바꿔도 되지만 **동작은 한 글자도 바꾸지 않는다.**

## 지켜야 할 것 (2026-11-12 사용자 결정: "서버 API 빼고 다 바꿔")

1. **서버 API 금지**: `scripts/lerobot_gui.py`, `scripts/monitor_gui.py`, `scripts/seam_yolo_view.py`의 라우트·요청/응답 형식은 건드리지 않는다. 화면에 필요한 값은 이미 있는 API(`/api/state`, `/api/catalog`, `/api/weld/config`, `/api/train`, `/api/reference`)에서 읽는다.
2. **기존 스크립트 그대로**: 페이지의 원래 `<script>`는 고치지 않고 옮긴다. 화면 전용 기능(탭, HUD, 시계 등)은 **별도 `<script>`** 로 덧붙이고, 원래 스크립트의 전역(`S`, `live`, `yolo`, `ghost`, `catalog`, `weld`)은 **읽기만** 한다.
3. **id 계약**: 원래 스크립트가 `$('…')`로 찾는 id는 모두 새 화면에 있어야 한다(템플릿 접두어 `live-`, `t-loss-` 포함). 특히
   - `#r-save`의 첫 자식은 **텍스트 노드**("저장 → ")여야 한다(스크립트가 `firstChild.textContent`를 바꿈).
   - `#guard`의 클래스는 스크립트가 `guard` / `guard ok` / `guard stop`으로 덮어쓴다.
   - `#phase` 클래스: `recording`·`reset`·`countdown`·`idle`. `.tbadge`: `running`·`done`·`error`·`stopped`.
   - `.w-pol[data-plate]`, `button.trim[data-trim]`, `.eps[data-ds] span[data-ep]`는 스크립트가 만들거나 찾는다.
   - 확인: 원래 스크립트에서 `\$\('([\w-]+)'\)`를 모두 뽑아 새 HTML에 `id="…"`가 있는지 본다.
4. **카메라 프레임은 서버를 거치지 않는다**: 페이지가 `ws://<host>:8770/ws`(`scripts/camera_zmq.py web`, 화면용으로 늦게·가볍게 보내는 JPEG)에서 직접 받는다. 녹화·실행 프로세스와 별개라 화면이 느려도 로봇에는 영향 없음. YOLO 덧그림은 `:8792/api/status`.
5. **안전 문구·확인창 유지**: 실행 버튼의 `confirm()`, "팔이 스스로 움직입니다", 손 감시 상태, 정지 버튼은 항상 보이는 곳에 둔다(정지 `#p-stop`은 탭 안에 숨기지 않는다).
6. **로봇이 도는 중에는 교체하지 않는다**: 교체 전 `pgrep -af "scripts/(record_lerobot|rollout_lerobot)\.py"`가 비어 있어야 한다. 8780은 HTML을 요청마다 새로 읽으므로 파일만 바꾸면 되고 서버 재시작은 필요 없다.
7. 다른 세션이 같은 HTML을 동시에 고치는 일이 잦다 — 교체 직전에 원래 파일의 `<script>`가 바뀌었는지 다시 확인하고 새 화면에 반영한다.

## 디자인 (콘솔 v2, `web/lerobot_gui_v2.html`)

- 어두운 관제실 톤. 토큰은 `:root`에: `--bg #0a0d11`, `--surface #11161d`, `--surface-2 #161c25`, `--inset #0c1015`, `--line #212a35`, `--text #e9eef4`, `--muted #8e9bab`.
- 강조색은 역할별로 하나씩: **용접/실행 = 주황 `--weld #ff8a3d`**, 정보·YOLO = 하늘 `--info`, 정상 = `--ok`, 경고 = `--warn`, 정지·녹화 = `--bad`. 같은 색을 다른 뜻으로 재사용하지 않는다.
- 글꼴: 본문 `Noto Sans CJK KR`(설치됨), 숫자·경로·시간은 `--mono`. 외부 글꼴·CDN 없이(실험실 오프라인 대비).
- 배치: 왼쪽 = 카메라(상단 크게, 손목 옆) + 겹쳐 보기 도구 + 학습 진행, 오른쪽 = **용접 시작 히어로 카드**(판 판정·정책·시작/정지) + 탭(실행 설정 / 녹화 / 데이터셋). 녹화가 시작되면 녹화 탭으로 자동 전환, 녹화·실행 중 탭에 빨간 점.
- 카메라 HUD(화면 전용 스크립트): 카메라별 fps·프레임 지연(ms), 끊기면 `NO SIGNAL`, 녹화 중 `● REC`, 정책 실행 중 `AUTO`.
- 체크박스는 토글 모양(`.opt`), 설명은 `<small>`로 한 줄.
- **학습한 판 자리 안내**(화면 전용 스크립트의 `TRAINED`, 체크박스 `#g-guide`): `config/splits/<데이터셋>.json`의 자리별 용접선 시작점(상단 카메라 원본 640×480 px)을 상단 화면에 점으로 찍고, YOLO(`yolo.top.lines[].pts[0]`)가 본 시작점과 가장 가까운 자리까지의 거리를 HUD에 쓴다(5 px 이하 초록, 15 px 이하 노랑, 그 밖 빨강). 상단 화면은 180° 돌려 보여 주므로 좌표를 `(1 - x/640, 1 - y/480)`로 뒤집는다. 새 데이터셋으로 학습하면 `scripts/make_val_split.py`로 자리를 다시 뽑아 `TRAINED` 숫자를 바꾼다.
- 1180 px 아래에서는 한 열.

`web/lerobot_gui_v2.html`은 이제 직접 고친다(처음 만들 때 쓴 조립 스크립트는 임시 폴더에 있었고 남아 있지 않다). 원래 페이지 `web/lerobot_gui.html`의 `<script>`가 바뀌면 v2의 첫 번째 `<script>`를 그 내용으로 통째로 바꾼다(두 번째 `<script>` = 화면 전용).

## 관제 v2 (`web/monitor.html`, 2026-11-13)

- **배치는 v2, 색·글꼴·카드는 v1 그대로**(11-13 사용자 결정). 회색 + 보라(`--accent`), 빨강 `--stop`은 정지·손 감지, 주황 `--warn`은 레이저 ON과 "조치 필요"에만. 콘솔 v2의 주황·하늘 토큰을 관제로 가져오지 않는다.
- 화면: 맨 위 상태 띠(상태 한 문장 · 인터록 · 레이저 · 경과 · **정지**) / 왼쪽 = 카메라 2대 + 핵심 숫자 4개, 아래 타임라인 / 오른쪽 = 조작 카드(단계 → 점검표 → 정책 → 큰 버튼 하나) + 관절. 1920×1080에서 스크롤 없음, 1180 px 아래는 한 열 + 아래 고정 정지.
- **스크립트 둘.** 첫 번째 = v1 것 그대로(`web/monitor_v1.html`에 보관, 고치지 않는다). 두 번째 = 화면 전용: `/ws/state`를 한 번 더 받아 상태 띠·단계·점검표·큰 버튼(`#acts[data-primary=setup|run|busy]`)·추종 오차 타일(`#tile-err`)·관절 차이 열(`.jrow .d`)·타임라인(`#chart2`)을 그린다. v1 전역(`views`, `weld`, `policyById`, `note`)은 읽기만, POST는 보내지 않는다.
- v1 스크립트가 값을 쓰지만 화면에 안 내는 자리는 맨 아래 `.legacy`에 있다(`#chip-phase/laser/hand`, `#clock`, `#ilk`, `#ilk-t`, `#ilk-d`, `#err-big`, `#chart`). 지우면 v1 스크립트가 멈춘다.
- 정지 `#b-stop`은 상태 띠 안에 있다(조작 카드 `#ctl` 밖). 보기 전용(`control.enabled=false`)이면 화면 전용 스크립트가 숨긴다.
- 카메라·상태는 8790 자신의 `/ws/cam`, `/ws/state`에서 받는다(콘솔처럼 8770 직접이 아님).
- 차트 세로축과 평균은 복귀 이동을 뺀다: 마지막 레이저 OFF + 1초 뒤, 손 감지가 있으면 그 시각 뒤(`weldPart`). 복귀 중에는 정책의 마지막 명령이 남아 차이가 100° 넘게 벌어지기 때문.
- "초기 설정 끝남"은 API에 없어 `guard.on && control.last !== 'torque'`로 추정한다.
- **클래스 이름 겹침 주의**: v1 스크립트가 붙이는 `off`·`bad`·`stale`·`old`·`laser-on`과 머리줄 `.top`을 다른 뜻으로 다시 쓰지 않는다. 11-13에 `.screen .off{display:none}`이 YOLO 토글 버튼(`button.pill.off`)까지 숨겨 다시 켤 수 없게 된 적이 있다 → 직계 `>`로 고침.
- 되돌리기: `cp web/monitor_v1.html web/monitor.html` (8790도 요청마다 파일을 새로 읽으므로 재시작 불필요).

## 미리보기와 확인

```bash
.venv/bin/python scripts/web_preview.py web/lerobot_gui_v2.html          # http://127.0.0.1:8781 (API는 8780으로 전달)
google-chrome --headless=new --disable-gpu --hide-scrollbars --window-size=1600,1150 \
  --virtual-time-budget=8000 --screenshot=/tmp/shot.png http://127.0.0.1:8781/
```

스크린샷을 직접 열어 겹침·잘림·빈 공간을 본다. YOLO·카메라가 없어도 화면 기능을 보려면 시험용 복사본 끝에 `setInterval(()=>{yolo.ok=true;yolo.top={...}},15)` 같은 흉내 스크립트를 붙여 `web_preview.py <복사본> --port 8782`로 띄운다(원본 파일에는 넣지 않는다). 미리보기의 버튼도 **진짜 서버로 간다**(로봇이 움직임).

## 재부팅 뒤

서비스는 `systemd-run --user`(임시)라 재부팅하면 사라진다. 다시 켜기:
`bash scripts/run_lerobot_gui.sh` (카메라 퍼블리셔·8770 포함), `bash scripts/run_seam_yolo.sh`, `bash scripts/run_monitor_gui.sh`.
