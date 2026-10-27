"""발표 자료(.pptx) 생성 — 수치는 experiments/·WORKLOG 의 측정값. 재실행하면 최신 그림으로 갱신."""
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN
from pptx.oxml.ns import qn
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(ROOT, "docs/presentation/fig")
UI = os.path.join(ROOT, "docs/figures")
INK, MUTED, ACC, BLUE, BG2 = RGBColor(0x14, 0x17, 0x1c), RGBColor(0x52, 0x51, 0x4e), RGBColor(0xEB, 0x68, 0x34), RGBColor(0x2a, 0x78, 0xd6), RGBColor(0xF3, 0xF2, 0xEF)
FONT = "맑은 고딕"

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]


def _font(run, size, bold=False, color=INK):
    run.font.size = Pt(size); run.font.bold = bold; run.font.color.rgb = color; run.font.name = FONT
    rPr = run._r.get_or_add_rPr()
    for tag in ("a:ea", "a:cs"):
        el = rPr.find(qn(tag))
        if el is None:
            el = rPr.makeelement(qn(tag), {}); rPr.append(el)
        el.set("typeface", FONT)


def text(slide, x, y, w, h, lines, size=18, color=INK, bold=False, bullet=False, spacing=6):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame; tf.word_wrap = True
    for i, ln in enumerate(lines if isinstance(lines, list) else [lines]):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.space_after = Pt(spacing)
        b, s, c = bold, size, color
        if isinstance(ln, tuple):
            ln, opt = ln
            b = opt.get("bold", b); s = opt.get("size", s); c = opt.get("color", c)
        r = p.add_run(); r.text = ("•  " if bullet else "") + ln; _font(r, s, b, c)
    return tb


def header(slide, title, sub=None, num=None):
    bar = slide.shapes.add_shape(1, 0, 0, prs.slide_width, Inches(0.12)); bar.fill.solid(); bar.fill.fore_color.rgb = ACC; bar.line.fill.background()
    text(slide, 0.6, 0.35, 12, 0.8, title, size=30, bold=True)
    if sub:
        text(slide, 0.6, 1.05, 12, 0.5, sub, size=16, color=MUTED)
    if num:
        text(slide, 12.3, 7.0, 0.8, 0.4, str(num), size=12, color=MUTED)


def img(slide, path, x, y, w=None, h=None):
    if os.path.exists(path):
        return slide.shapes.add_picture(path, Inches(x), Inches(y), Inches(w) if w else None, Inches(h) if h else None)
    text(slide, x, y, 4, 0.5, f"(그림 없음: {os.path.basename(path)})", size=12, color=MUTED)


def box(slide, x, y, w, h, title, body, color=BLUE):
    s = slide.shapes.add_shape(1, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid(); s.fill.fore_color.rgb = BG2; s.line.color.rgb = color; s.line.width = Pt(1.5)
    text(slide, x + 0.15, y + 0.1, w - 0.3, 0.5, title, size=16, bold=True, color=color)
    text(slide, x + 0.15, y + 0.55, w - 0.3, h - 0.6, body, size=13, spacing=3)


n = 0
def new(title, sub=None):
    global n
    n += 1
    s = prs.slides.add_slide(BLANK)
    if title:
        header(s, title, sub, n)
    return s

# 1 표지
s = new(None); n_ = n
bg = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height); bg.fill.solid(); bg.fill.fore_color.rgb = INK; bg.line.fill.background()
acc = s.shapes.add_shape(1, Inches(0.6), Inches(2.3), Inches(0.12), Inches(2.2)); acc.fill.solid(); acc.fill.fore_color.rgb = ACC; acc.line.fill.background()
text(s, 1.0, 2.2, 11, 1, "WeldBot", size=54, bold=True, color=RGBColor(255, 255, 255))
text(s, 1.0, 3.2, 11.5, 1, "말로 지시하면 AI가 용접 공정을 설계·검증하고 7축 로봇팔이 수행한다", size=24, color=RGBColor(0xFF, 0xB3, 0x5C))
text(s, 1.0, 4.0, 11.5, 1, "LLM 에이전트(OpenClaw + Qwen3.6-35B-A3B) · VLM 이음 인식 · 디지털 트윈 Sim-to-Real · 모방학습(ACT) — Jetson AGX Thor 단일 보드", size=16, color=RGBColor(0xC3, 0xC2, 0xB7))
text(s, 1.0, 6.4, 11, 0.5, "2026 IRC 매니퓰레이터 대회 · 자유 주제", size=14, color=RGBColor(0xC3, 0xC2, 0xB7))

# 2 동기
s = new("왜 용접인가", "숙련 용접공 부족 + 소량 다품종 → '가르치기(티칭) 없는' 용접 셀이 필요")
text(s, 0.6, 1.7, 6.3, 5, [
    "기존 로봇 용접: 전문가가 티칭 펜던트로 경로·각도·위빙을 수작업 입력",
    "우리 목표: 작업자는 말로 지시 → AI가 용접 표준(작업각·진행각·위빙·단속)을 적용해 계획",
    "실물을 움직이기 전에 디지털 트윈에서 먼저 보여주고 검증(시뮬 우선 게이트)",
    "저가 서보팔(STS3215)로도 mm 정밀도를 내는 Sim-to-Real 보상 제어",
    "모든 추론은 로봇 옆 Jetson Thor 한 대에서 오프라인 수행",
], size=18, bullet=True)
img(s, os.path.join(UI, "ui_weld_1.png"), 7.1, 1.8, w=5.8)
text(s, 7.1, 5.2, 5.8, 0.5, "웹 디지털 트윈: 고스트 미리보기 → 시뮬 비드 → 실물 실행", size=12, color=MUTED)

# 3 시스템 구조
s = new("시스템 구조", "인식 → 계획 → 검증 → 실행, 모든 단계가 하나의 API 도구로 LLM 에 노출")
box(s, 0.6, 1.7, 3.0, 2.3, "① 지시·에이전트", ["자연어(한국어)", "OpenClaw 스킬 weldbot", "또는 내장 툴콜 루프", "도구 7종 · 재계획 규칙"])
box(s, 3.8, 1.7, 3.0, 2.3, "② 인식 (CV + VLM)", ["상단 카메라 CV → 위치(mm)", "경사 카메라 VLM → 이음 종류", "ArUco 외부 보정"], ACC)
box(s, 7.0, 1.7, 3.0, 2.3, "③ 계획·검증", ["용접 표준 → 토치 자세", "L-BFGS-B 5축 IK", "검증 리포트 + 물리 시뮬"])
box(s, 10.2, 1.7, 2.6, 2.3, "④ 실행", ["50 Hz 제어", "중력 FF · 엔코더 적분", "명령 선행 120 ms", "MuJoCo 트윈 + 실기"], ACC)
text(s, 0.6, 4.3, 12.2, 2.8, [
    ("Jetson AGX Thor (128 GB) 한 대: llama.cpp(Qwen3.6-35B-A3B Q8_0 + 비전) · FastAPI 서버 · OpenClaw 게이트웨이 · ROS 2 Jazzy 브리지(/joint_states) · LeRobot", {"bold": True}),
    "시뮬 우선 게이트: sim_verified(계획 검증 + 물리 시뮬 추종오차 < 3 mm) 계획만 실기 실행 허용 — LLM 이 실수해도 서버가 거부",
    "안전: OpenClaw exec 허용목록 = weldbot CLI 1개, 소프트 리밋·스텝 속도 제한, ■/스페이스바 비상정지",
    "규정 준수: 완전 자율 모드(시작 신호 1회 → 공작물 감지·용접·검사, 사람은 재료 투입·비상정지만), LLM·VLM·모방학습 사용, 테이블 180×75 cm",
], size=15, bullet=True)

# 4 하드웨어
s = new("하드웨어: 자체 제작 7축 SO-ARM101", "SO-ARM101 + 손목 요(wrist_yaw) 추가 · STS3215 × 7 · 모의 용접 토치")
img(s, os.path.join(ROOT, "experiments/demo_cam_fillet.png"), 0.6, 1.7, w=6.0)
text(s, 7.0, 1.7, 5.8, 5, [
    "관절: pan · lift · elbow · wrist_flex · wrist_yaw · wrist_roll + 그리퍼",
    "토치 축 = wrist_roll 축 → 롤은 여유 자유도(과제는 5축: 팁 위치 3 + 축 방향 2)",
    "URDF → MuJoCo MJCF 자동 변환(테이블·공작물·카메라·서보 모델)",
    "작업공간 분석(6만 샘플): 테이블 높이에서 토치 최소 기울기 26° → 로봇을 향한 T-필릿(45°)이 기구학적 최적",
    "공작물 4종: T-필릿 · 겹치기 · 원형 보스 · 맞대기",
], size=16, bullet=True)

# 5 LLM 선정
s = new("AI ① LLM 에이전트와 모델 선정 (30B~70B, Thor 실측)", "토큰 생성은 메모리 대역폭 한계(273 GB/s) → 활성 파라미터가 속도를 결정")
img(s, os.path.join(FIG, "llm_bench.png"), 0.6, 1.6, w=8.2)
text(s, 9.0, 1.7, 3.9, 5.4, [
    ("채택: Qwen3.6-35B-A3B", {"bold": True, "color": BLUE}),
    "MoE 35B, 토큰당 3B 만 활성 → 디코드 42 tok/s",
    "한 모델로 툴콜 + 비전(이음 판정)",
    "70B 덴스: 4.7~6.4 tok/s(공개 자료) → 에이전트 부적합",
    "OpenClaw 시스템 프롬프트 ≈ 20k 토큰 → 프리필 1009 tok/s 가 체감 지연을 좌우",
    "CUDA 13.2 nvcc 오컴파일 회피: CUDA 13.0 빌드 + Q8_0",
], size=14, bullet=True)

# 6 에이전트 흐름
s = new("AI ① 에이전트가 하는 일 — 자기 교정 루프", "용접 표준 + 절차 + 재계획 규칙을 시스템 프롬프트/OpenClaw 스킬에 명시")
text(s, 0.6, 1.7, 6.2, 5.2, [
    ("지시: \"T자 필릿을 지그재그 위빙으로 용접해줘. 시뮬로 먼저 보여줘.\"", {"bold": True}),
    "get_status → detect_seams(V1, 101.6 mm, CV+VLM 일치)",
    "plan_weld(작업각 45°, push 10°, 지그재그 3 mm·1 Hz, 5 mm/s)",
    "리포트 확인 → 조건 수정 재계획(2.5 mm·0.8 Hz, 4 mm/s)",
    "sim_verified=true → execute_plan(sim) → 결과 보고",
    ("응답: 내장 에이전트 30~60 s / OpenClaw 약 24 s(계획 지시, 6/6) — 진행 단계는 실시간 스트리밍", {"color": MUTED}),
    ("OpenClaw 로 실물(Mock) 실행까지 검수: 108 s, 스킬 규칙 강화 후 4/4 성공", {"color": MUTED}),
], size=16, bullet=True)
img(s, os.path.join(UI, "ui_report.png"), 7.0, 1.7, w=5.9)

# 6b OpenClaw 실전 신뢰성
s = new("OpenClaw 실전 신뢰성 — 실행 기록으로 찾은 '도구 사용 습관'", "실패한 대화의 실제 exec 명령을 OpenClaw 에이전트 DB 에서 복원해 원인별로 대응")
rows = [("관찰된 명령", "결과", "대응"),
        ("sleep 25 && weldbot inspect", "허용목록 거부 → 반복 루프, 600 s 초과", "weldbot wait 추가, inspect 자동 대기, 루프 감지"),
        ("weldbot plan technique=lap", "공작물이 안 바뀜(인자 혼동)", "이음 종류 → 공작물 자동 변경, 모르는 키 경고"),
        ("weldbot workpiece butt 2>&1", "거부 → which/ls 진단으로 번짐", "'리다이렉션 금지·그대로 재실행' 규칙"),
        ("실기 미연결에 계속 시도", "컨텍스트 65k 초과", "'사람 조치 필요' next 지침 + 턴 240 s 제한")]
tbl = s.shapes.add_table(len(rows), 3, Inches(0.6), Inches(1.7), Inches(12.1), Inches(2.9)).table
for i, r in enumerate(rows):
    for j, v in enumerate(r):
        cell = tbl.cell(i, j); cell.text = ""
        run = cell.text_frame.paragraphs[0].add_run(); run.text = v
        _font(run, 14, bold=(i == 0), color=(RGBColor(255, 255, 255) if i == 0 else INK))
        cell.fill.solid(); cell.fill.fore_color.rgb = INK if i == 0 else (BG2 if i % 2 else RGBColor(255, 255, 255))
text(s, 0.6, 4.9, 12.1, 2.2, [
    ("결과: 6개 시나리오 전부 통과 · 계획 지시 6/6 평균 24 s · 미연결 거부 3/3 · 인수 시험 16/16", {"bold": True, "color": BLUE}),
    "교훈: 로컬 LLM 에이전트의 실패는 대부분 추론이 아니라 '도구 사용 습관' — 도구가 습관을 흡수하고 복구 지침을 주면 해결된다",
], size=16, bullet=True)

# 7 인식
s = new("AI ② 이음 인식 — 위치는 CV, 의미는 VLM", "상단 시점 VLM 은 8/20 → 경사 시점 VLM 20/20: 시점 설계가 VLM 성능을 좌우")
img(s, os.path.join(UI, "ui_camera.png"), 0.6, 1.7, w=6.4)
text(s, 7.3, 1.7, 5.6, 5, [
    "상단 카메라: Canny + Hough → 용접선 픽셀 → 판 윗면 평면 투영(mm)",
    "경사 카메라: Qwen3.6 비전 → 이음 종류 + 신뢰도",
    "융합: VLM 신뢰도 ≥ 0.7 이면 종류는 VLM, 위치는 항상 CV",
    ("결과 4/4 정답 (CV 단독 2/4)", {"bold": True, "color": BLUE}),
    "맞대기: CV 'lap' 오판 → VLM 'butt' 교정",
    "위치오차: 필릿 0.12 · 원형 0.87 · 겹치기 0.94 · 맞대기 1.88 mm",
    ("카메라가 1° 밀리면 약 10 mm 오차 → 스캔마다 ArUco 모서리 16점으로 재보정: 6.2 → 0.53 mm", {"bold": True}),
    "인식 → 트윈 동기화: 본 공작물(종류·위치·각도)로 트윈을 다시 세워 충돌 검사·검증 기준을 실제와 일치(4종, 위치 ≤ 1.1 mm)",
], size=14, bullet=True)

# 8 계획
s = new("용접 공정 계획과 검증 리포트", "작업각·진행각(push/drag)·위빙(지그재그/삼각/원/초승달)·단속·아크 시작/크레이터 필")
img(s, os.path.join(FIG, "joint_quality.png"), 0.6, 1.6, w=8.0)
text(s, 8.9, 1.7, 4.1, 5, [
    "위치는 강제, 토치 방향은 소프트 → 불가능하면 '가장 가까운 가능한 각도'를 찾고 편차를 수치로 보고",
    "검증: 도달성 · 실제 작업각/진행각 · 관절 속도 · 충돌 · 물리 시뮬 증착 오차",
    "LLM 이 리포트를 읽고 조건을 바꿔 재계획",
    "맞대기 90°는 손목 가동범위로 불가 → 에이전트가 이유를 설명",
], size=14, bullet=True)

# 8b 시뮬 → 실물
s = new("시뮬로 먼저 보여주고, 실물이 움직인다", "\"실제 로봇으로 용접해줘\" → 서버가 같은 계획을 디지털 트윈으로 재생 → 조건 재확인 → 실기 자동 실행")
img(s, os.path.join(UI, "ui_sim2real_preview.png"), 0.6, 1.6, w=6.0)
img(s, os.path.join(UI, "ui_sim2real_real.png"), 6.8, 1.6, w=6.0)
text(s, 0.6, 5.1, 6.0, 0.4, "① 시뮬 미리보기 (t = 35.8 s) — 실기는 정지 유지", size=13, color=MUTED)
text(s, 6.8, 5.1, 6.0, 0.4, "② 실기 실행 (t = 61.8 s) — 흰색 트윈과 파란 실기(엔코더)가 겹침", size=13, color=MUTED)
text(s, 0.6, 5.6, 12.2, 1.6, [
    "에이전트 평가 6/6 통과(정상 용접 · 계획만 · 한계 설명 · 미연결 실기 거부 · 정지 9.5 s · 카메라 자율 판단)",
    "평가에서 LLM 이 '실기 전 시뮬' 규칙을 건너뛰는 것을 관찰 → 규칙을 LLM 에 맡기지 않고 서버가 강제(이중 안전장치)",
], size=14, bullet=True)

# 8d 완전 자율 모드 (라이브 시연)
s = new("완전 자율 모드 — 공작물만 올려놓으면 스스로 용접한다", "▶ 자율 모드 한 번 → 감지 · 이음 판별 · 조건 결정 · 계획/시뮬 검증 · 미리보기 → 실물 · 검사 · 보고")
img(s, os.path.join(UI, "ui_autonomy_report.png"), 0.6, 1.6, w=7.4)
text(s, 8.3, 1.7, 4.7, 5.4, [
    "사람의 역할 = 재료 투입과 비상정지뿐(로봇 조작 없음)",
    "새 공작물 감지: 카메라 5 s 주기 스캔, 종류 변경·8 mm 이상 이동·지그 비움 후 재투입",
    ("신뢰성: OpenClaw + 실기 Mock 로 4종 번갈아 8회 → 8/8 pass(평균 94 s) · 카메라 경로 교체·재투입 3/3", {"bold": True, "color": BLUE}),
    "같은 공작물 유지 시 재용접 0회, 1회 미검출로 재무장하지 않음",
    "■ = 즉시 정지 + 자율 모드 해제, 진행 중 임무의 계획·실행을 서버가 거부",
    ("임무마다 에이전트가 판단 근거·검증·검사 수치를 채팅 창에 보고", {"color": MUTED}),
], size=14, bullet=True)

# 8c 조준점 보정
s = new("평가가 찾아낸 버그: 토치가 기울면 비드가 빗나간다", "팁 위치는 정확해도, 각도가 타협되면 토치 축 연장선이 standoff·sin(편차)만큼 빗나감 → 조준점 보정")
text(s, 0.6, 1.7, 5.6, 5, [
    "맞대기 보고서의 '비드 오차 5.4 mm' 를 추적해 원인 발견",
    "보정: 달성된 실제 토치 축 a 로 팁을 다시 잡음  tip = 용접점 − standoff · a  (최대 3회 반복)",
    "검증 기준에 '증착점 오차 < 1.5 mm' 추가 → 같은 종류의 문제는 게이트에서 차단",
], size=16, bullet=True)
rows = [("이음", "보정 전 (평균/최대)", "보정 후"), ("맞대기", "5.33 / 6.30 mm", "0.17 / 0.70 mm"),
        ("원형 보스", "3.44 / 10.08 mm", "0.20 / 0.99 mm"), ("겹치기", "0.37 / 2.00 mm", "0.13 / 0.85 mm"),
        ("T-필릿", "0.29 / 0.76 mm", "0.10 / 0.53 mm")]
tbl = s.shapes.add_table(len(rows), 3, Inches(6.5), Inches(1.8), Inches(6.3), Inches(2.6)).table
for i, r in enumerate(rows):
    for j, v in enumerate(r):
        cell = tbl.cell(i, j); cell.text = ""
        run = cell.text_frame.paragraphs[0].add_run(); run.text = v
        _font(run, 15, bold=(i == 0 or j == 2), color=(RGBColor(255, 255, 255) if i == 0 else (BLUE if j == 2 else INK)))
        cell.fill.solid(); cell.fill.fore_color.rgb = INK if i == 0 else (BG2 if i % 2 else RGBColor(255, 255, 255))
text(s, 6.5, 4.6, 6.3, 0.5, "물리 시뮬(명령 선행 120 ms · 중력 FF · 엔코더 적분) 비드-용접선 거리", size=12, color=MUTED)

# 9 sim2real
s = new("Sim-to-Real ① 저가 서보로 mm 정밀도", "MuJoCo 트윈에서 STS3215 양자화·지연·강성 불일치를 재현하고 보상기를 설계")
img(s, os.path.join(FIG, "sim2real_steps.png"), 0.6, 1.6, w=8.4)
text(s, 9.2, 1.7, 3.8, 5, [
    "중력 처짐 17 mm → 중력 feed-forward 0.38 mm",
    "강성 ±30% 불일치(도메인 랜덤화) 최악 6.6 mm → 엔코더 외부 적분 루프 0.44 mm",
    "기어 유격 1°: 적분 루프로 증착 ≤ 0.6 mm(엔코더가 못 보면 7.5 mm) · 가스 프리플로우로 아크 시작 2.55 → 0.51 mm",
    "기구학 캘리브레이션(토치 ArUco): 토치 끝 7~27 → 0.6~1.1 mm",
    "실기 강성·유격은 준비 단계에서 측정 → 검증 시뮬에 반영",
], size=13, bullet=True)

# 10 lead
s = new("Sim-to-Real ② 명령 선행으로 위빙 정확도 2.4배", "서보 동특성·통신 지연만큼 120 ms 앞선 목표를 명령, 적분 루프는 현재 기준과 비교")
img(s, os.path.join(FIG, "lead_sweep.png"), 0.6, 1.6, w=8.4)
text(s, 9.2, 1.7, 3.8, 5, [
    "지그재그 3 mm·1 Hz: 1.96 → 0.80 mm (최악 2.32 → 1.03)",
    "위빙 없음은 손해 없음(0.64 → 0.59)",
    "200 ms 이상은 과보상",
    "서버 실측: 지그재그 계획 증착오차 1.65 → 0.72 mm, 검증 통과",
], size=14, bullet=True)

# 11 IL — 수치는 experiments/E21_n10_*.json(같은 10개 미학습 배치)에서 읽는다
import json as _json
def _il(name):
    f = os.path.join(ROOT, "experiments", f"E21_n10_{name}.json")
    if not os.path.exists(f):
        return None
    d = _json.load(open(f)); return d.get("summary", d)
IL_ROWS = [("전문가(계획기)", "expert"), ("v1 관절만 @5k", "v1_5k"), ("v2 +진행 시계 @10k", "v2_10k"),
           ("v3 +진행 시계 +CV 끝점 @15k", "v3_15k"), ("v4 = v3 + 시연 ×2.5", "v4_15k"),
           ("대조: v3 + 추가 학습만", "v5c_006000"), ("v5 = v3 + DAgger 1회", "v5_006000"), ("v6 = v5 + DAgger 2회", "v6_006000")]
s = new("AI ③ 모방학습: 계획기 시연 → LeRobot ACT", "전문가(계획기+보상 제어) 시연 → LeRobotDataset → ACT(52M) 학습(Thor GPU), 같은 10개 미학습 배치로 평가")
rows = [("정책", "피복률", "성공(≥80%)", "횡편차")]
for label, key in IL_ROWS:
    r = _il(key)
    if r:
        rows.append((label, f"{100*r['coverage_mean']:.0f}%", f"{100*r['success_rate(cov>=0.8)']:.0f}%", f"{r['lateral_mm_mean']:.2f} mm"))
tbl = s.shapes.add_table(len(rows), 4, Inches(0.6), Inches(1.6), Inches(7.4), Inches(0.42 * len(rows))).table
for i, r in enumerate(rows):
    for j, v in enumerate(r):
        cell = tbl.cell(i, j); cell.text = ""
        run = cell.text_frame.paragraphs[0].add_run(); run.text = v
        _font(run, 14, bold=(i == 0), color=(RGBColor(255, 255, 255) if i == 0 else INK))
        cell.fill.solid(); cell.fill.fore_color.rgb = INK if i == 0 else (BG2 if i % 2 else RGBColor(255, 255, 255))
text(s, 8.1, 1.7, 4.9, 5.2, [
    "관측: 관절 7 + 전면·손목 카메라 (+ 진행 시계, CV 검출 용접선 끝점)",
    "v1 실패 분석: 시작점까진 정확, 이후 '현재 상태 복사'로 정지",
    "진행 시계 → 진행 시작, CV 끝점 → 위치 일반화: 피복률 약 3배",
    ("DAgger: 정책이 실제로 간 상태에 계획기 정답을 달아 재학습 → 데이터 ×2.5(v4)로는 안 되던 개선", {"bold": True, "color": BLUE}),
    "인식(정밀 CV)과 운동(학습 정책)의 분리가 핵심",
    ("시연의 주 경로는 검증 가능한 계획기 + LLM, ACT 는 연구 결과로 제시", {"color": MUTED}),
], size=15, bullet=True)

# 12 정리
s = new("정리 · 한계 · 향후")
box(s, 0.6, 1.4, 6.0, 5.4, "달성", [
    "완전 자율 모드: 공작물 감지 → 인식 → 계획 → 시뮬 검증 → 실행 → 검사(카메라 경로 3/3)",
    "OpenClaw + 로컬 LLM(Thor) 실동작, 툴 허용목록 보안",
    "CV+VLM 이음 인식 4/4, 스캔별 ArUco 재보정(카메라 1 cm·2.5° 밀려도 ~1 mm)",
    "계획 12/12 통과, 조준점 보정 후 비드 ≤ 0.2 mm(평균)",
    "시뮬 미리보기 → 실물 자동 실행(서버 강제), 에이전트 평가 6/6",
    "Sim-to-Real 보상: 17 mm → 0.4 mm, 위빙 0.8 mm",
    "디지털 트윈 웹 UI: 고스트 미리보기 → 실물, 진행 실시간 스트리밍",
    "용접 후 정량 검사(피복·끊김·편차) 3/3",
    "실기 안전: 독립 코드 리뷰 결함 17건 수정, 인수 시험 16/16 · 회귀 테스트 54건 · 시연 리허설 5/5",
    "ROS 2 브리지 · LeRobot 데이터셋/ACT",
])
box(s, 6.9, 1.4, 6.0, 5.4, "한계와 향후", [
    "모의 토치(실제 아크 없음) → 실제 아크 센싱·용접 전류 연동",
    "원형 360°: 회전 포지셔너 시제품(시뮬) 피복 53% → 100%, 유격 1° p95 2.5 → 0.7 mm — 턴테이블 제작 필요",
    "맞대기 수직 토치: 손목 한계 → 경사 지그",
    "실물 팔·카메라 투입 검증(현재 가상 서보로만 검증) — 저속 모드 25→50→100%, 강성·유격·기구학 캘리브레이션 스크립트 준비",
    "ACT 정책 진행 정지 문제 → 진행 시계·데이터 증강",
    "VLM 육안 검사 2/3 → 근접 검사 카메라·실사진으로 개선",
], ACC)


# 부록 A (질의응답용) 용접봉·재학습·강건성
s = new("부록 A · 용접봉을 바꾸면? 판이 어디에 놓여도?", "계획기는 공구 치수만 바꾸면 재학습 없이 따라간다 — 학습 정책(ACT)은 봉이 15 mm 만 달라져도 무너진다")
rows = [("공구(그리퍼 원점~봉 끝)", "계획기 통과(27배치×4종)", "ACT v6 피복", "계획기 피복"),
        ("모의 토치 135 mm", "90/90", "98.7%", "100%"), ("소형 MIG 150 mm", "90/90", "1%", "100%"),
        ("피복봉 Ø2.6 170 mm", "84/90", "0.6%", "100%"), ("피복봉 Ø3.2 200 mm", "54/90", "0%", "96.7%"),
        ("피복봉 Ø4.0 240 mm", "12/90", "—", "—")]
tbl = s.shapes.add_table(len(rows), 4, Inches(0.6), Inches(1.6), Inches(8.2), Inches(2.9)).table
for i, r in enumerate(rows):
    for j, v in enumerate(r):
        cell = tbl.cell(i, j); cell.text = ""
        run = cell.text_frame.paragraphs[0].add_run(); run.text = v
        _font(run, 13, bold=(i == 0), color=(RGBColor(255, 255, 255) if i == 0 else INK))
        cell.fill.solid(); cell.fill.fore_color.rgb = INK if i == 0 else (BG2 if i % 2 else RGBColor(255, 255, 255))
text(s, 9.1, 1.6, 3.9, 5.4, [
    "공구 프로파일(길이·반지름·질량·기본 공정)만 바꾸면 IK·충돌·시뮬 검증·중력 보상이 자동으로 새 치수 사용",
    "통과한 경우의 증착 오차는 공구와 무관하게 0.23 mm",
    ("권장 봉 길이 ≤ 170 mm(그리퍼 원점 기준)", {"bold": True, "color": BLUE}),
    "ACT 는 공구별 자동 재학습(47분)으로 1% → 84% 회복, 다른 공구에서는 다시 0% → 실기 주 경로는 계획기",
    "공구 길이를 입력으로 준 한 정책(E69): 학습한 길이 43~74%, 처음 보는 길이 0% → 일반화 안 됨",
    "판 위치·회전 860 조건: 563 → 714 통과(충돌 회피 이동 RRT-Connect, 접근/후퇴 방향 선택, 실패 시 용접 방향 반전)",
    "긴 봉은 로봇 받침대로: 200 mm 봉 54 → 89/90(받침 90 mm), 240 mm 12 → 66/90 — 봉이 길어진 만큼 올림",
], size=13, bullet=True)

# 부록 B 손목 카메라
s = new("부록 B · 손목 카메라: 장착 → 보정 → 스캔", "그리퍼 모터 아래 구멍 2개 + 공식 SO-101 Hex-Nut 마운트(같은 그리퍼 메시 기준으로 배치 대조)")
img(s, os.path.join(UI, "wristcam_mount.png"), 0.6, 1.6, w=12.1)
text(s, 0.6, 4.8, 12.1, 2.4, [
    "마운트: 그리퍼 모터 끝면 M3 구멍 2개(8.1 mm)에 공식 부품 그대로 — 작업 영역 30 계획 충돌 0, 860 조건 통과 수 변화 없음(714), 카메라 기판 구멍이 다르면 STL 변형 생성",
    "손-눈 보정(테이블 ArUco, 20 자세): 조립 오차 2.7 mm·1.6° → 0.86 mm·0.06°",
    "보정은 필수(E72): 건너뛰면 용접선 오차 평균 8 mm·최대 18 mm(보정 후 0.7 mm) → 보정 파일 없으면 서버가 실물 스캔 거부",
    ("손목 스캔: 이음 종류 16/16(VLM 을 바로 세워 확대 + 판 이음 3종 CAD 정합 점수로 판별), 위치 평균 0.62 mm(모델 기반 렌더-비교)", {"bold": True, "color": BLUE}),
    "종단간: 트윈과 다른 실제 공작물 4종 → 손목 스캔 → 트윈 동기화 → 용접, 실제 용접선 대비 피복 100%·횡편차 0.08~0.22 mm",
    "영상 교란(잡음·밝기 ±30%·흐림·JPEG)에서도 종류 8/8·위치 평균 ≤ 0.53 mm, 손목 카메라만으로 자율 감시·임무 3/3",
], size=13, bullet=True)

# 부록 C 산업 레퍼런스 적용
s = new("부록 C · 산업 용접 로봇에서 가져온 것", "출처: docs/ROADMAP.md — Fronius WeldCube·Abagy·FANUC·Lincoln·Miller·TWI·Novarc")
img(s, os.path.join(UI, "ui_layout_inspected.png"), 0.6, 1.5, w=6.6)
text(s, 7.4, 1.5, 5.6, 5.6, [
    ("작업 흐름: 적재 → 스캔 → 스캔 확인 → 경로 검토(시뮬) → 승인 → 용접 → 검사 (Abagy·Kranendonk·Yaskawa)", {"bold": True, "color": BLUE}),
    "용접선 신호등·진행률·보고서(Fronius WeldCube), 추종 오차 허용 띠·경보(FANUC·Lincoln), 비드 히트맵",
    "WPS 표 8행 — 값마다 출처(Miller·Lincoln·Hobart), LLM 이 'WPS-…' 를 인용하고 벗어남을 설명",
    "반복 학습 제어(ILC): 백래시 1°에서 원형 오차 0.51 → 0.14 mm, 최대 3.32 → 0.70 mm(시뮬)",
    "여러 판 4장 한 번에 + 가까운 순서(공중 이동 −48%) + TWI 후진법·건너뛰기 분할",
], size=13, bullet=True)

# ---------------------------------------------------------------- 발표자 노트(슬라이드 순서대로, 총 ~15분)
NOTES = [
    "(30초) 안녕하십니까. 저희 작품은 WeldBot, 말로 지시하면 AI가 용접 공정을 설계하고 디지털 트윈에서 먼저 검증한 뒤 7축 로봇팔이 실제로 용접하는 시스템입니다. 모든 AI 추론은 로봇 옆 젯슨 토르 한 대에서 오프라인으로 돌아갑니다.",
    "(1분) 용접은 숙련공 부족이 심각한 공정입니다. 기존 로봇 용접은 전문가가 티칭 펜던트로 경로와 각도를 일일이 입력해야 합니다. 저희는 작업자가 말로 지시하면 AI가 용접 표준을 적용해 계획하고, 실물을 움직이기 전에 디지털 트윈에서 먼저 보여주는 것을 목표로 했습니다. 오른쪽이 실제 웹 화면입니다.",
    "(1분 30초) 구조는 네 단계입니다. 지시를 받은 에이전트가 카메라로 이음을 인식하고, 용접 표준으로 계획하고, 물리 시뮬로 검증한 뒤 실행합니다. 핵심은 시뮬 우선 게이트입니다. 시뮬 검증을 통과한 계획만 서버가 실물 실행을 허용하기 때문에 LLM이 실수하더라도 위험한 동작이 나가지 않습니다. OpenClaw는 실행 명령을 weldbot 하나만 허용하도록 묶었습니다.",
    "(45초) 로봇은 SO-ARM101에 손목 요 축을 추가한 7축 자체 제작 팔입니다. 토치 축을 손목 롤 축과 일치시켜 롤을 여유 자유도로 썼습니다. 6만 자세를 샘플링해 보니 테이블 높이에서 토치가 최소 26도 기울어야 해서, 로봇을 향한 T-필릿이 가장 잘 맞는 이음이라는 것을 정량적으로 확인했습니다.",
    "(1분) 모델은 30~70B 범위에서 토르 실측으로 골랐습니다. 토큰 생성은 메모리 대역폭이 한계라 70B 덴스는 초당 5토큰 수준입니다. 활성 파라미터가 3B인 MoE, Qwen3.6-35B-A3B는 디코드 42, 프리필 1009 토큰으로 3배 빠르고 툴콜 정확도는 같았습니다. 한 모델이 비전까지 맡습니다.",
    "(45초) 에이전트는 상태를 확인하고, 용접선을 인식하고, 계획 리포트를 읽은 뒤 문제가 있으면 조건을 바꿔 다시 계획합니다. 진행 과정은 화면에 실시간으로 표시됩니다.",
    "(1분) OpenClaw를 실전에서 쓰며 실패한 대화를 기록에서 복원해 보니, 원인은 추론이 아니라 도구 사용 습관이었습니다. 실행을 기다리려고 sleep을 붙이거나, 이음 종류를 계획 인자로 넣거나, 습관적으로 리다이렉션을 붙여 보안 허용목록에 막혔습니다. 도구가 이런 습관을 흡수하도록 바꾸고 복구 지침을 주자 모든 시나리오를 통과했습니다.",
    "(1분) 인식은 역할을 나눴습니다. 위치는 상단 카메라의 고전 영상처리가 mm 단위로, 이음 종류는 비스듬한 카메라를 본 VLM이 판정합니다. 위에서 본 영상으로는 VLM이 20개 중 8개만 맞혔는데 비스듬히 보니 20개를 다 맞혔습니다. 결합하면 4종 모두 정답입니다. 또 카메라가 1도만 밀려도 1cm가 틀어지기 때문에, 매 스캔마다 테이블의 ArUco 마커로 카메라 자세를 다시 계산해 0.5mm 수준으로 유지합니다.",
    "(45초) 계획기는 위치는 강제하고 토치 방향은 부드럽게 최적화합니다. 불가능한 각도를 요구받으면 가장 가까운 가능한 각도를 찾고 편차를 숫자로 보고합니다. 맞대기 이음은 손목 한계로 90도가 불가능한데, 에이전트가 이 이유를 사용자에게 설명합니다.",
    "(30초) 실물로 실행하라고 하면 서버가 먼저 같은 계획을 디지털 트윈으로 재생하고, 조건을 다시 확인한 뒤 실물을 움직입니다. 흰색이 시뮬, 파란색이 실물 엔코더 값인데 겹쳐서 움직입니다. 이 순서는 LLM 이 아니라 서버가 강제합니다.",
    "(1분 30초 · 라이브 시연) 이제 자율 모드를 켜겠습니다. 저는 공작물을 지그에 올려놓기만 합니다. 로봇이 스스로 공작물을 감지하고, 이음 종류를 판별해 용접 조건을 정하고, 시뮬로 검증하고 미리 보여준 뒤 실제로 용접하고, 검사한 결과를 채팅 창에 보고합니다. 다른 공작물로 바꾸면 다시 스스로 시작합니다. 정지 버튼은 로봇과 자율 모드를 함께 멈춥니다.",
    "(45초) 평가 과정에서 버그도 찾았습니다. 토치가 기울면 팁 위치가 맞아도 토치 축 연장선이 용접선을 5mm 빗나갔습니다. 실제 달성한 축으로 팁을 다시 잡는 조준점 보정으로 맞대기 5.3mm를 0.17mm로 줄였습니다.",
    "(1분) 저가 서보로 mm 정밀도를 내는 것이 sim-to-real의 핵심이었습니다. 보상이 없으면 중력 처짐으로 17mm가 빗나갑니다. 중력 보상으로 0.4mm, 서보 강성이 30% 다를 때는 엔코더 적분 루프로 0.44mm로 줄였습니다. 기어 유격 1도도 같은 루프가 흡수해 0.6mm 이하이고, 아크 시작 직전 가스 프리플로우 동안 자세를 안정시킵니다.",
    "(45초) 위빙처럼 빠르게 흔드는 동작은 서보가 늦게 따라옵니다. 지연만큼 120ms 앞선 목표를 보내는 명령 선행으로 위빙 정확도를 2.4배 높였습니다. 200ms를 넘기면 오히려 과보상됩니다.",
    "(1분) 모방학습도 했습니다. 계획기 시연을 LeRobot 데이터셋으로 만들어 ACT를 학습했습니다. 처음 정책은 시작점까지는 정확했지만 진행하지 않고 멈췄습니다. 진행 시계와 영상처리로 찾은 용접선 끝점을 관측에 넣어 피복률을 약 3배 높였습니다. 데이터를 2.5배 늘려도 소용없어서 원인을 공변량 이동으로 보고, 정책이 실제로 간 상태에 계획기 정답을 다는 DAgger를 두 번 돌렸더니 성공률이 4/10에서 8/10으로 올랐습니다. 대조 실험으로 이 개선이 데이터 덕분임을 확인했습니다. 시연의 주 경로는 여전히 검증 가능한 계획기와 LLM입니다.",
    "(1분) 정리하면, 자연어에서 실물까지 자율 파이프라인을 토르 한 대로 완성했고, 각 단계를 수치로 검증했습니다. 한계로는 실제 아크가 없는 모의 토치, 손목 한계로 인한 맞대기·원형 360도 제약이 있으며, 회전 포지셔너와 실제 아크 센싱이 다음 단계입니다. 감사합니다.",
]
for sl, nt in zip(prs.slides, NOTES):
    sl.notes_slide.notes_text_frame.text = nt

out = os.path.join(ROOT, "docs/presentation/WeldBot_IRC2026.pptx")
prs.save(out)
print("saved", out, "slides", len(prs.slides))
