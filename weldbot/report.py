"""용접 보고서(HTML, 인쇄 → PDF).

참고: Fronius WeldCube Premium '용접선별 신호등 + 선택 용접선 PDF 내보내기'
(https://www.fronius.com/en/welding/products/digital-solutions/weldcube-premium), Novarc NovData 일일 보고·용접 영상
(https://www.novarctech.com/products/spool-welding-robot/), Hirebotics Beacon Pro 용접 기록
(https://www.hirebotics.com/solutions/beacon-platform/beacon-pro). 한 계획에 대해 공구·WPS·조건·시뮬 검증·용접선별 검사·
영상·보정 상태·승인 이력을 한 장에 모은다(추적성).
"""
from __future__ import annotations

import base64
import html
import os
import time

import cv2
import numpy as np

from .scene import ROOT


def _img(rgb, w=520):
    if rgb is None:
        return ""
    h = int(rgb.shape[0] * w / rgb.shape[1])
    ok, b = cv2.imencode(".jpg", cv2.resize(rgb, (w, h))[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
    return f'<img src="data:image/jpeg;base64,{base64.b64encode(b.tobytes()).decode()}" width="{w}" height="{h}" alt="">'


def _e(x):
    return html.escape(str(x))


def _badge(ok):
    if ok is None:
        return '<span class="b gray">—</span>'
    return '<span class="b ok">PASS</span>' if ok else '<span class="b ng">FAIL</span>'


def weld_report_html(core, plan) -> str:
    r, p = plan.report, plan.params
    tool = core.tool
    ins = getattr(core, "last_inspect", None)
    ins = ins if ins and ins.get("plan_id") in (plan.id, r.get("derived_from")) else None
    cal = {
        "기구 보정(kincal)": os.path.exists(os.path.join(ROOT, "config", "tool_calibration.json")),
        f"공구별 장착 보정({tool['name']})": os.path.exists(os.path.join(ROOT, "config", f"tool_calibration_{tool['name']}.json")),
        "손목 카메라 렌즈 보정": os.path.exists(os.path.join(ROOT, "config", "wrist_camera_intrinsics.json")),
        "손목 카메라 손-눈 보정": os.path.exists(os.path.join(ROOT, "config", "wrist_camera_calibration.json")),
    }
    wps = r.get("wps") or {}
    rows_p = "".join(f"<tr><th>{_e(k)}</th><td>{_e(v)}</td></tr>" for k, v in [
        ("작업각(°)", p.work_angle_deg if p.work_angle_deg is not None else "이음 기본"), ("진행각(°)", p.travel_angle_deg),
        ("기법", p.technique), ("속도(mm/s)", p.travel_speed_mm_s), ("토치 거리(mm)", p.standoff_mm),
        ("위빙", f"{p.weave} {p.weave_amp_mm} mm · {p.weave_freq_hz} Hz" if p.weave != "none" else "없음"),
        ("단속", f"{p.stitch_len_mm}/{p.stitch_pitch_mm} mm" if p.stitch_len_mm else "연속"),
        ("아크 시작·크레이터(s)", f"{p.arc_start_s} / {p.crater_fill_s}")])
    seam_rows = ""
    by_id = {s["id"]: s for s in (ins or {}).get("seams", [])}
    for sr in r.get("seams", []):
        si = by_id.get(sr["seam_id"])
        tr = (si or {}).get("track_mm") or {}
        seam_rows += (f"<tr><td>{_e(sr['seam_id'])}</td><td>{_e(sr['joint_type'])}</td><td>{sr['length_mm']}</td>"
                      f"<td>{sr['work_angle_deg']['target']} / {sr['work_angle_deg']['mean']}</td>"
                      f"<td>{sr['travel_angle_deg']['target']} / {sr['travel_angle_deg']['mean']}</td>"
                      f"<td>{(si or {}).get('coverage_pct', '—')}</td><td>{tr.get('mean', '—')}</td>"
                      f"<td>{_badge(None if si is None else si['verdict'] == 'pass')}</td></tr>")
    sim = plan.sim or {}
    tre, dep = sim.get("track_err_mm") or {}, sim.get("deposit_err_mm") or {}
    appr = r.get("approved")
    ev = [e for e in list(core.events)[-120:] if plan.id in e.get("msg", "") or e.get("kind") in ("inspect", "vision", "scene")][-25:]
    scan = (core.last_scan or {}).get("dbg") if getattr(core, "last_scan", None) else None
    return f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>용접 보고서 {_e(plan.id)}</title>
<style>
body{{font-family:system-ui,'Noto Sans KR',sans-serif;margin:24px;color:#1b1f24;max-width:980px}}
h1{{font-size:22px;margin:0 0 4px}} h2{{font-size:16px;margin:22px 0 8px;border-bottom:2px solid #e8a13a;padding-bottom:3px}}
table{{border-collapse:collapse;width:100%;font-size:13px}} th,td{{border:1px solid #d5d9de;padding:5px 8px;text-align:left}}
th{{background:#f4f6f8;width:28%}} .grid{{display:grid;grid-template-columns:1fr 1fr;gap:16px}}
.b{{padding:2px 8px;border-radius:10px;font-weight:700;font-size:12px}} .ok{{background:#d8f3dc;color:#14532d}} .ng{{background:#fde2e2;color:#7f1d1d}}
.gray{{background:#eceff3;color:#555}} .muted{{color:#666;font-size:12px}} img{{border:1px solid #d5d9de;border-radius:6px;max-width:100%;height:auto}}
@media print{{body{{margin:8mm}} h2{{break-after:avoid}}}}
</style></head><body>
<h1>WeldBot 용접 보고서 — 계획 {_e(plan.id)}</h1>
<div class="muted">작성 {time.strftime('%Y-%m-%d %H:%M:%S')} · 공작물 {_e(core.wp.name)} {_e(core.wp_args)} · 공구 {_e(tool['label'])} ({tool['length']*1000:.0f} mm)
 · 용접선 출처 {_e(r.get('seam_source'))}</div>
<h2>판정</h2>
<table><tr><th>시뮬 검증(실기 실행 조건)</th><td>{_badge(r.get('sim_verified'))} 품질 점수 {r.get('quality_score')} · 추종 최대 {tre.get('max', '—')} mm · 증착 평균 {dep.get('mean', '—')} mm</td></tr>
<tr><th>용접 후 검사</th><td>{_badge(None if ins is None else ins.get('verdict') == 'pass')} {('피복 ' + str(ins.get('coverage_pct')) + '% · 계획 대비 편차 ' + str((ins.get('track_mm') or {}).get('mean')) + ' mm') if ins else '검사 전'}</td></tr>
<tr><th>사람 승인</th><td>{(_e(appr['by']) + ' · ' + _e(appr['at'])) if appr else '승인 기록 없음'}</td></tr>
<tr><th>경고·문제</th><td>{_e('; '.join(r.get('issues', []) + r.get('warnings', [])) or '없음')}</td></tr></table>
<h2>용접 절차(WPS)·조건</h2>
<table><tr><th>WPS</th><td>{_e(wps.get('id', '—'))} {_e(wps.get('title', ''))} {('· 벗어남: ' + _e('; '.join(wps.get('deviations', [])))) if wps.get('deviations') else ''}</td></tr>{rows_p}</table>
<h2>용접선별 결과</h2>
<table><tr><th>용접선</th><th>이음</th><th>길이 mm</th><th>작업각 목표/평균</th><th>진행각 목표/평균</th><th>피복 %</th><th>편차 mm</th><th>판정</th></tr>{seam_rows}</table>
<h2>영상</h2><div class="grid"><div>{_img(scan)}<div class="muted">스캔(검출 용접선 겹침)</div></div>
<div>{_img(getattr(core, 'last_inspect_img', None))}<div class="muted">용접 후 검사 영상</div></div></div>
<h2>보정 상태(추적성)</h2><table>{''.join(f'<tr><th>{_e(k)}</th><td>{_badge(v) if v else "없음(시뮬/설계값)"}</td></tr>' for k, v in cal.items())}</table>
<h2>이벤트</h2><table>{''.join(f'<tr><td class="muted" style="width:90px">{time.strftime("%H:%M:%S", time.localtime(e["t"]))}</td><td>{_e(e["kind"])}</td><td>{_e(e["msg"])}</td></tr>' for e in ev)}</table>
<p class="muted">보고서 양식 참고: Fronius WeldCube Premium(용접선별 신호등·PDF), Novarc NovData, Hirebotics Beacon Pro. 브라우저 인쇄로 PDF 저장.</p>
</body></html>"""
