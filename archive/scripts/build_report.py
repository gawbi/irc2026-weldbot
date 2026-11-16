"""docs/report/template.html + experiments/*.json + docs/figures/*.jpg → docs/report/index.html

모든 수치는 실험 원본에서 집계한다(손으로 옮겨 적지 않음).
docs/AGENT.md(에이전트 세션 작성)가 있으면 07장에 포함, E21 정책 평가가 있으면 08장에 포함.
"""
import base64
import datetime as dt
import glob
import html
import json
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXP = os.path.join(ROOT, "experiments")
FIG = os.path.join(ROOT, "docs", "figures")
J = lambda name: json.load(open(os.path.join(EXP, name)))
KIND_KO = {"fillet": "T-필릿", "lap": "겹치기", "circle": "원형(반원)", "butt": "맞대기"}


def img(name, max_w=1400, q=82):
    """그림 → data URI. PNG(스크린샷)는 폭 제한 후 JPEG 로 재인코딩해 페이지 크기를 줄인다."""
    for ext in ("jpg", "png"):
        p = os.path.join(FIG, f"{name}.{ext}")
        if os.path.exists(p):
            if ext == "jpg":
                return "data:image/jpeg;base64," + base64.b64encode(open(p, "rb").read()).decode()
            import cv2
            im = cv2.imread(p, cv2.IMREAD_COLOR)
            if im.shape[1] > max_w:
                im = cv2.resize(im, (max_w, int(im.shape[0] * max_w / im.shape[1])), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, q])
            return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode()
    return ""


def pill(ok, warn=False):
    if ok and not warn:
        return '<span class="pill good">통과</span>'
    if ok:
        return '<span class="pill warn">통과 · 각도 편차</span>'
    return '<span class="pill bad">실패</span>'


def md_to_html(md):
    """docs/AGENT.md 용 최소 마크다운 변환(제목·목록·표·코드·문단)."""
    try:
        import markdown
        h = markdown.markdown(md, extensions=["tables", "fenced_code"])
        # 보고서 장(h2) 아래에 들어가므로 제목 수준을 한 단계씩 낮춘다(목차에 소제목이 장처럼 섞이지 않게)
        import re as _re
        return _re.sub(r"<(/?)h([1-5])>", lambda m: f"<{m.group(1)}h{min(int(m.group(2)) + 2, 6)}>", h)
    except ImportError:
        out = []
        for block in re.split(r"\n\s*\n", md.strip()):
            if block.startswith("#"):
                lvl = min(len(block) - len(block.lstrip("#")) + 1, 4)
                out.append(f"<h{lvl}>{html.escape(block.lstrip('#').strip())}</h{lvl}>")
            elif block.lstrip().startswith(("- ", "* ")):
                items = [html.escape(l.strip()[2:]) for l in block.splitlines() if l.strip()[:2] in ("- ", "* ")]
                out.append("<ul>" + "".join(f"<li>{i}</li>" for i in items) + "</ul>")
            else:
                out.append(f"<p>{html.escape(block)}</p>")
        return "\n".join(out)


def main():
    tpl = open(os.path.join(ROOT, "docs", "report", "template.html"), encoding="utf-8").read()

    # E5 계획
    e5 = [r for r in J("E5_planner_retime.json") if r["weave"] == "none"]
    order = ["fillet", "lap", "circle", "butt"]
    e5 = sorted(e5, key=lambda r: order.index(r["kind"]))
    all5 = J("E5_planner_retime.json")
    plan_rows = ""
    for r in e5:
        dw = abs(r["work"]["mean"] - r["work"]["target"])
        plan_rows += (f"<tr><td>{KIND_KO[r['kind']]}</td><td class='num'>{r['score']}</td>"
                      f"<td class='num'>{r['work']['mean']}° / {r['work']['target']:.0f}°</td>"
                      f"<td class='num'>{r['travel']['mean']}° / {r['travel']['target']:.0f}°</td>"
                      f"<td>{pill(r['ok'], dw > 12)}</td></tr>")
    angles = [{"label": KIND_KO[r["kind"]], "t": r["work"]["target"], "a": r["work"]["mean"]} for r in e5]

    # E6 요인
    e6 = J("E6_sim_tracking.json")
    lab = {"ideal(no quant, no latency, gcomp)": "이상적(양자화·지연 없음)", "no gravity comp": "중력 보상 없음",
           "gravity comp + quant + 1-step latency": "보상 + 양자화 + 지연 20 ms",
           "gcomp + latency 3 steps (60ms)": "보상 + 지연 60 ms", "gcomp + noise 1 tick": "보상 + 1 tick 잡음"}
    factors = [{"label": lab[r["label"]], "v": r["bead_dev_mm"]["mean"], "hl": r["label"] == "no gravity comp"}
               for r in e6 if r["label"] in lab]
    dr = [r["bead_dev_mm"]["mean"] for r in e6 if r["label"].startswith("DR#")]
    factors.append({"label": "보상 + 서보 강성 불일치(최악)", "v": max(dr), "hl": True,
                    "tip": f"강성 ±30% 5종: {', '.join(map(str, dr))} mm"})

    # E7 ki
    e7 = J("E7_outer_loop.json")
    ki = [{"label": f"ki = {k}", "v": v["bead_dev_worst"], "tip": f"평균 {v['bead_dev_mean']} mm",
           "hl": float(k) == 0.0} for k, v in e7.items()]

    # E10 mock
    mock_rows, best = "", []
    lines = open(os.path.join(EXP, "E10_mock_hardware.txt")).read().splitlines()
    rx = re.compile(r"kp_scale=([\d.]+) ki=([\d.]+) \{'mean': ([\d.]+), 'p95': ([\d.]+), 'max': ([\d.]+)\}")
    tab = {}
    for l in lines:
        m = rx.search(l)
        if m:
            tab[(m.group(1), m.group(2))] = (float(m.group(3)), float(m.group(5)))
    for kp in sorted({k[0] for k in tab}):
        a, b = tab.get((kp, "0.0")), tab.get((kp, "3.0"))
        mock_rows += f"<tr><td>모델 대비 ×{kp}</td><td class='num'>{a[0]} / {a[1]} mm</td><td class='num'><b>{b[0]} / {b[1]} mm</b></td></tr>"
        best.append(b[0])

    # E17 선행 보상(상대 세션)
    import ast
    e17 = J("E17_lead_comp.json")
    for line in open(os.path.join(EXP, "E17_lead_comp.txt"), encoding="utf-8"):   # 추가 실행분(lead 8~15)은 txt 에만
        line = line.strip()
        if line.startswith("{") and "lead" in line:
            try:
                e17.append(ast.literal_eval(line))
            except Exception:
                pass
    zz = {}
    for r in e17:
        if r["weave"] == "zigzag" and r.get("amp") == 3 and r.get("freq", 1.0) == 1.0:
            zz[r["lead"]] = r
    lead = [{"label": f"선행 {k} ({k*20} ms)", "v": zz[k]["dep_mean"], "hl": k == 6,
             "tip": f"최악 {zz[k]['dep_worst']} mm"} for k in sorted(zz)]
    head_dep = zz[6]["dep_mean"]

    # E19b 조준점 보정(상대 세션)
    aim_rows = ""
    f19 = os.path.join(EXP, "E19b_aim_correction.txt")
    if os.path.exists(f19):
        txt = open(f19, encoding="utf-8").read()
        before_part = txt.split("보정 전")[1] if "보정 전" in txt else ""
        after_part = txt.split("---")[0]
        rxb = re.compile(r"^(\w+)\s+sim_bead_vs_seam=\{'mean': ([\d.]+), 'p95': [\d.]+, 'max': ([\d.]+)\}", re.M)
        rxa = re.compile(r"^(\w+)\s+ok=.*?sim_bead_vs_seam=\{'mean': ([\d.]+), 'p95': [\d.]+, 'max': ([\d.]+)\}", re.M)
        bef = {m.group(1): (m.group(2), m.group(3)) for m in rxb.finditer(before_part)}
        aft = {m.group(1): (m.group(2), m.group(3)) for m in rxa.finditer(after_part)}
        for k in order:
            if k in bef and k in aft:
                aim_rows += (f"<tr><td>{KIND_KO[k]}</td><td class='num'>{bef[k][0]} / {bef[k][1]} mm</td>"
                             f"<td class='num'><b>{aft[k][0]} / {aft[k][1]} mm</b></td></tr>")

    # E22 시스템 식별
    sid = J("E22_sysid_effect.json")["results"]
    a0, b0 = sid["nominal kp=18, ki=0.0"]["bead_mean"], sid["identified kp, ki=0.0"]["bead_mean"]
    sysid_txt = f"{a0} mm → <b>{b0} mm</b>"

    # E9 비전
    e9 = [r for r in J("E9_vision.json") if r.get("ok")]
    vis = []
    for k in order:
        rr = [r["mean"] for r in e9 if r["kind"] == k]
        vis.append({"label": KIND_KO[k], "v": round(sum(rr) / len(rr), 2), "tip": f"{len(rr)}/5 검출"})
    vis_mean = round(sum(v["v"] for v in vis) / len(vis), 2)

    # E23 VLM
    vlm_rows = ""
    for view, ko in (("top", "상단(수직 하향)"), ("oblique", "비스듬(35°, 보조 카메라)")):
        f = os.path.join(EXP, f"E23_vlm_joint_type_{view}.json")
        if os.path.exists(f):
            rows = json.load(open(f))["rows"]
            import sys as _s; _s.path.insert(0, ROOT)
            from weldbot.vision import fuse_joint_type
            fu = sum(fuse_joint_type(r["cv"], {"joint_type": r["vlm"], "confidence": r["vlm_conf"]})[0] == r["kind"] for r in rows)
            cv_ = sum(r["cv"] == r["kind"] for r in rows); vl = sum(r["vlm"] == r["kind"] for r in rows)
            vlm_rows += f"<tr><td>{ko}</td><td class='num'>{cv_}/20</td><td class='num'>{'<b>' if vl==20 else ''}{vl}/20</td><td class='num'>{fu}/20</td></tr>"

    # E25 시스템 end-to-end
    e25 = J("E25_system_e2e.json")["summary"]
    e2e_rows = ""
    e2e_vals = []
    for k in order:
        v = e25.get(k)
        if not v:
            continue
        lat_m = v.get("lateral_mean", v["bead_mean"]); lat_x = v.get("lateral_max", v["bead_max"])
        e2e_vals.append(lat_m)
        e2e_rows += (f"<tr><td>{KIND_KO[k]}</td><td class='num'><b>{lat_m} mm</b></td><td class='num'>{lat_x} mm</td>"
                     f"<td class='num'>{str(v['end_err_abs_mean']) + ' mm' if 'end_err_abs_mean' in v else '—'}</td></tr>")
    e2e_mean = round(sum(e2e_vals) / len(e2e_vals), 2)

    # E8 LLM
    e8 = J("E8_llm_bench.json")
    name = {"qwen36": "Qwen3.6-35B-A3B", "qwen38": "Qwen3.8-27B + MTP", "qwen38_nomtp": "Qwen3.8-27B"}
    decode = [{"label": name[r["model"]], "v": r["decode"]["tok_s"], "hl": r["model"] == "qwen36"} for r in e8]
    latency = [{"label": name[r["model"]], "v": r["toolcall"]["mean_latency_s"], "hl": r["model"] == "qwen36"} for r in e8]
    llm_rows = "".join(
        f"<tr><td>{name[r['model']]}</td><td class='num'>{r['prefill']['tok_s']} tok/s</td>"
        f"<td class='num'>{r['decode']['tok_s']} tok/s</td><td class='num'>{r['toolcall']['pass']}/{r['toolcall']['total']}</td>"
        f"<td class='num'>{r['toolcall']['mean_latency_s']} s</td></tr>" for r in e8)
    qwen36 = next(r for r in e8 if r["model"] == "qwen36")

    # 07 에이전트(상대 세션 문서)
    agent_md = os.path.join(ROOT, "docs", "AGENT.md")
    agent_html = ""
    if os.path.exists(agent_md):
        agent_html = '<h3>에이전트 구조 (OpenClaw)</h3>' + md_to_html(open(agent_md, encoding="utf-8").read())
        for f in sorted(glob.glob(os.path.join(FIG, "ui_*.png")) + glob.glob(os.path.join(FIG, "ui_*.jpg"))):
            n = os.path.splitext(os.path.basename(f))[0]
            agent_html += f'<figure class="shot" style="margin:16px 0"><img src="{img(n)}" alt="웹 UI 화면" loading="lazy"><figcaption class="cap">웹 UI — {n[3:]}</figcaption></figure>'

    # 08 모방학습: 전문가 / v1~v4 비교(같은 10개 배치, 같은 지표)
    # 같은 10개 미학습 배치(seed 777)에서 평가한 결과만 비교한다
    variants = [("E21_n10_expert.json", "전문가(계획기)"), ("E21_n10_v1_5k.json", "ACT v1 · 관절 7 · 5k"),
                ("E21_n10_v2_10k.json", "ACT v2 · +진행 시계 · 10k"),
                ("E21_n10_v3_15k.json", "ACT v3 · +진행 시계 +CV 용접선 끝점 · 15k"),
                ("E21_n10_v4_15k.json", "ACT v4 · v3 + 시연 250개(×2.5) · 15k"),
                ("E21_n10_v5c_006000.json", "대조: v3 + 원래 시연으로 6k 추가 학습"),
                ("E21_n10_v5_006000.json", "ACT v5 · v3 + DAgger 1회(60 에피소드) · +6k"),
                ("E21_n10_v6_006000.json", "ACT v6 · v5 + DAgger 2회(+60 에피소드) · +6k")]
    il = ('<div class="tbl"><table><thead><tr><th>정책</th><th class="num">피복률</th><th class="num">성공(≥80%)</th>'
          '<th class="num">횡편차</th><th class="num">충돌</th></tr></thead><tbody>')
    for f, lab_ in variants:
        pth = os.path.join(EXP, f)
        if not os.path.exists(pth):
            continue
        s_ = json.load(open(pth))["summary"]
        n_ = s_["n"]; succ = round(s_["success_rate(cov>=0.8)"] * n_)
        il += (f"<tr><td>{lab_}</td><td class='num'>{s_['coverage_mean']*100:.0f}%</td><td class='num'>{succ}/{n_}</td>"
               f"<td class='num'>{s_['lateral_mm_mean']} mm</td><td class='num'>{s_['collision_episodes']}</td></tr>")
    il += "</tbody></table></div>"
    extra = os.path.join(ROOT, "docs", "report", "il_note.html")
    if os.path.exists(extra):
        il += open(extra, encoding="utf-8").read()

    data = {"lead": lead, "angles": angles, "factors": factors, "ki": ki, "vision": vis, "decode": decode, "latency": latency}
    out = tpl
    out = out.replace("{{DATA}}", json.dumps(data, ensure_ascii=False))
    out = out.replace("{{TABLE:plan}}", plan_rows).replace("{{TABLE:mock}}", mock_rows).replace("{{TABLE:llm}}", llm_rows)
    out = out.replace("{{M:bead}}", f"{head_dep:.2f}").replace("{{M:vision}}", f"{e2e_mean}")
    out = out.replace("{{M:llm}}", f"{qwen36['decode']['tok_s']:.0f}")
    out = out.replace("{{M:plan}}", f"{sum(r['ok'] for r in all5)}/{len(all5)}")
    out = out.replace("{{SYSID}}", sysid_txt).replace("{{TABLE:vlm}}", vlm_rows).replace("{{TABLE:aim}}", aim_rows).replace("{{TABLE:e2e}}", e2e_rows)
    out = out.replace("{{AGENT}}", agent_html).replace("{{IL}}", il)
    out = out.replace("{{BUILT}}", dt.datetime.now().strftime("%Y-%m-%d %H:%M"))
    out = re.sub(r"\{\{IMG:([a-z_0-9]+)\}\}", lambda m: img(m.group(1)), out)
    left = re.findall(r"\{\{[A-Z]+[^}]*\}\}", out)
    assert not left, left
    p = os.path.join(ROOT, "docs", "report", "index.html")
    open(p, "w", encoding="utf-8").write(out)
    print(p, f"{len(out)/1024:.0f} KB")


if __name__ == "__main__":
    main()
