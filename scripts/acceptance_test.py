"""WeldBot 인수 시험(검수): Jetson Thor 위 전체 스택이 실제로 동작하는지 항목별 통과/실패 판정.

  OMP_NUM_THREADS=1 python scripts/acceptance_test.py [--server http://127.0.0.1:8765] [--skip-openclaw] [--skip-ros]
결과: experiments/E24_acceptance.json + 표 출력. 서버 상태를 바꾼다(공작물 변경, 시뮬·Mock 실기 실행) — 시연 중 실행 금지.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

import httpx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS = []


def check(name, fn):
    t0 = time.time()
    try:
        ok, detail = fn()
    except Exception as e:  # noqa: BLE001
        ok, detail = False, f"{type(e).__name__}: {e}"[:300]
    RESULTS.append({"item": name, "pass": bool(ok), "detail": detail, "s": round(time.time() - t0, 1)})
    print(f"[{'PASS' if ok else 'FAIL'}] {name:38s} {time.time()-t0:6.1f}s  {str(detail)[:150]}", flush=True)
    return ok


def wait_idle(c, timeout=120):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if c.get("/api/status").json().get("exec") is None:
            return True
        time.sleep(0.5)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", default=os.environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765"))
    ap.add_argument("--llm", default="http://127.0.0.1:8080/v1")
    ap.add_argument("--skip-openclaw", action="store_true")
    ap.add_argument("--skip-ros", action="store_true")
    a = ap.parse_args()
    c = httpx.Client(base_url=a.server, timeout=600)
    st = {}

    # 1. 하드웨어/플랫폼
    def platform():
        rel = open("/etc/nv_tegra_release").readline().strip()[:40]
        smi = subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], capture_output=True, text=True).stdout.strip()
        return "Thor" in smi, f"{smi} | {rel}"
    check("플랫폼: Jetson AGX Thor GPU", platform)

    # 2. 로컬 LLM (툴콜)
    def llm():
        m = httpx.get(a.llm + "/models", timeout=10).json()["models"][0]["name"]
        tools = [{"type": "function", "function": {"name": "plan_weld", "description": "용접 계획",
                  "parameters": {"type": "object", "properties": {"weave": {"type": "string", "enum": ["none", "zigzag", "triangle", "circle", "crescent"]}}, "required": ["weave"]}}}]
        t = time.time()
        r = httpx.post(a.llm + "/chat/completions", timeout=120, json={
            "model": m, "messages": [{"role": "user", "content": "삼각 위빙으로 용접 계획 세워"}], "tools": tools,
            "max_tokens": 200, "temperature": 0}).json()
        tc = r["choices"][0]["message"].get("tool_calls") or []
        args = json.loads(tc[0]["function"]["arguments"]) if tc else {}
        tm = r.get("timings", {})
        # 판정은 실제 시스템과 동일하게 서버 정규화(normalize_params: '삼각'→triangle) 후 값으로. 원시 값도 함께 기록
        sys.path.insert(0, ROOT)
        from weldbot.server import normalize_params
        norm = normalize_params(args).get("weave")
        return bool(tc) and norm == "triangle", f"model={m}, tool={tc[0]['function']['name'] if tc else None} raw={args} → {norm}, {time.time()-t:.1f}s, decode {tm.get('predicted_per_second', 0):.0f} tok/s"
    check("로컬 LLM 툴콜 (llama.cpp)", llm)

    # 3. 서버
    def server():
        s = c.get("/api/status").json()
        st["status"] = s
        return "q" in s and len(s["q"]) == 7, f"workpiece={s.get('workpiece', {}).get('kind')}, real={s.get('real', {}).get('connected')}"
    if not check("제어 서버 상태 API", server):
        return finish()
    check("웹 UI 제공", lambda: ((r := c.get("/")).status_code == 200 and "<" in r.text, f"{len(r.text)} bytes"))
    check("3D 모델 기하 API", lambda: ((m := c.get("/api/model").json()) and len(m["bodies"]) == 9, f"bodies={len(m['bodies'])} (링크 8 + 토치)"))

    # 4. 비전 → 계획 → 게이트 → 시뮬 실행
    check("공작물 설정 (T-필릿)", lambda: (c.post("/api/workpiece", json={"kind": "fillet", "y0": 0.01, "yaw_deg": 5}).json()["ok"], "fillet y0=10mm yaw=5°"))

    def scan():
        r = c.post("/api/scan").json()
        e = r.get("error_vs_truth_mm", {})
        return r["n"] >= 1 and e.get("mean", 99) < 2.0, f"type={r['info'].get('joint_type')}, 횡오차 {e.get('mean')} mm"
    check("용접선 비전 인식", scan)

    def plan():
        r = c.post("/api/plan", json={"params": {"weave": "zigzag", "travel_speed_mm_s": 8}}).json()
        st["plan"] = r["plan_id"]
        rep, sim = r["report"], r.get("sim", {})
        dep = sim.get("deposit_err_mm", {}).get("mean")
        return rep["ok"] and rep.get("sim_verified"), f"plan={r['plan_id']} score={rep['quality_score']} sim_verified={rep.get('sim_verified')} deposit={dep} mm"
    check("용접 계획 + 물리 시뮬 검증", plan)

    def gate():
        if st["status"].get("real", {}).get("connected"):
            return True, "실기 연결 상태라 생략"
        r = c.post("/api/execute", json={"plan_id": st.get("plan", "x"), "target": "real"})
        if r.status_code == 200:      # 거부하지 않고 실행을 시작했다면 실패 — 정리 후 보고
            c.post("/api/stop"); wait_idle(c, 60)
        return r.status_code in (400, 403), f"HTTP {r.status_code}: {r.json().get('detail')}"
    check("시뮬 우선 게이트 (미연결 실기 거부)", gate)

    def sim_exec():
        n0 = 0
        r = c.post("/api/execute", json={"plan_id": st["plan"], "target": "sim"}).json()
        ok = wait_idle(c, 120)
        b = c.get("/api/bead").json()
        return ok and b["n"] > 50, f"duration {r.get('duration_s')} s, bead points {b['n']}"
    check("디지털 트윈 실시간 실행 (sim)", sim_exec)

    def inspect():
        r = c.post("/api/inspect", timeout=300)
        if r.status_code == 404:
            return False, "엔드포인트 없음"
        j = r.json()
        return j.get("verdict") in ("pass", "합격", "PASS") or str(j.get("verdict", "")).lower().startswith("pass"), \
            f"verdict={j.get('verdict')}, coverage={j.get('coverage_pct')}%, lateral={j.get('lateral_mm', {}).get('mean')} mm"
    check("용접 후 검사 (/api/inspect)", inspect)

    # 5. 실기 경로 (Mock 서보 버스)
    def mock_real():
        if st["status"].get("real", {}).get("connected"):
            return True, "이미 실기 연결됨 — 생략"
        c.post("/api/real/connect", json={"bus": "mock"}).raise_for_status()
        try:
            c.post("/api/home", params={"target": "real"})
            wait_idle(c, 60)
            # 가상 카메라 인식 계획은 실기 거부(403)가 정상 — 실물 연결 후 자동 계획은 지그(CAD) 좌표(cad_jig)
            g = c.post("/api/execute", json={"plan_id": st["plan"], "target": "real"})
            if g.status_code != 403:
                return False, f"가상 카메라 계획이 실기로 실행됨(HTTP {g.status_code}) — 안전 가드 실패"
            p = c.post("/api/plan", json={"params": {"weave": "zigzag"}, "source": "auto"}).json()
            if p["report"].get("seam_source") != "cad_jig":
                return False, f"실물 연결 후 계획 출처 {p['report'].get('seam_source')} (기대 cad_jig)"
            r = c.post("/api/execute", json={"plan_id": p["plan_id"], "target": "real"})
            if r.status_code != 200:
                return False, f"execute real HTTP {r.status_code} {r.text[:120]}"
            ok = wait_idle(c, 300)   # 미리보기(sim)→실기 자동 전환이면 2×duration
            s = c.get("/api/status").json()
            return ok and s["real"]["connected"], f"가상카메라 계획 403 ✓, cad_jig 계획 실기 실행 ✓, mock real q={s['real'].get('q', [])[:3]}"
        finally:
            c.post("/api/real/disconnect")
    check("실기 제어 경로 (Mock 서보, 게이트 통과 후)", mock_real)

    # 6. 에이전트 (OpenClaw)
    if not a.skip_openclaw:
        def agent():
            t = time.time()
            r = c.post("/api/agent/chat", json={"message": "겹치기 이음으로 바꾸고 위빙 없이 6mm/s 로 계획해서 시뮬로 실행해줘. 결과 점수만 짧게.",
                                                 "session": f"acceptance-{int(t)}", "backend": "openclaw"}, timeout=900).json()
            wait_idle(c, 120)
            s = c.get("/api/status").json()
            wp = s.get("workpiece", {}).get("kind")
            reply = (r.get("reply") or "")[:160].replace("\n", " ")
            return r.get("backend") == "openclaw" and wp == "lap" and bool(s.get("plans")), f"backend={r.get('backend')}, workpiece={wp}, {time.time()-t:.0f}s, reply: {reply}"
        check("OpenClaw 에이전트 E2E (자연어→실행)", agent)
        oc = shutil.which("openclaw") or os.path.expanduser("~/.npm-global/bin/openclaw")
        check("OpenClaw CLI 설치", lambda: ((v := subprocess.run([oc, "--version"], capture_output=True, text=True, timeout=60).stdout.strip()) != "", v))

    # 7. ROS 2
    if not a.skip_ros:
        def ros():
            env = "source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash"
            launch = subprocess.Popen(["bash", "-c", f"{env} && exec ros2 launch weldbot_ros weldbot.launch.py server:={a.server}"],
                                      cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
            try:
                time.sleep(8)
                out = subprocess.run(["bash", "-c", f"{env} && timeout 6 ros2 topic hz /joint_states 2>&1 | head -2; "
                                      f"for i in 1 2 3; do n=$(ros2 service list --no-daemon --spin-time 3 | grep -c /weldbot/); [ $n -ge 6 ] && break; done; echo $n"], cwd=ROOT, capture_output=True, text=True).stdout
                rate = [l for l in out.splitlines() if "average rate" in l]
                nsrv = out.strip().splitlines()[-1] if out.strip() else "0"
                return bool(rate) and int(nsrv) >= 6, f"{rate[0].strip() if rate else 'no /joint_states'}, services={nsrv}"
            finally:
                os.killpg(launch.pid, 15)
        check("ROS 2 브리지 (/joint_states, 서비스)", ros)

    # 8. 단위 시험
    def tests():
        r = subprocess.run([sys.executable, "-m", "pytest", "-q", "tests/", "-p", "no:cacheprovider"], cwd=ROOT,
                           capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1", "WELDBOT_TEST_API": a.server}, timeout=900)
        last = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr[-200:]
        return r.returncode == 0, last
    check("회귀 테스트 (pytest)", tests)
    finish()


def finish():
    n = sum(r["pass"] for r in RESULTS)
    print(f"\n인수 시험: {n}/{len(RESULTS)} 통과")
    json.dump({"time": time.strftime("%Y-%m-%d %H:%M"), "passed": n, "total": len(RESULTS), "results": RESULTS},
              open(os.path.join(ROOT, "experiments", "E24_acceptance.json"), "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
