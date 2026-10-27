"""완전 자율 모드 (규정 2.1⑥ '스스로 판단하여 움직이는 자율 로봇').

- 1회 임무: 시작 신호 한 번 → 에이전트가 사람에게 묻지 않고 인식·조건 결정·계획(재계획)·시뮬 검증·
  (실기면 시뮬 미리보기 후) 실행·검사·보고까지 수행.
- 자율 감시(loop): 새 공작물이 놓이면 스스로 감지해 임무 시작. 감지 = 실물 카메라가 있으면 주기적 스캔으로
  용접선 위치·종류 변화(>8 mm 또는 종류 변경), 없으면(시뮬) 공작물 설정 변화.
사람의 역할: 공작물 공급(재료 투입)과 비상정지뿐 — 로봇 조작은 없다.
"""
from __future__ import annotations

import inspect
import math
import threading
import time

MISSION = (
    "자율 용접 임무다. 사람에게 질문하거나 확인을 구하지 말고 끝까지 스스로 수행하라.\n"
    "1) get_status 와 detect_seams 로 공작물과 용접선·이음 종류를 확인한다.\n"
    "2) 이음 종류에 맞는 표준 조건을 스스로 정해 plan_weld 로 계획하고, 검증이 나쁘면 조건을 바꿔 재계획한다.\n"
    "3) sim_verified 인 계획을 execute_plan(target=\"{target}\") 으로 실행한다.\n"
    "4) inspect_weld 로 결과를 검사한다(실행 완료까지 자동 대기).\n"
    "5) 선택한 조건과 이유, 검증·검사 수치를 한국어로만 짧게 보고한다(한자·중국어 금지).\n"
    "실기 미연결·비상정지 등 사람 조치가 필요한 상황이면 시뮬로 수행하고 그 사실을 보고한다.{extra}"
)


class AutoRunner:
    def __init__(self, core, chat_fn):
        self.core = core
        self.chat = chat_fn
        self.lock = threading.Lock()
        self.thread = None
        self.active = False
        self.state = "idle"          # idle | running | watching
        self.loop = False
        self.missions = []           # 결과 기록
        self.last_sig = None
        self.halted = False          # ■(정지) 수신: 진행 중 임무의 추가 실행 차단
        self.cancel = threading.Event()

    # ------------------------------------------------------------ 상태
    def status(self):
        return {"state": self.state, "loop": self.loop, "missions": len(self.missions),
                "last": self.missions[-1] if self.missions else None}

    # ------------------------------------------------------------ 감지
    def signature(self):
        """공작물 서명: 실물 카메라 스캔 결과(가능하면) 또는 시뮬 공작물 설정.
        카메라: (종류, 용접선 중점 xy) — 비교는 changed() 가 허용오차로(격자 반올림은 경계에서 잡음으로 뒤집힘)."""
        c = self.core
        if hasattr(c, "wrist_mode") and c.wrist_mode():
            try:
                sig = c.wrist_watch_signature()             # 손목 카메라 전용 구성(E67)
            except Exception:                               # 카메라·이동 오류로 감시 스레드가 죽지 않게(리뷰 M)
                return ("wrist", "error")
            return sig if sig is not None else ("wrist", "error")
        cam = c.camera_available() if hasattr(c, "camera_available") else False
        if cam:
            try:
                import os
                r = c.scan("camera", use_vlm=bool(os.environ.get("WELDBOT_OBLIQUE_CAMERA")))
                if r.get("seams"):
                    p = r["seams"][0]["points"]
                    mid = ((p[0][0] + p[-1][0]) / 2, (p[0][1] + p[-1][1]) / 2)
                    return ("cam", r["seams"][0]["joint_type"], round(mid[0], 4), round(mid[1], 4))
                # 지그 비움(None)은 '공작물 자체가 안 보임'만. 공작물은 보이는데 용접선만 못 찾으면(용접 후 비드가
                # 가리는 등) "noseam" — 재무장하지 않는다(리뷰: 재무장 후 검출이 돌아오면 같은 부품 재용접)
                px = (r.get("info") or {}).get("workpiece_px", 0)
                return ("cam", None) if px < 500 else ("cam", "noseam")
            except Exception:
                return ("cam", "error")
        w = c.wp
        b0 = w.boxes[0].center if w.boxes else [0, 0, 0]
        return ("sim", w.name, round(b0[0], 3), round(b0[1], 3), len(w.seams))

    @staticmethod
    def changed(sig, last, tol_m=0.008) -> bool:
        """새 공작물인가: 종류가 바뀌었거나 용접선 중점이 tol 이상 이동(카메라), 또는 설정이 바뀜(시뮬)."""
        if last is None or sig[0] != last[0] or len(sig) != len(last):
            return True
        if sig[0] == "cam":
            return sig[1] != last[1] or math.hypot(sig[2] - last[2], sig[3] - last[3]) > tol_m
        if sig[0] == "wrist":       # 손목 감시: 공작물 영역의 중심 이동(화소)·면적 변화
            if sig[1] != last[1] or len(sig) < 5 or len(last) < 5:
                return sig[1] != last[1]
            return math.hypot(sig[2] - last[2], sig[3] - last[3]) > 6.0 or abs(sig[4] - last[4]) > 0.2 * max(last[4], 1)
        return sig != last

    # ------------------------------------------------------------ 실행
    def run_mission(self, goal=None, target="auto", backend="auto"):
        c = self.core
        real_ok = c.real is not None and c.real.connected and not c.real.estop
        tgt = ("real" if real_ok else "sim") if target == "auto" else target
        if tgt == "real" and not real_ok:
            tgt = "sim"
        extra = f"\n추가 목표: {goal}" if goal else ""
        msg = MISSION.format(target=tgt, extra=extra)
        n = len(self.missions) + 1
        if hasattr(c, "wrist_mode") and c.wrist_mode():
            c.scan_fresh = False            # 새 공작물 — 계획 전에 반드시 손목 스캔(서버가 보장, E67)
        c.log("auto", f"자율 임무 #{n} 시작 (대상: {tgt}, 에이전트: {backend})")
        t0 = time.time()
        try:
            kw = {"cancel": self.cancel} if "cancel" in inspect.signature(self.chat).parameters else {}
            res = self.chat(msg, f"auto-{n}-{int(t0)}", backend, **kw)
        except Exception as e:
            res = {"error": str(e), "reply": f"오류: {e}"}
        # 실행이 남아 있으면 완료까지 대기(에이전트가 inspect 를 생략했어도 기록은 완료 후)
        for _ in range(600):
            if c.exec is None:
                break
            time.sleep(0.5)
        if self.halted:
            res["error"] = res.get("error") or "정지(■)로 중단"
        rec = {"n": n, "target": tgt, "backend": res.get("backend"), "wall_s": round(time.time() - t0, 1),
               "reply": (res.get("reply") or res.get("error") or "")[:1500], "error": res.get("error")}
        self.missions.append(rec)
        c.log("auto", f"자율 임무 #{n} 완료 ({rec['wall_s']} s)" + (f" — 오류: {rec['error']}" if rec["error"] else ""))
        return rec

    def _worker(self, goal, target, backend, interval):
        try:
            if not self.loop:
                self.state = "running"
                self.run_mission(goal, target, backend)
                return
            self.state = "watching"
            self.core.log("auto", "자율 감시 시작 — 새 공작물이 놓이면 스스로 용접합니다")
            empty = 0
            while self.active:
                sig = self.signature()
                # 지그가 비었다(연속 2회 미검출 — 1회 미검출로 같은 공작물을 다시 용접하지 않게) → 다음에 놓이는
                # 공작물은 같은 종류·같은 자리여도 '새 공작물'(공장 라인: 동일 부품이 같은 지그에 반복 투입)
                empty = empty + 1 if sig[1] is None else 0
                if empty >= 2 and self.last_sig is not None:
                    self.last_sig = None
                    self.core.log("auto", "지그 비어 있음 확인 — 다음 공작물을 기다림")
                # 스캔(수 초) 중에 끄기·■ 가 들어왔으면 임무를 시작하지 않는다(리뷰 #2)
                if self.active and sig[1] not in (None, "error", "noseam") and self.changed(sig, self.last_sig):
                    self.state = "running"
                    self.run_mission(goal, target, backend)
                    after = self.signature()
                    # 임무 후 서명으로 '처리 완료' 기록 — 용접선이 안 보이면(비드가 가림 등) 임무 전 서명 유지(리뷰 #3)
                    self.last_sig = after if after[1] not in (None, "error", "noseam") else sig
                    self.state = "watching"
                for _ in range(int(interval / 0.5)):
                    if not self.active:
                        break
                    time.sleep(0.5)
        finally:
            if threading.current_thread() is self.thread:     # 옛 작업 스레드가 새 감시를 끄지 않게(리뷰 #1)
                self.state = "idle"
                self.active = False

    def start(self, goal=None, target="auto", loop=False, backend="auto", interval=5.0):
        with self.lock:
            if self.active:
                return {"ok": False, "detail": "이미 자율 모드 실행 중", **self.status()}
            if self.thread is not None and self.thread.is_alive():
                # 끄기·■ 후에도 진행 중이던 임무(에이전트 응답 대기)가 아직 끝나지 않음 — 겹쳐 돌리지 않는다(리뷰 #1)
                return {"ok": False, "detail": "이전 임무가 아직 끝나지 않음(에이전트 응답 대기) — 잠시 후 다시", **self.status()}
            self.active, self.loop, self.halted = True, bool(loop), False
            self.cancel = threading.Event()
            if loop:
                self.last_sig = None
            self.thread = threading.Thread(target=self._worker, args=(goal, target, backend, interval), daemon=True)
            self.thread.start()
        return {"ok": True, **self.status()}

    def halt(self):
        """비상정지(■) 연동: 감시 종료 + 진행 중 임무의 execute 차단(Core.execute 가 확인)."""
        self.halted = True
        self.active = False
        self.cancel.set()
        self.core.log("auto", "정지(■) 수신 — 자율 모드 해제, 진행 중 임무의 추가 실행 차단")

    def stop(self):
        self.active = False
        self.core.log("auto", "자율 모드 정지 요청 — 진행 중 임무는 끝까지 수행 후 종료(즉시 정지는 ■)")
        return {"ok": True, **self.status()}
