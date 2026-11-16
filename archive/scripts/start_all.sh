#!/usr/bin/env bash
# 대회 당일 원클릭 기동: LLM(:8080) → WeldBot 서버(:8765) → OpenClaw 게이트웨이(:18789)
# 사용: ./scripts/start_all.sh        (이미 떠 있는 서비스는 건너뜀)
#      ./scripts/start_all.sh stop   (모두 종료)
set -u
ROOT=/home/ubuntu/project/IRC2026
LOG=$ROOT/logs; mkdir -p $LOG
cd $ROOT
port_pid() { ss -ltnp 2>/dev/null | grep ":$1 " | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2; }
wait_port() { for _ in $(seq 1 "$2"); do [ -n "$(port_pid $1)" ] && return 0; sleep 1; done; return 1; }

if [ "${1:-}" = "stop" ]; then
  for p in 18789 8765 8080; do pid=$(port_pid $p); [ -n "$pid" ] && kill "$pid" && echo "stopped :$p (pid $pid)"; done
  exit 0
fi

if [ -z "$(port_pid 8080)" ]; then
  echo "[1/3] LLM 서버 시작 (Qwen3.6-35B-A3B Q8_0, 로드 ~10 s)"
  MODEL=${MODEL:-qwen36} nohup ./scripts/run_llm.sh > $LOG/llm.log 2>&1 &
  wait_port 8080 120 || { echo "LLM 기동 실패: $LOG/llm.log"; exit 1; }
  for _ in $(seq 1 120); do curl -sf localhost:8080/health >/dev/null && break; sleep 1; done
else echo "[1/3] LLM 이미 실행 중"; fi

if [ -z "$(port_pid 8765)" ]; then
  echo "[2/3] WeldBot 서버 시작"
  nohup ./scripts/run_server.sh > $LOG/server.log 2>&1 &
  wait_port 8765 60 || { echo "서버 기동 실패: $LOG/server.log"; exit 1; }
else echo "[2/3] 서버 이미 실행 중"; fi

if [ -z "$(port_pid 18789)" ]; then
  echo "[3/3] OpenClaw 게이트웨이 시작"
  nohup ./scripts/run_openclaw_gateway.sh > $LOG/openclaw.log 2>&1 &
  wait_port 18789 90 || echo "  (경고) 게이트웨이 미기동 → 웹 UI 는 내장 에이전트로 자동 대체"
else echo "[3/3] 게이트웨이 이미 실행 중"; fi

echo
curl -s localhost:8765/api/llm/health; echo
IP=$(hostname -I | awk '{print $1}')
echo "웹 UI:  http://$IP:8765/   (대회 모드 체크 → 자연어 지시만 노출)"
TS=$(tailscale ip -4 2>/dev/null | head -1)
[ -n "$TS" ] && echo "        http://$TS:8765/   (Tailscale 원격 접속, MagicDNS: http://$(tailscale status --self 2>/dev/null | awk 'NR==1{print $2}'):8765/)"
echo "로그:   $LOG/"
