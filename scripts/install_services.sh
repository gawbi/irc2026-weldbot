#!/usr/bin/env bash
# (선택) 부팅 시 자동 기동: systemd --user 유닛 3개(LLM → 서버 → OpenClaw 게이트웨이).
# 대회 PC 에서만 실행. 해제: systemctl --user disable --now weldbot-{llm,server,openclaw}
set -e
ROOT=/home/ubuntu/project/IRC2026
U=~/.config/systemd/user; mkdir -p $U
mk() { cat > $U/$1.service <<UNIT
[Unit]
Description=$2
After=network.target $3
Requires=$3

[Service]
ExecStart=$4
Restart=on-failure
RestartSec=3

[Install]
WantedBy=default.target
UNIT
}
mk weldbot-llm "WeldBot LLM (llama.cpp, Qwen3.6-35B-A3B)" "" "$ROOT/scripts/run_llm.sh"
mk weldbot-server "WeldBot server :8765" "weldbot-llm.service" "$ROOT/scripts/run_server.sh"
mk weldbot-openclaw "WeldBot OpenClaw gateway :18789" "weldbot-server.service" "$ROOT/scripts/run_openclaw_gateway.sh"
sed -i 's/^Requires=$//' $U/weldbot-llm.service
systemctl --user daemon-reload
systemctl --user enable weldbot-llm weldbot-server weldbot-openclaw
loginctl enable-linger "$USER" || true
echo "설치 완료. 지금 시작: systemctl --user start weldbot-openclaw (의존 서비스 함께 기동)"
