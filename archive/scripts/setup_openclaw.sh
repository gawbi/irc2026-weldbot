#!/usr/bin/env bash
# OpenClaw(로컬) 설정: llama.cpp 프로바이더 + weldbot 스킬 + exec 허용목록(weldbot CLI만).
set -e
ROOT=/home/ubuntu/project/IRC2026
export PATH=$HOME/.npm-global/bin:$PATH
mkdir -p ~/.openclaw/workspace/skills
TOKEN=$(cat $ROOT/openclaw/.gateway_token)
if [ -f ~/.openclaw/openclaw.json ]; then cp ~/.openclaw/openclaw.json ~/.openclaw/openclaw.json.bak.$(date +%s); fi
sed "s/__TOKEN__/$TOKEN/" $ROOT/openclaw/openclaw.json.template > ~/.openclaw/openclaw.json
chmod 600 ~/.openclaw/openclaw.json
rm -rf ~/.openclaw/workspace/skills/weldbot; cp -r $ROOT/openclaw/skills/weldbot ~/.openclaw/workspace/skills/weldbot   # 심볼릭 링크는 symlink-escape 로 거부됨
# 워크스페이스 AGENTS.md 에 WeldBot 명령 요약 주입(스킬 탐색 왕복 생략 → E47: 33.7 s → 25.1 s), 중복 방지
if ! grep -q "WeldBot 용접 로봇" ~/.openclaw/workspace/AGENTS.md 2>/dev/null; then
  cat $ROOT/openclaw/AGENTS_weldbot.md >> ~/.openclaw/workspace/AGENTS.md
fi
openclaw config validate || true
ln -sfn $ROOT/openclaw/bin/weldbot $HOME/.npm-global/bin/weldbot
openclaw approvals allowlist add --agent "*" "$HOME/.npm-global/bin/weldbot" || true
openclaw approvals allowlist add --agent "*" "$ROOT/openclaw/bin/weldbot" || true
echo "gateway token: $ROOT/openclaw/.gateway_token"
