#!/usr/bin/env bash
# OpenClaw 게이트웨이(루프백 전용). WeldBot 웹 UI 의 에이전트 채팅이 /v1/chat/completions 로 접속한다.
export PATH=$HOME/.npm-global/bin:$PATH
export OPENCLAW_GATEWAY_TOKEN=$(cat /home/ubuntu/project/IRC2026/openclaw/.gateway_token)
exec openclaw gateway run --bind loopback --port 18789
